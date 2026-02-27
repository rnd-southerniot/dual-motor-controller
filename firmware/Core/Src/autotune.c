#include "autotune.h"
#include "board_config.h"
#include "uart_protocol.h"

static float abs_f(float v) { return (v < 0.0f) ? -v : v; }
static int32_t abs_i32(int32_t v) { return (v < 0) ? -v : v; }

static float clamp_f(float val, float lo, float hi)
{
    if (val < lo) return lo;
    if (val > hi) return hi;
    return val;
}

static int16_t clamp_pwm(int32_t val)
{
    if (val > MOTOR_PWM_MAX_PERMILLE) return (int16_t)MOTOR_PWM_MAX_PERMILLE;
    if (val < MOTOR_PWM_MIN_PERMILLE) return (int16_t)MOTOR_PWM_MIN_PERMILLE;
    return (int16_t)val;
}

/* Run motor at given PWM for duration, return encoder delta and speed */
static uint8_t motor_run_and_check(MotorDriver *mot, Encoder *enc,
                                   int16_t pwm, uint32_t duration_ms,
                                   int32_t *delta, int32_t *speed_cps)
{
    int32_t start_count;
    uint32_t start_ms, now;

    Encoder_Reset(enc);
    start_count = Encoder_GetCount(enc);
    start_ms = HAL_GetTick();

    Motor_SetOutput(mot, pwm);

    /* Poll encoder while motor runs (tight loop for accuracy) */
    while (1) {
        now = HAL_GetTick();
        if ((now - start_ms) >= duration_ms) break;
        Encoder_Poll(enc, now);
    }

    Motor_Stop(mot);
    Encoder_Poll(enc, HAL_GetTick());

    *delta = Encoder_GetCount(enc) - start_count;
    if (duration_ms > 0) {
        *speed_cps = (int32_t)(((float)(*delta) * 1000.0f) / (float)duration_ms);
    } else {
        *speed_cps = 0;
    }

    /* Wait for motor to settle */
    HAL_Delay(300);

    return (abs_i32(*delta) > 10) ? 1U : 0U;
}

uint8_t Autotune_Speed(MotorDriver *mot, Encoder *enc,
                       int16_t pwm_permille, uint32_t run_ms,
                       TuningResult *result, PlantModel *plant)
{
    int32_t delta, speed_cps;
    float gain_sum = 0.0f;
    uint8_t gain_count = 0U;
    int16_t test_pwms[3];
    uint8_t i;

    pwm_permille = clamp_pwm((int32_t)pwm_permille);
    if (pwm_permille == 0) return 0U;
    if (run_ms == 0) run_ms = 1500U;

    /* Test three PWM points: nominal ±120 */
    test_pwms[0] = clamp_pwm((int32_t)(pwm_permille - 120));
    test_pwms[1] = clamp_pwm((int32_t)pwm_permille);
    test_pwms[2] = clamp_pwm((int32_t)(pwm_permille + 120));

    for (i = 0U; i < 3U; i++) {
        int16_t p = test_pwms[i];
        if (abs_i32((int32_t)p) < 180) continue;

        /* Forward */
        if (motor_run_and_check(mot, enc, p, run_ms, &delta, &speed_cps)) {
            gain_sum += abs_f((float)speed_cps) / (float)abs_i32((int32_t)p);
            gain_count++;
            UART_Sendf("MOTORCHECK,pwm=%d,dur_ms=%lu,delta=%ld,speed_cps=%ld\r\n",
                       (int)p, (unsigned long)run_ms, (long)delta, (long)speed_cps);
        }

        /* Reverse */
        if (motor_run_and_check(mot, enc, (int16_t)(-p), run_ms, &delta, &speed_cps)) {
            gain_sum += abs_f((float)speed_cps) / (float)abs_i32((int32_t)p);
            gain_count++;
            UART_Sendf("MOTORCHECK,pwm=%d,dur_ms=%lu,delta=%ld,speed_cps=%ld\r\n",
                       (int)(-p), (unsigned long)run_ms, (long)delta, (long)speed_cps);
        }
    }

    if (gain_count == 0U) return 0U;

    gain_sum /= (float)gain_count;
    if (gain_sum < 0.05f) return 0U;

    /* Populate plant model */
    if (plant) {
        plant->K = gain_sum;
        plant->T = 0.15f;      /* Approximate time constant */
        plant->L = 0.02f;      /* Approximate dead time */
        plant->deadzone = 150.0f;
        UART_Sendf("PLANT,K=%.3f,T=%.3f,L=%.3f,deadzone=%.0f\r\n",
                   (double)plant->K, (double)plant->T, (double)plant->L,
                   (double)plant->deadzone);
    }

    /* Compute PI gains from motor gain */
    result->kp = clamp_f(2.4f / gain_sum, 0.08f, 1.20f);
    result->ki = clamp_f(result->kp * 3.5f, 0.20f, 6.00f);
    result->kd = 0.0f;

    UART_Sendf("GAINS,speed_kp=%d,ki=%d,kd=0\r\n",
               (int)(result->kp * 1000.0f), (int)(result->ki * 1000.0f));

    return 1U;
}

uint8_t Autotune_Position(MotorDriver *mot, Encoder *enc,
                          float speed_kp, float speed_ki,
                          TuningResult *result)
{
    (void)mot;
    (void)enc;

    /* Position gains derived from speed gains:
     * Outer loop 3-5x slower than inner loop. */
    result->kp = clamp_f(speed_kp * 1.2f, 0.30f, 1.00f);
    result->ki = 0.0f;
    result->kd = clamp_f(speed_ki * 0.15f, 0.05f, 0.50f);

    UART_Sendf("GAINS,pos_kp=%d,ki=%d,kd=%d\r\n",
               (int)(result->kp * 1000.0f), (int)(result->ki * 1000.0f),
               (int)(result->kd * 1000.0f));

    return 1U;
}

uint8_t Autotune_RelayFeedback(MotorDriver *mot, Encoder *enc,
                               float target_cps, uint32_t run_ms,
                               TuningResult *result, PlantModel *plant)
{
    uint32_t start_ms, now;
    float speed, Ku, Tu;
    int16_t relay_hi = 600, relay_lo = -600;
    uint32_t last_cross_ms = 0;
    uint8_t above = 0, cross_count = 0;
    float period_sum = 0.0f;
    float amplitude_sum = 0.0f, peak_max = 0.0f, peak_min = 0.0f;
    uint8_t tracking_peak = 0;

    if (run_ms == 0) run_ms = 8000U;
    if (target_cps < 50.0f) target_cps = 500.0f;

    Encoder_Reset(enc);
    start_ms = HAL_GetTick();

    while (1) {
        now = HAL_GetTick();
        if ((now - start_ms) >= run_ms) break;

        Encoder_Poll(enc, now);
        speed = Encoder_GetSpeedCPS(enc);

        /* Relay: bang-bang around target */
        if (speed < target_cps) {
            Motor_SetOutput(mot, relay_hi);
            if (above) {
                /* Crossed from above to below */
                if (last_cross_ms > 0 && cross_count > 0) {
                    period_sum += (float)(now - last_cross_ms) * 2.0f;
                    amplitude_sum += (peak_max - peak_min);
                }
                last_cross_ms = now;
                cross_count++;
                peak_min = speed;
                peak_max = speed;
                tracking_peak = 1;
            }
            above = 0;
        } else {
            Motor_SetOutput(mot, relay_lo);
            above = 1;
        }

        if (tracking_peak) {
            if (speed > peak_max) peak_max = speed;
            if (speed < peak_min) peak_min = speed;
        }
    }

    Motor_Stop(mot);
    HAL_Delay(500);

    if (cross_count < 4) return 0U;

    /* Calculate ultimate gain and period */
    Tu = (period_sum / (float)(cross_count - 1)) / 1000.0f;
    float avg_amplitude = amplitude_sum / (float)(cross_count - 1);
    if (avg_amplitude < 1.0f) return 0U;

    Ku = (4.0f * (float)abs_i32((int32_t)relay_hi)) / (3.14159f * avg_amplitude);

    if (plant) {
        plant->K = avg_amplitude / (float)abs_i32((int32_t)relay_hi);
        plant->T = Tu * 0.63f;
        plant->L = Tu * 0.1f;
        plant->deadzone = 150.0f;
    }

    /* Ziegler-Nichols PI tuning from relay */
    result->kp = clamp_f(0.45f * Ku, 0.08f, 1.20f);
    result->ki = clamp_f(result->kp / (Tu * 0.83f), 0.20f, 6.00f);
    result->kd = 0.0f;

    UART_Sendf("RELAY,Ku=%.3f,Tu=%.3f,crosses=%u\r\n",
               (double)Ku, (double)Tu, (unsigned)cross_count);
    UART_Sendf("GAINS,speed_kp=%d,ki=%d,kd=0\r\n",
               (int)(result->kp * 1000.0f), (int)(result->ki * 1000.0f));

    return 1U;
}

uint8_t Autotune_CohenCoon(MotorDriver *mot, Encoder *enc,
                           int16_t pwm_permille, uint32_t run_ms,
                           TuningResult *result, PlantModel *plant)
{
    int32_t delta, speed_cps;
    float K, L, T, R;

    if (run_ms == 0) run_ms = 2000U;
    pwm_permille = clamp_pwm((int32_t)pwm_permille);
    if (abs_i32((int32_t)pwm_permille) < 180) return 0U;

    /* Step response to identify plant */
    if (!motor_run_and_check(mot, enc, pwm_permille, run_ms, &delta, &speed_cps)) {
        return 0U;
    }

    K = abs_f((float)speed_cps) / (float)abs_i32((int32_t)pwm_permille);
    if (K < 0.05f) return 0U;

    /* Approximate FOPDT parameters */
    L = 0.02f;     /* Dead time estimate */
    T = 0.15f;     /* Time constant estimate */
    R = L / T;     /* Delay ratio */

    if (plant) {
        plant->K = K;
        plant->T = T;
        plant->L = L;
        plant->deadzone = 150.0f;
    }

    /* Cohen-Coon PI formulas */
    result->kp = clamp_f((1.0f / K) * (T / L) * (0.9f + R / 12.0f),
                         0.08f, 1.20f);
    result->ki = clamp_f(result->kp / (L * (30.0f + 3.0f * R) / (9.0f + 20.0f * R)),
                         0.20f, 6.00f);
    result->kd = 0.0f;

    UART_Sendf("COHENCOON,K=%.3f,T=%.3f,L=%.3f,R=%.3f\r\n",
               (double)K, (double)T, (double)L, (double)R);
    UART_Sendf("GAINS,speed_kp=%d,ki=%d,kd=0\r\n",
               (int)(result->kp * 1000.0f), (int)(result->ki * 1000.0f));

    return 1U;
}
