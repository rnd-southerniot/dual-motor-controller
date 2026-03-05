#include "balance_controller.h"
#include "board_config.h"
#include "imu_filter.h"
#include "uart_protocol.h"

void Balance_Init(BalanceController *bc, SpeedController *spd0, SpeedController *spd1)
{
    bc->speed[0]       = spd0;
    bc->speed[1]       = spd1;
    bc->state          = BAL_IDLE;
    bc->setpoint_deg   = 0.0f;
    bc->kd_rate        = BALANCE_KD_RATE_DEFAULT;
    bc->prev_speed_cmd = 0.0f;
    bc->arming_ticks   = 0;
    bc->active         = 0;

    PID_Init(&bc->pid,
             BALANCE_KP_DEFAULT,
             BALANCE_KI_DEFAULT,
             0.0f,  /* D-term handled via gyro rate */
             -BALANCE_OUTPUT_LIMIT,
             BALANCE_OUTPUT_LIMIT,
             BALANCE_INTEGRAL_LIMIT);

    /* Velocity loop (outer) */
    bc->vel.kp             = VELOCITY_KP_DEFAULT;
    bc->vel.ki             = VELOCITY_KI_DEFAULT;
    bc->vel.integral       = 0.0f;
    bc->vel.output         = 0.0f;
    bc->vel.integral_limit = VELOCITY_INTEGRAL_LIMIT;
    bc->vel.output_limit   = VELOCITY_OUTPUT_LIMIT;
}

void Balance_Start(BalanceController *bc)
{
    if (bc->state == BAL_FALLEN || bc->state == BAL_IDLE) {
        bc->state = BAL_ARMING;
    }
    bc->arming_ticks   = 0;
    bc->prev_speed_cmd = 0.0f;
    PID_Reset(&bc->pid);

    /* Reset velocity loop */
    bc->vel.integral = 0.0f;
    bc->vel.output   = 0.0f;

    /* Set speed PID gains for balance mode */
    for (int i = 0; i < 2; i++) {
        Speed_SetGains(bc->speed[i],
                       BALANCE_SPEED_KP, BALANCE_SPEED_KI, BALANCE_SPEED_KD);
        Speed_SetTarget(bc->speed[i], 0.0f);
    }

    bc->active = 1;
}

void Balance_Stop(BalanceController *bc)
{
    Speed_Stop(bc->speed[0]);
    Speed_Stop(bc->speed[1]);
    PID_Reset(&bc->pid);

    /* Restore default speed gains */
    for (int i = 0; i < 2; i++) {
        Speed_SetGains(bc->speed[i],
                       DEFAULT_SPEED_KP, DEFAULT_SPEED_KI, DEFAULT_SPEED_KD);
    }

    bc->vel.integral   = 0.0f;
    bc->vel.output     = 0.0f;
    bc->state          = BAL_IDLE;
    bc->active         = 0;
    bc->arming_ticks   = 0;
    bc->prev_speed_cmd = 0.0f;
}

void Balance_Tick(BalanceController *bc, float dt)
{
    float tilt = IMU_GetTiltDeg();
    /* Effective setpoint = manual trim + velocity loop output */
    float effective_setpoint = bc->setpoint_deg + bc->vel.output;
    float tilt_err = tilt - effective_setpoint;

    switch (bc->state) {
        case BAL_IDLE:
            return;

        case BAL_ARMING: {
            float abs_err = tilt_err < 0.0f ? -tilt_err : tilt_err;
            if (abs_err <= BALANCE_ARMING_GATE_DEG) {
                bc->arming_ticks++;
                if (bc->arming_ticks >= BALANCE_ARMING_TICKS) {
                    PID_Reset(&bc->pid);
                    bc->prev_speed_cmd = 0.0f;
                    bc->state = BAL_BALANCING;
                }
            } else {
                bc->arming_ticks = 0;
            }
            return;
        }

        case BAL_BALANCING: {
            float abs_err = tilt_err < 0.0f ? -tilt_err : tilt_err;
            if (abs_err > BALANCE_FALL_THRESHOLD) {
                Speed_Stop(bc->speed[0]);
                Speed_Stop(bc->speed[1]);
                bc->state  = BAL_FALLEN;
                bc->active = 0;
                UART_Send("BAL FALLEN\r\n");
                return;
            }

            /* No deadband — always correct, even tiny errors.
             * Deadband caused uncorrected gyro drift accumulation (Run 5: 17s → fall). */

            /* P+I term from tilt error (via PID controller) */
            float pi_cmd = PID_Update(&bc->pid, tilt_err, dt);

            /* D-term from gyro rate directly (CPS per deg/s) */
            float rate = IMU_GetRateDPS();
            float d_cmd = bc->kd_rate * rate;

            /* Danger zone: boost P-term for aggressive recovery */
            if (abs_err > BALANCE_DANGER_ZONE_DEG) {
                pi_cmd *= BALANCE_DANGER_KP_MULT;
            }

            /* Combined speed setpoint in CPS */
            float speed_cmd = pi_cmd + d_cmd;

            /* Slew-rate limiter: prevent violent speed reversals that
             * overshoot due to motor/gearbox inertia (Run 7 analysis) */
            float max_slew = BALANCE_SLEW_RATE * dt;
            float delta = speed_cmd - bc->prev_speed_cmd;
            if (delta > max_slew)  delta = max_slew;
            if (delta < -max_slew) delta = -max_slew;

            /* Bypass slew limiter in danger zone for emergency response */
            if (abs_err > BALANCE_DANGER_ZONE_DEG) {
                /* No slew limit — full authority */
            } else {
                speed_cmd = bc->prev_speed_cmd + delta;
            }

            /* Output saturation */
            if (speed_cmd > BALANCE_OUTPUT_LIMIT) speed_cmd = BALANCE_OUTPUT_LIMIT;
            if (speed_cmd < -BALANCE_OUTPUT_LIMIT) speed_cmd = -BALANCE_OUTPUT_LIMIT;

            bc->prev_speed_cmd = speed_cmd;

            /* Drive both speed controllers with same target */
            Speed_SetTarget(bc->speed[0], speed_cmd);
            Speed_SetTarget(bc->speed[1], speed_cmd);

            /* Tick speed controllers to update motor PWM */
            Speed_Tick(bc->speed[0], dt);
            Speed_Tick(bc->speed[1], dt);
            return;
        }

        case BAL_FALLEN:
            return;

        default:
            return;
    }
}

void Balance_VelocityTick(BalanceController *bc, float dt)
{
    if (bc->state != BAL_BALANCING) return;

    /* Average wheel velocity from both encoders */
    float vel0 = Encoder_GetSpeedCPS(bc->speed[0]->encoder);
    float vel1 = Encoder_GetSpeedCPS(bc->speed[1]->encoder);
    float wheel_vel = (vel0 + vel1) * 0.5f;

    /* Target: zero velocity (station-keeping) */
    float vel_err = 0.0f - wheel_vel;

    /* PI controller: output is tilt setpoint adjustment */
    bc->vel.integral += vel_err * dt;
    if (bc->vel.integral > bc->vel.integral_limit)
        bc->vel.integral = bc->vel.integral_limit;
    if (bc->vel.integral < -bc->vel.integral_limit)
        bc->vel.integral = -bc->vel.integral_limit;

    float output = bc->vel.kp * vel_err + bc->vel.ki * bc->vel.integral;
    if (output > bc->vel.output_limit)  output = bc->vel.output_limit;
    if (output < -bc->vel.output_limit) output = -bc->vel.output_limit;

    bc->vel.output = output;
}

void Balance_SetTrim(BalanceController *bc, float setpoint_deg)
{
    bc->setpoint_deg = setpoint_deg;
}

void Balance_SetGains(BalanceController *bc, float kp, float ki, float kd)
{
    PID_SetGains(&bc->pid, kp, ki, 0.0f);
    bc->kd_rate = kd;
}

void Balance_SetVelocityGains(BalanceController *bc, float kp, float ki)
{
    bc->vel.kp = kp;
    bc->vel.ki = ki;
}

BalanceState Balance_GetState(const BalanceController *bc)
{
    return bc->state;
}

float Balance_GetSetpoint(const BalanceController *bc)
{
    return bc->setpoint_deg;
}

float Balance_GetSpeedTarget(const BalanceController *bc)
{
    if (bc->state != BAL_BALANCING) return 0.0f;
    return Speed_GetTarget(bc->speed[0]);
}

float Balance_GetSpeedCmd(const BalanceController *bc)
{
    return bc->prev_speed_cmd;
}

float Balance_GetVelocitySetpoint(const BalanceController *bc)
{
    return bc->vel.output;
}
