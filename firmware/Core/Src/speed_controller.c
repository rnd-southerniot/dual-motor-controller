#include "speed_controller.h"
#include "board_config.h"

void Speed_Init(SpeedController *sc, Encoder *enc, MotorDriver *mot)
{
    float integral_limit;

    sc->encoder    = enc;
    sc->motor      = mot;
    sc->target_cps = 0.0f;
    sc->active     = 0;

    /* Integral limit: 900 / ki prevents windup */
    integral_limit = (DEFAULT_SPEED_KI > 0.001f)
                         ? (900.0f / DEFAULT_SPEED_KI)
                         : 500.0f;

    PID_Init(&sc->pid, DEFAULT_SPEED_KP, DEFAULT_SPEED_KI, DEFAULT_SPEED_KD,
             (float)MOTOR_PWM_MIN_PERMILLE, (float)MOTOR_PWM_MAX_PERMILLE,
             integral_limit);
}

void Speed_SetTarget(SpeedController *sc, float target_cps)
{
    sc->target_cps = target_cps;
    sc->active = 1;
}

void Speed_Tick(SpeedController *sc, float dt_sec)
{
    float error, pwm_cmd;

    if (!sc->active) return;

    error = sc->target_cps - Encoder_GetSpeedCPS(sc->encoder);
    pwm_cmd = PID_Update(&sc->pid, error, dt_sec);
    Motor_SetOutput(sc->motor, (int16_t)pwm_cmd);
}

void Speed_Stop(SpeedController *sc)
{
    sc->active = 0;
    sc->target_cps = 0.0f;
    PID_Reset(&sc->pid);
    Motor_Stop(sc->motor);
}

void Speed_SetGains(SpeedController *sc, float kp, float ki, float kd)
{
    float integral_limit;

    PID_SetGains(&sc->pid, kp, ki, kd);

    integral_limit = (ki > 0.001f) ? (900.0f / ki) : 500.0f;
    sc->pid.integral_limit = integral_limit;
}

float Speed_GetTarget(const SpeedController *sc)
{
    return sc->target_cps;
}
