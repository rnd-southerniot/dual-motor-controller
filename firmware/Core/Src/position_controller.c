#include "position_controller.h"
#include "board_config.h"

static float clamp_f(float val, float lo, float hi)
{
    if (val < lo) return lo;
    if (val > hi) return hi;
    return val;
}

static float abs_f(float v) { return (v < 0.0f) ? -v : v; }

void Position_Init(PositionController *pc, SpeedController *sc,
                   Encoder *enc, MotorDriver *mot)
{
    pc->speed_ctrl    = sc;
    pc->encoder       = enc;
    pc->motor         = mot;
    pc->kp            = DEFAULT_POSITION_KP;
    pc->ki            = DEFAULT_POSITION_KI;
    pc->kd            = DEFAULT_POSITION_KD;
    pc->integral      = 0.0f;
    pc->target_counts = 0;
    pc->active        = 0;
    pc->arrived       = 0;
}

void Position_SetTarget(PositionController *pc, int32_t counts)
{
    pc->target_counts = counts;
    pc->arrived       = 0;
    pc->integral      = 0.0f;
    pc->active        = 1;
}

void Position_Tick(PositionController *pc, float dt_sec)
{
    float pos_error, speed_target, speed_cps;
    int32_t abs_err;

    if (!pc->active) return;

    pos_error = (float)(pc->target_counts - Encoder_GetCount(pc->encoder));
    speed_cps = Encoder_GetSpeedCPS(pc->encoder);
    abs_err = (pos_error >= 0.0f) ? (int32_t)pos_error : -(int32_t)pos_error;

    /* Check if arrived: within deadband and low speed */
    if (abs_err <= POSITION_DEADBAND_COUNTS && abs_f(speed_cps) < POSITION_SETTLE_SPEED_CPS) {
        pc->arrived = 1;
        pc->integral = 0.0f;
        Speed_Stop(pc->speed_ctrl);
        return;
    }

    /* Position PID generates speed setpoint */
    speed_target = pc->kp * pos_error;

    /* Integral term for steady-state error correction */
    pc->integral += pos_error * dt_sec;
    pc->integral = clamp_f(pc->integral, -500.0f, 500.0f);
    speed_target += pc->ki * pc->integral;

    /* Derivative damping (on measured speed, not error derivative) */
    speed_target -= pc->kd * speed_cps;

    /* Ensure minimum speed to overcome motor dead zone */
    if (abs_f(pos_error) > (float)POSITION_DEADBAND_COUNTS) {
        if (speed_target > 0.0f && speed_target < POSITION_MIN_SPEED_CPS) {
            speed_target = POSITION_MIN_SPEED_CPS;
        } else if (speed_target < 0.0f && speed_target > -POSITION_MIN_SPEED_CPS) {
            speed_target = -POSITION_MIN_SPEED_CPS;
        }
    }

    speed_target = clamp_f(speed_target, -MOTOR_MAX_SPEED_CPS, MOTOR_MAX_SPEED_CPS);

    Speed_SetTarget(pc->speed_ctrl, speed_target);
    Speed_Tick(pc->speed_ctrl, dt_sec);
}

void Position_Stop(PositionController *pc)
{
    pc->active   = 0;
    pc->integral = 0.0f;
    Speed_Stop(pc->speed_ctrl);
}

void Position_SetGains(PositionController *pc, float kp, float ki, float kd)
{
    pc->kp = kp;
    pc->ki = ki;
    pc->kd = kd;
}

uint8_t Position_HasArrived(const PositionController *pc)
{
    return pc->arrived;
}
