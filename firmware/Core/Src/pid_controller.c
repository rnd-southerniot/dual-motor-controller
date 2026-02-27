#include "pid_controller.h"

static float clamp_f(float val, float lo, float hi)
{
    if (val < lo) return lo;
    if (val > hi) return hi;
    return val;
}

void PID_Init(PIDController *pid, float kp, float ki, float kd,
              float out_min, float out_max, float integral_limit)
{
    pid->kp             = kp;
    pid->ki             = ki;
    pid->kd             = kd;
    pid->integral       = 0.0f;
    pid->prev_error     = 0.0f;
    pid->output_min     = out_min;
    pid->output_max     = out_max;
    pid->integral_limit = integral_limit;
}

float PID_Update(PIDController *pid, float error, float dt_sec)
{
    float p_term, i_term, d_term, output;

    if (dt_sec <= 0.0f) return 0.0f;

    /* Proportional */
    p_term = pid->kp * error;

    /* Integral with anti-windup clamping */
    pid->integral += error * dt_sec;
    pid->integral = clamp_f(pid->integral, -pid->integral_limit, pid->integral_limit);
    i_term = pid->ki * pid->integral;

    /* Derivative */
    d_term = pid->kd * (error - pid->prev_error) / dt_sec;
    pid->prev_error = error;

    /* Combined output with saturation */
    output = p_term + i_term + d_term;
    output = clamp_f(output, pid->output_min, pid->output_max);

    return output;
}

void PID_Reset(PIDController *pid)
{
    pid->integral   = 0.0f;
    pid->prev_error = 0.0f;
}

void PID_SetGains(PIDController *pid, float kp, float ki, float kd)
{
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
}
