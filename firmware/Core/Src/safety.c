#include "safety.h"
#include "board_config.h"

static float abs_f(float v) { return (v < 0.0f) ? -v : v; }
static int32_t abs_i32(int32_t v) { return (v < 0) ? -v : v; }

void Safety_Init(SafetyMonitor *sm, MotorDriver *mot, Encoder *enc)
{
    sm->motor              = mot;
    sm->encoder            = enc;
    sm->active_fault       = FAULT_NONE;
    sm->last_cmd_ms        = 0;
    sm->stall_start_ms     = 0;
    sm->windup_start_ms    = 0;
    sm->motor_commanded    = 0;
    sm->stall_detect_active = 0;
}

void Safety_Tick(SafetyMonitor *sm, uint32_t now_ms, int16_t pwm,
                 float speed_cps, float integral, float integral_limit)
{
    if (sm->active_fault != FAULT_NONE) return;

    /* Encoder stall detection: motor running but no movement */
    if (abs_i32((int32_t)pwm) > 100) {
        if (abs_f(speed_cps) < 5.0f) {
            if (!sm->stall_detect_active) {
                sm->stall_start_ms = now_ms;
                sm->stall_detect_active = 1;
            } else if ((now_ms - sm->stall_start_ms) > SAFETY_STALL_TIMEOUT_MS) {
                sm->active_fault = FAULT_ENCODER_STALL;
                Motor_EmergencyStop(sm->motor);
                return;
            }
        } else {
            sm->stall_detect_active = 0;
        }
    } else {
        sm->stall_detect_active = 0;
    }

    /* Command timeout: only when motor is actively driven */
    if (sm->last_cmd_ms > 0 && sm->motor_commanded && abs_i32((int32_t)pwm) > 0) {
        if ((now_ms - sm->last_cmd_ms) > SAFETY_CMD_TIMEOUT_MS) {
            sm->active_fault = FAULT_CMD_TIMEOUT;
            Motor_Stop(sm->motor);
            return;
        }
    }

    /* Integral windup guard: integral saturated for too long */
    if (integral_limit > 0.001f && abs_f(integral) > (integral_limit * 0.95f)) {
        if (sm->windup_start_ms == 0) {
            sm->windup_start_ms = now_ms;
        } else if ((now_ms - sm->windup_start_ms) > SAFETY_WINDUP_TIMEOUT_MS) {
            sm->active_fault = FAULT_WINDUP;
            Motor_Stop(sm->motor);
            return;
        }
    } else {
        sm->windup_start_ms = 0;
    }
}

void Safety_NotifyCommand(SafetyMonitor *sm, uint32_t now_ms)
{
    sm->last_cmd_ms = now_ms;
}

FaultCode Safety_GetFault(const SafetyMonitor *sm)
{
    return sm->active_fault;
}

void Safety_ClearFault(SafetyMonitor *sm)
{
    sm->active_fault = FAULT_NONE;
    sm->stall_detect_active = 0;
    sm->windup_start_ms = 0;
}
