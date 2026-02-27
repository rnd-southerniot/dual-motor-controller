#ifndef SAFETY_H
#define SAFETY_H

#include "motor_driver.h"
#include "encoder.h"
#include <stdint.h>

typedef enum {
    FAULT_NONE = 0,
    FAULT_ENCODER_STALL,
    FAULT_CMD_TIMEOUT,
    FAULT_WINDUP
} FaultCode;

typedef struct {
    MotorDriver *motor;
    Encoder *encoder;
    FaultCode active_fault;
    uint32_t last_cmd_ms;
    uint32_t stall_start_ms;
    uint32_t windup_start_ms;
    uint8_t motor_commanded;
    uint8_t stall_detect_active;
} SafetyMonitor;

void      Safety_Init(SafetyMonitor *sm, MotorDriver *mot, Encoder *enc);
void      Safety_Tick(SafetyMonitor *sm, uint32_t now_ms, int16_t pwm, float speed_cps,
                      float integral, float integral_limit);
void      Safety_NotifyCommand(SafetyMonitor *sm, uint32_t now_ms);
FaultCode Safety_GetFault(const SafetyMonitor *sm);
void      Safety_ClearFault(SafetyMonitor *sm);

#endif /* SAFETY_H */
