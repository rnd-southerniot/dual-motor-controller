#ifndef BALANCE_CONTROLLER_H
#define BALANCE_CONTROLLER_H

#include "pid_controller.h"
#include "speed_controller.h"
#include <stdint.h>

#define BALANCE_KP_DEFAULT       8.0f
#define BALANCE_KI_DEFAULT       0.0f
#define BALANCE_KD_DEFAULT       1.0f
#define BALANCE_OUTPUT_LIMIT     3000.0f
#define BALANCE_INTEGRAL_LIMIT   500.0f
#define BALANCE_FALL_THRESHOLD   35.0f
#define BALANCE_ARMING_TICKS     50U
#define BALANCE_ARMING_GATE_DEG  15.0f

typedef enum {
    BAL_IDLE = 0,
    BAL_ARMING,
    BAL_BALANCING,
    BAL_FALLEN
} BalanceState;

typedef struct {
    PIDController   pid;
    SpeedController *speed[2];
    BalanceState    state;
    float           setpoint_deg;
    uint16_t        arming_ticks;
    uint8_t         active;
} BalanceController;

void         Balance_Init(BalanceController *bc, SpeedController *speed0, SpeedController *speed1);
void         Balance_Start(BalanceController *bc);
void         Balance_Stop(BalanceController *bc);
void         Balance_Tick(BalanceController *bc, float dt);
void         Balance_SetTrim(BalanceController *bc, float setpoint_deg);
void         Balance_SetGains(BalanceController *bc, float kp, float ki, float kd);
BalanceState Balance_GetState(const BalanceController *bc);
float        Balance_GetSetpoint(const BalanceController *bc);

#endif /* BALANCE_CONTROLLER_H */
