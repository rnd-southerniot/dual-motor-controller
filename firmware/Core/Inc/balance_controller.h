#ifndef BALANCE_CONTROLLER_H
#define BALANCE_CONTROLLER_H

#include "pid_controller.h"
#include "speed_controller.h"
#include <stdint.h>

#define BALANCE_KP_DEFAULT       350.0f  /* CPS per degree tilt */
#define BALANCE_KI_DEFAULT       50.0f   /* CPS per degree-second */
#define BALANCE_KD_RATE_DEFAULT  15.0f   /* CPS per deg/s gyro rate */
#define BALANCE_OUTPUT_LIMIT     2500.0f /* Max speed setpoint in CPS */
#define BALANCE_INTEGRAL_LIMIT   200.0f  /* Tight: only corrects drift */
#define BALANCE_FALL_THRESHOLD   35.0f
#define BALANCE_DANGER_ZONE_DEG  25.0f   /* Boost Kp above this angle */
#define BALANCE_DANGER_KP_MULT   1.5f
#define BALANCE_ARMING_TICKS     50U
#define BALANCE_ARMING_GATE_DEG  15.0f

/* Slew-rate limiter: max CPS change per second */
#define BALANCE_SLEW_RATE        15000.0f

/* Speed PID gains tuned for balance: fast integral to punch through deadzone */
#define BALANCE_SPEED_KP         0.8f
#define BALANCE_SPEED_KI         5.0f
#define BALANCE_SPEED_KD         0.0f

/* Outer velocity loop (50 Hz) — keeps robot in place */
#define VELOCITY_KP_DEFAULT      0.005f  /* deg per CPS error */
#define VELOCITY_KI_DEFAULT      0.002f  /* deg per CPS-second */
#define VELOCITY_OUTPUT_LIMIT    5.0f    /* max tilt setpoint degrees */
#define VELOCITY_INTEGRAL_LIMIT  3.0f    /* degrees */
#define VELOCITY_LOOP_MS         20U     /* 50 Hz */

typedef enum {
    BAL_IDLE = 0,
    BAL_ARMING,
    BAL_BALANCING,
    BAL_FALLEN
} BalanceState;

typedef struct {
    float kp;
    float ki;
    float integral;
    float output;
    float integral_limit;
    float output_limit;
} VelocityLoop;

typedef struct {
    PIDController    pid;
    SpeedController  *speed[2];
    VelocityLoop     vel;
    BalanceState     state;
    float            setpoint_deg;     /* manual trim offset */
    float            kd_rate;
    float            prev_speed_cmd;   /* for slew-rate limiter */
    uint16_t         arming_ticks;
    uint8_t          active;
} BalanceController;

void         Balance_Init(BalanceController *bc, SpeedController *spd0, SpeedController *spd1);
void         Balance_Start(BalanceController *bc);
void         Balance_Stop(BalanceController *bc);
void         Balance_Tick(BalanceController *bc, float dt);
void         Balance_VelocityTick(BalanceController *bc, float dt);
void         Balance_SetTrim(BalanceController *bc, float setpoint_deg);
void         Balance_SetGains(BalanceController *bc, float kp, float ki, float kd);
void         Balance_SetVelocityGains(BalanceController *bc, float kp, float ki);
BalanceState Balance_GetState(const BalanceController *bc);
float        Balance_GetSetpoint(const BalanceController *bc);
float        Balance_GetSpeedTarget(const BalanceController *bc);
float        Balance_GetSpeedCmd(const BalanceController *bc);
float        Balance_GetVelocitySetpoint(const BalanceController *bc);

#endif /* BALANCE_CONTROLLER_H */
