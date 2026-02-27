#ifndef SPEED_CONTROLLER_H
#define SPEED_CONTROLLER_H

#include "pid_controller.h"
#include "encoder.h"
#include "motor_driver.h"

typedef struct {
    PIDController pid;
    Encoder *encoder;
    MotorDriver *motor;
    float target_cps;
    uint8_t active;
} SpeedController;

void  Speed_Init(SpeedController *sc, Encoder *enc, MotorDriver *mot);
void  Speed_SetTarget(SpeedController *sc, float target_cps);
void  Speed_Tick(SpeedController *sc, float dt_sec);
void  Speed_Stop(SpeedController *sc);
void  Speed_SetGains(SpeedController *sc, float kp, float ki, float kd);
float Speed_GetTarget(const SpeedController *sc);

#endif /* SPEED_CONTROLLER_H */
