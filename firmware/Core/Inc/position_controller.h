#ifndef POSITION_CONTROLLER_H
#define POSITION_CONTROLLER_H

#include "speed_controller.h"
#include "encoder.h"

#define POSITION_DEADBAND_COUNTS    30      /* ~5° with 2231 CPR; eliminates end jitter */
#define POSITION_SETTLE_SPEED_CPS   50.0f   /* counts/s; must be near-stopped to settle */
#define POSITION_MIN_SPEED_CPS      300.0f  /* Min speed to overcome dead zone */

typedef struct {
    SpeedController *speed_ctrl;
    Encoder *encoder;
    MotorDriver *motor;
    float kp, ki, kd;
    float integral;
    int32_t target_counts;
    uint8_t active;
    uint8_t arrived;
} PositionController;

void    Position_Init(PositionController *pc, SpeedController *sc,
                      Encoder *enc, MotorDriver *mot);
void    Position_SetTarget(PositionController *pc, int32_t counts);
void    Position_Tick(PositionController *pc, float dt_sec);
void    Position_Stop(PositionController *pc);
void    Position_SetGains(PositionController *pc, float kp, float ki, float kd);
uint8_t Position_HasArrived(const PositionController *pc);

#endif /* POSITION_CONTROLLER_H */
