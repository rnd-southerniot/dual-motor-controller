#ifndef AUTOTUNE_H
#define AUTOTUNE_H

#include "motor_driver.h"
#include "encoder.h"
#include <stdint.h>

typedef enum {
    AUTOTUNE_METHOD_STEP = 0,
    AUTOTUNE_METHOD_RELAY,
    AUTOTUNE_METHOD_COHEN_COON
} AutotuneMethod;

typedef struct {
    float K;            /* Plant gain: (cps) / permille */
    float T;            /* Time constant (seconds) */
    float L;            /* Dead time (seconds) */
    float deadzone;     /* Minimum PWM to overcome friction */
} PlantModel;

typedef struct {
    float kp, ki, kd;
} TuningResult;

/* Run multi-point step response autotune for speed loop */
uint8_t Autotune_Speed(MotorDriver *mot, Encoder *enc,
                       int16_t pwm_permille, uint32_t run_ms,
                       TuningResult *result, PlantModel *plant);

/* Run position autotune (requires speed gains already set) */
uint8_t Autotune_Position(MotorDriver *mot, Encoder *enc,
                          float speed_kp, float speed_ki,
                          TuningResult *result);

/* Run relay feedback method */
uint8_t Autotune_RelayFeedback(MotorDriver *mot, Encoder *enc,
                               float target_cps, uint32_t run_ms,
                               TuningResult *result, PlantModel *plant);

/* Run Cohen-Coon method */
uint8_t Autotune_CohenCoon(MotorDriver *mot, Encoder *enc,
                           int16_t pwm_permille, uint32_t run_ms,
                           TuningResult *result, PlantModel *plant);

#endif /* AUTOTUNE_H */
