#ifndef ENCODER_H
#define ENCODER_H

#include "stm32f4xx_hal.h"
#include "motor_config.h"
#include <stdint.h>

typedef struct {
    GPIO_TypeDef   *port;
    uint16_t        a_pin;
    uint16_t        b_pin;
    volatile int32_t count;
    int32_t prev_count_sample;
    uint8_t prev_raw;
    uint8_t prev_valid;
    uint32_t prev_ms;
    float speed_cps;
    uint8_t ready;
} Encoder;

void    Encoder_Init(Encoder *enc, const MotorConfig *cfg);
void    Encoder_Poll(Encoder *enc, uint32_t now_ms);
float   Encoder_GetSpeedCPS(const Encoder *enc);
int32_t Encoder_GetCount(const Encoder *enc);
void    Encoder_Reset(Encoder *enc);

#endif /* ENCODER_H */
