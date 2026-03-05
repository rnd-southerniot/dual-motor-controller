#include "encoder.h"
#include "motor_config.h"
#include "board_config.h"

void Encoder_Init(Encoder *enc, const MotorConfig *cfg)
{
    GPIO_InitTypeDef gpio = {0};

    /* Store per-instance pin config */
    enc->port  = cfg->enc_port;
    enc->a_pin = cfg->enc_a_pin;
    enc->b_pin = cfg->enc_b_pin;

    /* Encoder pins with pull-ups */
    gpio.Pin  = cfg->enc_a_pin | cfg->enc_b_pin;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(cfg->enc_port, &gpio);

    enc->count             = 0;
    enc->prev_count_sample = 0;
    enc->prev_raw          = 0;
    enc->prev_valid        = 0;
    enc->prev_ms           = 0;
    enc->speed_cps         = 0.0f;
    enc->ready             = 1;
}

void Encoder_Poll(Encoder *enc, uint32_t now_ms)
{
    uint8_t curr_a, curr_b, raw;
    uint8_t prev_a, prev_b;
    int32_t delta;
    uint32_t dt_ms;
    float inst_speed;

    if (!enc->ready) return;

    curr_a = (HAL_GPIO_ReadPin(enc->port, enc->a_pin) == GPIO_PIN_SET) ? 1U : 0U;
    curr_b = (HAL_GPIO_ReadPin(enc->port, enc->b_pin) == GPIO_PIN_SET) ? 1U : 0U;
    raw = (uint8_t)((curr_a << 1U) | curr_b);

    if (!enc->prev_valid) {
        enc->prev_raw          = raw;
        enc->prev_ms           = now_ms;
        enc->prev_count_sample = enc->count;
        enc->prev_valid        = 1;
        return;
    }

    if (raw != enc->prev_raw) {
        prev_a = (uint8_t)((enc->prev_raw >> 1U) & 0x01U);
        prev_b = (uint8_t)(enc->prev_raw & 0x01U);

        if ((prev_a == curr_b) && (prev_b != curr_a)) {
            enc->count++;
        } else if ((prev_a != curr_b) && (prev_b == curr_a)) {
            enc->count--;
        }
        enc->prev_raw = raw;
    }

    /* Speed estimation: compute every 20ms for stable readings.
     * At 500 cps this gives ~10 counts per window, reducing noise. */
    dt_ms = now_ms - enc->prev_ms;
    if (dt_ms < 20U) return;

    delta = enc->count - enc->prev_count_sample;
    inst_speed = ((float)delta * 1000.0f) / (float)dt_ms;
    enc->speed_cps = (0.50f * enc->speed_cps) + (0.50f * inst_speed);

    enc->prev_count_sample = enc->count;
    enc->prev_ms = now_ms;
}

float Encoder_GetSpeedCPS(const Encoder *enc)
{
    return enc->speed_cps;
}

int32_t Encoder_GetCount(const Encoder *enc)
{
    return enc->count;
}

void Encoder_Reset(Encoder *enc)
{
    enc->count             = 0;
    enc->prev_count_sample = 0;
    enc->speed_cps         = 0.0f;
}
