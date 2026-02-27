#ifndef TELEMETRY_H
#define TELEMETRY_H

#include <stdint.h>

typedef enum {
    TMODE_IDLE = 0,
    TMODE_SPEED,
    TMODE_POSITION,
    TMODE_AUTOTUNE,
    TMODE_OPEN_LOOP
} TelemetryMode;

typedef struct {
    uint8_t motor_id;       /* 1 or 2 */
    uint32_t timestamp_ms;
    TelemetryMode mode;
    float target;
    float actual;
    float error;
    int16_t pwm;
    int32_t count;
    float speed_cps;
    float iterm;
} TelemetryFrame;

void Telemetry_Init(void);
void Telemetry_SetStreaming(uint8_t enable, uint32_t period_ms);
void Telemetry_Publish(const TelemetryFrame *frame);
uint8_t Telemetry_IsStreaming(void);

#endif /* TELEMETRY_H */
