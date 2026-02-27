#include "telemetry.h"
#include "uart_protocol.h"

static uint8_t g_streaming;
static uint32_t g_period_ms = 20U;

static const char *mode_str(TelemetryMode m)
{
    switch (m) {
        case TMODE_SPEED:     return "SPD";
        case TMODE_POSITION:  return "POS";
        case TMODE_AUTOTUNE:  return "ATN";
        case TMODE_OPEN_LOOP: return "OPN";
        default:              return "IDL";
    }
}

void Telemetry_Init(void)
{
    g_streaming = 0;
    g_period_ms = 20U;
}

void Telemetry_SetStreaming(uint8_t enable, uint32_t period_ms)
{
    g_streaming = enable;
    if (period_ms >= 20U) {
        g_period_ms = period_ms;
    }
}

void Telemetry_Publish(const TelemetryFrame *frame)
{
    UART_Sendf("TEL,%d,%lu,%s,%d,%d,%d,%d,%ld,%d,%d\r\n",
               (int)frame->motor_id,
               (unsigned long)frame->timestamp_ms,
               mode_str(frame->mode),
               (int)(frame->target * 100.0f),
               (int)(frame->actual * 100.0f),
               (int)(frame->error * 100.0f),
               (int)frame->pwm,
               (long)frame->count,
               (int)(frame->speed_cps * 100.0f),
               (int)(frame->iterm * 100.0f));
}

uint8_t Telemetry_IsStreaming(void)
{
    return g_streaming;
}
