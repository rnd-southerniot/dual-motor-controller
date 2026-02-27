#include "main.h"
#include "board_config.h"
#include "motor_driver.h"
#include "encoder.h"
#include "pid_controller.h"
#include "speed_controller.h"
#include "position_controller.h"
#include "uart_protocol.h"
#include "autotune.h"
#include "telemetry.h"
#include "safety.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

/* ---- Module instances ---- */
static MotorDriver       g_motor;
static Encoder           g_encoder;
static SpeedController   g_speed;
static PositionController g_position;
static SafetyMonitor     g_safety;

/* ---- Control mode ---- */
typedef enum {
    MODE_IDLE = 0,
    MODE_SPEED,
    MODE_POSITION,
    MODE_OPEN_LOOP
} ControlMode;

static ControlMode g_mode = MODE_IDLE;

/* ---- Helpers ---- */
static int starts_with(const char *str, const char *prefix)
{
    return strncmp(str, prefix, strlen(prefix)) == 0;
}

static int parse_int(const char *str, int *val)
{
    char *end;
    long v = strtol(str, &end, 10);
    if (end == str) return 0;
    *val = (int)v;
    return 1;
}

static const char *skip_spaces(const char *s)
{
    while (*s == ' ') s++;
    return s;
}

static const char *next_token(const char *s)
{
    while (*s && *s != ' ') s++;
    return skip_spaces(s);
}

/* ---- Command dispatch ---- */
static void cmd_ping(void)
{
    UART_Send("PONG\r\n");
}

static void cmd_help(void)
{
    UART_Send("Commands:\r\n"
              "  PING\r\n"
              "  MOTOR RUN <pwm> | MOTOR STOP | MOTOR CHECK <pwm> <ms>\r\n"
              "  ENCODER READ | ENCODER RESET\r\n"
              "  CTRL SPEED <cps> | CTRL POSITION <counts>\r\n"
              "  CTRL STOP | CTRL STATUS\r\n"
              "  CTRL GAINS SPEED <kp_x1000> <ki_x1000> [<kd_x1000>]\r\n"
              "  CTRL GAINS POSITION <kp_x1000> [<ki_x1000>] <kd_x1000>\r\n"
              "  AUTOTUNE SPEED [<method>] [<pwm>] [<ms>]\r\n"
              "  AUTOTUNE POSITION\r\n"
              "  STREAM START [<period_ms>] | STREAM STOP\r\n"
              "  LED3 ON | LED3 OFF\r\n"
              "  HELP\r\n");
}

static void cmd_motor(const char *args)
{
    int pwm_val, dur_ms;
    int32_t delta;

    args = skip_spaces(args);

    if (starts_with(args, "RUN")) {
        args = next_token(args);
        if (!parse_int(args, &pwm_val)) {
            UART_Send("ERR MOTOR RUN requires <pwm>\r\n");
            return;
        }
        g_mode = MODE_OPEN_LOOP;
        Motor_SetOutput(&g_motor, (int16_t)pwm_val);
        UART_Sendf("OK MOTOR RUN %d\r\n", pwm_val);
    } else if (starts_with(args, "STOP")) {
        g_mode = MODE_IDLE;
        Motor_Stop(&g_motor);
        UART_Send("OK MOTOR STOP\r\n");
    } else if (starts_with(args, "DEBUG")) {
        Motor_DebugDump(&g_motor);
    } else if (starts_with(args, "CHECK")) {
        args = next_token(args);
        pwm_val = 300;
        dur_ms = 1500;
        parse_int(args, &pwm_val);
        args = next_token(args);
        parse_int(args, &dur_ms);

        Encoder_Reset(&g_encoder);
        Motor_SetOutput(&g_motor, (int16_t)pwm_val);

        uint32_t start = HAL_GetTick();
        while ((HAL_GetTick() - start) < (uint32_t)dur_ms) {
            Encoder_Poll(&g_encoder, HAL_GetTick());
        }
        Motor_Stop(&g_motor);
        Encoder_Poll(&g_encoder, HAL_GetTick());

        delta = Encoder_GetCount(&g_encoder);
        int32_t spd = (dur_ms > 0) ? (delta * 1000 / dur_ms) : 0;

        UART_Sendf("MOTORCHECK,pwm=%d,dur_ms=%d,delta=%ld,speed_cps=%ld\r\n",
                   pwm_val, dur_ms, (long)delta, (long)spd);
        HAL_Delay(300);
    } else {
        UART_Send("ERR MOTOR: RUN|STOP|CHECK\r\n");
    }
}

static void cmd_encoder(const char *args)
{
    args = skip_spaces(args);

    if (starts_with(args, "READ")) {
        UART_Sendf("ENCODER,count=%ld,speed_cps_x100=%d\r\n",
                   (long)Encoder_GetCount(&g_encoder),
                   (int)(Encoder_GetSpeedCPS(&g_encoder) * 100.0f));
    } else if (starts_with(args, "RESET")) {
        Encoder_Reset(&g_encoder);
        UART_Send("OK ENCODER RESET\r\n");
    } else {
        UART_Send("ERR ENCODER: READ|RESET\r\n");
    }
}

static void cmd_ctrl(const char *args)
{
    int val;

    args = skip_spaces(args);

    if (starts_with(args, "SPEED")) {
        args = next_token(args);
        if (!parse_int(args, &val)) {
            UART_Send("ERR CTRL SPEED requires <cps>\r\n");
            return;
        }
        g_mode = MODE_SPEED;
        Position_Stop(&g_position);
        Speed_SetTarget(&g_speed, (float)val);
        UART_Sendf("OK CTRL SPEED %d\r\n", val);
    } else if (starts_with(args, "POSITION")) {
        args = next_token(args);
        if (!parse_int(args, &val)) {
            UART_Send("ERR CTRL POSITION requires <counts>\r\n");
            return;
        }
        g_mode = MODE_POSITION;
        Position_SetTarget(&g_position, (int32_t)val);
        UART_Sendf("OK CTRL POSITION %d\r\n", val);
    } else if (starts_with(args, "STOP")) {
        g_mode = MODE_IDLE;
        Position_Stop(&g_position);
        Speed_Stop(&g_speed);
        UART_Send("OK CTRL STOP\r\n");
    } else if (starts_with(args, "STATUS")) {
        const char *mode_str = "IDLE";
        if (g_mode == MODE_SPEED) mode_str = "SPEED";
        else if (g_mode == MODE_POSITION) mode_str = "POSITION";
        else if (g_mode == MODE_OPEN_LOOP) mode_str = "OPEN_LOOP";

        UART_Sendf("STATUS,mode=%s,speed_target=%d,pos_target=%ld,"
                   "count=%ld,speed_cps_x100=%d,pwm=%d,fault=%d\r\n",
                   mode_str,
                   (int)(Speed_GetTarget(&g_speed) * 100.0f),
                   (long)g_position.target_counts,
                   (long)Encoder_GetCount(&g_encoder),
                   (int)(Encoder_GetSpeedCPS(&g_encoder) * 100.0f),
                   (int)Motor_GetPWM(&g_motor),
                   (int)Safety_GetFault(&g_safety));
    } else if (starts_with(args, "GAINS")) {
        args = next_token(args);
        if (starts_with(args, "SPEED")) {
            int kp_x1000, ki_x1000, kd_x1000 = 0;
            args = next_token(args);
            if (!parse_int(args, &kp_x1000)) {
                UART_Send("ERR CTRL GAINS SPEED requires <kp_x1000> <ki_x1000>\r\n");
                return;
            }
            args = next_token(args);
            if (!parse_int(args, &ki_x1000)) {
                UART_Send("ERR CTRL GAINS SPEED requires <ki_x1000>\r\n");
                return;
            }
            args = next_token(args);
            parse_int(args, &kd_x1000);

            Speed_SetGains(&g_speed,
                           (float)kp_x1000 / 1000.0f,
                           (float)ki_x1000 / 1000.0f,
                           (float)kd_x1000 / 1000.0f);
            UART_Sendf("OK GAINS SPEED kp=%d ki=%d kd=%d\r\n",
                       kp_x1000, ki_x1000, kd_x1000);
        } else if (starts_with(args, "POSITION")) {
            int kp_x1000, ki_x1000 = 0, kd_x1000;
            args = next_token(args);
            if (!parse_int(args, &kp_x1000)) {
                UART_Send("ERR CTRL GAINS POSITION requires <kp_x1000> <kd_x1000>\r\n");
                return;
            }
            args = next_token(args);
            if (!parse_int(args, &kd_x1000)) {
                UART_Send("ERR requires at least kp and kd\r\n");
                return;
            }
            /* Check if there's a third argument (ki was given) */
            const char *third = next_token(args);
            int tmp;
            if (parse_int(third, &tmp)) {
                /* Three args: kp, ki, kd */
                ki_x1000 = kd_x1000;
                kd_x1000 = tmp;
            }

            Position_SetGains(&g_position,
                              (float)kp_x1000 / 1000.0f,
                              (float)ki_x1000 / 1000.0f,
                              (float)kd_x1000 / 1000.0f);
            UART_Sendf("OK GAINS POSITION kp=%d ki=%d kd=%d\r\n",
                       kp_x1000, ki_x1000, kd_x1000);
        } else {
            UART_Send("ERR CTRL GAINS: SPEED|POSITION\r\n");
        }
    } else {
        UART_Send("ERR CTRL: SPEED|POSITION|STOP|STATUS|GAINS\r\n");
    }
}

static void cmd_autotune(const char *args)
{
    TuningResult result;
    PlantModel plant;
    int pwm_val = 400, dur_ms = 2000;
    uint8_t ok;

    args = skip_spaces(args);

    if (starts_with(args, "SPEED")) {
        args = next_token(args);

        /* Check for method keyword */
        AutotuneMethod method = AUTOTUNE_METHOD_STEP;
        if (starts_with(args, "RELAY")) {
            method = AUTOTUNE_METHOD_RELAY;
            args = next_token(args);
        } else if (starts_with(args, "COHENCOON")) {
            method = AUTOTUNE_METHOD_COHEN_COON;
            args = next_token(args);
        } else if (starts_with(args, "STEP")) {
            method = AUTOTUNE_METHOD_STEP;
            args = next_token(args);
        }

        parse_int(args, &pwm_val);
        args = next_token(args);
        parse_int(args, &dur_ms);

        /* Stop any active control */
        g_mode = MODE_IDLE;
        Position_Stop(&g_position);
        Speed_Stop(&g_speed);

        switch (method) {
            case AUTOTUNE_METHOD_RELAY:
                ok = Autotune_RelayFeedback(&g_motor, &g_encoder,
                                            500.0f, (uint32_t)dur_ms,
                                            &result, &plant);
                break;
            case AUTOTUNE_METHOD_COHEN_COON:
                ok = Autotune_CohenCoon(&g_motor, &g_encoder,
                                        (int16_t)pwm_val, (uint32_t)dur_ms,
                                        &result, &plant);
                break;
            default:
                ok = Autotune_Speed(&g_motor, &g_encoder,
                                    (int16_t)pwm_val, (uint32_t)dur_ms,
                                    &result, &plant);
                break;
        }

        if (ok) {
            Speed_SetGains(&g_speed, result.kp, result.ki, result.kd);
            UART_Send("OK AUTOTUNE SPEED\r\n");
        } else {
            UART_Send("ERR AUTOTUNE SPEED failed\r\n");
        }
    } else if (starts_with(args, "POSITION")) {
        TuningResult pos_result;
        g_mode = MODE_IDLE;
        Position_Stop(&g_position);

        if (Autotune_Position(&g_motor, &g_encoder,
                              g_speed.pid.kp, g_speed.pid.ki,
                              &pos_result)) {
            Position_SetGains(&g_position, pos_result.kp, pos_result.ki, pos_result.kd);
            UART_Send("OK AUTOTUNE POSITION\r\n");
        } else {
            UART_Send("ERR AUTOTUNE POSITION failed\r\n");
        }
    } else {
        UART_Send("ERR AUTOTUNE: SPEED|POSITION\r\n");
    }
}

static void cmd_stream(const char *args)
{
    int period_ms = 20;
    args = skip_spaces(args);

    if (starts_with(args, "START")) {
        args = next_token(args);
        parse_int(args, &period_ms);
        if (period_ms < 20) period_ms = 20;
        Telemetry_SetStreaming(1, (uint32_t)period_ms);
        UART_Sendf("OK STREAM START %d\r\n", period_ms);
    } else if (starts_with(args, "STOP")) {
        Telemetry_SetStreaming(0, 20);
        UART_Send("OK STREAM STOP\r\n");
    } else {
        UART_Send("ERR STREAM: START|STOP\r\n");
    }
}

static void cmd_led3(const char *args)
{
    args = skip_spaces(args);
    if (starts_with(args, "ON")) {
        BSP_LED_On(STATUS_LED);
        UART_Send("OK LED3 ON\r\n");
    } else if (starts_with(args, "OFF")) {
        BSP_LED_Off(STATUS_LED);
        UART_Send("OK LED3 OFF\r\n");
    } else {
        UART_Send("ERR LED3: ON|OFF\r\n");
    }
}

/* ---- UART command callback ---- */
void UART_ProcessCommand(const char *cmd)
{
    const char *c = skip_spaces(cmd);

    Safety_NotifyCommand(&g_safety, HAL_GetTick());

    if (starts_with(c, "PING"))           { cmd_ping(); }
    else if (starts_with(c, "HELP"))      { cmd_help(); }
    else if (starts_with(c, "MOTOR"))     { g_safety.motor_commanded = 1; cmd_motor(c + 5); }
    else if (starts_with(c, "ENCODER"))   { cmd_encoder(c + 7); }
    else if (starts_with(c, "CTRL"))      { g_safety.motor_commanded = 1; cmd_ctrl(c + 4); }
    else if (starts_with(c, "AUTOTUNE"))  { g_safety.motor_commanded = 1; cmd_autotune(c + 8); }
    else if (starts_with(c, "STREAM"))    { cmd_stream(c + 6); }
    else if (starts_with(c, "LED3"))      { cmd_led3(c + 4); }
    else {
        UART_Sendf("ERR unknown command: %s\r\n", c);
    }
}

/* ---- Main ---- */
int main(void)
{
    uint32_t now;
    uint32_t last_encoder_ms   = 0;
    uint32_t last_control_ms   = 0;
    uint32_t last_telemetry_ms = 0;
    uint32_t last_heartbeat_ms = 0;

    HAL_Init();
    Board_ClockConfig();
    Board_GpioInit();

    UART_Init();
    Telemetry_Init();

    Motor_Init(&g_motor);
    Encoder_Init(&g_encoder);
    Speed_Init(&g_speed, &g_encoder, &g_motor);
    Position_Init(&g_position, &g_speed, &g_encoder, &g_motor);
    Safety_Init(&g_safety, &g_motor, &g_encoder);

    UART_Send("BOOT speed-position-controller v0.1.0\r\n");

    while (1) {
        now = HAL_GetTick();

        /* Poll encoder every loop iteration for accurate counting.
         * Speed estimation inside Encoder_Poll runs once per ms. */
        Encoder_Poll(&g_encoder, now);

        /* 250 Hz control loop */
        if ((now - last_control_ms) >= CONTROL_LOOP_MS) {
            float dt = (float)(now - last_control_ms) / 1000.0f;
            last_control_ms = now;

            if (g_mode == MODE_SPEED) {
                Speed_Tick(&g_speed, dt);
            } else if (g_mode == MODE_POSITION) {
                Position_Tick(&g_position, dt);
                if (Position_HasArrived(&g_position)) {
                    g_mode = MODE_IDLE;
                }
            }

            /* Safety monitoring */
            Safety_Tick(&g_safety, now,
                        Motor_GetPWM(&g_motor),
                        Encoder_GetSpeedCPS(&g_encoder),
                        g_speed.pid.integral,
                        g_speed.pid.integral_limit);

            if (Safety_GetFault(&g_safety) != FAULT_NONE) {
                g_mode = MODE_IDLE;
                Speed_Stop(&g_speed);
                Position_Stop(&g_position);
                UART_Sendf("ERR FAULT %d\r\n", (int)Safety_GetFault(&g_safety));
                Safety_ClearFault(&g_safety);
            }
        }

        /* 50 Hz telemetry streaming */
        if (Telemetry_IsStreaming() && (now - last_telemetry_ms) >= TELEMETRY_MS) {
            last_telemetry_ms = now;

            TelemetryFrame frame;
            frame.timestamp_ms = now;
            frame.pwm = Motor_GetPWM(&g_motor);
            frame.count = Encoder_GetCount(&g_encoder);
            frame.speed_cps = Encoder_GetSpeedCPS(&g_encoder);
            frame.iterm = g_speed.pid.integral;

            switch (g_mode) {
                case MODE_SPEED:
                    frame.mode = TMODE_SPEED;
                    frame.target = Speed_GetTarget(&g_speed);
                    frame.actual = frame.speed_cps;
                    frame.error = frame.target - frame.actual;
                    break;
                case MODE_POSITION:
                    frame.mode = TMODE_POSITION;
                    frame.target = (float)g_position.target_counts;
                    frame.actual = (float)frame.count;
                    frame.error = frame.target - frame.actual;
                    break;
                case MODE_OPEN_LOOP:
                    frame.mode = TMODE_OPEN_LOOP;
                    frame.target = (float)frame.pwm;
                    frame.actual = frame.speed_cps;
                    frame.error = 0.0f;
                    break;
                default:
                    frame.mode = TMODE_IDLE;
                    frame.target = 0.0f;
                    frame.actual = frame.speed_cps;
                    frame.error = 0.0f;
                    break;
            }

            Telemetry_Publish(&frame);
        }

        /* 4 Hz heartbeat */
        if ((now - last_heartbeat_ms) >= HEARTBEAT_MS) {
            last_heartbeat_ms = now;
            BSP_LED_Toggle(HEARTBEAT_LED);
        }

        /* Non-blocking UART receive */
        UART_PollRx();
    }
}

void SysTick_Handler(void)
{
    HAL_IncTick();
}

void Error_Handler(void)
{
    __disable_irq();
    while (1) {}
}
