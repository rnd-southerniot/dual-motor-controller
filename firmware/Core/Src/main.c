#include "main.h"
#include "board_config.h"
#include "motor_config.h"
#include "motor_driver.h"
#include "encoder.h"
#include "pid_controller.h"
#include "speed_controller.h"
#include "position_controller.h"
#include "uart_protocol.h"
#include "autotune.h"
#include "telemetry.h"
#include "safety.h"
#include "sync_controller.h"
#include "balance_controller.h"
#include "imu_l3gd20.h"
#include "imu_lsm303.h"
#include "imu_filter.h"
#include "imu_lsm303d.h"
#include "lcd_display.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

/* ---- Module instances (dual) ---- */
static MotorDriver        g_motor[NUM_MOTORS];
static Encoder            g_encoder[NUM_MOTORS];
static SpeedController    g_speed[NUM_MOTORS];
static PositionController g_position[NUM_MOTORS];
static SafetyMonitor      g_safety[NUM_MOTORS];

/* ---- Control mode (per motor) ---- */
typedef enum {
    MODE_IDLE = 0,
    MODE_SPEED,
    MODE_POSITION,
    MODE_OPEN_LOOP,
    MODE_BALANCE
} ControlMode;

static ControlMode g_mode[NUM_MOTORS] = { MODE_IDLE, MODE_IDLE };

/* ---- Sync controller ---- */
static SyncController g_sync;

/* ---- Balance controller ---- */
static BalanceController g_balance;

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

static int parse_float(const char *str, float *val)
{
    char *end;
    float v = strtof(str, &end);
    if (end == str) return 0;
    *val = v;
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

/* Parse motor ID from command args. Returns 0 or 1 (array index).
 * If a motor ID (1 or 2) is found, *rest points past it.
 * If no motor ID found, defaults to 0 (motor 1) and *rest = args. */
static int parse_motor_id(const char *args, const char **rest)
{
    int id;
    args = skip_spaces(args);
    if (parse_int(args, &id) && (id == 1 || id == 2)) {
        *rest = next_token(args);
        return id - 1;  /* 0-indexed */
    }
    *rest = args;
    return 0;  /* default to motor 1 */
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
              "  MOTOR [1|2] RUN <pwm> | MOTOR [1|2] STOP\r\n"
              "  MOTOR [1|2] CHECK <pwm> <ms>\r\n"
              "  ENCODER [1|2] READ | ENCODER [1|2] RESET\r\n"
              "  CTRL [1|2] SPEED <cps> | CTRL [1|2] POSITION <counts>\r\n"
              "  CTRL [1|2] STOP | CTRL [1|2] STATUS\r\n"
              "  CTRL [1|2] GAINS SPEED <kp_x1000> <ki_x1000> [<kd_x1000>]\r\n"
              "  CTRL [1|2] GAINS POSITION <kp_x1000> [<ki_x1000>] <kd_x1000>\r\n"
              "  AUTOTUNE [1|2] SPEED [<method>] [<pwm>] [<ms>]\r\n"
              "  AUTOTUNE [1|2] POSITION\r\n"
              "  SYNC SPEED <cps> | SYNC POSITION <counts>\r\n"
              "  SYNC RATIO <ratio> <leader_cps>\r\n"
              "  SYNC STOP | SYNC STATUS\r\n"
              "  BAL START | BAL STOP | BAL STATUS\r\n"
              "  BAL TRIM <deg_x100> | BAL GAINS <kp_x1000> [<ki_x1000>] <kd_x1000>\r\n"
              "  BAL VEL <kp_x1000> [<ki_x1000>]\r\n"
              "  STREAM START [<period_ms>] | STREAM STOP\r\n"
              "  IMU READ\r\n"
              "  LED3 ON | LED3 OFF\r\n"
              "  HELP\r\n");
}

static void cmd_motor(const char *args)
{
    const char *rest;
    int m = parse_motor_id(args, &rest);
    int pwm_val, dur_ms;
    int32_t delta;

    rest = skip_spaces(rest);

    if (starts_with(rest, "RUN")) {
        rest = next_token(rest);
        if (!parse_int(rest, &pwm_val)) {
            UART_Send("ERR MOTOR RUN requires <pwm>\r\n");
            return;
        }
        g_mode[m] = MODE_OPEN_LOOP;
        Motor_SetOutput(&g_motor[m], (int16_t)pwm_val);
        UART_Sendf("OK MOTOR %d RUN %d\r\n", m + 1, pwm_val);
    } else if (starts_with(rest, "STOP")) {
        g_mode[m] = MODE_IDLE;
        Motor_Stop(&g_motor[m]);
        UART_Sendf("OK MOTOR %d STOP\r\n", m + 1);
    } else if (starts_with(rest, "DEBUG")) {
        Motor_DebugDump(&g_motor[m]);
    } else if (starts_with(rest, "CHECK")) {
        rest = next_token(rest);
        pwm_val = 300;
        dur_ms = 1500;
        parse_int(rest, &pwm_val);
        rest = next_token(rest);
        parse_int(rest, &dur_ms);

        Encoder_Reset(&g_encoder[m]);
        Motor_SetOutput(&g_motor[m], (int16_t)pwm_val);

        uint32_t start = HAL_GetTick();
        while ((HAL_GetTick() - start) < (uint32_t)dur_ms) {
            Encoder_Poll(&g_encoder[m], HAL_GetTick());
        }
        Motor_Stop(&g_motor[m]);
        Encoder_Poll(&g_encoder[m], HAL_GetTick());

        delta = Encoder_GetCount(&g_encoder[m]);
        int32_t spd = (dur_ms > 0) ? (delta * 1000 / dur_ms) : 0;

        UART_Sendf("MOTORCHECK,%d,pwm=%d,dur_ms=%d,delta=%ld,speed_cps=%ld\r\n",
                   m + 1, pwm_val, dur_ms, (long)delta, (long)spd);
    } else {
        UART_Send("ERR MOTOR: RUN|STOP|CHECK\r\n");
    }
}

static void cmd_encoder(const char *args)
{
    const char *rest;
    int m = parse_motor_id(args, &rest);

    rest = skip_spaces(rest);

    if (starts_with(rest, "READ")) {
        UART_Sendf("ENCODER,%d,count=%ld,speed_cps_x100=%d\r\n",
                   m + 1,
                   (long)Encoder_GetCount(&g_encoder[m]),
                   (int)(Encoder_GetSpeedCPS(&g_encoder[m]) * 100.0f));
    } else if (starts_with(rest, "RESET")) {
        Encoder_Reset(&g_encoder[m]);
        UART_Sendf("OK ENCODER %d RESET\r\n", m + 1);
    } else {
        UART_Send("ERR ENCODER: READ|RESET\r\n");
    }
}

static void cmd_ctrl(const char *args)
{
    const char *rest;
    int m = parse_motor_id(args, &rest);
    int val;

    rest = skip_spaces(rest);

    if (starts_with(rest, "SPEED")) {
        rest = next_token(rest);
        if (!parse_int(rest, &val)) {
            UART_Send("ERR CTRL SPEED requires <cps>\r\n");
            return;
        }
        g_mode[m] = MODE_SPEED;
        Position_Stop(&g_position[m]);
        Speed_SetTarget(&g_speed[m], (float)val);
        UART_Sendf("OK CTRL %d SPEED %d\r\n", m + 1, val);
    } else if (starts_with(rest, "POSITION")) {
        rest = next_token(rest);
        if (!parse_int(rest, &val)) {
            UART_Send("ERR CTRL POSITION requires <counts>\r\n");
            return;
        }
        g_mode[m] = MODE_POSITION;
        Position_SetTarget(&g_position[m], (int32_t)val);
        UART_Sendf("OK CTRL %d POSITION %d\r\n", m + 1, val);
    } else if (starts_with(rest, "STOP")) {
        g_mode[m] = MODE_IDLE;
        Position_Stop(&g_position[m]);
        Speed_Stop(&g_speed[m]);
        UART_Sendf("OK CTRL %d STOP\r\n", m + 1);
    } else if (starts_with(rest, "STATUS")) {
        const char *mode_str = "IDLE";
        if (g_mode[m] == MODE_SPEED) mode_str = "SPEED";
        else if (g_mode[m] == MODE_POSITION) mode_str = "POSITION";
        else if (g_mode[m] == MODE_OPEN_LOOP) mode_str = "OPEN_LOOP";

        UART_Sendf("STATUS,%d,mode=%s,speed_target=%d,pos_target=%ld,"
                   "count=%ld,speed_cps_x100=%d,pwm=%d,fault=%d\r\n",
                   m + 1, mode_str,
                   (int)(Speed_GetTarget(&g_speed[m]) * 100.0f),
                   (long)g_position[m].target_counts,
                   (long)Encoder_GetCount(&g_encoder[m]),
                   (int)(Encoder_GetSpeedCPS(&g_encoder[m]) * 100.0f),
                   (int)Motor_GetPWM(&g_motor[m]),
                   (int)Safety_GetFault(&g_safety[m]));
    } else if (starts_with(rest, "GAINS")) {
        rest = next_token(rest);
        if (starts_with(rest, "SPEED")) {
            int kp_x1000, ki_x1000, kd_x1000 = 0;
            rest = next_token(rest);
            if (!parse_int(rest, &kp_x1000)) {
                UART_Send("ERR CTRL GAINS SPEED requires <kp_x1000> <ki_x1000>\r\n");
                return;
            }
            rest = next_token(rest);
            if (!parse_int(rest, &ki_x1000)) {
                UART_Send("ERR CTRL GAINS SPEED requires <ki_x1000>\r\n");
                return;
            }
            rest = next_token(rest);
            parse_int(rest, &kd_x1000);

            Speed_SetGains(&g_speed[m],
                           (float)kp_x1000 / 1000.0f,
                           (float)ki_x1000 / 1000.0f,
                           (float)kd_x1000 / 1000.0f);
            UART_Sendf("OK GAINS %d SPEED kp=%d ki=%d kd=%d\r\n",
                       m + 1, kp_x1000, ki_x1000, kd_x1000);
        } else if (starts_with(rest, "POSITION")) {
            int kp_x1000, ki_x1000 = 0, kd_x1000;
            rest = next_token(rest);
            if (!parse_int(rest, &kp_x1000)) {
                UART_Send("ERR CTRL GAINS POSITION requires <kp_x1000> <kd_x1000>\r\n");
                return;
            }
            rest = next_token(rest);
            if (!parse_int(rest, &kd_x1000)) {
                UART_Send("ERR requires at least kp and kd\r\n");
                return;
            }
            /* Check if there's a third argument (ki was given) */
            const char *third = next_token(rest);
            int tmp;
            if (parse_int(third, &tmp)) {
                /* Three args: kp, ki, kd */
                ki_x1000 = kd_x1000;
                kd_x1000 = tmp;
            }

            Position_SetGains(&g_position[m],
                              (float)kp_x1000 / 1000.0f,
                              (float)ki_x1000 / 1000.0f,
                              (float)kd_x1000 / 1000.0f);
            UART_Sendf("OK GAINS %d POSITION kp=%d ki=%d kd=%d\r\n",
                       m + 1, kp_x1000, ki_x1000, kd_x1000);
        } else {
            UART_Send("ERR CTRL GAINS: SPEED|POSITION\r\n");
        }
    } else {
        UART_Send("ERR CTRL: SPEED|POSITION|STOP|STATUS|GAINS\r\n");
    }
}

static void cmd_autotune(const char *args)
{
    const char *rest;
    int m = parse_motor_id(args, &rest);
    TuningResult result;
    PlantModel plant;
    int pwm_val = 400, dur_ms = 2000;
    uint8_t ok;

    rest = skip_spaces(rest);

    if (starts_with(rest, "SPEED")) {
        rest = next_token(rest);

        /* Check for method keyword */
        AutotuneMethod method = AUTOTUNE_METHOD_STEP;
        if (starts_with(rest, "RELAY")) {
            method = AUTOTUNE_METHOD_RELAY;
            rest = next_token(rest);
        } else if (starts_with(rest, "COHENCOON")) {
            method = AUTOTUNE_METHOD_COHEN_COON;
            rest = next_token(rest);
        } else if (starts_with(rest, "STEP")) {
            method = AUTOTUNE_METHOD_STEP;
            rest = next_token(rest);
        }

        parse_int(rest, &pwm_val);
        rest = next_token(rest);
        parse_int(rest, &dur_ms);

        /* Stop any active control on this motor */
        g_mode[m] = MODE_IDLE;
        Position_Stop(&g_position[m]);
        Speed_Stop(&g_speed[m]);

        switch (method) {
            case AUTOTUNE_METHOD_RELAY:
                ok = Autotune_RelayFeedback(&g_motor[m], &g_encoder[m],
                                            500.0f, (uint32_t)dur_ms,
                                            &result, &plant);
                break;
            case AUTOTUNE_METHOD_COHEN_COON:
                ok = Autotune_CohenCoon(&g_motor[m], &g_encoder[m],
                                        (int16_t)pwm_val, (uint32_t)dur_ms,
                                        &result, &plant);
                break;
            default:
                ok = Autotune_Speed(&g_motor[m], &g_encoder[m],
                                    (int16_t)pwm_val, (uint32_t)dur_ms,
                                    &result, &plant);
                break;
        }

        if (ok) {
            Speed_SetGains(&g_speed[m], result.kp, result.ki, result.kd);
            UART_Sendf("OK AUTOTUNE %d SPEED\r\n", m + 1);
        } else {
            UART_Sendf("ERR AUTOTUNE %d SPEED failed\r\n", m + 1);
        }
    } else if (starts_with(rest, "POSITION")) {
        TuningResult pos_result;
        g_mode[m] = MODE_IDLE;
        Position_Stop(&g_position[m]);

        if (Autotune_Position(&g_motor[m], &g_encoder[m],
                              g_speed[m].pid.kp, g_speed[m].pid.ki,
                              &pos_result)) {
            Position_SetGains(&g_position[m], pos_result.kp, pos_result.ki, pos_result.kd);
            UART_Sendf("OK AUTOTUNE %d POSITION\r\n", m + 1);
        } else {
            UART_Sendf("ERR AUTOTUNE %d POSITION failed\r\n", m + 1);
        }
    } else {
        UART_Send("ERR AUTOTUNE: SPEED|POSITION\r\n");
    }
}

static void cmd_sync(const char *args)
{
    int val;
    float fval;

    args = skip_spaces(args);

    if (starts_with(args, "SPEED")) {
        args = next_token(args);
        if (!parse_int(args, &val)) {
            UART_Send("ERR SYNC SPEED requires <cps>\r\n");
            return;
        }
        /* Both motors enter speed mode */
        g_mode[0] = MODE_SPEED;
        g_mode[1] = MODE_SPEED;
        Position_Stop(&g_position[0]);
        Position_Stop(&g_position[1]);
        Sync_StartSpeed(&g_sync, (float)val);
        UART_Sendf("OK SYNC SPEED %d\r\n", val);
    } else if (starts_with(args, "POSITION")) {
        args = next_token(args);
        if (!parse_int(args, &val)) {
            UART_Send("ERR SYNC POSITION requires <counts>\r\n");
            return;
        }
        g_mode[0] = MODE_POSITION;
        g_mode[1] = MODE_POSITION;
        Sync_StartPosition(&g_sync, (int32_t)val);
        UART_Sendf("OK SYNC POSITION %d\r\n", val);
    } else if (starts_with(args, "RATIO")) {
        args = next_token(args);
        if (!parse_float(args, &fval)) {
            UART_Send("ERR SYNC RATIO requires <ratio> <leader_cps>\r\n");
            return;
        }
        args = next_token(args);
        if (!parse_int(args, &val)) {
            UART_Send("ERR SYNC RATIO requires <leader_cps>\r\n");
            return;
        }
        g_mode[0] = MODE_SPEED;
        g_mode[1] = MODE_SPEED;
        Position_Stop(&g_position[0]);
        Position_Stop(&g_position[1]);
        Sync_StartRatio(&g_sync, fval, (float)val);
        UART_Sendf("OK SYNC RATIO %d %d\r\n", (int)(fval * 1000), val);
    } else if (starts_with(args, "STOP")) {
        Sync_Stop(&g_sync);
        /* Stop both motors */
        for (int i = 0; i < NUM_MOTORS; i++) {
            g_mode[i] = MODE_IDLE;
            Position_Stop(&g_position[i]);
            Speed_Stop(&g_speed[i]);
        }
        UART_Send("OK SYNC STOP\r\n");
    } else if (starts_with(args, "STATUS")) {
        const char *mode_str = "INACTIVE";
        if (g_sync.mode == SYNC_SPEED) mode_str = "SPEED";
        else if (g_sync.mode == SYNC_POSITION) mode_str = "POSITION";
        else if (g_sync.mode == SYNC_RATIO) mode_str = "RATIO";
        UART_Sendf("SYNC_STATUS,mode=%s,target=%d,ratio_x1000=%d\r\n",
                   mode_str,
                   (int)(g_sync.target * 100),
                   (int)(g_sync.ratio * 1000));
    } else {
        UART_Send("ERR SYNC: SPEED|POSITION|RATIO|STOP|STATUS\r\n");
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

static void cmd_imu(const char *args)
{
    args = skip_spaces(args);
    if (starts_with(args, "READ")) {
        UART_Sendf("IMU,tilt_deg_x100=%d\r\n",
                   (int)(IMU_GetTiltDeg() * 100.0f));
    } else if (starts_with(args, "RAW")) {
        float gx, gy, gz, ax, ay, az;
        uint8_t gwho = IMU_L3GD20_WhoAmI();
        uint8_t awho = IMU_LSM303_WhoAmI();
        IMU_L3GD20_ReadDPS(&gx, &gy, &gz);
        IMU_LSM303_ReadAccelG(&ax, &ay, &az);
        UART_Sendf("IMU_RAW,gwho=0x%02X,awho=0x%02X,gx=%d,gy=%d,gz=%d,ax=%d,ay=%d,az=%d,tilt=%d\r\n",
                   gwho, awho,
                   (int)(gx * 100), (int)(gy * 100), (int)(gz * 100),
                   (int)(ax * 1000), (int)(ay * 1000), (int)(az * 1000),
                   (int)(IMU_GetTiltDeg() * 100));
        /* Also show LSM303D external accel if available */
        if (IMU_LSM303D_Available()) {
            float dx, dy, dz;
            IMU_LSM303D_ReadAccelG(&dx, &dy, &dz);
            UART_Sendf("LSM303D,who=0x%02X,ax=%d,ay=%d,az=%d\r\n",
                       IMU_LSM303D_WhoAmI(),
                       (int)(dx * 1000), (int)(dy * 1000), (int)(dz * 1000));
        }
    } else if (starts_with(args, "RECAL")) {
        UART_Send("OK IMU RECAL starting (hold still ~1s)...\r\n");
        IMU_Filter_Init();
        UART_Sendf("OK IMU RECAL done, tilt=%d\r\n",
                   (int)(IMU_GetTiltDeg() * 100));
    } else if (starts_with(args, "SCAN")) {
        /* I2C bus scan: try all 7-bit addresses */
        extern I2C_HandleTypeDef I2cHandle;
        UART_Send("I2C_SCAN:");
        for (uint16_t addr = 0x02; addr < 0xFE; addr += 2) {
            if (HAL_I2C_IsDeviceReady(&I2cHandle, addr, 1, 10) == HAL_OK) {
                UART_Sendf(" 0x%02X", addr);
            }
        }
        UART_Send("\r\n");
    } else {
        UART_Send("ERR IMU: READ|RAW|RECAL|SCAN\r\n");
    }
}

/* ---- Balance telemetry ---- */
static void publish_balance_telemetry(uint32_t now)
{
    const char *state_str = "IDL";
    BalanceState st = Balance_GetState(&g_balance);
    if (st == BAL_ARMING)    state_str = "ARM";
    if (st == BAL_BALANCING) state_str = "BAL";
    if (st == BAL_FALLEN)    state_str = "FLN";

    UART_Sendf("BAL,%lu,%s,%d,%d,%d,%d,%d,%d,%d,%d\r\n",
               (unsigned long)now,
               state_str,
               (int)(IMU_GetTiltDeg() * 100.0f),
               (int)(IMU_GetRateDPS() * 100.0f),
               (int)(Balance_GetSetpoint(&g_balance) * 100.0f),
               (int)(Balance_GetSpeedCmd(&g_balance) * 100.0f),
               (int)(Encoder_GetSpeedCPS(&g_encoder[0]) * 100.0f),
               (int)(Encoder_GetSpeedCPS(&g_encoder[1]) * 100.0f),
               (int)Motor_GetPWM(&g_motor[0]),
               (int)Motor_GetPWM(&g_motor[1]));
}

/* ---- BAL command handler ---- */
static void cmd_bal(const char *args)
{
    args = skip_spaces(args);

    if (starts_with(args, "START")) {
        Sync_Stop(&g_sync);
        for (int i = 0; i < NUM_MOTORS; i++) {
            g_mode[i] = MODE_BALANCE;
            Position_Stop(&g_position[i]);
            Speed_Stop(&g_speed[i]);
            g_safety[i].motor_commanded = 1;
            Safety_NotifyCommand(&g_safety[i], HAL_GetTick());
        }
        Balance_Start(&g_balance);
        UART_Send("OK BAL START\r\n");

    } else if (starts_with(args, "STOP")) {
        Balance_Stop(&g_balance);
        for (int i = 0; i < NUM_MOTORS; i++) {
            g_mode[i] = MODE_IDLE;
            Speed_Stop(&g_speed[i]);
        }
        UART_Send("OK BAL STOP\r\n");

    } else if (starts_with(args, "TRIM")) {
        int val;
        args = next_token(args);
        if (!parse_int(args, &val)) {
            UART_Send("ERR BAL TRIM requires <deg_x100>\r\n");
            return;
        }
        Balance_SetTrim(&g_balance, (float)val / 100.0f);
        UART_Sendf("OK BAL TRIM %d\r\n", val);

    } else if (starts_with(args, "GAINS")) {
        int kp_x1000, ki_x1000 = 0, kd_x1000 = 0;
        args = next_token(args);
        if (!parse_int(args, &kp_x1000)) {
            UART_Send("ERR BAL GAINS requires <kp_x1000> [<ki_x1000>] <kd_x1000>\r\n");
            return;
        }
        args = next_token(args);
        parse_int(args, &ki_x1000);
        args = next_token(args);
        parse_int(args, &kd_x1000);
        Balance_SetGains(&g_balance,
                         (float)kp_x1000 / 1000.0f,
                         (float)ki_x1000 / 1000.0f,
                         (float)kd_x1000 / 1000.0f);
        UART_Sendf("OK BAL GAINS kp=%d ki=%d kd=%d\r\n", kp_x1000, ki_x1000, kd_x1000);

    } else if (starts_with(args, "VEL")) {
        int kp_x1000, ki_x1000 = 0;
        args = next_token(args);
        if (!parse_int(args, &kp_x1000)) {
            UART_Send("ERR BAL VEL requires <kp_x1000> [<ki_x1000>]\r\n");
            return;
        }
        args = next_token(args);
        parse_int(args, &ki_x1000);
        Balance_SetVelocityGains(&g_balance,
                                 (float)kp_x1000 / 1000.0f,
                                 (float)ki_x1000 / 1000.0f);
        UART_Sendf("OK BAL VEL kp=%d ki=%d\r\n", kp_x1000, ki_x1000);

    } else if (starts_with(args, "STATUS")) {
        const char *state_str = "IDLE";
        BalanceState st = Balance_GetState(&g_balance);
        if (st == BAL_ARMING)    state_str = "ARMING";
        if (st == BAL_BALANCING) state_str = "BALANCING";
        if (st == BAL_FALLEN)    state_str = "FALLEN";
        UART_Sendf("BAL_STATUS,state=%s,tilt_x100=%d,setpoint_x100=%d,vel_x100=%d\r\n",
                   state_str,
                   (int)(IMU_GetTiltDeg() * 100.0f),
                   (int)(Balance_GetSetpoint(&g_balance) * 100.0f),
                   (int)(Balance_GetVelocitySetpoint(&g_balance) * 100.0f));
    } else {
        UART_Send("ERR BAL: START|STOP|TRIM|GAINS|VEL|STATUS\r\n");
    }
}

/* ---- UART command callback ---- */
void UART_ProcessCommand(const char *cmd)
{
    const char *c = skip_spaces(cmd);

    /* Notify safety on both motors */
    uint32_t now = HAL_GetTick();
    for (int i = 0; i < NUM_MOTORS; i++) {
        Safety_NotifyCommand(&g_safety[i], now);
    }

    if (starts_with(c, "PING"))           { cmd_ping(); }
    else if (starts_with(c, "HELP"))      { cmd_help(); }
    else if (starts_with(c, "MOTOR")) {
        for (int i = 0; i < NUM_MOTORS; i++) g_safety[i].motor_commanded = 1;
        cmd_motor(c + 5);
    }
    else if (starts_with(c, "ENCODER"))   { cmd_encoder(c + 7); }
    else if (starts_with(c, "CTRL")) {
        for (int i = 0; i < NUM_MOTORS; i++) g_safety[i].motor_commanded = 1;
        cmd_ctrl(c + 4);
    }
    else if (starts_with(c, "AUTOTUNE")) {
        for (int i = 0; i < NUM_MOTORS; i++) g_safety[i].motor_commanded = 1;
        cmd_autotune(c + 8);
    }
    else if (starts_with(c, "SYNC")) {
        for (int i = 0; i < NUM_MOTORS; i++) g_safety[i].motor_commanded = 1;
        cmd_sync(c + 4);
    }
    else if (starts_with(c, "BAL")) {
        for (int i = 0; i < NUM_MOTORS; i++) g_safety[i].motor_commanded = 1;
        cmd_bal(c + 3);
    }
    else if (starts_with(c, "STREAM"))    { cmd_stream(c + 6); }
    else if (starts_with(c, "IMU"))       { cmd_imu(c + 3); }
    else if (starts_with(c, "LED3"))      { cmd_led3(c + 4); }
    else {
        UART_Sendf("ERR unknown command: %s\r\n", c);
    }
}

/* Build and publish a telemetry frame for one motor */
static void publish_motor_telemetry(int m, uint32_t now)
{
    TelemetryFrame frame;
    frame.motor_id     = (uint8_t)(m + 1);
    frame.timestamp_ms = now;
    frame.pwm          = Motor_GetPWM(&g_motor[m]);
    frame.count        = Encoder_GetCount(&g_encoder[m]);
    frame.speed_cps    = Encoder_GetSpeedCPS(&g_encoder[m]);
    frame.iterm        = g_speed[m].pid.integral;

    switch (g_mode[m]) {
        case MODE_SPEED:
            frame.mode   = TMODE_SPEED;
            frame.target = Speed_GetTarget(&g_speed[m]);
            frame.actual = frame.speed_cps;
            frame.error  = frame.target - frame.actual;
            break;
        case MODE_POSITION:
            frame.mode   = TMODE_POSITION;
            frame.target = (float)g_position[m].target_counts;
            frame.actual = (float)frame.count;
            frame.error  = frame.target - frame.actual;
            break;
        case MODE_OPEN_LOOP:
            frame.mode   = TMODE_OPEN_LOOP;
            frame.target = (float)frame.pwm;
            frame.actual = frame.speed_cps;
            frame.error  = 0.0f;
            break;
        case MODE_BALANCE:
            /* Balance drives PWM directly; report PWM as target for telemetry */
            frame.mode   = TMODE_OPEN_LOOP;
            frame.target = (float)frame.pwm;
            frame.actual = frame.speed_cps;
            frame.error  = 0.0f;
            break;
        default:
            frame.mode   = TMODE_IDLE;
            frame.target = 0.0f;
            frame.actual = frame.speed_cps;
            frame.error  = 0.0f;
            break;
    }

    Telemetry_Publish(&frame);
}

/* ---- Main ---- */
int main(void)
{
    uint32_t now;
    uint32_t last_control_ms   = 0;
    uint32_t last_telemetry_ms = 0;
    uint32_t last_velocity_ms  = 0;
    uint32_t last_heartbeat_ms = 0;
    uint32_t last_lcd_ms       = 0;

    HAL_Init();
    Board_ClockConfig();
    Board_GpioInit();

    UART_Init();
    Telemetry_Init();

    /* Initialize all motor subsystems */
    for (int i = 0; i < NUM_MOTORS; i++) {
        Motor_Init(&g_motor[i], &g_motor_config[i]);
        Encoder_Init(&g_encoder[i], &g_motor_config[i]);
        Speed_Init(&g_speed[i], &g_encoder[i], &g_motor[i]);
        Position_Init(&g_position[i], &g_speed[i], &g_encoder[i], &g_motor[i]);
        Safety_Init(&g_safety[i], &g_motor[i], &g_encoder[i]);
    }

    Sync_Init(&g_sync, g_speed, g_position, g_encoder, NUM_MOTORS);
    Balance_Init(&g_balance, &g_speed[0], &g_speed[1]);

    /* Initialize IMU sensors and calibrate */
    if (!IMU_L3GD20_Init()) {
        UART_Send("ERR IMU GYRO init failed\r\n");
    }
    if (!IMU_LSM303_Init()) {
        UART_Send("WARN IMU onboard accel not found (expected)\r\n");
    }
    if (IMU_LSM303D_Init()) {
        UART_Send("OK IMU LSM303D external accel detected\r\n");
    } else {
        UART_Send("WARN IMU LSM303D not found, gyro-only mode\r\n");
    }
    IMU_Filter_Init();   /* ~1 second gyro bias calibration */

    /* Initialize LCD display */
    LCD_Display_Init();

    /* LCD BSP reconfigures PB8/PB9 (Motor 2 encoder) as LTDC pins.
     * Re-init encoder GPIOs to restore input mode after LCD init. */
    for (int i = 0; i < NUM_MOTORS; i++) {
        GPIO_InitTypeDef gpio = {0};
        gpio.Pin  = g_motor_config[i].enc_a_pin | g_motor_config[i].enc_b_pin;
        gpio.Mode = GPIO_MODE_INPUT;
        gpio.Pull = GPIO_PULLUP;
        HAL_GPIO_Init(g_motor_config[i].enc_port, &gpio);
    }

    UART_Send("BOOT dual-motor-controller v0.2.0\r\n");

    while (1) {
        now = HAL_GetTick();

        /* Poll encoders every loop iteration */
        for (int i = 0; i < NUM_MOTORS; i++) {
            Encoder_Poll(&g_encoder[i], now);
        }

        /* 250 Hz control loop */
        if ((now - last_control_ms) >= CONTROL_LOOP_MS) {
            float dt = (float)(now - last_control_ms) / 1000.0f;
            last_control_ms = now;

            /* Update tilt angle first so balance controller (Phase 3) sees fresh data */
            IMU_Filter_Update(dt);

            /* Balance controller: drives PWM directly from tilt PID */
            if (g_mode[0] == MODE_BALANCE) {
                Balance_Tick(&g_balance, dt);
                /* Refresh safety command timeout each tick to prevent false FAULT_CMD_TIMEOUT */
                for (int i = 0; i < NUM_MOTORS; i++) {
                    Safety_NotifyCommand(&g_safety[i], now);
                }
            }

            /* Sync controller modifies targets before individual ticks */
            if (g_sync.mode != SYNC_INACTIVE) {
                Sync_Tick(&g_sync, dt);
            }

            for (int i = 0; i < NUM_MOTORS; i++) {
                if (g_mode[i] == MODE_SPEED) {
                    Speed_Tick(&g_speed[i], dt);
                } else if (g_mode[i] == MODE_POSITION) {
                    Position_Tick(&g_position[i], dt);
                    if (Position_HasArrived(&g_position[i])) {
                        g_mode[i] = MODE_IDLE;
                    }
                }

                /* Safety monitoring — suppress stall + windup false-triggers in balance mode */
                if (g_mode[i] == MODE_BALANCE) {
                    Safety_Tick(&g_safety[i], now, 0,
                                Encoder_GetSpeedCPS(&g_encoder[i]), 0.0f, 0.0f);
                } else {
                    Safety_Tick(&g_safety[i], now,
                                Motor_GetPWM(&g_motor[i]),
                                Encoder_GetSpeedCPS(&g_encoder[i]),
                                g_speed[i].pid.integral,
                                g_speed[i].pid.integral_limit);
                }

                if (Safety_GetFault(&g_safety[i]) != FAULT_NONE) {
                    g_mode[i] = MODE_IDLE;
                    Speed_Stop(&g_speed[i]);
                    Position_Stop(&g_position[i]);
                    UART_Sendf("ERR FAULT %d motor=%d\r\n",
                               (int)Safety_GetFault(&g_safety[i]), i + 1);
                    Safety_ClearFault(&g_safety[i]);
                }
            }
        }

        /* 50 Hz velocity outer loop for balance station-keeping */
        if (g_mode[0] == MODE_BALANCE && (now - last_velocity_ms) >= VELOCITY_LOOP_MS) {
            float vel_dt = (float)(now - last_velocity_ms) / 1000.0f;
            last_velocity_ms = now;
            Balance_VelocityTick(&g_balance, vel_dt);
        }

        /* 50 Hz telemetry streaming — one TEL line per motor */
        if (Telemetry_IsStreaming() && (now - last_telemetry_ms) >= TELEMETRY_MS) {
            last_telemetry_ms = now;

            for (int i = 0; i < NUM_MOTORS; i++) {
                publish_motor_telemetry(i, now);
            }

            /* Sync telemetry when active */
            if (g_sync.mode != SYNC_INACTIVE) {
                Sync_PublishTelemetry(&g_sync, now);
            }

            /* Balance telemetry when active */
            if (g_mode[0] == MODE_BALANCE) {
                publish_balance_telemetry(now);
            }
        }

        /* 10 Hz LCD update */
        if ((now - last_lcd_ms) >= 100U) {
            last_lcd_ms = now;
            LCD_Display_Update(
                IMU_GetTiltDeg(),
                Balance_GetState(&g_balance),
                Encoder_GetSpeedCPS(&g_encoder[0]),
                Encoder_GetSpeedCPS(&g_encoder[1]));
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
