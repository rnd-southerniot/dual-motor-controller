#include "balance_controller.h"
#include "imu_filter.h"
#include "uart_protocol.h"

void Balance_Init(BalanceController *bc, SpeedController *speed0, SpeedController *speed1)
{
    bc->speed[0]     = speed0;
    bc->speed[1]     = speed1;
    bc->state        = BAL_IDLE;
    bc->setpoint_deg = 0.0f;
    bc->arming_ticks = 0;
    bc->active       = 0;

    PID_Init(&bc->pid,
             BALANCE_KP_DEFAULT,
             BALANCE_KI_DEFAULT,
             BALANCE_KD_DEFAULT,
             -BALANCE_OUTPUT_LIMIT,
             BALANCE_OUTPUT_LIMIT,
             BALANCE_INTEGRAL_LIMIT);
}

void Balance_Start(BalanceController *bc)
{
    if (bc->state == BAL_FALLEN || bc->state == BAL_IDLE) {
        bc->state = BAL_ARMING;
    }
    bc->arming_ticks = 0;
    PID_Reset(&bc->pid);
    bc->active = 1;
}

void Balance_Stop(BalanceController *bc)
{
    Speed_Stop(bc->speed[0]);
    Speed_Stop(bc->speed[1]);
    PID_Reset(&bc->pid);
    bc->state        = BAL_IDLE;
    bc->active       = 0;
    bc->arming_ticks = 0;
}

void Balance_Tick(BalanceController *bc, float dt)
{
    float tilt     = IMU_GetTiltDeg();
    float tilt_err = tilt - bc->setpoint_deg;

    switch (bc->state) {
        case BAL_IDLE:
            return;

        case BAL_ARMING: {
            float abs_err = tilt_err < 0.0f ? -tilt_err : tilt_err;
            if (abs_err <= BALANCE_ARMING_GATE_DEG) {
                bc->arming_ticks++;
                if (bc->arming_ticks >= BALANCE_ARMING_TICKS) {
                    PID_Reset(&bc->pid);
                    bc->state = BAL_BALANCING;
                }
            } else {
                bc->arming_ticks = 0;
            }
            return;
        }

        case BAL_BALANCING: {
            float abs_err = tilt_err < 0.0f ? -tilt_err : tilt_err;
            if (abs_err > BALANCE_FALL_THRESHOLD) {
                Speed_Stop(bc->speed[0]);
                Speed_Stop(bc->speed[1]);
                bc->state  = BAL_FALLEN;
                bc->active = 0;
                UART_Send("BAL FALLEN\r\n");
                return;
            }

            float speed_cmd = PID_Update(&bc->pid, tilt_err, dt);

            Speed_SetTarget(bc->speed[0], speed_cmd);
            Speed_SetTarget(bc->speed[1], speed_cmd);

            Speed_Tick(bc->speed[0], dt);
            Speed_Tick(bc->speed[1], dt);
            return;
        }

        case BAL_FALLEN:
            return;

        default:
            return;
    }
}

void Balance_SetTrim(BalanceController *bc, float setpoint_deg)
{
    bc->setpoint_deg = setpoint_deg;
}

void Balance_SetGains(BalanceController *bc, float kp, float ki, float kd)
{
    PID_SetGains(&bc->pid, kp, ki, kd);
}

BalanceState Balance_GetState(const BalanceController *bc)
{
    return bc->state;
}

float Balance_GetSetpoint(const BalanceController *bc)
{
    return bc->setpoint_deg;
}
