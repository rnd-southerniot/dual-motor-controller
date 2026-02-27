#ifndef SYNC_CONTROLLER_H
#define SYNC_CONTROLLER_H

#include "pid_controller.h"
#include "speed_controller.h"
#include "position_controller.h"
#include "encoder.h"
#include <stdint.h>

typedef enum {
    SYNC_INACTIVE = 0,
    SYNC_SPEED,
    SYNC_POSITION,
    SYNC_RATIO
} SyncMode;

typedef struct {
    SyncMode mode;
    PIDController coupling_pid;     /* Cross-coupling PID (trims M2) */
    SpeedController    *speed;      /* Array of speed controllers */
    PositionController *position;   /* Array of position controllers */
    Encoder            *encoder;    /* Array of encoders */
    uint8_t num_motors;
    float target;                   /* Speed (cps) or position (counts) */
    float ratio;                    /* For SYNC_RATIO: M2 = ratio * M1 */
} SyncController;

void Sync_Init(SyncController *sc,
               SpeedController *speed, PositionController *position,
               Encoder *encoder, uint8_t num_motors);

void Sync_StartSpeed(SyncController *sc, float target_cps);
void Sync_StartPosition(SyncController *sc, int32_t target_counts);
void Sync_StartRatio(SyncController *sc, float ratio, float leader_cps);
void Sync_Stop(SyncController *sc);
void Sync_Tick(SyncController *sc, float dt);
void Sync_PublishTelemetry(const SyncController *sc, uint32_t now_ms);

#endif /* SYNC_CONTROLLER_H */
