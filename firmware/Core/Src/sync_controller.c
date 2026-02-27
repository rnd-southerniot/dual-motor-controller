#include "sync_controller.h"
#include "uart_protocol.h"

/* Default coupling PID gains */
#define SYNC_COUPLING_KP    0.30f
#define SYNC_COUPLING_KI    0.10f
#define SYNC_COUPLING_KD    0.02f
#define SYNC_COUPLING_LIMIT 200.0f  /* Max trim in cps */

void Sync_Init(SyncController *sc,
               SpeedController *speed, PositionController *position,
               Encoder *encoder, uint8_t num_motors)
{
    sc->mode       = SYNC_INACTIVE;
    sc->speed      = speed;
    sc->position   = position;
    sc->encoder    = encoder;
    sc->num_motors = num_motors;
    sc->target     = 0.0f;
    sc->ratio      = 1.0f;

    PID_Init(&sc->coupling_pid,
             SYNC_COUPLING_KP, SYNC_COUPLING_KI, SYNC_COUPLING_KD,
             -SYNC_COUPLING_LIMIT, SYNC_COUPLING_LIMIT, SYNC_COUPLING_LIMIT);
}

void Sync_StartSpeed(SyncController *sc, float target_cps)
{
    sc->mode   = SYNC_SPEED;
    sc->target = target_cps;
    sc->ratio  = 1.0f;
    PID_Reset(&sc->coupling_pid);

    /* Set both motors to same speed target */
    Speed_SetTarget(&sc->speed[0], target_cps);
    Speed_SetTarget(&sc->speed[1], target_cps);
}

void Sync_StartPosition(SyncController *sc, int32_t target_counts)
{
    sc->mode   = SYNC_POSITION;
    sc->target = (float)target_counts;
    sc->ratio  = 1.0f;
    PID_Reset(&sc->coupling_pid);

    /* Set both motors to same position target */
    Position_SetTarget(&sc->position[0], target_counts);
    Position_SetTarget(&sc->position[1], target_counts);
}

void Sync_StartRatio(SyncController *sc, float ratio, float leader_cps)
{
    sc->mode   = SYNC_RATIO;
    sc->target = leader_cps;
    sc->ratio  = ratio;
    PID_Reset(&sc->coupling_pid);

    /* M1 = leader, M2 = follower at ratio * leader */
    Speed_SetTarget(&sc->speed[0], leader_cps);
    Speed_SetTarget(&sc->speed[1], leader_cps * ratio);
}

void Sync_Stop(SyncController *sc)
{
    sc->mode = SYNC_INACTIVE;
    PID_Reset(&sc->coupling_pid);
}

void Sync_Tick(SyncController *sc, float dt)
{
    float error, trim;

    if (sc->mode == SYNC_INACTIVE || sc->num_motors < 2) return;

    switch (sc->mode) {
        case SYNC_SPEED: {
            /* Coupling error: M1 speed - M2 speed */
            float s0 = Encoder_GetSpeedCPS(&sc->encoder[0]);
            float s1 = Encoder_GetSpeedCPS(&sc->encoder[1]);
            error = s0 - s1;
            trim = PID_Update(&sc->coupling_pid, error, dt);
            /* Trim M2 target: if M1 is faster, increase M2 target */
            Speed_SetTarget(&sc->speed[1], sc->target + trim);
            break;
        }
        case SYNC_POSITION: {
            /* Coupling error: M1 count - M2 count */
            int32_t c0 = Encoder_GetCount(&sc->encoder[0]);
            int32_t c1 = Encoder_GetCount(&sc->encoder[1]);
            error = (float)(c0 - c1);
            trim = PID_Update(&sc->coupling_pid, error, dt);
            /* Adjust M2 position target by trim (mapped to speed bias) */
            /* For position sync, apply trim as speed feed-forward */
            Speed_SetTarget(&sc->speed[1],
                            Encoder_GetSpeedCPS(&sc->encoder[0]) + trim);
            break;
        }
        case SYNC_RATIO: {
            /* M1 is leader; M2 should track ratio * M1_speed */
            float s0 = Encoder_GetSpeedCPS(&sc->encoder[0]);
            float desired_s1 = s0 * sc->ratio;
            float s1 = Encoder_GetSpeedCPS(&sc->encoder[1]);
            error = desired_s1 - s1;
            trim = PID_Update(&sc->coupling_pid, error, dt);
            Speed_SetTarget(&sc->speed[1], desired_s1 + trim);
            break;
        }
        default:
            break;
    }
}

void Sync_PublishTelemetry(const SyncController *sc, uint32_t now_ms)
{
    if (sc->mode == SYNC_INACTIVE) return;

    const char *mode_str = "OFF";
    float m1_actual = 0.0f, m2_actual = 0.0f;
    float error = 0.0f;

    switch (sc->mode) {
        case SYNC_SPEED:
            mode_str = "SPD";
            m1_actual = Encoder_GetSpeedCPS(&sc->encoder[0]);
            m2_actual = Encoder_GetSpeedCPS(&sc->encoder[1]);
            error = m1_actual - m2_actual;
            break;
        case SYNC_POSITION:
            mode_str = "POS";
            m1_actual = (float)Encoder_GetCount(&sc->encoder[0]);
            m2_actual = (float)Encoder_GetCount(&sc->encoder[1]);
            error = m1_actual - m2_actual;
            break;
        case SYNC_RATIO:
            mode_str = "RAT";
            m1_actual = Encoder_GetSpeedCPS(&sc->encoder[0]);
            m2_actual = Encoder_GetSpeedCPS(&sc->encoder[1]);
            error = (m1_actual * sc->ratio) - m2_actual;
            break;
        default:
            break;
    }

    UART_Sendf("SYN,%lu,%s,%d,%d,%d,%d,%d\r\n",
               (unsigned long)now_ms,
               mode_str,
               (int)(sc->target * 100),
               (int)(m1_actual * 100),
               (int)(m2_actual * 100),
               (int)(error * 100),
               (int)(sc->coupling_pid.integral * 100));
}
