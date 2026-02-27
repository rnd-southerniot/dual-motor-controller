# Project State

## Project Reference

See: .planning/PROJECT.md (updated 2026-03-01)

**Core value:** The robot must stand upright on two wheels without falling over
**Current focus:** Phase 3 — Balance Control Core

## Current Position

Phase: 3 of 5 (Balance Control Core)
Plan: 2 of 4 in current phase complete (03-01, 03-02)
Status: In progress
Last activity: 2026-03-01 — Plan 03-02 complete: balance controller integrated into main.c (MODE_BALANCE, Balance_Tick, BAL UART commands, BAL telemetry, safety bypass)

Progress: [█████████████░░░░░░░] ~40% (8 plans done; Phase 1 01-04 deferred; Phase 2 complete; Phase 3 plans 03-01 and 03-02 done)

## Performance Metrics

**Velocity:**
- Total plans completed: 5 (01-01, 01-02, 01-03, 02-01..02-03, 03-01) + 02-02 02-03
- Average duration: ~14 min
- Total execution time: ~1.2 hours

**By Phase:**

| Phase | Plans | Total | Avg/Plan |
|-------|-------|-------|----------|
| 01-hardware-validation | 3 done / 4 total (01-04 deferred) | ~50 min | ~17 min |
| 02-imu-and-angle-estimation | 3 done / 3 total (COMPLETE) | ~25 min | ~8 min |
| 03-balance-control-core | 2 done / 4 total | ~5 min | ~2.5 min |

**Recent Trend:**
- Last 5 plans: 03-02 (~3 min), 03-01 (~2 min), 02-03 (~20 min), 02-02 (2 min), 01-03 (1 min)
- Trend: Fast execution on well-scoped plans; hardware validation gates add real-world time

*Updated after each plan completion*

## Accumulated Context

### Decisions

- [Pre-roadmap]: Use on-board L3GD20 (SPI5) + LSM303DLHC (I2C3) — no external wiring needed, official BSP drivers exist
- [Pre-roadmap]: Complementary filter chosen over Kalman — within 0.4° accuracy, far simpler
- [Pre-roadmap]: Balance controller outputs to Speed_SetTarget(), never Motor_SetOutput() — preserves PI integral state
- [Pre-roadmap]: No RTOS — existing 250 Hz super-loop has ~300 µs spare budget per tick
- [01-03]: I2C3 PA8/PC9 and SPI5 PF7/PF8/PF9 are available for Phase 2 IMU integration — no conflicts in current firmware
- [01-03]: GPIOF and SPI5 clocks intentionally absent from board_config.c; BSP SPIx_MspInit() handles them on demand
- [01-01]: Motor 2 encoder remapped PD7/PD11 → PB9/PB8. PD7 (FMC_NE1) and PD11 (FMC_A16) connected to on-board LCD, unusable as GPIO inputs
- [01-01]: Encoder ChA/ChB swapped in firmware (PB9=ChA, PB8=ChB) to correct direction polarity
- [01-02]: Motor direction convention: positive PWM → Motor 1 CW, Motor 2 CCW (same-side view) = vehicle forward. No corrections needed.
- [02-01]: BSP transport used for IMU — GYRO_IO_* for SPI, IOE_* for I2C; not raw HAL calls
- [02-01]: GYRO_IO_*/IOE_* declared with extern in driver .c files; BSP header does not expose these symbols
- [02-01]: L3GD20 WHO_AM_I accepts 0xD4, 0xD5, and 0xD7 (three silicon revisions on Discovery boards)
- [02-01]: imu_filter.c stub created in plan 02-01 to satisfy Makefile build; plan 02-02 fills implementation
- [02-02]: Gyro bias calibrated over Z-axis; correct axis (which axis shows rotation on forward tilt) validated physically in 02-03
- [02-02]: atan2f(ay, az) for accelerometer tilt angle — Y-forward, Z-up convention; only these args need changing if wrong
- [02-02]: IMU_Filter_Update placed BEFORE sync/speed/position ticks in 250Hz block for freshness
- [02-02]: Boot sequence: sensors init + calibration runs BEFORE BOOT message so host knows system is fully ready
- [02-03]: Tilt direction confirmed correct as-is — atan2f(ay, az) with Y-forward, Z-up convention gives forward=positive; no axis swap needed
- [02-03]: Gate 11 stability threshold set at std_dev <= 0.5 deg over 10 seconds at ~2Hz (20 samples)
- [03-01]: Speed_Tick() called inside Balance_Tick() in BALANCING state — main.c Plan 02 must skip per-motor Speed_Tick when MODE_BALANCE active to avoid double-tick
- [03-01]: Both motors receive identical speed_cmd sign in BALANCING — positive CPS = vehicle forward for both (confirmed Phase 1 convention)
- [03-01]: FALLEN state is sticky — requires explicit Balance_Start() call to re-arm; no auto-restart after fall
- [03-01]: Manual abs() pattern (x < 0.0f ? -x : x) used throughout balance module — avoids math.h dependency
- [03-02]: MODE_BALANCE telemetry maps to TMODE_SPEED in publish_motor_telemetry — inner speed loop is active; speed target/error are most useful values for existing host tools
- [03-02]: BAL START calls Sync_Stop first to prevent sync controller from overwriting balance speed targets
- [03-02]: cmd_bal and publish_balance_telemetry must be defined before UART_ProcessCommand in C (no implicit declarations with -Wall)

### Pending Todos

None.

### Blockers/Concerns

- [Phase 1 RESOLVED]: Motor 2 encoder verified — Gate 3 PASS on PB9/PB8 (delta=6409/-6513)
- [Phase 2 RESOLVED]: GPIOF and SPI5 clocks — BSP GYRO_IO_Init() handles them on demand via SPIx_MspInit
- [Phase 2 RESOLVED]: I2C3 at 400 kHz — implemented via -DBSP_I2C_SPEED=400000 in Makefile
- [Phase 2 RESOLVED]: HAL_Delay(300) in cmd_motor() removed in 02-02 — was freezing control loop 300ms on MOTORCHECK
- [Phase 3 prerequisite]: Balance setpoint is physical trim angle (not 0.0°) — cannot be determined until chassis is assembled (Phase 1 HW-04)
- [Phase 3 note]: Balance PID gain ranges are MEDIUM confidence — expect 2-4 empirical tuning sessions; start Kp=5-20, Kd=0.5-5, Ki last
- [Phase 2 RESOLVED]: Tilt direction validated on hardware (02-03) — forward=positive, backward=negative confirmed; IMU_GetTiltDeg() ready for Phase 3

## Session Continuity

Last session: 2026-03-01
Stopped at: Plan 03-02 complete. Balance controller integrated into main.c (MODE_BALANCE, Balance_Tick, BAL UART commands, BAL telemetry, safety bypass). Firmware builds clean (75308 bytes). Ready for Plan 03-03 (gate validation).
Resume file: None
