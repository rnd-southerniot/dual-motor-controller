# Project State

## Project Reference

See: .planning/PROJECT.md (updated 2026-03-01)

**Core value:** The robot must stand upright on two wheels without falling over
**Current focus:** Phase 2 — IMU and Angle Estimation

## Current Position

Phase: 2 of 5 (IMU and Angle Estimation)
Plan: 2 of 3 in current phase complete (02-02)
Status: Executing
Last activity: 2026-03-01 — Plan 02-02 complete: Complementary filter + IMU integration into main.c

Progress: [█████████░] ~25% (5/6 Phase 1+2 plans done; Phase 1 plan 01-04 deferred)

## Performance Metrics

**Velocity:**
- Total plans completed: 4 (01-01, 01-02, 01-03, 02-01)
- Average duration: ~19 min
- Total execution time: ~1.1 hours

**By Phase:**

| Phase | Plans | Total | Avg/Plan |
|-------|-------|-------|----------|
| 01-hardware-validation | 3 done / 4 total (01-04 deferred) | ~50 min | ~17 min |
| 02-imu-and-angle-estimation | 2 done / 3 total | ~5 min | ~2.5 min |

**Recent Trend:**
- Last 5 plans: 02-02 (2 min), 01-03 (1 min), 01-01 (45 min), 01-02 (5 min), 02-01 (3 min)
- Trend: Fast execution on well-scoped plans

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

### Pending Todos

None.

### Blockers/Concerns

- [Phase 1 RESOLVED]: Motor 2 encoder verified — Gate 3 PASS on PB9/PB8 (delta=6409/-6513)
- [Phase 2 RESOLVED]: GPIOF and SPI5 clocks — BSP GYRO_IO_Init() handles them on demand via SPIx_MspInit
- [Phase 2 RESOLVED]: I2C3 at 400 kHz — implemented via -DBSP_I2C_SPEED=400000 in Makefile
- [Phase 2 RESOLVED]: HAL_Delay(300) in cmd_motor() removed in 02-02 — was freezing control loop 300ms on MOTORCHECK
- [Phase 3 prerequisite]: Balance setpoint is physical trim angle (not 0.0°) — cannot be determined until chassis is assembled (Phase 1 HW-04)
- [Phase 3 note]: Balance PID gain ranges are MEDIUM confidence — expect 2-4 empirical tuning sessions; start Kp=5-20, Kd=0.5-5, Ki last

## Session Continuity

Last session: 2026-03-01T14:02:56Z
Stopped at: Plan 02-02 complete. Complementary filter implemented, wired into boot/250Hz/UART. Ready for 02-03 (physical validation).
Resume file: None
