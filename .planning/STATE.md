# Project State

## Project Reference

See: .planning/PROJECT.md (updated 2026-03-01)

**Core value:** The robot must stand upright on two wheels without falling over
**Current focus:** Phase 1 — Hardware Validation

## Current Position

Phase: 1 of 5 (Hardware Validation)
Plan: 3 of 4 in current phase
Status: In progress
Last activity: 2026-03-01 — Completed 01-03-PLAN.md (pin audit + comment fix)

Progress: [█░░░░░░░░░] ~5% (1/4 Phase 1 plans done; plans 01, 02 not yet executed)

## Performance Metrics

**Velocity:**
- Total plans completed: 1
- Average duration: 1 min
- Total execution time: 0.02 hours

**By Phase:**

| Phase | Plans | Total | Avg/Plan |
|-------|-------|-------|----------|
| 01-hardware-validation | 1 done / 4 total | 1 min | 1 min |

**Recent Trend:**
- Last 5 plans: 01-03 (1 min)
- Trend: —

*Updated after each plan completion*

## Accumulated Context

### Decisions

- [Pre-roadmap]: Use on-board L3GD20 (SPI5) + LSM303DLHC (I2C3) — no external wiring needed, official BSP drivers exist
- [Pre-roadmap]: Complementary filter chosen over Kalman — within 0.4° accuracy, far simpler
- [Pre-roadmap]: Balance controller outputs to Speed_SetTarget(), never Motor_SetOutput() — preserves PI integral state
- [Pre-roadmap]: No RTOS — existing 250 Hz super-loop has ~300 µs spare budget per tick
- [01-03]: I2C3 PA8/PC9 and SPI5 PF7/PF8/PF9 are available for Phase 2 IMU integration — no conflicts in current firmware
- [01-03]: GPIOF and SPI5 clocks intentionally absent from board_config.c; BSP SPIx_MspInit() handles them on demand

### Pending Todos

None.

### Blockers/Concerns

- [Phase 1 prerequisite]: Motor 2 encoder not yet verified after pin remap (Gate 3 Motor 2 was delta=0, pins now fixed, awaiting physical rewire + retest)
- [Phase 2 prerequisite]: GPIOF and SPI5 clocks not enabled in board_config.c — must be added when Phase 2 IMU code is written (BSP init path or explicit enable)
- [Phase 2 prerequisite]: HAL_Delay(300) in cmd_motor() must be removed before Phase 3 — freezes balance loop for 300 ms if MOTORCHECK command is sent during balancing
- [Phase 3 prerequisite]: Balance setpoint is physical trim angle (not 0.0°) — cannot be determined until chassis is assembled (Phase 1 HW-04)
- [Phase 3 note]: Balance PID gain ranges are MEDIUM confidence — expect 2-4 empirical tuning sessions; start Kp=5-20, Kd=0.5-5, Ki last

## Session Continuity

Last session: 2026-03-01T11:06:27Z
Stopped at: Completed 01-03-PLAN.md (pin audit + Motor 2 comment fix)
Resume file: None
