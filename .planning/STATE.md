# Project State

## Project Reference

See: .planning/PROJECT.md (updated 2026-03-01)

**Core value:** The robot must stand upright on two wheels without falling over
**Current focus:** Phase 1 — Hardware Validation

## Current Position

Phase: 1 of 5 (Hardware Validation)
Plan: 0 of 4 in current phase
Status: Ready to plan
Last activity: 2026-03-01 — Roadmap created, requirements mapped, STATE initialized

Progress: [░░░░░░░░░░] 0%

## Performance Metrics

**Velocity:**
- Total plans completed: 0
- Average duration: — min
- Total execution time: 0 hours

**By Phase:**

| Phase | Plans | Total | Avg/Plan |
|-------|-------|-------|----------|
| - | - | - | - |

**Recent Trend:**
- Last 5 plans: —
- Trend: —

*Updated after each plan completion*

## Accumulated Context

### Decisions

- [Pre-roadmap]: Use on-board L3GD20 (SPI5) + LSM303DLHC (I2C3) — no external wiring needed, official BSP drivers exist
- [Pre-roadmap]: Complementary filter chosen over Kalman — within 0.4° accuracy, far simpler
- [Pre-roadmap]: Balance controller outputs to Speed_SetTarget(), never Motor_SetOutput() — preserves PI integral state
- [Pre-roadmap]: No RTOS — existing 250 Hz super-loop has ~300 µs spare budget per tick

### Pending Todos

None yet.

### Blockers/Concerns

- [Phase 1 prerequisite]: Motor 2 encoder not yet verified after pin remap (Gate 3 Motor 2 was delta=0, pins now fixed, awaiting physical rewire + retest)
- [Phase 2 prerequisite]: GPIOF and SPI5 clocks not enabled in board_config.c — will silently fail without this fix
- [Phase 2 prerequisite]: HAL_Delay(300) in cmd_motor() must be removed before Phase 3 — freezes balance loop for 300 ms if MOTORCHECK command is sent during balancing
- [Phase 3 prerequisite]: Balance setpoint is physical trim angle (not 0.0°) — cannot be determined until chassis is assembled (Phase 1 HW-04)
- [Phase 3 note]: Balance PID gain ranges are MEDIUM confidence — expect 2-4 empirical tuning sessions; start Kp=5-20, Kd=0.5-5, Ki last

## Session Continuity

Last session: 2026-03-01
Stopped at: Roadmap and STATE created; no plans yet created
Resume file: None
