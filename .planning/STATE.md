# Project State

## Project Reference

See: .planning/PROJECT.md (updated 2026-03-01)

**Core value:** The robot must stand upright on two wheels without falling over
**Current focus:** Phase 3 — Balance Control Core (controller redesign, then Plan 03-04 validation)

## Current Position

Phase: 3 of 5 (Balance Control Core)
Plan: 3 of 4 in current phase complete (03-01, 03-02, 03-03)
Status: Controller redesigned (docs/04-controller-design.md), firmware built, awaiting flash and test
Last activity: 2026-03-06 — Full controller redesign based on test data analysis

Progress: [████████████████░░░░] ~75% (11 plans done; Phase 1 01-04 deferred; Phase 2 complete; Phase 3 plans 03-01 through 03-03 done)

## Performance Metrics

**Velocity:**
- Total plans completed: 11 (01-01..01-03, 02-01..02-03, 03-01..03-03, plus out-of-plan work)
- Average duration: ~12 min
- Total execution time: ~2.5 hours

**By Phase:**

| Phase | Plans | Total | Avg/Plan |
|-------|-------|-------|----------|
| 01-hardware-validation | 3 done / 4 total (01-04 deferred) | ~50 min | ~17 min |
| 02-imu-and-angle-estimation | 3 done / 3 total (COMPLETE) | ~25 min | ~8 min |
| 03-balance-control-core | 3 done / 4 total | ~45 min | ~15 min |

## Accumulated Context

### Decisions

- [Pre-roadmap]: Balance controller outputs to Speed_SetTarget(), never Motor_SetOutput()
- [Pre-roadmap]: No RTOS — existing 250 Hz super-loop has ~300 us spare budget per tick
- [03-03]: Board has I3G4250D gyro (WHO_AM_I=0xD3), not L3GD20 (0xD4)
- [03-03]: On-board LSM303DLHC not responding — gyro-only mode
- [03-04 prep]: External LSM303D driver added; LCD display added
- [03-04 prep]: Motor/encoder DIR pins swapped for correct forward direction

**Controller Redesign (2026-03-06):**
- [04-design]: 3-loop cascade: velocity (50Hz) → balance (250Hz) → speed PID (250Hz)
- [04-design]: Deadband REMOVED — 0.3 deg deadband caused 17s uncorrected drift (Run 5)
- [04-design]: Slew-rate limiter added (15000 CPS/s) — prevents violent speed reversals
- [04-design]: Danger zone at 25 deg — Kp boost 1.5x, slew bypass for emergency recovery
- [04-design]: Velocity loop — PI on wheel speed to generate tilt setpoint, prevents spatial drift
- [04-design]: Encoder filter lag reduced (IIR 0.70→0.50, lag ~60ms→~40ms)
- [04-design]: Balance gains: Kp=350, Ki=50, Kd_rate=15, output limit=2500, integral limit=200
- [04-design]: Speed PID for balance: Kp=0.8, Ki=5.0 (faster deadzone penetration)
- [04-design]: BAL telemetry extended to 10 fields (added rate, speed_cmd, pwm1, pwm2)

### Pending Todos

- Flash and test redesigned controller firmware
- Tune gains on hardware per docs/04-controller-design.md Section 8
- Complete Plan 03-04 validation (3x30s runs, nudge, fall detection)

### Blockers/Concerns

- [RESOLVED] Telemetry parser off-by-one — BAL telemetry format now has 10 fields (was 7)
- [RESOLVED] LCD BSP pin conflict — re-init encoder GPIOs after LCD init
- [RESOLVED] Motor deadzone — cascaded speed control with integral handles it
- [RESOLVED] FAULT_WINDUP false triggers — suppressed in MODE_BALANCE
- [ACTIVE] Board not connected — ST-Link not found, battery may need charging
- [ACTIVE] Controller redesign NOT YET TESTED — built binary ready at build/dual-motor-controller.bin

## Session Continuity

Last session: 2026-03-06
Stopped at: Controller redesigned based on test data analysis. Firmware built successfully (94KB). 6 changes: removed deadband, added slew limiter, reduced encoder lag, updated gains, added velocity loop, extended telemetry. New BAL VEL command for velocity loop gains. All documentation updated.
Resume file: None

Next steps when board available:
1. `cd firmware && make flash`
2. `BAL START` — test with default gains (Kp=350, Ki=50, Kd=15)
3. If oscillations grow: increase Kd_rate (18→21) or reduce Kp (300)
4. If stable but drifts: velocity loop should handle it (check `BAL STATUS` for vel_x100)
5. Complete 03-04 validation
