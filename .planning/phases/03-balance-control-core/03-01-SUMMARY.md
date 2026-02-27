---
phase: 03-balance-control-core
plan: 01
subsystem: firmware
tags: [stm32, c, balance, pid, state-machine, speed-controller, imu]

# Dependency graph
requires:
  - phase: 02-imu-and-angle-estimation
    provides: IMU_GetTiltDeg() returning forward=positive float in degrees
  - phase: 01-hardware-validation
    provides: Speed_SetTarget/Speed_Tick API, motor direction convention (positive=forward both motors)
provides:
  - balance_controller.h: BalanceController struct, BalanceState enum, 8-function public API
  - balance_controller.c: State machine (IDLE/ARMING/BALANCING/FALLEN), PID outer loop, Speed integration
affects:
  - 03-02: main.c integration that calls Balance_Init/Balance_Start/Balance_Tick
  - 03-03: UART command handler for BAL START/STOP/TRIM/GAINS
  - 03-04: gate tests that verify balance state machine transitions

# Tech tracking
tech-stack:
  added: []
  patterns:
    - "Balance PID drives Speed_SetTarget() — never Motor_SetOutput() directly, preserving PI integral state"
    - "Balance_Tick() calls Speed_Tick() internally — main loop must skip per-motor speed tick in BALANCE mode"
    - "Manual abs() pattern: x < 0.0f ? -x : x — avoids math.h dependency in balance module"

key-files:
  created:
    - firmware/Core/Inc/balance_controller.h
    - firmware/Core/Src/balance_controller.c
  modified:
    - firmware/Makefile

key-decisions:
  - "Speed_Tick called inside Balance_Tick (BALANCING state) — main loop must skip normal per-motor tick when MODE_BALANCE active to avoid double-tick"
  - "Both motors receive identical speed_cmd sign (positive CPS = vehicle forward) — confirmed by Phase 1 motor direction convention"
  - "ARMING gate: must hold within 15 deg for 50 consecutive ticks (200ms at 250Hz) before engaging — prevents arm-on-fall"
  - "PID_Reset in Balance_Start prevents derivative kick from previous tilt history"

patterns-established:
  - "ARMING state: hysteresis counter (arming_ticks) resets to 0 if tilt exits gate — all-or-nothing 200ms window"
  - "FALLEN state is sticky — requires explicit Balance_Start() call to re-arm, preventing auto-restart after fall"
  - "UART_Send('BAL FALLEN\r\n') on fall — host tools can detect and log fall events from telemetry stream"

# Metrics
duration: 2min
completed: 2026-03-01
---

# Phase 3 Plan 01: Balance Controller Module Summary

**Self-contained balance_controller module with 4-state machine (IDLE/ARMING/BALANCING/FALLEN), PID outer loop driving Speed_SetTarget/Speed_Tick, and 35-degree fall detection with UART notification**

## Performance

- **Duration:** ~2 min
- **Started:** 2026-03-01T16:00:59Z
- **Completed:** 2026-03-01T16:02:15Z
- **Tasks:** 3
- **Files modified:** 3

## Accomplishments
- Created balance_controller.h with BalanceState enum (4 states), BalanceController struct, and 8-function public API
- Created balance_controller.c implementing the full state machine with PID outer loop and speed controller integration
- Added balance_controller.c to Makefile; firmware builds clean (73420 bytes, 0 errors, 0 new warnings)

## Task Commits

Each task was committed atomically:

1. **Task 1: Create balance_controller.h** - `966e125` (feat)
2. **Task 2: Create balance_controller.c** - `838e6dc` (feat)
3. **Task 3: Add to Makefile and build** - `dd2a23e` (chore)

**Plan metadata:** (see final docs commit)

## Files Created/Modified
- `firmware/Core/Inc/balance_controller.h` - Public API: BalanceState enum, BalanceController struct, 8 API function declarations
- `firmware/Core/Src/balance_controller.c` - State machine implementation: Init, Start, Stop, Tick (all 4 states), SetTrim, SetGains, GetState, GetSetpoint
- `firmware/Makefile` - Added Core/Src/balance_controller.c to APP_SRCS after imu_filter.c

## Decisions Made
- Speed_Tick() is called inside Balance_Tick() in the BALANCING state. This means main.c (Plan 02) must skip the per-motor Speed_Tick call when in BALANCE mode to avoid double-ticking the speed controllers.
- Both motors receive the same speed_cmd sign (no negation for Motor 2), consistent with the motor direction convention confirmed in Phase 1: positive CPS = vehicle forward for both motors.
- No fabsf() or math.h — used manual `x < 0.0f ? -x : x` pattern throughout to keep the module free of math library dependency.

## Deviations from Plan

None - plan executed exactly as written.

## Issues Encountered
None. The module compiled cleanly on first build. The only warning during build is the pre-existing `startup.c` initialized-field-overwritten warning present before this plan.

## User Setup Required
None - no external service configuration required.

## Next Phase Readiness
- balance_controller module is fully self-contained and ready for main.c integration (Plan 02)
- Plan 02 must add `BalanceController g_balance` global, call `Balance_Init` at boot, add `Balance_Tick` to 250Hz loop, and skip per-motor `Speed_Tick` calls when in BALANCE mode
- ARMING_GATE_DEG (15 deg) and FALL_THRESHOLD (35 deg) are conservative starting values; may need tuning once physical trim angle is known (Phase 1 HW-04 prerequisite still outstanding)

---
*Phase: 03-balance-control-core*
*Completed: 2026-03-01*
