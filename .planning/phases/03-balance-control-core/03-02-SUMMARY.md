---
phase: 03-balance-control-core
plan: "02"
subsystem: firmware
tags: [stm32, balance-control, uart-protocol, telemetry, safety, main-loop]

# Dependency graph
requires:
  - phase: 03-01
    provides: balance_controller module (header, source) with Balance_Init/Start/Stop/Tick/SetTrim/SetGains/GetState/GetSetpoint API
  - phase: 02-03
    provides: IMU_GetTiltDeg() validated on hardware; IMU_Filter_Update in 250Hz loop
provides:
  - MODE_BALANCE in ControlMode enum integrated into main.c runtime
  - Balance_Tick wired into 250Hz control loop (after IMU_Filter_Update, before Sync_Tick)
  - Safety bypass: pwm=0 passed to Safety_Tick and Safety_NotifyCommand refreshed each tick
  - cmd_bal() handling BAL START/STOP/TRIM/GAINS/STATUS via UART
  - publish_balance_telemetry() emitting BAL frame at 50Hz
  - Firmware compiles clean at 75308 bytes
affects:
  - 03-03 (gate validation gates that test BAL UART commands)
  - 03-04 (PID tuning relies on BAL telemetry and TRIM/GAINS commands)

# Tech tracking
tech-stack:
  added: []
  patterns:
    - "Balance mode bypasses per-motor Speed_Tick (already called inside Balance_Tick in BALANCING state)"
    - "Safety bypass pattern: safety_pwm=0 suppresses stall detection; Safety_NotifyCommand prevents cmd timeout"
    - "MODE_BALANCE maps to TMODE_SPEED in motor telemetry (inner speed loop active)"
    - "cmd_* functions must be defined before UART_ProcessCommand in C (no implicit declarations)"

key-files:
  created: []
  modified:
    - firmware/Core/Src/main.c

key-decisions:
  - "MODE_BALANCE telemetry maps to TMODE_SPEED in publish_motor_telemetry — inner speed loop is active and speed target/actual are most useful values to stream"
  - "publish_balance_telemetry and cmd_bal placed before UART_ProcessCommand to satisfy C forward-declaration rules with -Wall -Wimplicit-function-declaration"
  - "BAL START calls Sync_Stop first to prevent sync controller interference with balance speed targets"

patterns-established:
  - "Safety bypass pattern for balance mode: int16_t safety_pwm = (g_mode[i] == MODE_BALANCE) ? 0 : Motor_GetPWM(); and Safety_NotifyCommand each tick"
  - "BAL telemetry format: BAL,<timestamp>,<state>,<tilt_x100>,<setpoint_x100>,<spd1_x100>,<spd2_x100>"

# Metrics
duration: 3min
completed: 2026-03-01
---

# Phase 3 Plan 02: Balance Controller main.c Integration Summary

**MODE_BALANCE wired into STM32 super-loop with BAL UART commands (START/STOP/TRIM/GAINS/STATUS), 50Hz BAL telemetry frame, and safety false-trigger bypass; firmware compiles clean at 75308 bytes**

## Performance

- **Duration:** ~3 min
- **Started:** 2026-03-01T16:05:13Z
- **Completed:** 2026-03-01T16:08:03Z
- **Tasks:** 2
- **Files modified:** 1

## Accomplishments

- MODE_BALANCE added to ControlMode enum; g_balance global declared; Balance_Init called in startup sequence after Sync_Init
- Balance_Tick wired into 250Hz control loop after IMU_Filter_Update and before sync check, with per-tick Safety_NotifyCommand to prevent FAULT_CMD_TIMEOUT
- Safety stall detection bypassed in balance mode (safety_pwm=0 passed to Safety_Tick)
- All 5 BAL UART commands implemented: START (arms balance, stops sync), STOP (returns to IDLE), TRIM (setpoint), GAINS (PID), STATUS (state readout)
- BAL telemetry frame (state, tilt, setpoint, motor speeds) emitted at 50Hz alongside existing motor and sync telemetry
- MODE_BALANCE handled in publish_motor_telemetry as TMODE_SPEED (inner speed loop active)

## Task Commits

Each task was committed atomically:

1. **Task 1: Add MODE_BALANCE, g_balance instance, and Balance_Init to main.c** - `1dc5a90` (feat)
2. **Task 2: Add BAL UART commands, telemetry frame, and build verification** - `91a74c5` (feat)

**Plan metadata:** (docs commit follows)

## Files Created/Modified

- `firmware/Core/Src/main.c` - Added MODE_BALANCE enum value, g_balance instance, Balance_Init, Balance_Tick in 250Hz block, safety bypass, cmd_bal(), publish_balance_telemetry(), UART dispatch and HELP update, 50Hz BAL telemetry emission

## Decisions Made

- MODE_BALANCE maps to TMODE_SPEED in publish_motor_telemetry: the inner speed loop is active during balance; streaming speed target/error is more useful than a custom TMODE for the existing telemetry host tooling
- publish_balance_telemetry and cmd_bal placed before UART_ProcessCommand in source order to satisfy C's implicit-declaration rules (compiler flags include -Wimplicit-function-declaration as error)
- BAL START calls Sync_Stop before transitioning modes to prevent sync controller from overwriting balance speed targets in subsequent 250Hz ticks

## Deviations from Plan

### Auto-fixed Issues

**1. [Rule 1 - Bug] Fixed forward-declaration error: cmd_bal defined after UART_ProcessCommand**

- **Found during:** Task 2 (BAL UART commands implementation) — first clean build attempt
- **Issue:** cmd_bal and publish_balance_telemetry were inserted after publish_motor_telemetry (after UART_ProcessCommand), causing `-Wimplicit-function-declaration` error treated as error by the compiler
- **Fix:** Moved both functions to before UART_ProcessCommand in the source file
- **Files modified:** firmware/Core/Src/main.c
- **Verification:** `make clean && make` succeeded with 0 errors
- **Committed in:** 91a74c5 (Task 2 commit, corrected in same task)

---

**Total deviations:** 1 auto-fixed (Rule 1 - Bug: C forward-declaration ordering)
**Impact on plan:** Build blocker fixed inline in Task 2; no scope changes. All plan requirements met.

## Issues Encountered

- C compiler requires functions to be defined before use (or forward-declared). The plan placed cmd_bal and publish_balance_telemetry after the UART_ProcessCommand that calls them. Fixed by reordering — both functions now appear before UART_ProcessCommand.

## User Setup Required

None - no external service configuration required.

## Next Phase Readiness

- Firmware is ready to flash and test BAL commands via UART
- BAL UART commands provide full control surface for Phase 3 gate validation (03-03)
- BAL telemetry (state, tilt_x100, setpoint_x100, motor speeds) supports host-side gate scripts
- Blocker noted in STATE.md remains: physical trim setpoint cannot be determined until chassis is assembled (hardware-04, deferred)
- Phase 03-03 can proceed immediately to gate validation with hardware in hand

---
*Phase: 03-balance-control-core*
*Completed: 2026-03-01*
