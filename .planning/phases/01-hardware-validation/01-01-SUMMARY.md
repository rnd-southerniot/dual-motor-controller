---
phase: 01-hardware-validation
plan: 01
subsystem: hardware
tags: [encoder, gpio, stm32f429i-disc1, motor-2, pin-remap]

requires:
  - phase: none
    provides: first plan in project
provides:
  - Motor 2 encoder verified working on PB9/PB8 (Gate 3 PASS both motors)
  - Pin conflict documented: PD7/PD11 unusable due to on-board LCD
affects: [01-02, 01-04, phase-2]

tech-stack:
  added: []
  patterns: [raw GPIO IDR register debugging for pin conflict diagnosis]

key-files:
  created: []
  modified:
    - firmware/Core/Inc/board_config.h
    - firmware/Core/Src/board_config.c
    - firmware/Core/Src/motor_config.c

key-decisions:
  - "Motor 2 encoder remapped from PD7/PD11 to PB9/PB8 — PD7 (FMC_NE1) and PD11 (FMC_A16) are connected to on-board LCD on STM32F429I-DISC1"
  - "Encoder direction corrected by swapping ChA/ChB pin assignment in firmware rather than physical wire swap"

patterns-established:
  - "On STM32F429I-DISC1, avoid PD7 and PD11 for GPIO — connected to LCD via FMC"
  - "Use raw GPIOD->IDR register reads to diagnose pin conflicts"

duration: ~45min
completed: 2026-03-01
---

# Plan 01-01: Motor 2 Rewire and Encoder Verification Summary

**Motor 2 encoder verified on PB9/PB8 after discovering PD7/PD11 LCD conflict — Gate 3 passes both motors forward and reverse**

## Performance

- **Duration:** ~45 min
- **Started:** 2026-03-01
- **Completed:** 2026-03-01
- **Tasks:** 2
- **Files modified:** 3

## Accomplishments
- Motor 2 physically rewired to new conflict-free encoder pins (PB9/PB8)
- Gate 3 passes: Motor 1 delta=6617/-6593, Motor 2 delta=6409/-6513
- Discovered and documented critical pin conflict: PD7 (FMC_NE1) and PD11 (FMC_A16) connected to on-board LCD

## Task Commits

1. **Task 1: Physically rewire Motor 2 to new pins** — N/A (human action, multiple iterations)
2. **Task 2: Pin remap and Gate 3 verification** — `5bc896a` (fix)

**Previous plan 01-03 commits:** `ee957cd` (comment fix), `2194dc5` (plan metadata)

## Files Created/Modified
- `firmware/Core/Inc/board_config.h` — Motor 2 encoder pins changed from GPIOD PD7/PD11 to GPIOB PB9/PB8
- `firmware/Core/Src/board_config.c` — Updated GPIOD clock comment (direction only, not encoder)
- `firmware/Core/Src/motor_config.c` — Updated Motor 2 pin comment to match new assignment

## Decisions Made
- PD7/PD11 abandoned due to on-board LCD conflict (FMC_NE1/FMC_A16 traces load pins)
- PB8/PB9 selected as replacements: confirmed free via BSP grep and GPIO IDR testing
- Encoder ChA/ChB swapped in firmware (PB9=ChA, PB8=ChB) to correct direction polarity

## Deviations from Plan

### Auto-fixed Issues

**1. [Rule 3 - Blocking] Motor 2 encoder pins PD7/PD11 conflict with on-board LCD**
- **Found during:** Task 2 (Gate 3 verification)
- **Issue:** PD7 (FMC_NE1) is LCD chip select, PD11 (FMC_A16) is LCD address line. Raw GPIOD IDR confirmed pins never toggle despite encoder signals at header. PD11 stuck LOW despite pull-up enabled.
- **Fix:** Remapped encoder to PB9 (ChA) / PB8 (ChB) on GPIOB. Verified no BSP or on-board connections to these pins. Swapped ChA/ChB to correct direction polarity.
- **Files modified:** board_config.h, board_config.c, motor_config.c
- **Verification:** Gate 3 PASS — Motor 2 forward delta=6409, reverse delta=-6513
- **Committed in:** `5bc896a`

---

**Total deviations:** 1 auto-fixed (1 blocking pin conflict)
**Impact on plan:** Pin remap was necessary — original pins physically unusable. No scope creep.

## Issues Encountered
- Multiple physical wiring iterations required: initial wires on wrong header pins, then one channel floating, then off-by-one position. Resolved by voltage toggle test with multimeter at MCU pins.
- Raw GPIO IDR register debugging was essential to prove pins weren't responding despite multimeter showing encoder signals — the signals were reaching header pins the user identified but NOT the MCU's actual PD7/PD11 pins.

## User Setup Required
None - no external service configuration required.

## Next Phase Readiness
- Motor 2 encoder confirmed working — unblocks plan 01-02 (motor direction verification)
- Pin map updated in CLAUDE.md and board_config.h
- Remaining concern: PD4/PD5 (Motor 2 DIR) also have FMC connections (FMC_NOE/FMC_NWE) but work as push-pull outputs — strong enough to override LCD loading

---
*Phase: 01-hardware-validation*
*Completed: 2026-03-01*
