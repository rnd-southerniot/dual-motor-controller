---
phase: 02-imu-and-angle-estimation
plan: "02"
subsystem: firmware
tags: [complementary-filter, imu, gyroscope, accelerometer, tilt-estimation, stm32]

# Dependency graph
requires:
  - phase: 02-01
    provides: L3GD20 gyroscope driver and LSM303DLHC accelerometer driver with BSP SPI/I2C transport
provides:
  - Complementary filter with 200-sample gyro bias calibration at boot
  - IMU tilt angle updated at 250Hz in control tick
  - IMU READ UART command returning tilt_deg_x100 integer
  - HAL_Delay(300) removed from MOTORCHECK (unblocks balance controller in Phase 3)
affects:
  - 02-03 (validation and axis calibration depends on IMU READ working)
  - 03-balance-controller (reads tilt via IMU_GetTiltDeg(), needs 250Hz update active)

# Tech tracking
tech-stack:
  added: []
  patterns:
    - "Complementary filter: alpha=0.98 gyro trust, 0.02 accel correction, prevents gyro drift"
    - "Bias calibration: 200 samples at 5ms intervals at boot, stored as static float"
    - "atan2f(ay, az) for accel tilt angle — Y-forward, Z-up convention (validated in 02-03)"
    - "IMU_Filter_Update called first in 250Hz tick so tilt is fresh before balance controller"

key-files:
  created: []
  modified:
    - firmware/Core/Inc/imu_filter.h
    - firmware/Core/Src/imu_filter.c
    - firmware/Core/Src/main.c

key-decisions:
  - "Gyro bias calibrated over Z-axis (dummy_z); correct axis validated physically in 02-03"
  - "atan2f(ay, az) for accelerometer tilt angle — Y-forward, Z-up board convention"
  - "IMU_Filter_Update placed BEFORE sync/speed/position ticks in 250Hz block for freshness"
  - "HAL_Delay in IMU_Filter_Init is acceptable — runs once at boot before super-loop starts"
  - "IMU READ response format: IMU,tilt_deg_x100=N (integer, scaled x100 for precision)"

patterns-established:
  - "Boot sequence: sensors init → calibrate → BOOT message (host sees BOOT only when system ready)"
  - "UART command handler pattern: static cmd_X function + dispatch in UART_ProcessCommand"
  - "Sensor fusion: always use float and atan2f — M4 FPU is single-precision only"

# Metrics
duration: 2min
completed: 2026-03-01
---

# Phase 2 Plan 02: Complementary Filter and IMU Integration Summary

**Complementary filter (alpha=0.98) with 200-sample gyro bias calibration wired into 250Hz control tick and IMU READ UART command**

## Performance

- **Duration:** 2 min
- **Started:** 2026-03-01T14:00:33Z
- **Completed:** 2026-03-01T14:02:56Z
- **Tasks:** 2 completed
- **Files modified:** 3

## Accomplishments

- Full complementary filter implementation replacing stubs from 02-01: bias calibration at boot, gyro+accel fusion at 250Hz, tilt accessor
- IMU wired into main.c boot sequence (sensors init + calibration before BOOT message so host knows system is ready)
- IMU_Filter_Update called first in 250Hz control tick ensuring tilt angle is fresh for balance controller (Phase 3)
- IMU READ command returns tilt_deg_x100 integer, matching protocol pattern of existing commands
- HAL_Delay(300) removed from MOTORCHECK — eliminates 300ms control loop freeze that would have broken balance in Phase 3

## Task Commits

Each task was committed atomically:

1. **Task 1: Implement complementary filter** - `3361bdb` (feat)
2. **Task 2: Integrate IMU into main.c** - `85fedbf` (feat)

**Plan metadata:** (committed with this summary)

## Files Created/Modified

- `firmware/Core/Inc/imu_filter.h` - Added IMU_FILTER_ALPHA 0.98, IMU_BIAS_SAMPLES 200, RAD_TO_DEG 57.29 defines; updated docs
- `firmware/Core/Src/imu_filter.c` - Full implementation: 200-sample gyro bias calibration, complementary filter, tilt accessor
- `firmware/Core/Src/main.c` - IMU includes, IMU init before BOOT, IMU_Filter_Update in 250Hz tick, cmd_imu handler, dispatch, HELP entry, HAL_Delay(300) removed

## Decisions Made

- **Gyro axis for bias**: Z-axis (dummy_z) used; correct axis determined physically in 02-03 by observing which axis shows rotation when board tilts forward
- **Accelerometer axis convention**: atan2f(ay, az) — Y-forward, Z-up. Only atan2f arguments and gz selection need changing if wrong
- **IMU update placement**: BEFORE sync/speed/position ticks in 250Hz block so tilt is always fresh when Phase 3 balance controller reads it
- **Boot sequencing**: IMU_Filter_Init runs before UART_Send("BOOT...") so host tool knows system is fully ready when it sees BOOT
- **HAL_Delay in IMU_Filter_Init**: Acceptable because it runs once at boot before the super-loop; does not block the control loop

## Deviations from Plan

None - plan executed exactly as written.

## Issues Encountered

None.

## User Setup Required

None - no external service configuration required.

## Next Phase Readiness

- IMU tilt estimation is fully functional in firmware: boots with calibration, updates at 250Hz, accessible via IMU READ and IMU_GetTiltDeg()
- Plan 02-03 (validation) can now run gate tests to verify tilt angle changes correctly when board is physically tilted
- Physical axis validation needed: tilt board forward and confirm IMU READ shows expected sign and magnitude
- After 02-03 completes, Phase 3 balance controller can directly call IMU_GetTiltDeg() — all wiring is in place

---
*Phase: 02-imu-and-angle-estimation*
*Completed: 2026-03-01*
