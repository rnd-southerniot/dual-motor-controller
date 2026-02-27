---
phase: 02-imu-and-angle-estimation
plan: "01"
subsystem: imu-drivers
tags: [stm32, spi, i2c, gyroscope, accelerometer, bsp, hal]

dependency-graph:
  requires:
    - 01-hardware-validation
  provides:
    - L3GD20 gyroscope driver (SPI5, GYRO_IO transport)
    - LSM303DLHC accelerometer driver (I2C3, IOE transport)
    - imu_filter stub (filled in plan 02-02)
    - HAL SPI and I2C linked into build
  affects:
    - 02-02-complementary-filter (calls IMU_L3GD20_ReadDPS + IMU_LSM303_ReadAccelG)
    - 02-03-gate-and-telemetry (depends on sensor stack being complete)

tech-stack:
  added:
    - stm32f4xx_hal_spi.c (HAL SPI driver, ~8KB text)
    - stm32f4xx_hal_i2c.c (HAL I2C driver, ~12KB text)
  patterns:
    - BSP transport pattern: GYRO_IO_* for SPI, IOE_* for I2C
    - extern declarations for BSP link functions not exposed in discovery.h
    - imu_filter stub pattern for forward-compatible build

file-tracking:
  key-files:
    created:
      - firmware/Core/Inc/imu_l3gd20.h
      - firmware/Core/Src/imu_l3gd20.c
      - firmware/Core/Inc/imu_lsm303.h
      - firmware/Core/Src/imu_lsm303.c
      - firmware/Core/Inc/imu_filter.h
      - firmware/Core/Src/imu_filter.c
    modified:
      - firmware/Makefile

decisions:
  - id: bsp-transport-not-raw-hal
    summary: Use GYRO_IO_* and IOE_* BSP link functions, not raw HAL SPI/I2C calls
    rationale: BSP manages pin mux, clock enables, and error recovery; consistency with LCD path
  - id: extern-declarations
    summary: Forward-declare GYRO_IO_*/IOE_* with extern in driver .c files
    rationale: BSP header does not expose these symbols; they are defined in the .c as non-static but undeclared in .h
  - id: filter-stub-in-plan-01
    summary: imu_filter.c/h created as empty stubs in plan 02-01 to avoid second Makefile edit
    rationale: Makefile references imu_filter.c; stub avoids build error until plan 02-02 fills the implementation
  - id: who-am-i-three-values
    summary: L3GD20 WHO_AM_I accepts 0xD4, 0xD5, and 0xD7 (three silicon revisions)
    rationale: Discovery boards ship with multiple L3GD20 revisions; 0xD7 is Rev D variant

metrics:
  duration: "3 minutes"
  completed: "2026-03-01"
---

# Phase 2 Plan 01: IMU Driver Foundation Summary

**One-liner:** L3GD20 gyroscope (SPI5/GYRO_IO) and LSM303DLHC accelerometer (I2C3/IOE) drivers with HAL SPI+I2C linked, 400 kHz I2C override, and imu_filter stub for clean forward-compatible build.

## What Was Built

Four new firmware files implement the sensor hardware access layer for Phase 2:

- `imu_l3gd20.h/.c` — L3GD20 gyroscope driver via GYRO_IO BSP transport on SPI5. Configures 380 Hz ODR, 500 dps full scale. Reads 6-byte burst and converts to float dps.
- `imu_lsm303.h/.c` — LSM303DLHC accelerometer driver via IOE BSP transport on I2C3 at 400 kHz. Configures 100 Hz ODR, +/-2 g HR mode. Reads 6-byte burst with auto-increment and right-shifts 12-bit values to float g.
- `imu_filter.h/.c` — Empty stub exposing `IMU_Filter_Init`, `IMU_Filter_Update`, `IMU_GetTiltDeg` so the Makefile compiles without plan 02-02's implementation.

The Makefile gained: `stm32f4xx_hal_spi.c`, `stm32f4xx_hal_i2c.c` in HAL_SRCS; the three IMU sources in APP_SRCS; and `-DBSP_I2C_SPEED=400000` in C_DEFS.

## Verification Results

| Check | Result |
|-------|--------|
| `make clean && make` — 0 errors | PASS |
| `grep -c "hal_spi\|hal_i2c" Makefile` returns 2 | PASS |
| `grep BSP_I2C_SPEED Makefile` contains 400000 | PASS |
| All 6 new files exist | PASS |
| Binary text section: 60748 bytes (HAL SPI ~8KB + HAL I2C ~12KB added) | PASS |

## Decisions Made

1. **BSP transport, not raw HAL:** Used `GYRO_IO_*` for SPI and `IOE_*` for I2C rather than calling `HAL_SPI_TransmitReceive` directly. The BSP functions encapsulate pin mux, clock enables, CS toggling, and error recovery. This matches the LCD driver pattern already in the codebase.

2. **extern declarations for BSP link functions:** `stm32f429i_discovery.h` does not declare `GYRO_IO_*` or `IOE_*` functions (they are link functions defined in the .c, not part of the public API). Added `extern` declarations at the top of each IMU driver .c file to satisfy the compiler without modifying the BSP header.

3. **imu_filter stub in plan 02-01:** The Makefile references `imu_filter.c` to avoid a second Makefile edit in plan 02-02. The stub has empty function bodies and `IMU_GetTiltDeg` returning 0.0f. Plan 02-02 overwrites the implementation in-place.

4. **L3GD20 WHO_AM_I accepts 0xD7:** In addition to the documented 0xD4 and 0xD5 values, silicon revision D (common on later Discovery batches) returns 0xD7. All three are accepted as valid.

## Deviations from Plan

### Auto-fixed Issues

**1. [Rule 2 - Missing Critical] Added extern declarations for BSP link functions**

- **Found during:** Task 2 — first build attempt
- **Issue:** `stm32f429i_discovery.h` does not expose `GYRO_IO_Init`, `GYRO_IO_Read`, `GYRO_IO_Write`, `IOE_Init`, `IOE_Read`, `IOE_Write`, `IOE_ReadMultiple`. The plan says `#include "stm32f429i_discovery.h"` but those symbols are not declared in the header.
- **Fix:** Added `extern` forward declarations directly in `imu_l3gd20.c` and `imu_lsm303.c`. This is the correct approach — the BSP header is a vendor file and should not be modified.
- **Files modified:** `firmware/Core/Src/imu_l3gd20.c`, `firmware/Core/Src/imu_lsm303.c`
- **Commit:** a0b552e, ba6c68c

## Next Phase Readiness

Plan 02-02 (complementary filter) can proceed immediately:
- `IMU_L3GD20_ReadDPS(x, y, z)` is callable from any .c that includes `imu_l3gd20.h`
- `IMU_LSM303_ReadAccelG(ax, ay, az)` is callable from any .c that includes `imu_lsm303.h`
- `imu_filter.c` just needs its function bodies filled in — no Makefile or header changes needed

No blockers for plan 02-02.
