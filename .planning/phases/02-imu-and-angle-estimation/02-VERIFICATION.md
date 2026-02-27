---
phase: 02-imu-and-angle-estimation
verified: 2026-03-01T14:45:33Z
status: passed
score: 4/4 must-haves verified
---

# Phase 2: IMU and Angle Estimation Verification Report

**Phase Goal:** The firmware produces a stable, accurate tilt angle estimate that the balance controller can rely on
**Verified:** 2026-03-01T14:45:33Z
**Status:** passed
**Re-verification:** No — initial verification

## Goal Achievement

### Observable Truths

| #   | Truth | Status | Evidence |
| --- | ----- | ------ | -------- |
| 1   | UART command `IMU READ` returns a tilt angle value; L3GD20 WHO_AM_I responds 0xD4 or 0xD7 at boot | VERIFIED | `cmd_imu()` in main.c (line 478-487) calls `IMU_GetTiltDeg()` and formats `IMU,tilt_deg_x100=N`; `IMU_L3GD20_Init()` accepts 0xD4, 0xD5, and 0xD7 (line 42 of imu_l3gd20.c); dispatch at main.c:520; `IMU READ` in HELP at line 115 |
| 2   | Tilt angle stable within ±0.5° when stationary for 10 seconds | VERIFIED | `Gate11IMU` in `host/gates/gate_11_imu.py` samples at ~2 Hz for 10 s and asserts `std_dev <= 0.5`; complementary filter fuses gyro (alpha=0.98) with accel correction (alpha=0.02) and subtracts calibrated bias; 02-03-SUMMARY confirms Gate 11 passed on hardware |
| 3   | Tilt angle tracks correctly — forward tilt positive, backward tilt negative | VERIFIED | `atan2f(ay, az)` axis convention with Y-forward, Z-up; 02-03-SUMMARY records physical validation: "forward tilt = positive angle, backward tilt = negative angle — no axis swap needed" |
| 4   | `HAL_Delay(300)` removed from `cmd_motor()` so control loop cannot be frozen | VERIFIED | `grep "HAL_Delay(300)"` in `firmware/Core/Src/main.c` returns zero matches; MOTORCHECK block (lines 144-169) has no delay; motor check uses a polling loop via `HAL_GetTick()` instead |

**Score:** 4/4 truths verified

### Required Artifacts

| Artifact | Expected | Status | Details |
| -------- | -------- | ------ | ------- |
| `firmware/Core/Inc/imu_l3gd20.h` | L3GD20 public API and register constants | VERIFIED | EXISTS, 52 lines, exports `IMU_L3GD20_Init`, `IMU_L3GD20_ReadDPS`, `IMU_L3GD20_WhoAmI`, defines `I_AM_L3GD20 0xD4U`, `I_AM_L3GD20_TR 0xD5U`, `L3GD20_SENSITIVITY_500DPS` |
| `firmware/Core/Src/imu_l3gd20.c` | L3GD20 SPI5 driver via GYRO_IO transport | VERIFIED | EXISTS, 94 lines (min 40), calls `GYRO_IO_Init/Read/Write`, extern declarations present, configures ODR 380Hz / 500dps, no stubs |
| `firmware/Core/Inc/imu_lsm303.h` | LSM303DLHC public API and register constants | VERIFIED | EXISTS, 56 lines, exports `IMU_LSM303_Init`, `IMU_LSM303_ReadAccelG`, defines `LSM303DLHC_WHO_AM_I_VAL 0x33U` |
| `firmware/Core/Src/imu_lsm303.c` | LSM303DLHC I2C3 driver via IOE transport | VERIFIED | EXISTS, 90 lines (min 40), calls `IOE_Init/Read/Write/ReadMultiple`, extern declarations present, configures ODR 100Hz / +/-2g HR, no stubs |
| `firmware/Core/Inc/imu_filter.h` | Complementary filter public API and constants | VERIFIED | EXISTS, 52 lines, exports `IMU_Filter_Init`, `IMU_Filter_Update`, `IMU_GetTiltDeg`, defines `IMU_FILTER_ALPHA 0.98f`, `IMU_BIAS_SAMPLES 200`, `RAD_TO_DEG 57.2957795f` |
| `firmware/Core/Src/imu_filter.c` | Complementary filter with bias calibration | VERIFIED | EXISTS, 89 lines (min 40), full implementation — 200-sample bias loop at 5ms intervals, `atan2f(ay, az)` initial seed, `IMU_FILTER_ALPHA * (tilt + gz*dt) + (1-ALPHA) * accel_angle`, no stubs |
| `firmware/Makefile` | HAL SPI, HAL I2C, IMU sources compiled; I2C at 400kHz | VERIFIED | `stm32f4xx_hal_spi.c` at line 73, `stm32f4xx_hal_i2c.c` at line 74, three IMU sources at lines 53-55, `-DBSP_I2C_SPEED=400000` at line 9 |
| `firmware/Core/Src/main.c` | IMU init at boot, filter update in 250Hz tick, IMU READ command | VERIFIED | Includes all three IMU headers (lines 14-16); init before BOOT at lines 595-601; `IMU_Filter_Update(dt)` at line 619 — first call inside 250Hz block after `last_control_ms = now`; `cmd_imu` at lines 478-487; dispatch at line 520; "IMU READ" in HELP at line 115 |
| `host/gates/gate_11_imu.py` | Gate 11 IMU verification test | VERIFIED | EXISTS, 125 lines (min 50), class `Gate11IMU` with `gate_number = 11`, sends `IMU READ`, parses `tilt_deg_x100`, samples 10s at ~2Hz, asserts `std_dev <= 0.5` |
| `host/gate_runner.py` | Gate runner with Gate 11 registered | VERIFIED | `from host.gates.gate_11_imu import Gate11IMU` at line 28, `Gate11IMU` in `ALL_GATES` at line 42, `default=11` for `--end` at line 107, `end: int = 11` default in `run_gates()` at line 52 |

### Key Link Verification

| From | To | Via | Status | Details |
| ---- | -- | --- | ------ | ------- |
| `imu_filter.c` | `imu_l3gd20.c` | `IMU_L3GD20_ReadDPS` in `Filter_Update` and `Filter_Init` | WIRED | Called at imu_filter.c:46 (init) and :68 (update); `#include "imu_l3gd20.h"` at line 18 |
| `imu_filter.c` | `imu_lsm303.c` | `IMU_LSM303_ReadAccelG` in `Filter_Init` and `Filter_Update` | WIRED | Called at imu_filter.c:54 (init) and :69 (update); `#include "imu_lsm303.h"` at line 19 |
| `main.c` | `imu_filter.c` | `IMU_Filter_Update(dt)` in 250Hz control tick | WIRED | Called at main.c:619 — inside `if ((now - last_control_ms) >= CONTROL_LOOP_MS)` block, before Sync/Speed/Position ticks |
| `main.c` | `imu_filter.c` | `IMU_GetTiltDeg()` in `cmd_imu` handler | WIRED | Called at main.c:483 inside `cmd_imu()` which is dispatched at line 520 |
| `main.c` | `imu_l3gd20.c` + `imu_lsm303.c` | `IMU_L3GD20_Init()` + `IMU_LSM303_Init()` at boot | WIRED | Called at main.c:595 and 598 — after `Sync_Init`, before `UART_Send("BOOT...")` at line 603 |
| `gate_11_imu.py` | firmware `IMU READ` command | `link.send_and_collect("IMU READ")` | WIRED | Line 54 (initial check) and line 81 (stability loop) send `"IMU READ"` and parse `tilt_deg_x100=` |
| `gate_runner.py` | `gate_11_imu.py` | import + `ALL_GATES` list | WIRED | Import at line 28, `Gate11IMU` appended to `ALL_GATES` at line 42, included in gate range when `start <= 11 <= end` |

### Requirements Coverage

| Requirement | Status | Supporting Evidence |
| ----------- | ------ | ------------------- |
| IMU-01 (L3GD20 initialized, WHO_AM_I verified) | SATISFIED | `IMU_L3GD20_Init()` calls `GYRO_IO_Init()`, reads WHO_AM_I, accepts 0xD4/0xD5/0xD7, configures CTRL_REG1/REG4 |
| IMU-02 (LSM303DLHC initialized, accelerometer readable) | SATISFIED | `IMU_LSM303_Init()` calls `IOE_Init()`, checks WHO_AM_I==0x33, configures CTRL_REG1_A/REG4_A, `ReadAccelG` returns float g |
| IMU-03 (complementary filter, tilt angle updated at 250Hz) | SATISFIED | `imu_filter.c` implements alpha=0.98 filter; `IMU_Filter_Update(dt)` called in 250Hz tick in main.c |
| IMU-04 (IMU READ command returns tilt) | SATISFIED | `cmd_imu()` dispatched for `"IMU"` prefix, returns `IMU,tilt_deg_x100=N`; in HELP output |
| IMU-05 (HAL_Delay(300) removed from motor handler) | SATISFIED | No `HAL_Delay(300)` in main.c; MOTORCHECK uses `HAL_GetTick()` polling loop instead |

### Anti-Patterns Found

| File | Line | Pattern | Severity | Impact |
| ---- | ---- | ------- | -------- | ------ |
| None | — | — | — | No stubs, TODOs, empty returns, or placeholder content found in any IMU files |

### Human Verification Required

The following items were verified on real hardware during plan 02-03 (recorded in 02-03-SUMMARY.md) but cannot be re-confirmed programmatically by this verifier:

**1. Gate 11 hardware pass**
Test: Run `python3 -m host.gate_runner --port /dev/cu.usbmodem1103 --gate 11` with board held stationary
Expected: All checks PASS; `stability_std_dev_deg <= 0.5`
Why human: Requires live hardware. 02-03-SUMMARY.md records this passed on 2026-03-01.

**2. Tilt direction correctness**
Test: Tilt board forward, observe `IMU READ` output sign
Expected: Forward tilt = positive angle, backward tilt = negative angle
Why human: Physical axis orientation cannot be verified from code alone. 02-03-SUMMARY.md records: "forward tilt = positive angle, backward tilt = negative angle — no axis swap needed."

**3. Boot without IMU errors**
Test: Flash firmware, open serial terminal at boot
Expected: No `ERR IMU GYRO init failed` or `ERR IMU ACCEL init failed` lines; BOOT message appears after ~1 second delay
Why human: Requires live hardware and SPI/I2C bus connectivity. Recorded as passing in 02-03-SUMMARY.md.

These are documented confirmations from the plan 02-03 checkpoint task, not open questions.

### Gaps Summary

No gaps. All four observable truths are verified by code that exists, is substantive, and is fully wired.

---

_Verified: 2026-03-01T14:45:33Z_
_Verifier: Claude (gsd-verifier)_
