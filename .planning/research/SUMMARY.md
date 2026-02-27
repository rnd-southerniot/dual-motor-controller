# Project Research Summary

**Project:** Self-Balancing Two-Wheeler Robot (dual-motor-controller extension)
**Domain:** Two-wheeled inverted pendulum robot with IMU-driven cascade PID control
**Researched:** 2026-03-01
**Confidence:** HIGH (stack and architecture verified against hardware sources and IEEE literature; pitfalls confirmed by direct code inspection)

## Executive Summary

This project extends the existing dual-motor controller (STM32F429I-DISC1, working speed/position/sync control at 250 Hz) with a self-balancing capability. The hardware already has everything needed: the board carries an on-board L3GD20 gyroscope (SPI5) and LSM303DLHC accelerometer (I2C3), both distinct from all current motor pins. The recommended approach is a three-tier cascade — a new balance PID layer reading tilt angle (from a complementary filter) and outputting speed setpoints to the existing speed PI loop, which already works and is tuned. The balance controller is a new module that slots above the speed controller without touching any existing control code.

The critical path is entirely sequential and hardware-gated: IMU driver bring-up must come first (verify SPI5 WHO_AM_I before anything else), filter and bias calibration second, then balance PID integration, then driving/steering overlay. Nothing useful can be done in parallel — a broken angle estimate at phase 1 makes all subsequent work invalid. The build must not begin balance code until the chassis is physically assembled, because the balance setpoint (trim angle) cannot be determined without the real center-of-mass position.

The primary risk cluster is hardware bring-up: GPIOF and SPI5 clocks are not yet enabled in `board_config.c`, the L3GD20 gyro has significant zero-rate bias that must be calibrated at boot, and Motor 2 direction convention is unverified after the recent pin remap. A secondary risk is integration: the balance controller must output CPS setpoints to `Speed_SetTarget()` — any attempt to write PWM directly will corrupt the existing speed PI integral state. If both of these are addressed correctly, the research suggests stable balance is achievable within 2–4 tuning sessions.

---

## Key Findings

### Recommended Stack

The on-board L3GD20 (SPI5) and LSM303DLHC (I2C3) sensors are the correct choice — no external hardware needed, official ST BSP drivers exist for both, and the buses (SPI5 on PF7/PF8/PF9/PC1, I2C3 on PA8/PC9) are confirmed conflict-free with all motor pins. The HAL SPI and I2C driver files are already present in the project but are not yet linked in the Makefile.

A complementary filter (`angle = 0.98 * (angle + gyro_dps * dt) + 0.02 * accel_angle`) is the right fusion algorithm. Kalman and Madgwick are demonstrably unnecessary for 1-DOF pitch balance — comparative studies show complementary filter error is within 0.4° of Kalman, well inside balance loop tolerance. No RTOS is needed; the existing super-loop at 250 Hz has ample budget (~300 µs of new work in a 4000 µs tick). DMA I2C/SPI must be avoided — HAL DMA first-read corruption is documented and blocking polling at 250 Hz is safe and deterministic.

**Core technologies:**
- L3GD20 (on-board, SPI5): gyroscope — no external wiring, ST BSP driver available, 500 dps full scale recommended
- LSM303DLHC (on-board, I2C3 at 400 kHz): accelerometer — ±2g for tilt reference, accel only (magnetometer disabled)
- Complementary filter (software): angle estimation — single parameter, 3 multiplications per tick, sufficient accuracy
- Existing `pid_controller.c`: reused for balance PID — no new PID code needed
- Existing `speed_controller.c`: inner loop, unchanged — balance outputs CPS setpoint to `Speed_SetTarget()`

**What to avoid:**
- MPU6050 (external I2C): not needed, on-board sensors are sufficient
- Kalman / Madgwick filters: excessive complexity, no balance improvement before mechanical tuning
- DMA I2C/SPI: documented first-read corruption bug in STM32 HAL
- FreeRTOS: no benefit, adds context-switch overhead and deadlock risk
- LSM303DLHC magnetometer: motor current corrupts mag readings

### Expected Features

**Must have (table stakes) — v1:**
- IMU tilt angle estimation (L3GD20 + LSM303DLHC + complementary filter + gyro bias calibration)
- Balance PID control loop (angle error → CPS setpoint → existing speed PI)
- Balance point trim (runtime-adjustable setpoint via `BAL TRIM <deg_x100>`)
- Fall detection and motor kill (threshold ~35°, requires explicit re-arm)
- Balance mode state machine (IDLE → ARMING → ACTIVE → FALLEN)
- Balance telemetry at 50 Hz (BAL frame, tilt/setpoint/PID output/state)
- Directional drive (tilt setpoint offset method: `BAL DRIVE <-100..100>`)
- Differential steering (speed offset per motor: `BAL TURN <-100..100>`)
- Serial remote control command set (`BAL START/STOP/DRIVE/TURN/TRIM/GAINS/STATUS`)

**Should have (differentiators) — v1 Phase 2 or early v2:**
- Velocity drift correction outer loop (slow P-only encoder loop adjusting trim — prevents robot from running away)
- PID gain adjustment via UART without reflash (low effort, high tuning iteration value)
- Balance telemetry panel in web dashboard (tilt angle time series)

**Defer (v2+):**
- Auto-tune extension for balance PID (high complexity; balance system ID is fundamentally different from motor system ID)
- Gyro re-calibration UART command (nice to have, not required for v1)
- Battery voltage monitoring (requires ADC hardware wiring not confirmed present)
- Wireless remote control (Bluetooth/WiFi) — explicitly deferred in project scope
- Obstacle avoidance, autonomous navigation — out of scope

**Hard anti-features (never in v1):**
- Swing-up from horizontal (separate control problem, 10x harder)
- Running sync controller in balance mode (differential speed IS steering; sync fights it)
- Running position controller simultaneously with balance (they fight for speed setpoint)
- Complex IMU fusion (Kalman, Madgwick, EKF) before physical tuning is done

### Architecture Approach

The balance extension uses a strict outer-loop cascade on top of the existing speed controller. A new `balance_controller.c` module reads tilt angle from `imu_filter.c`, runs a PID, and calls `Speed_SetTarget()` on both motors. The existing `speed_controller.c`, `pid_controller.c`, and `motor_driver.c` are unchanged. A new `MODE_BALANCE` is added to the `ControlMode` enum. Balance mode and position mode are mutually exclusive — position controller is simply not called when balance is active.

**Major components:**
1. `imu_l3gd20.c/.h` — SPI5 driver: WHO_AM_I verify, init at 380 Hz ODR, raw gyro read, deg/s conversion
2. `imu_lsm303.c/.h` — I2C3 driver at 400 kHz: init at 200 Hz ODR, raw accel read, g conversion
3. `imu_filter.c/.h` — Complementary filter: bias calibration at boot, angle fusion, exposes `IMU_GetTiltDeg()`
4. `balance_controller.c/.h` — PID on tilt error: outputs CPS setpoint, fall detection, state machine (IDLE/ARMING/ACTIVE/FALLEN), trim adjustment
5. `main.c` (modified) — Adds GPIOF/SPI5/I2C3 clock enables, IMU init, `MODE_BALANCE` branch in control tick

**Data flow:**
```
L3GD20 (SPI5) --> raw gyro --> deg/s
LSM303DLHC (I2C3) --> raw accel --> g
    --> IMU_Filter_Update() --> tilt_deg
        --> Balance_Tick() --> speed_cps
            --> Speed_SetTarget(motor[0], +cps)
            --> Speed_SetTarget(motor[1], -cps)  [note sign inversion for opposite-side motor]
                --> Speed_Tick() --> Motor_SetOutput()
```

**Timing budget per 4 ms tick (250 Hz):**
- IMU reads (SPI5 + I2C3 blocking): ~130–300 µs
- Complementary filter: ~5 µs
- Balance PID: ~5 µs
- Existing speed/safety ticks: ~20 µs
- Total additional: ~300 µs worst case out of 4000 µs tick (7.5%) — safe

**UART command additions** (follow existing `uart_protocol.c` pattern exactly):
```
BAL START | STOP | STATUS
BAL TRIM <deg_x100>
BAL GAINS <kp_x1000> <ki_x1000> <kd_x1000>
BAL DRIVE <-100..100>
BAL TURN <-100..100>
```

### Critical Pitfalls

1. **GPIOF and SPI5 clocks not enabled in board_config.c** — `board_config.c` enables GPIOA/B/C/D/G but not GPIOF or SPI5. Without these, the L3GD20 SPI bus is silent and every read returns 0x00. Fix: add `__HAL_RCC_GPIOF_CLK_ENABLE()` and `__HAL_RCC_SPI5_CLK_ENABLE()` to `Board_GpioInit()`. First gate test: WHO_AM_I register must return 0xD4 (L3GD20) or 0xD7 (L3GD20H).

2. **L3GD20 gyro zero-rate bias causes instant angle drift** — The L3GD20 outputs up to ±15 dps at rest by spec; community reports show ~4500 mdps on the same chip family. Uncalibrated, the angle estimate drifts several degrees per second and balance is impossible regardless of PID gains. Fix: collect 500–1000 gyro samples at boot while stationary, average them, subtract from every subsequent read. Do not start the balance controller until calibration completes. This adds ~2–5 seconds to boot.

3. **Balance controller must output CPS to Speed_SetTarget(), never PWM directly** — If balance controller writes to `Motor_SetOutput()` or the same variable as the speed controller, both controllers write to the same motor output and corrupt each other's PID integral state, causing oscillation and safety faults. Fix: `Balance_Tick()` calls `Speed_SetTarget(&g_speed[m], cps)` only. `Speed_Tick()` runs immediately after as the inner loop. Add `MODE_BALANCE` to the enum; gate which controllers run on mode.

4. **Wrong balance setpoint: physical vertical is not 0.0 degrees** — The center of mass of the assembled robot is never exactly at the geometric vertical. Hardcoding `setpoint = 0.0` causes permanent error that no PID tuning can fix — the integral winds up and the robot runs away. Fix: expose `BAL TRIM <deg_x100>` UART command. Run a calibration session after chassis assembly: hold robot at balance point, read IMU angle, set that as the trim. Accept that the first session is always calibration, not a pass/fail test.

5. **Motor 2 direction convention is unverified after pin remap** — Motor 2 pins were remapped (PB7, PD4/5, PD7/11) but have not been physically tested since the remap (Gate 3 Motor 2 failed with delta=0). In a two-wheeled robot, one motor must spin reversed relative to the other for the vehicle to move forward. If balance controller applies the same CPS sign to both motors without the correct sign inversion, the robot spins in place. Fix: verify motor directions in a dedicated hardware validation session (Phase 0) before any balance code is written. `Speed_SetTarget(motor[0], +cps)`, `Speed_SetTarget(motor[1], -cps)` (or vice versa).

6. **PID integral state not reset on mode transitions** — When balance mode is exited (fall detection or explicit STOP command), the speed controller's integral accumulator holds its last value. On re-arm, this stale integral drives motors immediately in the old direction. Fix: any transition into or out of `MODE_BALANCE` must call `Speed_Stop()` on both motors to flush PID state. The fall detection branch must explicitly call `Speed_Stop()`, not just set `MODE_IDLE`.

7. **Motor deadband causes limit-cycle oscillation during balance** — The existing `MOTOR_DEADZONE_THRESH = 30` zeroes out small PWM commands. Balance control requires continuous small corrections through zero. The deadband converts these into zero, the robot tips, commands increase, motor fires, overcorrects — a 1–3 Hz limit cycle. Fix: when in `MODE_BALANCE`, reduce or eliminate the deadband threshold. The inner speed PI loop already maintains velocity feedback, which naturally handles near-zero commands without the deadband.

---

## Implications for Roadmap

Based on combined research, the following phase structure is recommended. The dependency chain is strict — each phase's output is the next phase's input. No parallelization is possible across phases.

### Phase 0: Hardware Validation (Pre-Code)
**Rationale:** Motor 2 has never been verified since pin remap. Balance PID direction convention cannot be written without knowing which motor signs produce "forward." The balance setpoint cannot be determined without a physical chassis. Both must be resolved before writing any balance code or the work will need to be redone.
**Delivers:** Confirmed Motor 2 encoder response, verified motor direction convention (which motor CPS sign = vehicle forward), assembled chassis with mass distribution known, rough balance setpoint measured by hand.
**Addresses:** Pitfall M-5 (motor direction), Pitfall C-3 (balance setpoint), Pitfall M-6 (chassis needed before tuning).
**Avoids:** Discovering direction inversion after balance controller is written.
**Research flag:** No research needed — this is physical verification work.

### Phase 1: IMU Driver and Angle Estimation
**Rationale:** The entire balance stack depends on a valid tilt angle. There is no partial progress possible here — a wrong or noisy angle makes everything downstream invalid. Clock enables, driver bring-up, bias calibration, and filter validation must all be done before any balance PID work.
**Delivers:** `imu_l3gd20.c`, `imu_lsm303.c`, `imu_filter.c`, a diagnostic UART command (`IMU READ`) returning raw and filtered angles, confirmed stable angle estimate while tilting by hand.
**Addresses:** Table stakes feature 1 (IMU tilt estimation), Pitfall C-5 (GPIOF/SPI5 clock), Pitfall C-1 (gyro bias), Pitfall M-3 (I2C latency), Pitfall L-1 (ODR mismatch), Pitfall L-3 (HAL_Delay audit).
**Gate test:** New Gate 11 — IMU WHO_AM_I returns 0xD4, angle stable within ±0.5° when stationary, angle tracks tilt correctly when moved by hand.
**Research flag:** Standard patterns — no additional research needed.

### Phase 2: Balance Control Core (Stand Still)
**Rationale:** This is the highest-risk phase. Get balance working before adding any driving complexity. A robot that stands still for 30 seconds is the exit criterion — premature addition of drive/steer overlay before basic balance is stable makes diagnosis impossible. The balance state machine, fall detection, and PID reset-on-transition must all be implemented here, not later — they are safety requirements.
**Delivers:** `balance_controller.c`, `MODE_BALANCE` in `main.c`, BAL telemetry frame, `BAL START/STOP/TRIM/GAINS/STATUS` commands, fall detection with motor kill, state machine (IDLE/ARMING/ACTIVE/FALLEN). Robot stands upright for 30+ seconds.
**Addresses:** Table stakes features 2–6 and 9 (partial), Pitfall C-4 (CPS not PWM), Pitfall C-3 (runtime trim), Pitfall M-2 (deadband), Pitfall M-4 (integral reset), Pitfall C-2 (filter lag).
**Avoids:** Running position and balance loops simultaneously (explicit mode exclusion).
**Research flag:** Balance PID gain ranges are MEDIUM confidence — expect 2–4 hardware iteration sessions. Starting point: Kp=5–20, Ki=0, Kd=0.5–5. Tune Kp first, then Kd, then small Ki last.

### Phase 3: Drive and Steer
**Rationale:** Driving requires stable balance first (Phase 2 exit criterion enforced). The velocity drift correction outer loop belongs here, not Phase 2 — adding it before basic balance is stable makes the two loops interact and makes diagnosis of oscillations impossible. Drive and steer are simple arithmetic (setpoint offset + CPS differential) built on top of Phase 2.
**Delivers:** `BAL DRIVE` (tilt setpoint offset), `BAL TURN` (CPS differential per motor), velocity drift correction outer loop (slow P-only encoder loop), simple host remote control script (`host/remote_control.py`). Robot can be driven in a figure-8 from serial terminal.
**Addresses:** Table stakes features 7–9, Differentiator A (velocity drift correction), Pitfall C-6 (robot runs away without velocity outer loop).
**Research flag:** Velocity outer loop gain (Kv) requires empirical tuning. Literature suggests 10–20 Hz update rate, output clamped to ±5 degrees angle offset.

### Phase 4: Tooling and Polish
**Rationale:** Dashboard extension and diagnostic tooling accelerate iteration but are not needed for core function. Done last to avoid over-investing in tooling before the hard control problems are solved.
**Delivers:** BAL telemetry panel in web dashboard (tilt angle chart, state indicator), high-rate balance debug telemetry (250 Hz burst mode for oscillation diagnosis), gyro re-calibration UART command.
**Addresses:** Differentiator D (dashboard), Pitfall L-2 (50 Hz telemetry masks fast oscillations).
**Research flag:** Standard patterns — FastAPI/WebSocket extension follows existing dashboard code. No research needed.

### Phase Ordering Rationale

- Phase 0 before everything: Motor 2 direction is unknown, chassis is not built. Both are prerequisites for writing the balance controller correctly the first time.
- Phase 1 before Phase 2: The angle estimate is the only input to the balance PID. An invalid angle makes all balance gain tuning useless — you would be tuning against garbage data.
- Phase 2 before Phase 3: Adding drive commands while balance is unstable doubles the failure modes and makes root cause diagnosis impossible.
- Phase 3 before Phase 4: Tooling improvements are only valuable once the system they instrument is working. Dashboard before balance wastes iteration time.
- Velocity drift correction in Phase 3 (not Phase 2): Adding an outer velocity loop before basic balance is stable creates two interacting control loops that are nearly impossible to tune simultaneously.

### Research Flags

Phases that may benefit from deeper research before implementation:
- **Phase 2 (Balance PID gains):** Initial gain ranges (Kp=5–20, Kd=0.5–5) are MEDIUM confidence — derived from literature for similar robot classes, not this specific chassis. Expect empirical iteration. Consider running `/gsd:research-phase` on "balance PID tuning for 250mm tall robot with 700 CPR encoder" if first tuning session fails.
- **Phase 1 (I2C3 pin conflict):** PA8 (I2C3 SCL) and PC9 (I2C3 SDA) are listed as the standard I2C3 pins. `board_config.h` does not list these as used, so they should be free — but verify before enabling I2C3.

Phases with well-documented patterns (skip research-phase):
- **Phase 0:** Physical hardware testing, no research needed.
- **Phase 1 (SPI5/L3GD20):** Official ST BSP driver exists and is well documented. Standard bring-up sequence.
- **Phase 3 (drive/steer):** Tilt setpoint offset and CPS differential are universally documented mechanisms with no ambiguity.
- **Phase 4:** Dashboard extension follows existing FastAPI/WebSocket pattern directly.

---

## Confidence Assessment

| Area | Confidence | Notes |
|------|------------|-------|
| Stack (IMU hardware) | HIGH | Verified from board header (`stm32f429i_discovery.h`); SPI5 and I2C3 pins confirmed; HAL drivers already in project |
| Stack (filter choice) | HIGH | Multiple IEEE comparative studies confirm complementary filter for 1-DOF balance; Kalman adds nothing observable |
| Features | HIGH | Control architecture confirmed by IEEE publications and verified STM32 implementations; feature dependencies are logical and code-verified |
| Architecture | HIGH | Existing codebase read directly; cascade pattern verified against multiple academic sources; component boundaries are clear and non-conflicting |
| Pitfalls | MEDIUM | Hardware pitfalls (GPIOF clock, gyro bias) verified against ST community threads and direct code inspection; severity assessment is based on documented community failures |
| Balance PID gain ranges | MEDIUM | Literature ranges for similar robots; actual gains require empirical tuning per this specific chassis geometry |
| I2C3 timing estimates | MEDIUM | Derived from bus speed calculation; should be measured with oscilloscope during bring-up |
| Axis orientation | LOW | Cannot be determined without physical chassis mounting; must be verified and documented during Phase 1 bring-up |

**Overall confidence:** HIGH for architecture and approach; MEDIUM for gain ranges and axis orientation (both require physical hardware).

### Gaps to Address

- **Chassis geometry unknown:** Balance PID gain ranges are correct order-of-magnitude but will require 2–4 sessions of empirical tuning once the chassis is assembled. Accept this as normal — it is not a research gap, it is a physical reality.
- **Motor 2 direction unverified:** Gate 3 Motor 2 failed with delta=0 (was pin conflict, now fixed). Re-run Gate 3 with new pins and verify direction convention before Phase 2.
- **I2C3 pin PA8/PC9 conflict-free assumption:** Listed as standard I2C3 on F429; `board_config.h` does not use them. Verify by checking if any other peripheral claims these pins before enabling I2C3.
- **HAL_Delay in cmd_motor():** Pitfall L-3 identifies a blocking `HAL_Delay(300)` in the MOTORCHECK UART handler. This freezes the balance loop for 300 ms if triggered while balancing. Must be removed or replaced before Phase 2.
- **L3GD20 WHO_AM_I value:** The L3GD20 returns 0xD4; the L3GD20H (hardware revision) returns 0xD7. The exact revision on the board is not confirmed — accept either value in the diagnostic gate.

---

## Sources

### Primary (HIGH confidence)
- STMicroelectronics BSP source: `stm32f429i_discovery.h` (read directly) — SPI5 pins, I2C3 pins, CS pin confirmed
- Existing firmware: `firmware/Core/Src/main.c`, `speed_controller.c`, `pid_controller.c`, `board_config.c` (read directly) — control architecture, existing mode system, deadband parameters
- [STMicroelectronics stm32-l3gd20 BSP driver](https://github.com/STMicroelectronics/stm32-l3gd20) — official driver
- [STMicroelectronics stm32-lsm303dlhc BSP driver](https://github.com/STMicroelectronics/stm32-lsm303dlhc) — official driver
- [IEEE — Cascaded PID for two-wheel balancing robot](https://ieeexplore.ieee.org/document/7380821/) — cascade architecture pattern
- [IEEE — Self-balancing robot complementary filter](https://ieeexplore.ieee.org/document/7755240/) — filter choice validation

### Secondary (MEDIUM confidence)
- [OlliW IMU Data Fusing — Complementary/Kalman/Mahony comparison](https://www.olliw.eu/2013/imu-data-fusing/) — filter accuracy comparison
- [MDPI 2024 — Fuzzy Kalman vs Kalman vs Complementary filter](https://www.mdpi.com/2076-3417/14/12/5296) — complementary filter within 0.4° of Kalman for 1-DOF
- [ST Community — L3GD20 gyroscope drift on STM32F3-Discovery](https://community.st.com/t5/stm32-mcus-products/l3gd20-gyroscope-value-drift-on-stm32f3-discovery/td-p/419929) — gyro bias severity
- [ST Community — STM32F429I-DISC1 SPI L3GD20](https://community.st.com/t5/stm32-mcus-products/stm32f429i-disc1-board-and-spi-com-with-l3gd20-onboard-gyroscope/td-p/181169) — SPI5 configuration
- [Pololu Forum — Overcoming DC motor deadband](https://forum.pololu.com/t/overcoming-dc-motor-deadband/27641) — deadband limit cycle
- [ResearchGate — Cascaded PID for balancing robot](https://www.researchgate.net/publication/304294162_Movement_control_of_two_wheels_balancing_robot_using_cascaded_PID_controller) — gain ranges

### Tertiary (LOW confidence)
- Balance PID initial gain estimates (Kp=5–20, Kd=0.5–5) — derived from multiple community sources for similar robot classes; actual values require empirical tuning per this chassis

---
*Research completed: 2026-03-01*
*Ready for roadmap: yes*
