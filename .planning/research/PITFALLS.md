# Domain Pitfalls: Self-Balancing Robot

**Domain:** Two-wheeled inverted pendulum robot added to existing dual-motor controller
**Platform:** STM32F429I-DISC1, bare metal, on-board L3GD20 + LSM303DLHC
**Researched:** 2026-03-01
**Confidence:** MEDIUM — verified against ST community posts, academic literature, and direct code inspection

---

## Critical Pitfalls

Mistakes that cause rewrites or complete failure. Fix before writing balance code.

---

### Pitfall C-1: L3GD20 Raw Gyro Bias Makes Balance Impossible

**What goes wrong:** The L3GD20 power-on zero-rate output is non-zero by specification — ST's datasheet allows up to ±15 dps. Community reports on the STM32F3-Discovery (same L3GD20) document the chip outputting ~4500 mdps at rest even after averaging 3000 samples over 15 seconds. If you integrate this bias to get angle, the angle drifts at up to 15 deg/s. The robot falls within seconds regardless of PID gains.

**Why it happens:** MEMS gyros have inherent zero-rate offset that varies per device, per temperature, and even per power cycle. Treating the raw ADC output as a calibrated rate is a wrong assumption carried over from gyro demos that only care about dynamic motion.

**Consequences:** Angle estimate drifts monotonically. Balance controller fights a phantom tilt that doesn't exist, drives wheels hard to one side, robot runs away or tips before a human can react.

**Prevention:**
1. At startup, while the robot is stationary on a flat surface, collect 500–1000 samples of all three gyro axes (takes ~2–5 seconds at the L3GD20's default 95 Hz ODR).
2. Compute the mean of each axis. Store as `gyro_bias[3]`.
3. Subtract bias from every subsequent reading before integration.
4. Do NOT start the balance controller until calibration is complete. Use a dedicated boot state.
5. Consider storing calibration in Flash so users do not wait every power cycle.

**Warning signs:** Robot consistently leans and drives in one direction immediately after enabling balance mode. Angle estimate climbs linearly when robot is held stationary.

**Phase to address:** Phase 1 (IMU driver), before any balance control.

---

### Pitfall C-2: Accelerometer Reads Motor Vibration as Gravity — Filter Lag Kills Balance

**What goes wrong:** Two opposite failure modes are commonly chosen. Either (a) the accelerometer is over-trusted (no filtering), and motor vibration plus PWM switching noise causes the angle estimate to jitter by several degrees, making the PID output oscillate at motor noise frequency. Or (b) a heavy low-pass filter is applied to the accelerometer signal, adding 50–200 ms of lag to angle corrections — at 250 RPM and 20 kHz PWM switching, this lag is fatal for a 30 cm tall robot.

**Why it happens:** Builders copy generic IMU filter tutorials that use aggressive IIR filters meant for orientation display, not control. The complementary filter alpha selection (commonly 0.98) is tuned for the tutorial author's robot geometry, not this one.

**Consequences:** With too little filtering: robot vibrates and oscillates at high frequency, indistinguishable from wrong Kd. With too much filtering: robot "sees" tilt late, overshoots, and falls. Intermediate states are hard to diagnose.

**Prevention:**
- Use a complementary filter: `angle = alpha * (angle + gyro_rate * dt) + (1 - alpha) * accel_angle` where alpha is approximately 0.98 at 250 Hz update rate.
- The L3GD20 has a hardware digital low-pass filter (DLPF). Configure it at 25 Hz cutoff (LPF2 mode) via CTRL_REG1 bits. This removes PWM switching noise before the CPU even reads the data.
- Do NOT add a second software IIR filter on top of the hardware filter — the cascaded lag has been documented as preventing balance entirely.
- Use only the accelerometer pitch angle (not the filtered rate) as the low-frequency anchor for the complementary filter.
- The alpha value must be retuned when robot geometry (height, mass distribution) changes.

**Warning signs:** Balance oscillates at a fixed frequency that correlates with motor PWM (20 kHz) or its subharmonics. Robot responds sluggishly and always overshoots after a push.

**Phase to address:** Phase 1 (IMU driver) and Phase 2 (filter tuning).

---

### Pitfall C-3: Balance Setpoint is Not the Same as "Vertical" — No Chassis Means No Setpoint

**What goes wrong:** The balance controller's error is `measured_angle - setpoint`. The setpoint is not 0.0 degrees. It is the physical angle at which the robot's center of mass is directly over the wheel axle. This depends on the chassis geometry, mass distribution, battery position, and even cable routing. Without a chassis, the setpoint is undefined.

**Why it happens:** Builders assume "vertical" means zero degrees from the IMU, then spend days tuning gains that cannot compensate for a permanent offset. The robot always falls toward the heavier side.

**Consequences:** The balance controller produces a permanent non-zero error. The integral term winds up to its limit trying to hold the robot upright at the wrong angle. The robot runs away to compensate. This is not a tuning problem — it is a calibration problem that tuning cannot fix.

**Prevention:**
- Define a "balance calibration" procedure: hold the robot at its natural balance point (where it balances with a finger touch), record the IMU angle, store this as `balance_setpoint`.
- Make `balance_setpoint` a runtime-adjustable parameter via UART command (e.g., `BAL SETPOINT <angle_x100>`).
- If payload (battery, cables) changes position after chassis is built, recalibrate.
- Accept that the first physical balance test is a calibration exercise, not a success/fail test.

**Warning signs:** Robot tips consistently in one direction even with symmetric gains. Adjusting Kp makes it tip faster or slower but always in the same direction.

**Phase to address:** Phase 2 (first balance attempt), documented as a required calibration step.

---

### Pitfall C-4: Balance Loop Overwrites Speed Loop — Existing PI Controller Breaks

**What goes wrong:** The existing `speed_controller.c` takes a `target_cps` setpoint and drives `Motor_SetOutput()` directly. A naive balance controller also calls `Motor_SetOutput()` directly based on angle error. Both controllers write to the same motor output. They fight each other. One resets the other's integral. The safety monitor triggers stall detection.

**Why it happens:** Builders add balance as a third `ControlMode` but fail to define the interface between balance and speed layers. The typical cascade architecture is:

```
[Position/velocity outer loop] -> setpoint for [Balance loop] -> setpoint for [Speed PI loop] -> PWM
```

Each layer outputs a setpoint for the next, not a direct PWM command. The existing code's `speed_controller` already implements the innermost layer correctly — but the balance layer must feed it a speed setpoint (in CPS), not bypass it.

**Consequences:** Motor output is indeterminate. Speed PI's integral state is corrupted by balance controller overwriting the motor. Safety faults fire spuriously. Encoder-based speed feedback conflicts with balance-driven motion.

**Prevention:**
- Balance controller output is a speed setpoint in CPS (positive = forward, negative = backward), passed to `Speed_SetTarget()`.
- Do NOT call `Motor_SetOutput()` from the balance controller. Ever.
- Add `MODE_BALANCE` to the `ControlMode` enum in `main.c`. In the control loop, when in `MODE_BALANCE`, call `Balance_Tick()` which internally calls `Speed_SetTarget()`, then call `Speed_Tick()` normally.
- The safety monitor's `motor_commanded` flag and stall timeout need to be suppressed or adapted for balance mode (the motor is always "commanded" in balance mode).

**Warning signs:** Motor makes grinding sounds switching directions rapidly. Speed PI integral saturates immediately. Safety faults fire within seconds of enabling balance mode.

**Phase to address:** Phase 2 (architecture integration), this is the highest-risk integration point.

---

### Pitfall C-5: SPI5 Pins for L3GD20 Not Initialized — Gyro Returns Garbage

**What goes wrong:** The L3GD20 is on SPI5 using PF7 (SCK), PF8 (MISO), PF9 (MOSI), PC1 (CS) on the STM32F429I-DISC1. The existing `board_config.c` enables clocks for GPIOA, GPIOB, GPIOC, GPIOD, GPIOG, and TIM3/TIM4. It does NOT enable GPIOF clock or SPI5 clock. If you write a gyro driver without explicitly adding these clock enables, GPIOF pins power up in reset state (high-impedance input), SPI communication fails silently, and every read returns 0x00 or 0xFF.

**Why it happens:** The existing `Board_GpioInit()` only enables the GPIO ports it needs. GPIOF is not used by anything else. This is correct architecture — but it means adding IMU support requires modifying `board_config.c` or `board_config.h` to add `__HAL_RCC_GPIOF_CLK_ENABLE()` and `__HAL_RCC_SPI5_CLK_ENABLE()`.

**Consequences:** IMU reads return constant 0x00 or 0xFF. Angle estimates are constant zero. Balance controller sits still but angle is "zero" so no output — appears to work until you tilt it and nothing happens.

**Prevention:**
- Add to `Board_GpioInit()`: `__HAL_RCC_GPIOF_CLK_ENABLE()` and `__HAL_RCC_SPI5_CLK_ENABLE()`.
- Add to `Board_GpioInit()`: `__HAL_RCC_GPIOC_CLK_ENABLE()` is already present (check — UART uses GPIOA, encoder 1 uses GPIOC, so GPIOC clock IS enabled — PC1 CS pin should work).
- Verify SPI5 communication by reading the L3GD20 WHO_AM_I register (expected value: 0xD4 for L3GD20, 0xD7 for L3GD20H). If it does not return the expected value, the clock is missing or CS toggling is wrong.
- Write a diagnostic gate test that reads WHO_AM_I and fails clearly before any balance attempt.

**Warning signs:** Gyro reads return 0 or 0xFF consistently. No communication errors raised by HAL (because the peripheral is just not clocked, not broken).

**Phase to address:** Phase 1 (IMU driver), first thing to verify.

---

### Pitfall C-6: Robot "Runs Away" — No Position/Velocity Outer Loop

**What goes wrong:** A pure angle balance controller (with no speed or position outer loop) has no concept of where the robot is. If the IMU bias is slightly off, or the setpoint is 0.01 degrees wrong, the speed integrates forever and the robot accelerates until it hits something. Even with perfect setpoint calibration, any external force (floor slope, cable drag) causes slow drift that the balance loop compensates by leaning — which accelerates the robot to match the lean — which drifts further.

**Why it happens:** Most tutorials show a single-loop balance controller. It works on video because the tuner is adjusting gains in real time and the robot runs for 10 seconds before falling. Long-duration stable balance requires a position or velocity outer loop.

**Consequences:** Robot appears to balance but slowly drifts in one direction, accelerating over 5–30 seconds. Not safe for extended operation. Cannot be fixed by retuning Kp/Ki.

**Prevention:**
- Implement a cascade: Outer position/velocity loop generates a target lean angle. Inner balance loop generates wheel speed. This is the standard architecture.
- Even a simple P-only velocity controller as the outer loop helps: `target_angle_offset = Kv * (target_velocity - measured_velocity)`. This is what "target_angle_offset feeds into balance setpoint" means.
- The existing speed loop already measures velocity via encoder. This measurement can be used as the velocity feedback for the outer loop without additional sensing.
- For initial testing, limit outer loop output to ±5 degrees of angle offset.

**Warning signs:** Robot balances for 5–30 seconds then accelerates in one direction and cannot recover without stopping. Robot does not respond to "stop" commands in expected way.

**Phase to address:** Phase 3 (outer loop), after Phase 2 achieves basic balance.

---

## Moderate Pitfalls

Mistakes that cause delays or require significant rework.

---

### Pitfall M-1: Control Loop Timing Jitter Destabilizes Balance

**What goes wrong:** The existing main loop uses `HAL_GetTick()` with millisecond resolution and a free-running super loop. For motor speed control at 250 Hz this works — a few microseconds of jitter at 4 ms intervals is negligible. For balance control, the `dt` in the complementary filter and PID derivative term is computed from the same tick. If UART processing or encoder polling takes variable time (which it does when commands arrive), `dt` can vary from 3.8 ms to 5.2 ms. The derivative term `kd * (error - prev_error) / dt` amplifies this variation.

**Why it happens:** Bare metal super loops without a dedicated timer-interrupt for the control tick have inherently variable `dt`. The existing code computes `dt = (now - last_control_ms) / 1000.0f` — this is measured `dt`, which is correct, but the IMU read takes variable time over SPI5 (blocking poll vs. interrupt-driven), adding to jitter.

**Prevention:**
- Move the balance tick (IMU read + filter + PID) into a timer interrupt (e.g., TIM2 or TIM6 at exactly 250 Hz). Keep the motor output write in the interrupt. This gives deterministic timing.
- Alternatively, use interrupt-driven SPI for the IMU read so it completes asynchronously before the control tick.
- If staying with super loop, use measured `dt` (current code already does this) but clamp `dt` to the range `[0.003, 0.007]` seconds to prevent derivative spikes from large gaps.
- Do not put UART command processing in an interrupt that can preempt the balance tick.

**Warning signs:** Balance oscillates at irregular intervals. Kd has to be set near zero to suppress oscillation even though derivative action is needed. Removing UART cable (eliminating command processing overhead) improves stability.

**Phase to address:** Phase 1 (timing architecture), decide before writing balance code.

---

### Pitfall M-2: Motor Deadband Causes Balance Loop Hunting at Small Errors

**What goes wrong:** The existing firmware defines `MOTOR_DEADZONE_PWM = 430` and `MOTOR_DEADZONE_THRESH = 30`. Below 30 PWM units, the motor is stopped entirely. When balance error is small (robot nearly vertical), the balance loop commands small PWM values that alternate between +30 and -30, the deadband logic zeroes them out, the robot doesn't move, it tips, commands increase past deadband, motor fires, overcorrects, tips other way. This creates a 1–3 Hz limit cycle oscillation that cannot be eliminated by PID tuning alone.

**Why it happens:** The deadband was designed for commanded speed control where small commands near zero are intentionally treated as "stop." Balance control operates continuously through zero with small corrections — the deadband is wrong for this use case.

**Prevention:**
- When in `MODE_BALANCE`, bypass the deadband in `motor_driver.c` or reduce `MOTOR_DEADZONE_THRESH` to 0 and let balance PID handle zero crossings naturally.
- Add a minimum-magnitude kick: when balance command is nonzero but below deadband, apply the minimum physical PWM (430) in the commanded direction for one cycle. This is sometimes called "stiction compensation."
- The existing speed controller already bypasses deadband by maintaining continuous velocity feedback — the inner speed loop should naturally handle this if balance feeds velocity setpoints rather than direct PWM.

**Warning signs:** Robot oscillates at a fixed ~1–3 Hz frequency with a distinct "click" sound from motors switching direction. Frequency correlates with motor response time at deadband threshold, not with PID gains.

**Phase to address:** Phase 2 (first balance attempt), discoverable only on hardware.

---

### Pitfall M-3: LSM303DLHC Accelerometer Uses I2C — Address Conflicts and Speed

**What goes wrong:** The LSM303DLHC accelerometer uses I2C (address 0x32/0x33 for accelerometer, 0x3C/0x3D for magnetometer). On the STM32F429I-DISC1, I2C3 is connected to the LSM303DLHC. The existing firmware has no I2C initialization. If I2C3 clock stretching is misconfigured or the I2C peripheral is not enabled, reads block indefinitely in a polling loop, freezing the control loop.

**Why it happens:** I2C is slower than SPI (typically 100–400 kHz vs. SPI's multi-MHz). A blocking I2C read at 100 kHz for 6 bytes of accelerometer data takes ~480 microseconds — this is 12% of the 4 ms control period. If the bus is busy or stretching occurs, this can extend to several milliseconds.

**Prevention:**
- Use interrupt-driven or DMA-driven I2C to read the accelerometer asynchronously.
- Alternatively, use only the L3GD20 gyro (on SPI5, fast) for the balance controller and use the accelerometer only at startup for bias calibration (where latency is acceptable).
- A complementary filter with a gyro-only high-frequency path and accelerometer only for long-term drift correction means the accelerometer can be sampled at a lower rate (10–50 Hz) without impacting balance bandwidth.
- Verify I2C3 pins: PH7 (SCL) and PH8 (SDA) on the STM32F429I-DISC1. Add `__HAL_RCC_I2C3_CLK_ENABLE()` and `__HAL_RCC_GPIOH_CLK_ENABLE()` to `Board_GpioInit()` if using the accelerometer.

**Warning signs:** Control loop appears to run at less than 250 Hz under load. HAL_GetTick() measurements show control ticks taking 8–15 ms instead of 4 ms. I2C transaction stuck in polling loop.

**Phase to address:** Phase 1 (IMU driver design).

---

### Pitfall M-4: Integral Windup in Speed Loop Fights Balance Recovery

**What goes wrong:** When the robot tips beyond its recovery angle and the firmware kills balance mode (safety cutoff), the speed loop's integral accumulator (`g_speed[i].pid.integral`) holds whatever value it had at the moment of cutoff. When the robot is placed upright again and balance mode re-enabled, the stale integral immediately drives the motors in the old direction — the robot tips the opposite way. The user calls this "the robot fights me when I pick it up."

**Why it happens:** `Speed_Stop()` calls `PID_Reset()` which zeros the integral — but if the safety cutoff goes directly to `MODE_IDLE` without calling `Speed_Stop()`, the reset does not happen. Looking at the existing code: `Safety_GetFault()` branches to `Speed_Stop()` which does call `PID_Reset()`. However, if balance mode is exited by the balance safety logic (not the existing fault path), and the new code does not call `Speed_Stop()`, the integral persists.

**Prevention:**
- Any transition into or out of `MODE_BALANCE` must call `Speed_Stop()` on both motors to flush PID state.
- Define a clean state machine: IDLE -> BALANCE_CALIBRATE -> BALANCE_ACTIVE -> IDLE. Each transition resets all relevant PID state.
- The tipping-over safety cutoff (angle > threshold) should set `MODE_IDLE`, call `Speed_Stop()` on both motors, and require an explicit restart command via UART.

**Warning signs:** Robot lurches immediately when balance mode re-enabled after a fall. Direction of lurch is consistent (not random).

**Phase to address:** Phase 2 (balance mode state machine).

---

### Pitfall M-5: Motor 2 Wire Inversion Causes Differential Steering During Balance

**What goes wrong:** For a two-wheeled robot, Motor 1 and Motor 2 spin in opposite physical directions when the robot moves forward (they are on opposite sides of the chassis). If the balance controller applies the same PWM sign to both motors, one motor drives forward and the other drives backward — the robot spins in place instead of moving forward. This appears as "balance loop commands forward, robot turns in circles."

**Why it happens:** The existing dual-motor firmware controls motors independently. Sync mode handles this for synchronized speed commands. But the balance controller needs to think about "forward" as a vehicle direction, not as individual motor direction. Motor 2's forward direction is electrically reversed relative to Motor 1.

**Prevention:**
- Define a `vehicle_forward_pwm` value that maps to positive CPS on Motor 1 and negative CPS on Motor 2 (or vice versa, depending on mounting).
- The balance controller should output a single scalar `balance_output_cps` and then set `Speed_SetTarget(&g_speed[0], +balance_output_cps)` and `Speed_SetTarget(&g_speed[1], -balance_output_cps)`.
- Determine the correct sign convention empirically: command MOTOR 1 RUN 400, observe which physical direction the robot would move. Command MOTOR 2 RUN 400, observe. Document before writing balance code.
- Note: Motor 2 has just had pins remapped (PB7, PD4/5, PD7/11) and has not been physically tested yet. Verify direction behavior as part of Phase 0 hardware validation.

**Warning signs:** Robot spins when balance controller outputs non-zero. Spinning direction reverses when balance output sign flips.

**Phase to address:** Phase 0 (hardware validation), before any balance controller development.

---

### Pitfall M-6: Chassis Height and Mass Distribution Not Known Until Built — Gains Cannot Be Pre-Tuned

**What goes wrong:** Balance PID gains (especially Kp for angle) are determined by the robot's physical properties: pendulum length (distance from wheel axle to center of mass), total mass, moment of inertia. Without a chassis, these are unknown. Gains cannot be computed analytically without measurement. Gains chosen from "working examples online" almost never transfer because the referenced robots have different dimensions.

**Why it happens:** Most documentation shows final tuned gains without the physical parameters of the robot. Builders attempt to use those gains on their own robot and spend weeks tuning because they are starting from a wrong initial estimate.

**Prevention:**
- Build the chassis before writing balance code. The balance controller parameters are physically determined.
- Use the existing autotune pipeline to characterize the motor plant. The plant model (Km, tau) already captured will inform the inner speed loop bandwidth, which constrains viable outer balance loop bandwidth.
- Use the "hold and tilt" method for initial Kp estimation: compute the approximate pendulum gain as `Kp_angle ≈ 1 / (L * g)` where L is the distance from wheel axle to CoM in meters and g is 9.81. This gives a starting point within 2-3x of the correct value.
- Expect 2–4 hours of iterative tuning sessions on hardware before stable balance is achieved.

**Warning signs:** Robot oscillates at a frequency that changes when mass is redistributed. Same gains on different chassis height give different oscillation character.

**Phase to address:** Phase 2 (balance tuning), accept this as a mandatory hardware iteration.

---

## Minor Pitfalls

Mistakes that cause annoyance but are recoverable.

---

### Pitfall L-1: L3GD20 Output Data Rate Must Match Control Loop Rate

**What goes wrong:** The L3GD20 defaults to 95 Hz ODR (output data rate). Reading it at 250 Hz in the control loop means 60% of reads return stale data (same value as previous read). While this does not cause failure, it reduces the effective bandwidth of the gyro measurement and can introduce subtle aliasing in the derivative term.

**Prevention:** Configure L3GD20 ODR to 190 Hz or 380 Hz via CTRL_REG1. At 250 Hz control loop, 380 Hz ODR ensures fresh data every cycle. Use the DRDY (data ready) pin on INT2 if deterministic timing is needed, or simply read at the control loop rate with ODR > control rate.

**Phase to address:** Phase 1 (IMU driver).

---

### Pitfall L-2: Telemetry at 50 Hz May Mask Balance Loop Problems

**What goes wrong:** The existing telemetry runs at 50 Hz. Balance control runs at 250 Hz. A balance oscillation at 100 Hz is aliased to appear as a slow 2 Hz oscillation in the telemetry stream. Builders conclude "the oscillation is slow and PID needs more damping" when actually the oscillation is fast and needs less Kd.

**Prevention:** Add a balance-specific high-rate telemetry frame (logged at 250 Hz, e.g., raw angle, filter output, PID terms). Log to UART in burst mode or store in a RAM circular buffer and dump on request. Always correlate telemetry observations with actual motor sound frequency before adjusting gains.

**Phase to address:** Phase 2 (balance debugging tools).

---

### Pitfall L-3: HAL_Delay() Calls Block Balance Loop

**What goes wrong:** The existing `cmd_motor()` handler contains `HAL_Delay(300)` after the motor check sequence (line 163 of `main.c`). If any UART command with `HAL_Delay()` is sent while in balance mode, the balance loop freezes for 300 ms. At 250 Hz, this is 75 missed control cycles — the robot falls.

**Prevention:** Audit all code paths callable via UART for any blocking delay. Remove or replace with non-blocking alternatives before adding balance mode. The `HAL_Delay()` in `cmd_motor()` (the MOTORCHECK subcommand) should be removed or replaced with a state-machine based wait. Balance mode should reject MOTORCHECK commands while active.

**Phase to address:** Phase 1 (pre-balance code audit).

---

### Pitfall L-4: Floor Surface Affects Balance Tuning Significantly

**What goes wrong:** Balance gains tuned on a smooth floor (low friction, potential wheel slip) produce oscillation on carpet (high friction, no slip), and vice versa. The wheel slip behavior changes the effective plant model.

**Prevention:** Test on multiple floor surfaces before declaring gains "final." If wheel slip occurs (common on smooth floors at high PWM), the encoder reads lower speed than actual wheel motion, causing the controller to drive harder and slip more — a positive feedback loop. Rubber-tired wheels on the GB37Y3530 motors reduce but do not eliminate this.

**Phase to address:** Phase 2 (hardware testing environment).

---

## Phase-Specific Warnings

| Phase Topic | Likely Pitfall | Mitigation |
|-------------|---------------|------------|
| IMU driver (SPI5/I2C3) | GPIOF and SPI5 clocks not enabled (C-5) | First test: WHO_AM_I register returns 0xD4 |
| IMU driver | Gyro bias not calibrated (C-1) | Dedicated boot calibration state, 500+ samples |
| Complementary filter | Accelerometer I2C latency freezes loop (M-3) | Use interrupt-driven I2C or reduce accel sample rate |
| First balance attempt | Balance controller fights speed controller (C-4) | Balance outputs CPS setpoint, never direct PWM |
| First balance attempt | Wrong balance setpoint (C-3) | Runtime-adjustable setpoint via UART before first run |
| First balance attempt | Motor deadband causes limit cycle (M-2) | Reduce or eliminate deadband threshold in balance mode |
| First balance attempt | Motor 2 direction convention wrong (M-5) | Verify motor directions before writing balance code |
| Balance stability | Robot runs away indefinitely (C-6) | Implement velocity outer loop in Phase 3 |
| Balance tuning | Integral windup after fall (M-4) | PID reset on every mode transition |
| Safety system | HAL_Delay() in UART handlers (L-3) | Audit and remove all blocking calls |
| Telemetry debugging | 50 Hz telemetry masks 100 Hz oscillation (L-2) | Add 250 Hz balance debug telemetry |
| Chassis design | Gains cannot be pre-tuned without physical robot (M-6) | Build chassis first, tune on hardware |

---

## Sources

- STMicroelectronics Community: [L3GD20 gyroscope value drift on STM32F3-Discovery](https://community.st.com/t5/stm32-mcus-products/l3gd20-gyroscope-value-drift-on-stm32f3-discovery/td-p/419929)
- STMicroelectronics Community: [STM32F429I_DISC1 board and SPI COM with L3GD20](https://community.st.com/t5/stm32-mcus-products/stm32f429i-disc1-board-and-spi-com-with-l3gd20-onboard-gyroscope/td-p/181169)
- IEEE: [Design and Implementation of a Two-wheeled Self-balancing Robot Based on STM32](https://ieeexplore.ieee.org/document/10810144/)
- Backyardrobotics: [Designing and Building an Agile Inverted Pendulum Robot](https://backyardrobotics.wordpress.com/2019/08/09/designing-and-building-an-agile-inverted-pendulum-robot/)
- Arduino Forum: [Flawed Complementary Filter Theory discussion](https://forum.arduino.cc/t/flawed-complementary-filter-theory/553871)
- Pololu Forum: [Overcoming DC motor deadband](https://forum.pololu.com/t/overcoming-dc-motor-deadband/27641)
- IEEE: [Tilt set-point correction system for balancing robot using PID controller](https://ieeexplore.ieee.org/document/7337031/)
- Husarion Blog: [Fresh look at self-balancing robot algorithm](https://medium.com/husarion-blog/fresh-look-at-self-balancing-robot-algorithm-d50d41711d58)
- Aalto University MEX: [Self-balancing robot](https://wiki.aalto.fi/display/MEX/Self-balancing+robot)
- ResearchGate: [Movement control of two wheels balancing robot using cascaded PID controller](https://www.researchgate.net/publication/304294162_Movement_control_of_two_wheels_balancing_robot_using_cascaded_PID_controller)
- Direct code inspection: `/Users/arif/Developer/projects/prod/dual-motor-controller/firmware/Core/Src/main.c`, `speed_controller.c`, `pid_controller.c`, `board_config.c`, `board_config.h`
