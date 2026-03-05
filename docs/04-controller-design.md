# 04 — Controller Design for Self-Balancing Two-Wheeler

## 1. System Identification

### 1.1 Physical Plant

The robot is an inverted pendulum on wheels. The key dynamics:

- **Unstable equilibrium** at theta=0 (upright). Small perturbations grow exponentially without active control.
- **Actuator**: DC motors driving wheels. Wheel torque creates a ground reaction force that tilts the body.
- **Sensors**: Gyroscope (I3G4250D, 380Hz ODR, ±500 dps) + optional accelerometer (LSM303D external). Encoders (700 CPR, software quadrature = 2231 effective CPR).

### 1.2 Measured Plant Characteristics (from test data)

From 8 balance runs with different gain configurations:

| Parameter | Value | Source |
|-----------|-------|--------|
| Natural oscillation period | ~0.71s (1.41 Hz) | Run 7 zero-crossing analysis |
| Motor deadzone | 430 PWM (43% duty) | Hardware measurement |
| Max motor speed | ~9300 CPS | 251 RPM × 2231 CPR / 60 |
| Useful speed range | ±3000 CPS | Balance output limit |
| Gyro drift (no accel) | ~0.04 deg/s | Run 5, 17s of near-zero tilt |
| Encoder speed filter lag | ~60ms | 20ms window + 0.7/0.3 IIR |
| Control loop period | 4ms (250 Hz) | Timer-based |
| Encoder poll rate | 1ms (1 kHz) | Main loop |

### 1.3 Failure Mode Analysis (from test data)

**Run 5** (best stability, then sudden divergence at t=17.7s):
- Robot sat in deadband (tilt 0.0-0.3°) for 17 seconds — motors at 0 CPS
- Gyro drift slowly accumulated to ~0.3° (deadband edge)
- At 0.36° tilt, broke through deadband → first motor response at 0.55°
- By then, angular momentum was too large for gentle correction
- Oscillation grew from ±1° to ±33° in 2 seconds → fall

**Run 7** (aggressive oscillation from start):
- Oscillation amplitude grew from ±13° to ±35° over 26 seconds
- Motor speed lagged tilt peaks by ~100-200ms
- At tilt peaks of ±20°, speed was still changing direction (lag)
- Speed reached ±1100 CPS but tilt was already swinging back → overshoot

**Root causes identified:**
1. **Deadband creates a control gap** — tilt drifts uncorrected until it's already moving fast
2. **Encoder speed filter adds 60ms lag** — destructive for 0.71s oscillation period (30% of half-period)
3. **Speed PID integral lag** — Ki=3.0 accumulates slowly through deadzone, then overshoots
4. **No position/velocity outer loop** — robot drifts in space, accumulating tilt offset

---

## 2. Recommended Control Architecture

### 2.1 Block Diagram

```
                    ┌─────────────────────────────────────────────────┐
                    │              OUTER LOOP (50 Hz)                  │
                    │                                                  │
  vel_cmd ─────────►│  PI velocity  ──► theta_ref (tilt setpoint)     │
  (from UART        │  controller       clamped ±5°                   │
   or 0 for         │                                                  │
   station-keep)    └──────────────────────┬──────────────────────────┘
                                           │
                    ┌──────────────────────▼──────────────────────────┐
                    │            INNER LOOP (250 Hz)                   │
                    │                                                  │
  theta_ref ───────►│  ┌─────────┐   ┌──────────┐   ┌─────────────┐  │
                    │  │  P·err  │ + │  I·∫err  │ + │ D·gyro_rate │  │
  theta ───────────►│  │ (tilt)  │   │ (tilt)   │   │ (direct)    │  │
                    │  └────┬────┘   └────┬─────┘   └──────┬──────┘  │
  gyro_rate ───────►│       └─────────────┴────────────────┘          │
                    │                     │ speed_cmd (CPS)            │
                    │                     ▼                            │
                    │              ┌──────────────┐                    │
                    │              │  Slew-rate   │                    │
                    │              │  limiter     │                    │
                    │              └──────┬───────┘                    │
                    │                     ▼                            │
                    │         ┌────────────────────────┐               │
                    │         │  Speed PID (per motor) │               │
                    │         │  with integral for     │               │
                    │         │  deadzone penetration  │               │
                    │         └────────────┬───────────┘               │
                    │                      │ PWM                       │
                    │                      ▼                           │
                    │              ┌──────────────┐                    │
                    │              │  Motor       │                    │
                    │              │  driver      │                    │
                    │              └──────────────┘                    │
                    └─────────────────────────────────────────────────┘

                    ┌─────────────────────────────────────────────────┐
                    │            YAW LOOP (50 Hz, future)             │
                    │                                                  │
  yaw_cmd ─────────►│  P controller  ──► differential speed offset    │
                    │  on yaw rate       applied to L/R motor targets  │
                    └─────────────────────────────────────────────────┘
```

### 2.2 Why This Architecture

| Design choice | Reason |
|---------------|--------|
| Cascaded speed PID (inner) | Motor deadzone (430 PWM = 43%) makes direct PWM control impractical. Speed PID integral accumulates through deadzone naturally. **Proven working** in runs 5-8. |
| Gyro rate as D-term (not error derivative) | Numerical derivative of tilt error at 250Hz amplifies noise by 250x. Gyro gives clean rate signal at sensor bandwidth. |
| Outer velocity loop | Without it, robot drifts in space → tilt offset accumulates → eventual fall. Run 5 showed 17s of near-zero tilt followed by drift-induced divergence. |
| Slew-rate limiter on speed command | Run 7 showed speed reversals of 2000+ CPS in <0.1s. Motor+gearbox inertia can't follow this — integral winds up, then overshoots when it catches up. |
| Remove deadband on tilt | Current 0.3° deadband creates a control gap where gyro drift accumulates uncorrected for seconds (Run 5). Better to always correct, even tiny errors. |
| Reduce encoder speed filter lag | 60ms lag on a 710ms oscillation period means the speed PID is always 30% of a half-cycle behind — guarantees overshoot. |

---

## 3. Inner Balance Loop (250 Hz)

### 3.1 State Estimation

**Complementary filter** (current implementation, adequate):
```
tilt = alpha * (tilt + gyro_z * dt) + (1 - alpha) * accel_angle
```

| Parameter | Current | Recommended |
|-----------|---------|-------------|
| Alpha (gyro trust) | 0.96 (with accel) / 1.0 (gyro-only) | 0.98 (with external LSM303D) |
| Gyro bias cal | 200 samples at boot | Keep — add `IMU RECAL` for runtime |
| Rate output | `IMU_GetRateDPS()` (bias-corrected) | Keep — clean signal for D-term |

**No EKF needed** — complementary filter is sufficient for balance. The 0.04 deg/s drift in gyro-only mode is acceptable for 30s balance but will cause problems for longer runs. External LSM303D (already driver-ready) eliminates drift entirely.

### 3.2 Balance PID

The inner loop computes a speed command (CPS) from tilt error:

```
tilt_err = theta - theta_ref

P_cmd  = Kp * tilt_err                    // CPS per degree
I_cmd  = Ki * integral(tilt_err * dt)     // CPS per degree-second
D_cmd  = Kd_rate * gyro_rate              // CPS per deg/s

speed_cmd = P_cmd + I_cmd + D_cmd
speed_cmd = slew_limit(speed_cmd, prev_speed_cmd, max_slew)
speed_cmd = clamp(speed_cmd, -OUTPUT_LIMIT, +OUTPUT_LIMIT)
```

### 3.3 Recommended Gains

Starting from current working gains (Kp=500, Kd_rate=12) and addressing observed failure modes:

| Parameter | Current | Recommended | Rationale |
|-----------|---------|-------------|-----------|
| **Kp** | 500 CPS/deg | **350** CPS/deg | Run 7: at ±20° tilt, Kp=500 demands ±10000 CPS (saturates at 3000). Lower Kp stays in linear range longer. |
| **Ki** | 0 | **50** CPS/deg·s | Small integral corrects steady-state tilt offset from gyro drift and CG asymmetry. Without it, trim must be manually set. |
| **Kd_rate** | 12 CPS/deg/s | **15** CPS/deg/s | Increased damping to fight oscillation growth. At 50 deg/s rate (typical peak), gives 750 CPS opposing command. |
| **Integral limit** | 1000 | **200** CPS | Tight limit — integral only needs to correct ~2-3° of drift, not be a primary actuator. |
| **Output limit** | 3000 CPS | **2500** CPS | Reduce max speed to stay in controllable motor range. 3000 CPS with speed Ki=3 overshoots to full PWM. |
| **Deadband** | 0.3° | **0** (remove) | Deadband creates uncontrolled drift zone. Run 5: 17s uncorrected drift until catastrophic breakaway. |

### 3.4 Slew-Rate Limiter (NEW)

This is the single most impactful change. Currently, speed command can reverse by thousands of CPS in one tick. The motor+gearbox cannot physically follow this — the speed PID integral winds up trying, then overshoots when it catches up.

```c
#define BALANCE_SLEW_LIMIT  15000.0f  /* CPS/s max rate of change */
                                       /* = 60 CPS per 4ms tick */
                                       /* Full reversal 0→3000 in 0.2s */

float slew_limit(float cmd, float prev_cmd, float max_slew_per_tick) {
    float delta = cmd - prev_cmd;
    if (delta > max_slew_per_tick)  delta = max_slew_per_tick;
    if (delta < -max_slew_per_tick) delta = -max_slew_per_tick;
    return prev_cmd + delta;
}
```

**Why 15000 CPS/s:** At 1.41 Hz oscillation with ±20° amplitude, peak tilt rate is ~180 deg/s. With Kp=350, the P-term changes at 350×180 = 63000 CPS/s. The slew limiter cuts this to 15000 CPS/s, giving the motor a physically achievable trajectory. The D-term (opposing rate) naturally reduces the effective rate-of-change anyway.

### 3.5 Speed PID (Inner Motor Loop)

The speed PID converts the balance speed command to PWM. This loop handles motor deadzone automatically through integral accumulation.

| Parameter | Current | Recommended | Rationale |
|-----------|---------|-------------|-----------|
| **Kp** | 1.0 | **0.8** | Slightly less aggressive to reduce oscillation coupling |
| **Ki** | 3.0 | **5.0** | Faster integral ramp through 430-PWM deadzone. At 100 CPS error, integral reaches 430 in ~0.9s (was 1.4s). |
| **Kd** | 0.0 | **0.0** | Keep zero — D-term in speed loop fights the balance controller |
| **Integral limit** | 900/Ki = 180 | 900/Ki = **180** | Same formula, auto-adjusts |
| **Output range** | ±1000 permille | ±1000 | No change |

### 3.6 Encoder Speed Filter (CHANGE)

The current 0.7/0.3 IIR filter with 20ms window adds ~60ms effective lag. For a 710ms oscillation, this is 8.5% of a full cycle — significant.

**Recommended:** Reduce filter coefficient from 0.70 to 0.50:
```c
enc->speed_cps = (0.50f * enc->speed_cps) + (0.50f * inst_speed);
```

This reduces effective lag from ~60ms to ~40ms. The tradeoff is slightly noisier speed readings, but the speed PID integral smooths this out.

**Alternative (more aggressive):** Remove filter entirely and use raw 20ms window speed. This gives 20ms lag but noisy signal. Worth trying if 0.50 isn't enough.

---

## 4. Outer Velocity Loop (50 Hz) — NEW

### 4.1 Purpose

Without a velocity loop, the robot has no concept of "staying in place." The balance PID corrects tilt, but if the robot drifts forward at 0.5 m/s, it has no way to stop — the tilt is zero (it's balanced while moving). Eventually it hits a wall, or the drift creates a tilt offset that grows until it falls.

Run 5 demonstrated this: 17 seconds of perfect tilt control (±0.1°) with zero motor command, meaning the robot was slowly drifting on its wheels from gravity/floor-slope, accumulating an unrecoverable position.

### 4.2 Design

The velocity loop runs at 50 Hz (every 20ms, same as telemetry) and adjusts the tilt setpoint to control wheel velocity:

```
wheel_velocity = average(encoder1_speed, encoder2_speed)  // CPS
vel_error = vel_cmd - wheel_velocity                       // CPS (vel_cmd = 0 for station-keep)

theta_ref = Kp_vel * vel_error + Ki_vel * integral(vel_error * dt)
theta_ref = clamp(theta_ref, -5.0, +5.0)                  // degrees — safety limit
```

**Key insight:** To make the robot move forward, you tilt it forward. To make it stop, you tilt it backward. The velocity PI computes how much tilt is needed to achieve the desired velocity.

### 4.3 Gains

| Parameter | Value | Rationale |
|-----------|-------|-----------|
| **Kp_vel** | 0.005 deg/CPS | At 200 CPS drift, requests 1° tilt correction |
| **Ki_vel** | 0.002 deg/(CPS·s) | Slowly eliminates steady-state velocity error |
| **Output limit** | ±5° | Never request more than 5° tilt — beyond this, balance becomes precarious |
| **Integral limit** | ±3° | Prevents integral from dominating the setpoint |

### 4.4 Interaction with Balance Loop

The velocity loop output replaces `Balance_SetTrim()` as the tilt setpoint source:

```
theta_ref = velocity_loop_output + manual_trim
```

Manual trim (`BAL TRIM`) still works as a fixed offset for CG compensation. The velocity loop adds dynamic correction on top.

**Rate separation:** The inner loop runs at 250 Hz, outer at 50 Hz. The 5:1 ratio ensures the inner loop settles between outer loop updates. This is critical — if both loops run at the same rate, they fight each other.

---

## 5. Yaw Loop (50 Hz) — Phase 4

Not implemented in Phase 3. Design for Phase 4:

```
yaw_error = yaw_cmd - measured_yaw_rate     // deg/s
differential = Kp_yaw * yaw_error

motor1_speed = speed_cmd + differential/2
motor2_speed = speed_cmd - differential/2
```

Uses gyro X or Y axis (perpendicular to tilt axis) for yaw rate. Simple proportional control is sufficient since yaw is naturally stable (not an inverted pendulum).

---

## 6. Saturation and Failsafe Logic

### 6.1 Motor Command Saturation

Already implemented: PWM clamped to ±1000 permille in `Motor_SetOutput()`.

### 6.2 Slew-Rate Limiter (NEW)

Added to balance loop output (Section 3.4). Limits speed command rate-of-change to 15000 CPS/s (60 CPS per tick).

### 6.3 Integrator Anti-Windup

**Balance PID integral:** Clamped to ±200 CPS (reduced from 1000). Only corrects drift, not a primary actuator.

**Speed PID integral:** Clamped to 900/Ki. Standard anti-windup clamp in `PID_Update()`.

**Velocity loop integral:** Clamped to ±3°. Prevents runaway tilt setpoint.

### 6.4 Tilt-Angle Trip

Already implemented: `BALANCE_FALL_THRESHOLD = 35°`. When exceeded:
- Motors cut immediately (Speed_Stop on both)
- State → BAL_FALLEN
- UART message sent
- Requires explicit `BAL START` to re-arm

**Recommendation:** Add a softer "danger zone" at 25°:
```c
if (abs_err > 25.0f) {
    /* In danger zone — boost Kp by 50% for aggressive recovery */
    p_cmd *= 1.5f;
    /* Disable slew limiter — emergency response */
    use_slew = 0;
}
```

### 6.5 Sensor Timeout / Invalid-Data Trip (NEW)

Not currently implemented. Add:

```c
/* In IMU_Filter_Update: */
if (abs(gz) > 400.0f) {
    /* Gyro saturated — data unreliable at ±500 dps range */
    g_sensor_fault = 1;
}

/* In Balance_Tick: */
if (IMU_GetSensorFault()) {
    Balance_Stop(bc);
    UART_Send("ERR IMU_FAULT\r\n");
}
```

### 6.6 Undervoltage Motor Cutoff

Not currently implemented. The STM32F429I-DISC1 has no battery voltage ADC connected by default. **Defer to Phase 5** — add external voltage divider to an ADC pin if battery monitoring is needed. For now, the user monitors battery externally.

### 6.7 Command Timeout

Already implemented in safety module: 10-second timeout. During balance, `Safety_NotifyCommand()` is called every tick (refreshes timer). If balance stops updating (crash/hang), timeout triggers motor stop.

---

## 7. Control-Rate Targets

| Loop | Target Rate | Current | Implementation |
|------|------------|---------|----------------|
| IMU sampling | ≥380 Hz | 380 Hz (gyro ODR) | L3GD20 CTRL_REG1=0xAF |
| Encoder polling | ≥500 Hz | 1000 Hz | `ENCODER_POLL_MS=1` in main loop |
| Inner balance loop | 250 Hz | 250 Hz | `CONTROL_LOOP_MS=4` |
| Inner speed PID | 250 Hz | 250 Hz | Called from Balance_Tick |
| Outer velocity loop | 50 Hz | NEW (not yet) | Add 20ms timer in main loop |
| Telemetry streaming | 50 Hz | 50 Hz | `TELEMETRY_MS=20` |
| LCD display | 10 Hz | 10 Hz | 100ms update in main loop |
| Navigation commands | 10-30 Hz | N/A | Phase 4 (UART command rate) |

**Jitter requirement:** Inner loop must execute within 1ms of its 4ms deadline. Current implementation is timer-polled (`HAL_GetTick()` comparison) which has ≤1ms jitter from encoder polling. Acceptable.

---

## 8. Tuning Sequence

### Step 1: Verify IMU Alignment and Bias Calibration

```
IMU RECAL          # Hold robot still, upright
IMU READ           # Confirm tilt ≈ 0.0° ± 0.5°
```

Wait 30s, read again. Drift should be < 1.5° (0.04 deg/s × 30s = 1.2°). If external LSM303D is connected, drift should be < 0.1°.

### Step 2: Tune Inner Balance Loop (Robot Constrained)

Hold robot by hand or in a stand that allows free tilt but catches falls.

```
BAL GAINS 350000 0 15000       # Kp=350, Ki=0, Kd_rate=15
STREAM START 20                # 50Hz telemetry
BAL START
```

**Success criteria:** Oscillation amplitude decreasing or constant over 10s. If growing:
- Growing fast (doubles in <5s): Reduce Kp to 250
- Growing slowly (doubles in >10s): Increase Kd_rate to 20
- Not oscillating but drifting: Robot is barely responding — increase Kp to 500

### Step 3: Tune Free-Standing Balance

Release robot on flat surface.

```
BAL GAINS 350000 50000 15000   # Add Ki=50 for drift correction
BAL START
```

**Success criteria:** 30+ seconds upright, tilt RMS < 5°.

**If robot drifts in space** (stays balanced but walks away): Enable velocity loop (Step 4).

**If oscillations grow:** Increase Kd_rate in steps of 3 (15→18→21). If Kd_rate > 25 and still oscillating, reduce Kp by 50 and restart.

### Step 4: Add Velocity Loop and Re-Tune

Enable outer velocity loop at 50 Hz:
```
BAL VEL 5 2       # Kp_vel=0.005, Ki_vel=0.002 (×1000 encoding)
```

**Success criteria:** Robot stays within ±50cm of starting position over 30s.

**If balance becomes unstable after adding velocity loop:** The two loops are interacting. Reduce velocity Kp by 50% (to 0.0025). The outer loop must be much slower than the inner loop.

### Step 5: Nudge Recovery and Fall Detection

```
BAL START
# Nudge robot 5-10° by hand
# Should recover within 2 seconds
# Push past 35° → BAL FALLEN, motors cut
```

### Step 6: Add Yaw Loop and Turn-Rate Limits (Phase 4)

Defer until balance is rock-solid.

---

## 9. Data Logging Requirements

### 9.1 BAL Telemetry Frame (Current)

```
BAL,timestamp_ms,state,tilt_x100,setpoint_x100,motor1_speed_x100,motor2_speed_x100
```

### 9.2 Extended BAL Frame (Recommended)

Add fields for debugging control behavior:

```
BAL,timestamp_ms,state,tilt_x100,rate_x100,setpoint_x100,speed_cmd_x100,spd1_x100,spd2_x100,pwm1,pwm2
```

New fields:
- `rate_x100` — gyro rate in deg/s × 100 (D-term input)
- `speed_cmd_x100` — balance PID output before split to motors (diagnose slew limiter)
- `pwm1`, `pwm2` — actual PWM permille (diagnose deadzone)

### 9.3 Minimum Fields for Advancing to Navigation

Before Phase 4 (Drive and Steer) can begin, logs must show:

| Field | Requirement |
|-------|-------------|
| theta (tilt) | RMS < 3° over 60s |
| theta_dot (gyro rate) | Peak < 100 deg/s during steady balance |
| setpoint | Tracks velocity loop output, stays within ±5° |
| speed_cmd | Slew-limited, no discontinuities > 60 CPS/tick |
| encoder speed (both) | Tracks speed_cmd within 200 CPS |
| PWM (both) | No sustained saturation (±1000) for > 0.5s |
| loop period | Mean 4.0ms, max 5.0ms, no missed ticks |
| battery voltage | > minimum (once ADC is connected) |
| trip flags | Zero faults during 60s balance |

---

## 10. Implementation Plan

### 10.1 Changes to Existing Files

| File | Change | Risk |
|------|--------|------|
| `balance_controller.h` | Add slew limiter field, velocity loop struct, remove deadband, new gains | Medium — gains change behavior |
| `balance_controller.c` | Add slew limiter in Balance_Tick, remove deadband, update gain defaults | Medium |
| `encoder.c` | Change IIR filter from 0.70/0.30 to 0.50/0.50 | Low — reduces lag |
| `main.c` | Add 50Hz velocity loop tick, extended BAL telemetry | Low — additive |
| `board_config.h` | Add velocity loop defaults | Low — constants only |

### 10.2 New Code

| Component | Lines (est.) | Description |
|-----------|-------------|-------------|
| `velocity_controller` | ~80 | PI loop on wheel velocity → theta_ref. Can live inside balance_controller.c as a sub-struct. |
| Slew-rate limiter | ~10 | Inline in Balance_Tick |
| Extended telemetry | ~15 | Additional fields in publish_balance_telemetry |

### 10.3 What NOT to Change

- **PID_Update algorithm** — working correctly, no need to modify
- **Motor_SetOutput** — PWM clamping is correct
- **Safety module** — balance mode bypass is correct
- **IMU filter** — complementary filter is adequate
- **LCD display** — informational only, no control impact

### 10.4 Implementation Order

1. Remove deadband (1 line change, immediate improvement)
2. Add slew-rate limiter (10 lines, prevents violent reversals)
3. Adjust encoder filter (1 line, reduces lag)
4. Update balance gains (constants only)
5. Add velocity loop (new struct + 50Hz tick in main)
6. Extend telemetry (additive, no risk)
7. Tune on hardware (iterative, per Section 8)

---

## 11. Migration Path to LQR (Future)

The cascaded PID architecture supports clean migration to LQR once a system model is identified:

1. **System identification**: Use step-response data from balance runs to fit a linear model: `x_dot = Ax + Bu` where state `x = [theta, theta_dot, x_wheel, x_dot_wheel]`
2. **LQR design**: Compute gain matrix `K` using MATLAB/Python `scipy.linalg.solve_continuous_are()`
3. **Drop-in replacement**: Replace `Balance_Tick` PID computation with `speed_cmd = -K * [tilt_err; gyro_rate; wheel_pos; wheel_vel]`. The speed PID inner loop, motor driver, encoder, and safety module remain unchanged.
4. **No hardware changes needed**.

LQR is recommended if PID tuning hits a wall (can't simultaneously achieve low oscillation and fast recovery). The current 1.41 Hz oscillation with growing amplitude suggests the system may benefit from full-state feedback that PID cannot provide — PID treats each state variable independently, while LQR optimally balances all four states simultaneously.

---

## Appendix A: Gain Encoding Convention

All UART gain commands use integer encoding to avoid float parsing on the MCU:

| Parameter | UART encoding | Real value |
|-----------|--------------|------------|
| Kp | × 1000 | `BAL GAINS 350000` → Kp=350 |
| Ki | × 1000 | `BAL GAINS 350000 50000` → Ki=50 |
| Kd_rate | × 1000 | `BAL GAINS 350000 50000 15000` → Kd=15 |
| Trim | × 100 | `BAL TRIM -150` → -1.5° |
| Vel Kp | × 1000 | Future: `BAL VEL 5` → 0.005 |
| Vel Ki | × 1000 | Future: `BAL VEL 5 2` → 0.002 |

## Appendix B: Balance Run Data Summary

| Run | Duration | Gains | Peak Tilt | Notes |
|-----|----------|-------|-----------|-------|
| 1 | 35.0s | Kp=200, Kd=20 (direct PWM) | ±9° | Original direct PWM approach |
| 2 | 20.0s | Kp=200, Kd=20 (direct PWM) | ±32° | Growing oscillations |
| 3 | 10.6s | Unknown | ±33° | Fast divergence |
| 4 | 10.2s | Unknown | ±34° | Fast divergence |
| 5 | 20.2s | Cascaded, Kp=500, Kd=5 | ±34° | 17s perfect then sudden fall |
| 6 | 3.1s | Unknown | ±1° | Short test |
| 7 | 25.9s | Cascaded, Kp=500, Kd=5 | ±35° | Best cascaded, growing oscillations |
| 8 | 5.1s | Cascaded, Kp=500, Kd=12 | ±34° | Short, immediate oscillation |
