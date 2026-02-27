# Feature Landscape: Self-Balancing Two-Wheeler Robot

**Domain:** Two-wheeled inverted pendulum robot with remote control
**Platform:** STM32F429I-DISC1, existing dual-motor controller codebase
**Researched:** 2026-03-01
**Confidence:** HIGH for control architecture; MEDIUM for specific IMU details; LOW for some advanced features

---

## Context: What Already Exists

The existing codebase is not starting from zero. The following are fully implemented and working:

| Existing Capability | Relevance to Balance |
|---------------------|----------------------|
| PI speed control loop (250 Hz) | Balance loop drives this as inner plant |
| PD position control cascading through speed | Pattern for cascade; balance replaces position outer loop |
| Quadrature encoder feedback (700 CPR) | Odometry for drift correction (velocity outer loop) |
| Sync controller with coupling PID | Differential steering built on top of this |
| UART text protocol (115200) | Remote control commands already have a channel |
| Real-time telemetry at 50 Hz | Balance telemetry follows same pattern |
| Safety bounds and parameter validation | Fall detection can extend this |
| Auto-tune pipeline | Can be extended for balance PID gains |

The feature work is **additive** to this base. The biggest new system is the IMU + balance control loop. Everything else plugs into existing infrastructure.

---

## Table Stakes

Features the robot *must have* or it fundamentally does not work. Missing any one of these means the project fails.

### 1. IMU Tilt Angle Estimation

**Why expected:** Without a valid, low-noise tilt angle signal, there is nothing for the balance PID to act on. This is the single most critical feature.

**What it requires:**
- Initialize the on-board L3GD20 gyroscope via SPI5 (the F429-DISC1 uses SPI, not I2C, for L3GD20)
- Initialize the on-board LSM303DLHC accelerometer via I2C3
- Complementary filter: `angle = alpha * (angle + gyro_rate * dt) + (1 - alpha) * accel_angle`
  - alpha typically 0.98 (trust gyro short-term, accel long-term)
  - Runs at control loop rate (250 Hz minimum)
- Gyroscope bias calibration on startup (average N samples while stationary, subtract offset)
- Output: `float tilt_angle_deg` updated every control tick

**Complexity:** High — driver bring-up is non-trivial; calibration and filter tuning require iteration
**Confidence in approach:** HIGH (complementary filter is universal, well-understood)

**Notes:**
- The L3GD20 on the F429-DISC1 is connected via SPI5 (PE2 SCK, PE3 MISO, PE4 MOSI, PC1 CS). This is distinct from MPU6050 I2C patterns seen in most hobbyist examples.
- The LSM303DLHC is on I2C3 (PA8 SCL, PC9 SDA on the Discovery board).
- Madgwick or Kalman filters are superior to complementary filter but not necessary for v1. Complementary filter achieves adequate performance at far lower implementation complexity.
- Accelerometer alone is noisy at high frequency. Gyroscope alone drifts over time. The complementary filter is the minimum viable fusion.

---

### 2. Balance PID Control Loop

**Why expected:** This is the core feature — the robot cannot stand without it.

**What it requires:**
- Single PID controller: `tilt_error = tilt_angle - balance_setpoint`
- Output: symmetric motor speed command (both motors same speed, same direction)
- Runs at control loop rate (250 Hz), feeding into the existing speed controller
- Balance setpoint starts as 0.0 degrees (upright), adjustable for CoG offset

**Cascade structure:**
```
tilt_error
    → Balance PID
        → speed_setpoint (counts/sec, same for both motors)
            → Speed PI [existing]
                → PWM duty [existing]
```

**Complexity:** Medium — PID structure exists (`pid_controller.c`), integration is the work
**Confidence:** HIGH (identical cascade pattern to existing position → speed cascade)

**Notes:**
- The balance PID replaces the position controller as the outermost loop.
- The existing `PID_Init`, `PID_Update`, `PID_Reset` functions in `pid_controller.c` are directly reusable.
- Starting gains: Kp ~20-40, Ki ~0.0, Kd ~0.5-2.0 (tilt in degrees, output in CPS). These are initial values for manual tuning; autotune can refine later.
- The balance loop MUST NOT be slower than 250 Hz. At 100 Hz, phase margin degrades and instability is likely.

---

### 3. Balance Point Calibration (Zero Angle Trim)

**Why expected:** The physical center of gravity of the assembled robot is never exactly at the geometric vertical. The balance setpoint (the angle the robot tries to hold) must be adjustable.

**What it requires:**
- UART command: `BAL TRIM <float_degrees>` — adjusts the balance setpoint
- Startup default: 0.0 degrees (refined after physical assembly)
- Persistent trim is nice-to-have; non-persistent (RAM only) is sufficient for v1

**Complexity:** Low — one float variable, one command handler
**Confidence:** HIGH

**Notes:**
- Without this, the robot will drift forward or backward depending on where the body's CoG sits relative to the wheel axle.
- A common failure mode: builder assumes zero angle = vertical, but the robot constantly rolls one direction. This is CoG offset, fixed by trim.

---

### 4. Fall Detection and Motor Kill

**Why expected:** Without fall detection, a tipped robot spins its wheels at full speed on the floor, draining the battery and potentially damaging the motors.

**What it requires:**
- Threshold: if `|tilt_angle| > FALL_THRESHOLD_DEG` (typically 30-45 degrees), declare fall
- Action: immediately stop all motors (`Motor_SetPWM(0)` for both), set mode to IDLE
- UART notification: `ERR FALL DETECTED`
- Recovery: explicit re-arm command required before re-enabling balance mode

**Complexity:** Low — threshold check + motor stop
**Confidence:** HIGH

**Notes:**
- The threshold depends on the chassis geometry. A tall narrow robot may fall at 25 degrees. A short wide robot may tolerate 45 degrees. The threshold should be a configurable parameter.
- Recovery policy matters: auto-restart after fall is dangerous and should NOT be implemented in v1.

---

### 5. Balance Mode State Machine

**Why expected:** The robot needs to safely transition between idle, balance, drive, and fallen states. Without a state machine, enabling balance mid-tilt causes motor spikes.

**What it requires:**
- States: `BAL_IDLE`, `BAL_ARMING`, `BAL_ACTIVE`, `BAL_FALLEN`
- ARMING state: brief period (500ms) to confirm robot is near vertical before engaging balance control
- Transition guard: refuse to arm if `|tilt_angle| > ARM_THRESHOLD_DEG` (typically 15 degrees)
- UART commands: `BAL START`, `BAL STOP`

**Complexity:** Low-Medium — straightforward FSM
**Confidence:** HIGH

---

### 6. Balance Telemetry

**Why expected:** Without real-time tilt angle data streamed over UART, there is no way to tune the balance PID. The robot cannot be debugged blind.

**What it requires:**
- Telemetry frame extending existing TEL format:
  `BAL,<timestamp_ms>,<tilt_angle_x100>,<bal_setpoint_x100>,<pid_output_x100>,<state>\r\n`
- Emitted at 50 Hz (same as existing telemetry rate)
- Host `protocol.py` parser extended to handle BAL frame

**Complexity:** Low — existing telemetry infrastructure handles formatting
**Confidence:** HIGH

---

### 7. Directional Driving While Balanced

**Why expected:** A robot that only stands still is not useful. Forward/backward motion is the primary use case for remote control.

**Mechanism:** Tilt setpoint offset method (standard approach)
- To drive forward: increase balance setpoint by +delta_degrees (robot leans forward, wheels chase CoG)
- To drive backward: decrease balance setpoint by -delta_degrees
- The balance PID corrects to the new setpoint, causing forward/backward motion

**What it requires:**
- Drive speed command: `BAL DRIVE <speed>` where speed is -100 to +100 (percentage)
- Maps speed percentage to tilt setpoint offset (e.g., 100% = ±3.0 degrees tilt offset)
- Maximum offset clamped to prevent the robot from tipping out of balance range

**Complexity:** Low — one additional variable added to balance setpoint
**Confidence:** HIGH (this is the universal mechanism for self-balancing robot locomotion)

---

### 8. Differential Steering (Turn Left / Turn Right)

**Why expected:** A robot that can only drive straight is not useful for remote control.

**Mechanism:** Differential speed offset
- Balance PID output = `base_speed` (same for both motors)
- Steering command adds `turn_offset` to one motor, subtracts from the other
- `motor1_speed = base_speed + turn_offset`
- `motor2_speed = base_speed - turn_offset`

**What it requires:**
- UART command: `BAL TURN <value>` where value is -100 to +100
- Turn offset scaled to appropriate CPS value
- Combined with drive: both drive setpoint offset AND turn offset active simultaneously

**Complexity:** Low — arithmetic on top of balance output
**Confidence:** HIGH

---

### 9. Serial Remote Control Commands

**Why expected:** The v1 remote control interface is serial (wired USB/UART). This is stated in PROJECT.md. Without it, the robot has no user interface.

**Required commands:**
| Command | Action |
|---------|--------|
| `BAL START` | Arm and start balance mode |
| `BAL STOP` | Disable balance, idle motors |
| `BAL DRIVE <-100..100>` | Set forward/backward drive speed |
| `BAL TURN <-100..100>` | Set left/right turn rate |
| `BAL TRIM <degrees>` | Set balance point offset |
| `BAL GAINS <kp> <ki> <kd>` | Set balance PID gains |
| `BAL STATUS` | Query current state and tilt angle |

**Complexity:** Low — UART parser extension following existing `uart_protocol.c` pattern
**Confidence:** HIGH

---

## Differentiators

Features that make this robot more capable or easier to work with. Not required for the robot to stand and drive, but add real value.

### A. Velocity Drift Correction (Outer Speed Loop)

**What:** An additional outer loop that reads encoder-derived velocity (already available) and slowly adjusts the balance setpoint to keep the robot from drifting.

**How:** Without this, the balance PID alone causes the robot to slowly drift in one direction as any tiny bias accumulates in the integrator. An outer velocity loop corrects this by nudging the balance setpoint to bring velocity toward zero (or toward a commanded speed).

**Cascade structure:**
```
velocity_error
    → Velocity PD (slow, ~10-20 Hz)
        → tilt_setpoint_correction
            → Balance PID (250 Hz)
                → speed_setpoint
                    → Speed PI [existing]
```

**Value:** The difference between a robot that drifts into a wall after 5 seconds and one that holds position for minutes.
**Complexity:** Medium — requires tuning a second PID, interactions with drive commands need care
**Confidence:** HIGH (this is the standard approach in academic literature — see cascaded PID papers)

**Note:** This is the most important differentiator and likely belongs in v1 if balance proves stable. Without it, the robot drifts. Recommend implementing in v1 Phase 2 after basic balance works.

---

### B. Auto-Tune Extension for Balance PID

**What:** Extend the existing `agents/orchestrator.py` autotune pipeline to include balance PID gains.

**Value:** The balance PID is harder to tune manually than speed/position PIDs because the robot can fall during tuning. Automated tuning reduces this risk.

**Complexity:** High — requires a safe tuning mode (small perturbations, fall detection active), new system identification approach for the inverted pendulum plant
**Confidence:** MEDIUM (the existing pipeline structure supports this, but balance system ID is harder than motor system ID)

---

### C. PID Gain Tuning via UART (Live Adjustment)

**What:** Adjust balance PID gains without reflashing. Already works for speed/position via `CTRL <motor> GAINS <kp> <ki> <kd>`.

**Value:** Manual tuning of the balance loop requires many iterations. Being able to change gains over serial without reflash dramatically reduces iteration time.
**Complexity:** Low — `BAL GAINS <kp> <ki> <kd>` command, same pattern as existing CTRL GAINS
**Confidence:** HIGH

**Note:** This should arguably be table stakes for a first firmware bring-up. Include early.

---

### D. Balance Telemetry Extension in Web Dashboard

**What:** Extend the existing FastAPI + WebSocket dashboard to display real-time tilt angle and balance PID state.

**Value:** Visual feedback dramatically accelerates balance tuning versus reading raw serial output.
**Complexity:** Low — new BAL frame in `protocol.py`, new chart panel in dashboard
**Confidence:** HIGH

---

### E. Gyroscope Bias Re-Calibration Command

**What:** UART command `BAL CALIBRATE` that temporarily stops motors, averages gyro readings for 2 seconds, and updates the bias offset.

**Value:** Gyroscope bias drifts with temperature. The ability to re-calibrate without reflash extends usable session length.
**Complexity:** Low-Medium — requires brief motor stop, state machine integration
**Confidence:** HIGH

---

### F. Battery Voltage Monitoring

**What:** Read battery voltage via ADC and stream in telemetry. Alert when voltage drops below threshold.

**Value:** Balance performance degrades as battery voltage drops. Knowing battery state prevents unexpected falls due to weak motors.
**Complexity:** Medium — requires ADC channel setup, voltage divider on hardware
**Confidence:** MEDIUM (depends on whether a voltage divider is wired to an ADC pin — not guaranteed in current hardware)

---

## Anti-Features

Features to explicitly NOT build in v1. These are common overscoping mistakes in self-balancing robot projects.

### X1. Obstacle Avoidance / Distance Sensors

**Why avoid:** Adds ultrasonic or IR sensors, interrupt handling, emergency stop logic, and software complexity. The robot cannot navigate until it can first stand still and drive straight. Do not add sensors before the base behavior is proven.
**What to do instead:** Get stable balance and basic remote driving working. Obstacle avoidance is a second milestone.

---

### X2. Wireless Communication (Bluetooth / WiFi)

**Why avoid:** PROJECT.md explicitly defers this to a future milestone. Wired serial (USB/UART) is sufficient for v1 remote control. Adding HC-05, ESP32, or WiFi module before balance is proven adds hardware complexity and failure modes.
**What to do instead:** All remote control via existing USART1 connection.

---

### X3. Mobile App or Web Remote Control Interface

**Why avoid:** The host already has a serial link and dashboard. Building a dedicated app is substantial work that adds nothing to the core robot function.
**What to do instead:** A simple Python script with keyboard input (`host/remote_control.py`) that sends `BAL DRIVE` and `BAL TURN` commands. Takes one session to write.

---

### X4. Autonomous Path Following / Navigation

**Why avoid:** Requires reliable localization, mapping, and path planning — none of which exist. Navigation is milestone 3+ (RPi + LiDAR).
**What to do instead:** Remote-controlled driving only.

---

### X5. Swing-Up (Inverted Pendulum Recovery from Lying Down)

**Why avoid:** Swing-up from horizontal to vertical is a separate control problem (energy pumping) that is 10x harder to implement than balance. Self-balancing robots are started by hand in the upright position.
**What to do instead:** The ARMING state (see table stakes #5) requires the operator to hold the robot upright before enabling balance. This is standard practice.

---

### X6. Speed / Position Control of Body (Absolute Positioning)

**Why avoid:** In balance mode, the existing position controller cannot be used directly. The robot's body position in the room is not known without localization. Trying to use the encoder-based position controller for absolute positioning while balancing leads to instability because the balance setpoint and position setpoint fight each other.
**What to do instead:** Drive by setpoint offset (table stakes #7) controls motion. Encoder odometry can be used for relative drift correction (differentiator A) but not absolute positioning.

---

### X7. Sync Controller in Balance Mode

**Why avoid:** The existing sync controller uses the speed controller API to synchronize motor speeds. In balance mode, differential speed is how steering works — tight coupling (sync) fights the steering mechanism.
**What to do instead:** Balance loop drives both motors independently with arithmetic offset for steering. The sync controller is bypassed in BAL mode.

---

### X8. Complex IMU Sensor Fusion (Kalman, Madgwick, EKF)

**Why avoid:** A properly tuned complementary filter gives angle accuracy of ±0.5-1.0 degrees, which is sufficient for balance. Kalman and Madgwick filters offer marginal improvement in accuracy but significant implementation complexity and more failure modes.
**What to do instead:** Complementary filter with alpha = 0.98. Revisit only if balance proves unstable due to sensor noise specifically.

---

## Feature Dependencies

```
IMU Tilt Estimation (1)
    |
    +---> Balance PID (2) ─────────────────> Speed PI [existing]
              |
              +---> Balance Point Calibration (3)
              |
              +---> Fall Detection (4)
              |
              +---> State Machine (5)
              |
              +---> Telemetry (6)
              |
              +---> Drive Commands (7)
              |         |
              |         +---> Steering (8)
              |
              +---> Serial Remote Control (9) ──(wraps 7 + 8)

Velocity Drift Correction (A) ──> requires (2) stable first
Auto-Tune Extension (B) ──> requires (2) working, (A) optional
```

**Critical path:** 1 → 2 → 5 → 4 → 6 → 7 → 8 → 9

Feature 1 (IMU) blocks everything. Feature 2 (balance PID) must be stable before adding driving. Fall detection (4) and the state machine (5) are safety requirements that must exist before the robot is left running unattended.

---

## MVP Recommendation

### Phase 1: Stand Still (Core Balance)
1. IMU driver bring-up (L3GD20 + LSM303DLHC)
2. Complementary filter, gyro calibration
3. Balance PID loop
4. Fall detection + motor kill
5. Balance state machine (IDLE / ARMING / ACTIVE / FALLEN)
6. Balance telemetry (BAL frame)
7. Balance point trim command
8. PID gain adjustment via UART (critical for tuning iteration speed)

**Exit criterion:** Robot stands upright for at least 30 seconds without falling.

### Phase 2: Drive and Steer
1. Tilt setpoint offset for forward/backward
2. Differential speed offset for steering
3. Full BAL DRIVE / BAL TURN command set
4. Velocity drift correction (outer encoder loop)
5. Simple host remote control script

**Exit criterion:** Robot can be driven in a figure-8 from serial terminal.

### Phase 3: Tuning and Polish
1. Dashboard BAL panel (tilt angle chart, state indicator)
2. Gyro re-calibration command
3. Auto-tune extension for balance PID (if time permits)

---

## Sources

- [Control Strategies for Two-Wheeled Self-Balancing Robotic Systems — MDPI 2025](https://www.mdpi.com/2218-6581/14/8/101)
- [Cascaded PID for balancing robot — ResearchGate](https://www.researchgate.net/publication/304294162_Movement_control_of_two_wheels_balancing_robot_using_cascaded_PID_controller)
- [Tilt set-point correction system — IEEE](https://ieeexplore.ieee.org/document/7337031/)
- [STM32 Self-Balancing Robot — Mealy project on GitHub](https://github.com/bytecod3/Mealy)
- [Self-Balancing Robot with Bluetooth — MDPI Electronics 2024](https://www.mdpi.com/2673-4052/6/3/42)
- [L3GD20 and LSM303DLHC HAL Drivers — GitHub g0mb4](https://github.com/g0mb4/L3GD20-and-LSM303DLHC-HAL-drivers)
- [Fresh look at self-balancing robot algorithm — Husarion Medium](https://medium.com/husarion-blog/fresh-look-at-self-balancing-robot-algorithm-d50d41711d58)
- [Complementary Filter vs Kalman — robottini](https://robottini.altervista.org/kalman-filter-vs-complementary-filter)
- [Cornell ECE4760 Self-Balancing Robot Project](https://people.ece.cornell.edu/land/courses/ece4760/FinalProjects/f2015/dc686_nn233_hz263/final_project_webpage_v2/dc686_nn233_hz263/index.html)
- [Design and Implementation — STM32 Balancing Robot, IEEE 2024](https://ieeexplore.ieee.org/document/10810144/)
