# Architecture Patterns: Self-Balancing Two-Wheeler Integration

**Domain:** Self-balancing two-wheeled robot (inverted pendulum) with existing dual-motor cascade controller
**Researched:** 2026-03-01
**Overall confidence:** HIGH (existing code verified by read; hardware interface verified against board header; control patterns verified against multiple IEEE/community sources)

---

## Existing System Snapshot

Before describing the new architecture, the existing system is documented here as the integration baseline.

### Current Control Hierarchy (as implemented)

```
UART command
    |
    v
uart_protocol.c  (text parser)
    |
    +-- MODE_SPEED    --> Speed_Tick()     [PI on speed error -> PWM]
    |
    +-- MODE_POSITION --> Position_Tick()  [PD on pos error -> speed setpoint -> Speed_Tick()]
    |
    +-- MODE_OPEN_LOOP --> Motor_SetOutput() directly
    |
    +-- SYNC_* mode    --> Sync_Tick()     [coupling PID trims M2 speed target]
```

### Current Main Loop (250 Hz, super-loop, no RTOS)

```
while(1) {
    Encoder_Poll()           // every iteration (~1 kHz effective)
    if 4 ms elapsed:
        Sync_Tick()          // adjust targets
        Speed_Tick() / Position_Tick()  // per-motor control
        Safety_Tick()
    if 20 ms elapsed:
        Telemetry publish
    UART_PollRx()
}
```

Control rates: encoder poll ~1 kHz, control 250 Hz, telemetry 50 Hz.

---

## Recommended Architecture: Balance Outer Loop

### Top-Level Design Decision

**Balance control sits ABOVE the existing speed loop, not the position loop.**

The balance controller's output is a speed setpoint (in counts/sec) fed into `Speed_SetTarget()`. The existing speed PI loop then closes that inner loop to the motors. The existing position loop is **suspended** when balance mode is active — balance and position are mutually exclusive operational modes.

This is the dominant pattern in the self-balancing robot literature (cascade: balance angle → speed → PWM) and is the correct integration point for the following reasons:

1. The speed loop already exists, is tuned, and is correct. Reusing it avoids double-work.
2. The position loop (outer to speed) would conflict structurally — balance control needs to command speed directly to recover from tilt; it cannot wait for position-loop dynamics.
3. Speed setpoint as balance output is physically meaningful: leaning forward commands positive wheel speed, which moves the wheel under the center of mass.

### New Mode

A new `MODE_BALANCE` is added to `ControlMode` in `main.c`. When active:
- Balance controller runs at every 250 Hz control tick.
- Balance controller calls `Speed_SetTarget(&g_speed[m], balance_output)` for both motors.
- `Speed_Tick()` follows immediately (already in the loop for `MODE_SPEED`).
- Position controller is inactive.

---

## Component Boundaries

### New Components to Add

| Component | File(s) | Responsibility |
|-----------|---------|----------------|
| IMU Driver (L3GD20) | `imu_l3gd20.c/.h` | SPI5 read of X/Y/Z angular rate; initialization at desired ODR (e.g. 200 Hz); convert raw to deg/s |
| IMU Driver (LSM303DLHC) | `imu_lsm303.c/.h` | I2C3 read of X/Y/Z acceleration; initialization; convert raw to g |
| IMU Fusion Filter | `imu_filter.c/.h` | Complementary filter fusing gyro + accel into tilt angle estimate; exposes `float IMU_GetTiltDeg(void)` |
| Balance Controller | `balance_controller.c/.h` | PID on tilt angle error; outputs speed setpoint (cps) for both motors; holds `BalanceController` struct |

### Existing Components — Role in Balance Mode

| Component | Role | Changes Needed |
|-----------|------|----------------|
| `speed_controller.c` | Inner loop, unchanged | None — it is driven by balance output |
| `position_controller.c` | Inactive in balance mode | None — just not called |
| `sync_controller.c` | Optional: enforce equal speed during balance | May be called alongside balance tick |
| `motor_driver.c` | Output stage, unchanged | None |
| `pid_controller.c` | Reused by balance controller | None |
| `main.c` | Orchestrator | Add `MODE_BALANCE`, IMU init, balance tick |

---

## Data Flow

```
Hardware                   Firmware
--------                   --------

L3GD20 (SPI5)
  PF7 SCK, PF8 MISO        IMU_L3GD20_Read()
  PF9 MOSI, PC1 CS    -->  raw_gyro_xyz (raw int16)
  200 Hz ODR               --> deg/s conversion
                            |
                            |  (every 4 ms, 250 Hz)
                            v
LSM303DLHC (I2C3)          IMU_LSM303_Read()
  PA8 SCL, PC9 SDA    -->  raw_accel_xyz (raw int16)
  100/400 Hz ODR           --> g conversion
                            |
                            v
                           IMU_Filter_Update(gyro_y_dps, accel_x_g, accel_z_g, dt)
                            |
                            v
                           tilt_deg  (float, degrees from vertical)
                            |
                            v
                           Balance_Tick(&g_balance, tilt_deg, dt)
                            |    [PID: error = tilt_deg - setpoint_deg]
                            |    [output = speed_setpoint_cps]
                            |
                            v
                    Speed_SetTarget(&g_speed[0], speed_setpoint_cps)
                    Speed_SetTarget(&g_speed[1], speed_setpoint_cps)
                            |
                            v
                    Speed_Tick(&g_speed[0], dt)   --> Motor_SetOutput(&g_motor[0], pwm)
                    Speed_Tick(&g_speed[1], dt)   --> Motor_SetOutput(&g_motor[1], pwm)
                            |
                            v
                    DBH-12V drivers --> Motor 1, Motor 2
```

### Axis Convention

The robot leans forward/backward along one horizontal axis. For the STM32F429I-DISC1 mounted on the robot chassis:
- Tilt angle is derived from: `atan2(accel_x, accel_z)` (verify axis orientation during IMU driver bring-up)
- Gyroscope Y-axis rate integrates to track tilt (verify axis orientation during bring-up)
- Axis mapping must be validated physically — document the verified convention in `imu_filter.h`

---

## IMU Hardware Details (Verified from Board Header)

### L3GD20 — Gyroscope

| Property | Value |
|----------|-------|
| Interface | SPI5 (blocking HAL, `HAL_SPI_TransmitReceive`) |
| SCK | PF7 (AF5) |
| MISO | PF8 (AF5) |
| MOSI | PF9 (AF5) |
| CS | PC1 (GPIO output) |
| INT1 | PA1 (optional EXTI) |
| INT2 | PA2 (optional EXTI) |
| HAL SPI driver | `stm32f4xx_hal_spi.c` — already in Drivers |
| ODR options | 95, 190, 380, 760 Hz |
| Recommended ODR | 190 Hz (exceeds 250 Hz control loop requirement with margin) |
| Full scale | 500 dps recommended for balance (sufficient range, good resolution) |
| Read protocol | Set bit 7 for read, bit 6 for multi-byte; send address byte then dummy bytes |

### LSM303DLHC — Accelerometer

| Property | Value |
|----------|-------|
| Interface | I2C3 (blocking HAL, `HAL_I2C_Mem_Read`) |
| SCL | PA8 (AF4, I2C3) |
| SDA | PC9 (AF4, I2C3) |
| I2C address | 0x32 (accelerometer, 7-bit: 0x19) |
| HAL I2C driver | `stm32f4xx_hal_i2c.c` — already in Drivers |
| ODR options | 1, 10, 25, 50, 100, 200, 400, 1344 Hz |
| Recommended ODR | 200 Hz (matches gyro) |
| Full scale | ±2g (sufficient for tilt measurement, best resolution) |
| Read protocol | Set MSB of sub-address for auto-increment multi-byte read |

**Important pin conflict check:** I2C3 uses PA8 (SCL) and PC9 (SDA). PA8 conflicts with nothing in current motor assignments (PA5, PA7 are Motor 1 DIR). PC9 conflicts with nothing (PC4, PC5 are Motor 1 encoder). I2C3 is safe. SPI5 uses PF7/PF8/PF9 — these are in port F, no conflicts with any motor pins.

**Note:** The HAL `stm32f4xx_hal_spi.c` and `stm32f4xx_hal_i2c.c` files are already present in the project Drivers. They are not linked in the Makefile yet — the Makefile must be updated to include them.

---

## IMU Fusion Filter Design

### Recommended Filter: Complementary

**Rationale:** For a self-balancing robot, the complementary filter is the correct choice over Kalman or Madgwick. Reasons:

1. **Simplicity and reliability:** Single parameter (alpha), deterministic, no matrix operations, no risk of numerical issues.
2. **Sufficient accuracy:** Academic comparisons show complementary filter error is within 0.4° of Kalman on average — well within the balance controller's tolerance.
3. **Bare metal fit:** No dynamic memory, no RTOS, 3 multiplications per update cycle. Runs comfortably in the 250 Hz control tick.
4. **Madgwick/Mahony not needed:** Those algorithms shine for 3D orientation in 6-DOF. Balance only needs pitch (1 DOF).

### Filter Formula

```
angle_gyro = prev_angle + gyro_y_dps * dt
angle_accel = atan2f(accel_x, accel_z) * (180.0f / M_PI)
angle_filtered = alpha * angle_gyro + (1.0f - alpha) * angle_accel
```

Where `alpha` is typically 0.95–0.98 (tune empirically; start at 0.98).

### Struct Definition

```c
typedef struct {
    float alpha;         /* Filter coefficient 0..1 */
    float angle_deg;     /* Current filtered angle */
    float gyro_bias_dps; /* Gyro zero-rate offset (calibrated at boot) */
} IMUFilter;
```

### Gyro Bias Calibration

At boot, before balance mode engages, sample the gyro for ~500 ms while stationary and compute average Y-axis rate. This is the bias. Subtract it every update.

```c
void IMU_Filter_Calibrate(IMUFilter *f, uint32_t duration_ms);
```

This is critical — uncalibrated gyro bias causes the angle estimate to drift visibly within seconds, making balance impossible.

---

## Balance Controller Design

### Struct

```c
typedef struct {
    PIDController pid;       /* Reuse existing PIDController */
    float setpoint_deg;      /* Balance setpoint (trim angle, ~0.0f) */
    float max_speed_cps;     /* Speed clamp (e.g. 2000 cps) */
    uint8_t active;
} BalanceController;
```

### Tick

```c
void Balance_Tick(BalanceController *bc, float tilt_deg, float dt)
{
    float error, speed_cmd;
    if (!bc->active) return;
    error = tilt_deg - bc->setpoint_deg;
    speed_cmd = PID_Update(&bc->pid, error, dt);
    /* speed_cmd is the speed setpoint for both motors */
    /* caller applies this to Speed_SetTarget */
}
```

### Gains Tuning Order

Balance PID is typically tuned in this order:
1. Kp first: increase until robot just barely balances but oscillates slowly.
2. Kd second: damp oscillations.
3. Ki last and small: compensate for mechanical offset from true vertical (motor asymmetry, CoG offset).

Expected gain ranges for this class of robot (MEDIUM confidence — requires empirical tuning):
- Kp: 5–20 (maps degree error to cps)
- Ki: 0–2
- Kd: 0.5–5

### Setpoint Trim

The balance setpoint (target angle) is the angle at which the robot is in equilibrium. This is rarely exactly 0°. Expose a UART command `BALANCE TRIM <angle_x100>` to adjust it at runtime. A velocity feedback loop can also auto-adjust the trim to prevent slow drift (see Anti-Patterns).

---

## Interrupt / Timer Architecture (No RTOS)

The existing super-loop approach is retained and extended. No timer interrupts for the control loop — the `HAL_GetTick()` polling gates work correctly.

### IMU Read Timing

IMU reads (blocking SPI/I2C calls) happen inside the 250 Hz control tick, before the filter and balance controller run:

```
[Every 4 ms tick]
1. IMU_L3GD20_Read()       ~10–50 us (SPI, 8 bytes at 10 MHz = ~6 us + overhead)
2. IMU_LSM303_Read()       ~50–200 us (I2C at 400 kHz, 6 bytes = ~150 us)
3. IMU_Filter_Update()     ~5 us (3 multiplications, 1 atan2)
4. Balance_Tick()          ~5 us (PID)
5. Speed_Tick() x2         ~10 us
6. Safety_Tick() x2        ~10 us
```

Total additional time per 250 Hz tick: ~300 us worst case. The 4 ms tick budget is 4000 us. This is very safe.

**Decision: blocking I2C/SPI is acceptable** for this application. The bus transactions are short and deterministic. DMA would add complexity with no benefit at 250 Hz.

### SysTick

SysTick is already configured by HAL at 1 ms (`HAL_IncTick()` in `SysTick_Handler`). No changes needed.

### Optional: EXTI for IMU Data-Ready

The L3GD20 exposes INT2 on PA2. This interrupt could be used to signal when new gyro data is available, avoiding polling. This is an optional optimization — polling the IMU at the same rate as the control tick is simpler and works fine. Mark this as a post-MVP enhancement.

---

## Mode System Extension

### Updated ControlMode Enum

```c
typedef enum {
    MODE_IDLE = 0,
    MODE_SPEED,
    MODE_POSITION,
    MODE_OPEN_LOOP,
    MODE_BALANCE       /* NEW: IMU-driven self-balance */
} ControlMode;
```

### Mode Transition Rules

| From | To | Action |
|------|----|--------|
| Any | MODE_BALANCE | Stop position loops, reset balance PID, engage IMU filter, arm balance controller |
| MODE_BALANCE | MODE_IDLE | Stop both motors immediately, disarm balance controller |
| MODE_BALANCE | MODE_SPEED | Not allowed (unsafe — use BALANCE STOP first) |
| MODE_BALANCE | MODE_POSITION | Not allowed (unsafe) |

### UART Commands to Add

```
BALANCE START           -- engage balance mode
BALANCE STOP            -- disengage, motors idle
BALANCE TRIM <x100>     -- adjust setpoint in degrees*100 (e.g. 200 = 2.00 deg)
BALANCE GAINS <kp_x1000> <ki_x1000> <kd_x1000>
BALANCE STATUS          -- report tilt_deg, speed_cmd, setpoint, gains
```

---

## Build Order (Phase Dependencies)

Build order is dictated by functional dependencies. Each layer must be working before the next adds complexity.

```
Phase 1: IMU Hardware Drivers
  imu_l3gd20.c   -- SPI5 init, WHO_AM_I verification, raw read
  imu_lsm303.c   -- I2C3 init, raw read
  Verify: UART "IMU READ" command returns plausible raw values
  Dependency: HAL SPI + I2C added to Makefile

Phase 2: Fusion Filter
  imu_filter.c   -- complementary filter, bias calibration
  Verify: UART stream shows stable angle estimate while tilting by hand
  Dependency: Phase 1 working

Phase 3: Balance Controller (angle-hold only)
  balance_controller.c  -- PID on tilt angle, outputs speed setpoint
  Integrate into main.c MODE_BALANCE
  Verify: robot holds balance in place (no forward/backward motion command)
  Dependency: Phase 2 working + speed_controller already working

Phase 4: Velocity Trim (drift correction)
  Add outer slow loop: if mean speed != 0, adjust balance setpoint
  Verify: robot stays in place over 30+ seconds
  Dependency: Phase 3 working
```

### Why This Order

- Phase 1 before Phase 2: filter input must be validated before trusting filter output.
- Phase 2 before Phase 3: balance controller receives angle — that angle must be correct.
- Phase 3 before Phase 4: get balance first, then add drift correction. Tuning balance with an active drift loop running simultaneously makes diagnosis impossible.

---

## Anti-Patterns to Avoid

### Anti-Pattern 1: PWM-Only Balance (No Inner Speed Loop)

**What it is:** Balance controller outputs a raw PWM value directly to the motor.

**Why it's wrong:** Both motors are assumed identical and speed is assumed linear with voltage. Neither is true. Motor deadzone, friction, and asymmetry cause drift. The existing speed PI loop solves this — use it.

**What to do instead:** Balance controller outputs speed setpoint in cps. Speed PI loop closes around that.

### Anti-Pattern 2: Running Balance and Position Loops Simultaneously

**What it is:** Attempting to add position holding by running `Position_Tick()` while `Balance_Tick()` is also running.

**Why it's wrong:** Position loop outputs a speed setpoint. Balance loop also outputs a speed setpoint. They fight each other. The robot will oscillate and fall.

**What to do instead:** Balance mode and position mode are mutually exclusive. Position hold in balance mode requires a separate, very slow, outer loop that adjusts the balance setpoint trim (velocity integration approach), not the position controller.

### Anti-Pattern 3: Skipping Gyro Bias Calibration

**What it is:** Using raw gyro output without subtracting the zero-rate offset.

**Why it's wrong:** MEMS gyros always have a non-zero output at rest. The L3GD20 datasheet specifies typ. ±75 dps zero-rate offset. Integrating this bias causes the angle estimate to drift several degrees per second, making balance impossible within seconds.

**What to do instead:** Always calibrate at boot. Expose a UART command `IMU CALIBRATE` to re-calibrate if needed.

### Anti-Pattern 4: Tuning Balance Gains While Speed Loop Gains Are Wrong

**What it is:** Balance PID gains are tuned while speed loop gains are poorly set, then both are adjusted.

**Why it's wrong:** The balance loop and speed loop interact. If the speed loop is slow or underdamped, balance loop tuning becomes invalid when speed loop is later corrected.

**What to do instead:** Verify speed loop is well-tuned (use existing gate test infrastructure) before touching balance gains. The existing autotune pipeline covers this.

### Anti-Pattern 5: I2C in Balance-Critical Path at 100 kHz

**What it is:** I2C3 configured at 100 kHz standard mode for the LSM303DLHC.

**Why it's wrong:** At 100 kHz, a 6-byte read takes ~480 us. That is 12% of the 4 ms tick budget — marginal but functional. More importantly it increases jitter.

**What to do instead:** Configure I2C3 at 400 kHz fast mode. The LSM303DLHC supports up to 400 kHz. The STM32F4 HAL supports fast mode. This reduces the read to ~120 us.

### Anti-Pattern 6: Forgetting Axis Orientation After Chassis Mount

**What it is:** IMU driver verified on the bench with board horizontal, then mounted to the robot chassis at an angle without re-verifying axis convention.

**Why it's wrong:** The "vertical" axis changes when the board is mounted. What was Z on the bench may be X on the robot.

**What to do instead:** After mounting, verify: (a) tilt angle reads ~0° when robot is upright, and (b) sign convention is correct (tilting forward increases angle, tilting backward decreases). Document the verified axis mapping in a comment in `imu_filter.h`.

---

## Scalability Considerations

| Concern | Current (balance-only) | With velocity control | With position hold |
|---------|------------------------|----------------------|-------------------|
| CPU load | ~300 us / 4 ms tick (7.5%) | +10 us | +5 us |
| UART protocol | Add BALANCE commands | Add VELOCITY commands | Add POSITION BALANCE commands |
| Tuning complexity | 3 gains (balance PID) | +1 gain (velocity trim) | +2 gains (position trim) |
| Safety | Fall detection (tilt > threshold) | Velocity cap | Geofencing |

---

## Confidence Assessment

| Area | Confidence | Reason |
|------|------------|--------|
| Existing codebase | HIGH | Read and analyzed all relevant source files |
| IMU hardware interface | HIGH | Verified from board header (`stm32f429i_discovery.h`), SPI5 and I2C3 pins confirmed |
| HAL SPI/I2C availability | HIGH | Both `stm32f4xx_hal_spi.c` and `stm32f4xx_hal_i2c.c` present in project Drivers |
| Cascade balance → speed architecture | HIGH | Multiple IEEE papers, verified STM32 implementations |
| Complementary filter recommendation | HIGH | Multiple comparative studies confirm fitness for 1-DOF balance |
| Gyro bias calibration requirement | HIGH | MEMS physics, documented in L3GD20 datasheet |
| Balance PID gain ranges | MEDIUM | Literature ranges; actual gains require empirical tuning per this specific robot |
| I2C 400 kHz timing estimates | MEDIUM | Derived from bus speed calculation; verify with oscilloscope during bring-up |
| Axis orientation | LOW | Cannot know without physical chassis mounting — must verify at bring-up |

---

## Sources

- Existing firmware: `/Users/arif/Developer/projects/prod/dual-motor-controller/firmware/Core/Src/` (read directly)
- Board hardware header: `firmware/Drivers/BSP/STM32F429I-Discovery/stm32f429i_discovery.h` (read directly — SPI5, I2C3, gyro CS pins confirmed)
- L3GD20 gyroscope: [ST Community thread on SPI communication](https://community.st.com/t5/stm32-mcus-products/stm32f429i-disc1-board-and-spi-com-with-l3gd20-onboard-gyroscope/td-p/181169)
- LSM303DLHC accelerometer: [ST product page](https://www.st.com/en/mems-and-sensors/lsm303dlhc.html)
- Official STM32F429I-Discovery BSP: [STMicroelectronics/32f429idiscovery-bsp GitHub](https://github.com/STMicroelectronics/32f429idiscovery-bsp)
- Cascade PID self-balancing robot: [IEEE — Movement Control Using Cascaded PID](https://ieeexplore.ieee.org/document/7380821/)
- Cascade PID implementation study: [ResearchGate — Autonomous Self-Balancing Using Cascaded PID](https://www.researchgate.net/publication/341920824_Implementation_of_an_Autonomous_Self-Balancing_Robot_Using_Cascaded_PID_Strategy)
- Complementary vs Kalman comparison: [OlliW IMU Data Fusing](https://www.olliw.eu/2013/imu-data-fusing/)
- Complementary filter for balance robots (IEEE): [Self balancing robot using complementary filter](https://ieeexplore.ieee.org/document/7755240/)
- Pictorus self-balancing robot design: [blog.pictor.us/self-balancing-robot](https://blog.pictor.us/self-balancing-robot/)
- Zephyr board reference (pin confirmation): [STM32F429I-DISC1 Zephyr docs](https://docs.zephyrproject.org/latest/boards/st/stm32f429i_disc1/doc/index.html)
