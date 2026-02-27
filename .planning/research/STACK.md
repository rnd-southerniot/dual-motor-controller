# Technology Stack: Self-Balancing Extension

**Project:** Self-Balancing Two-Wheeler Robot (dual-motor-controller extension)
**Researched:** 2026-03-01
**Scope:** IMU integration, filter implementation, balance control loop

---

## Executive Recommendation

Use the **on-board L3GD20 + LSM303DLHC sensors** (already on the Discovery board) with a
**complementary filter** for angle estimation, feeding a **three-tier cascaded PID**:

```
tilt angle error
      |
  [balance PID]  ← outer loop (angle → speed target, ~250Hz)
      |
  speed target
      |
  [speed PID]    ← inner loop (already exists, 250Hz)
      |
     PWM
      |
    motors
```

Do not introduce an RTOS. Do not use Kalman or Madgwick for the first pass. Do not switch
to the external MPU6050 unless the on-board sensors prove unworkable after characterization.

---

## Recommended Stack

### IMU Layer

| Component | Hardware | Interface | Driver Approach | Confidence |
|-----------|----------|-----------|-----------------|------------|
| Gyroscope | L3GD20 (on-board) | SPI5 | STM32Cube BSP or direct HAL_SPI | HIGH |
| Accelerometer | LSM303DLHC (on-board) | I2C3 | STM32Cube BSP or direct HAL_I2C | HIGH |
| Backup option | MPU6050 (external, I2C1) | I2C | Custom HAL_I2C_Mem_Read | MEDIUM |

**Why L3GD20 + LSM303DLHC first:**
The Discovery board physically has these sensors soldered. No wiring needed. ST provides
BSP component drivers for both in the STM32Cube F4 package. The SPI5 bus for L3GD20 is
entirely separate from I2C3 used for LSM303DLHC — no bus contention. The sensors are
battle-tested in countless STM32F4 Discovery projects.

**Why not MPU6050 as primary:**
The MPU6050 requires an external I2C connection. The project already has I2C complexity
from the LSM303DLHC occupying I2C3. Adding MPU6050 to a different I2C instance is
additional bus-init work. The on-board sensors are sufficient for a 250Hz balance loop.
Use MPU6050 as a fallback only if L3GD20 noise proves unmanageable after real testing.

### L3GD20 Driver Approach

**Recommendation: Use STM32Cube BSP component driver (polling, not DMA).**

The STM32Cube F4 BSP for STM32F429I-Discovery (`stm32f429i_discovery_gyroscope.c`) wraps
the L3GD20 component driver and handles SPI5 initialization, CS pin (PC1), SCK (PF7),
MISO (PF8), MOSI (PF9). This is HIGH confidence — it is the official ST driver.

```c
/* Key configuration parameters for balance application */
L3GD20_InitTypeDef GyroInit = {
    .Power_Mode          = L3GD20_MODE_ACTIVE,
    .Output_DataRate     = L3GD20_OUTPUT_DATARATE_4,   /* 760 Hz ODR */
    .Axes_Enable         = L3GD20_AXES_ENABLE,
    .Band_Width          = L3GD20_BANDWIDTH_4,          /* Widest BW at 760 Hz */
    .BlockData_Update    = L3GD20_BlockDataUpdate_Continous,
    .Endianness          = L3GD20_BLE_LSB,
    .Full_Scale          = L3GD20_FULLSCALE_500,        /* 500 dps — see rationale */
};
```

**Full-scale selection — 500 dps, not 250 dps:**
A balancing robot correcting a fall can generate angular velocities well above 100 dps.
At 250 dps full scale, aggressive corrections or accidental kicks can saturate the sensor.
500 dps provides headroom. The noise density increase from 250→500 dps is modest; the
complementary filter's accelerometer blend corrects accumulated drift regardless.
Do not use 2000 dps — the noise is disproportionately high.

**Polling, not DMA for gyroscope reads:**
DMA-based I2C on STM32 HAL has known pitfalls (circular mode corruption on first read,
requires careful buffer alignment). Since the balance loop reads gyro at exactly 250 Hz
(one read per control tick), polling via `HAL_SPI_Transmit/Receive` inside the control
ISR or main loop is simpler, deterministic, and fast enough — an SPI5 read at 1 MHz bus
speed completes in under 50 µs for 6 bytes.

### LSM303DLHC Driver Approach

**Recommendation: Use STM32Cube BSP component driver (polling, 400 kHz I2C3).**

The accelerometer is on I2C3 (PF7 repurposed? — verify: I2C3 uses PC9/PA8 on F429).
The LSM303DLHC BSP driver handles address selection (accel at 0x32, mag at 0x3C).

```c
/* Accelerometer for tilt reference — ±2g range is correct for balance */
LSM303DLHC_AccInit.Power_Mode         = LSM303DLHC_NORMAL_MODE;
LSM303DLHC_AccInit.AccOutput_DataRate = LSM303DLHC_ODR_400_HZ;
LSM303DLHC_AccInit.Axes_Enable        = LSM303DLHC_AXES_ENABLE;
LSM303DLHC_AccInit.AccFull_Scale      = LSM303DLHC_FULLSCALE_2G;  /* ±2g for balance */
LSM303DLHC_AccInit.BlockData_Update   = LSM303DLHC_BlockUpdate_Continous;
LSM303DLHC_AccInit.High_Resolution    = LSM303DLHC_HR_ENABLE;
```

**Do not use the magnetometer for balance.** The mag is present in LSM303DLHC but
unnecessary for a 2D tilt angle. Heading/yaw correction complicates the filter without
improving balance stability. Enable accel only.

### Angle Estimation Filter

**Recommendation: Complementary filter. Start here, do not jump to Kalman.**

The complementary filter for a 2D inverted pendulum is:

```c
/* Complementary filter — run at every control tick (dt_sec = 0.004 at 250 Hz) */
float accel_angle = atan2f(accel_y, accel_z) * (180.0f / M_PI);
float gyro_rate_dps = gyro_x_raw * GYRO_SENSITIVITY;  /* deg/s */

/* α typically 0.98 — gyro-heavy for responsiveness, accel corrects drift */
#define COMPLEMENTARY_ALPHA 0.98f
g_tilt_angle = COMPLEMENTARY_ALPHA * (g_tilt_angle + gyro_rate_dps * dt_sec)
             + (1.0f - COMPLEMENTARY_ALPHA) * accel_angle;
```

**Why complementary filter, not Kalman:**
- Complementary filter: ~10 operations per tick including the atan2f call (FPU handles
  this in a few cycles at 180 MHz). Zero matrix allocation, no covariance tuning.
- Kalman filter: requires tuning Q, R matrices; 5×5 matrix operations; provides
  marginally better accuracy that will be invisible in a first-pass balance loop
  before mechanical tuning is done.
- Madgwick/Mahony: designed for 6-DOF or 9-DOF orientation (full 3D). Overkill for a
  2D tilt angle. Introduces a separate tuning parameter (beta/gain) with no benefit.
- Empirical result: published STM32 balancing robot projects consistently achieve stable
  balance with a complementary filter at α=0.98. Kalman adds complexity, not stability.

**When to upgrade to Kalman:** Only if the robot cannot balance after thorough PID tuning
and you have strong evidence that angle noise (not PID gains) is the root cause. This is
unlikely to be the bottleneck.

**Alpha tuning guidance:**
- α closer to 1.0 (e.g., 0.99): more gyro trust, faster response, more drift over time
- α closer to 0.95: more accelerometer trust, slower response, less drift
- Starting value α=0.98 is the industry default for 250 Hz control loops

### Gyroscope Bias Calibration

**Recommendation: Static average at boot, 200–500 samples.**

The L3GD20 has a zero-rate offset (bias) that causes the angle estimate to drift if
uncorrected. Collect 200 samples of gyro output with the robot stationary, average them,
and subtract from every subsequent read:

```c
void IMU_CalibrateBias(void) {
    float sum_x = 0;
    for (int i = 0; i < 200; i++) {
        sum_x += BSP_GYRO_ReadRate();  /* or direct SPI read */
        HAL_Delay(2);  /* ~500 Hz sampling, 400ms total */
    }
    g_gyro_bias_x = sum_x / 200.0f;
}
```

This runs once at boot before the control loop starts. It adds ~400ms to startup. This is
non-negotiable — without bias removal, the angle estimate will drift 5–10 degrees per
minute and balance becomes impossible.

### Control Loop Architecture

**Recommendation: Three-tier cascade, balance loop at 250 Hz.**

```
TIER 1 — BALANCE CONTROLLER (new, 250 Hz)
  Input:  tilt angle (from complementary filter)
  Output: speed setpoint (counts/sec) for both motors (same sign for balance)
  Gains:  balance_kp, balance_ki, balance_kd
  Note:   angle setpoint is the trim angle where the robot naturally stands upright
          (measured empirically, not assumed to be 0°)

TIER 2 — SPEED CONTROLLER (existing, 250 Hz, both motors)
  Input:  speed setpoint from balance controller (+ drive override)
  Output: PWM for motor driver
  Already implemented in speed_controller.c / pid_controller.c

TIER 3 — DRIVE/TURN OVERLAY (new, command-driven)
  Input:  UART commands (BALANCE DRIVE forward/back, BALANCE TURN left/right)
  Output: differential speed bias added to balance speed setpoint
  Both motors share balance setpoint; turn adds/subtracts from left vs right
```

**Why this architecture fits the existing codebase:**
`Speed_SetTarget()` already exists. The balance controller simply calls this on both
motors. No changes to speed_controller.c or pid_controller.c. The balance controller
is a new module (`balance_controller.c`) that reads from the IMU and writes speed targets.

**Key insight — balance setpoint is NOT zero degrees:**
The robot's center of mass is forward of its wheel axle. The tilt angle where the robot
is balanced (net zero force) is typically 1–5 degrees from the nominal "upright" position.
This trim angle must be measured empirically once the chassis is assembled, not hardcoded.
Hardcoding zero will make the robot drift or fall in a consistent direction.

**Anti-windup for balance PID:**
The balance PI's integral must be clamped to prevent windup when the robot falls
(motor saturates, error accumulates). The existing `PID_Update()` already implements
integral clamping via `integral_limit` — reuse it directly.

**Fall detection — disable motors when tilt exceeds threshold:**
```c
#define BALANCE_FALL_ANGLE_DEG  35.0f   /* beyond this, balance is lost */
if (fabsf(g_tilt_angle - g_trim_angle) > BALANCE_FALL_ANGLE_DEG) {
    Motor_Stop(&g_motor[0]);
    Motor_Stop(&g_motor[1]);
    g_balance_mode = BALANCE_FALLEN;
}
```
Without fall detection, a tipped robot with spinning motors is dangerous and drains
batteries fast. This is safety-critical, not optional.

### Control Loop Timing Integration

**Recommendation: Run IMU read + complementary filter inside existing 250 Hz tick.**

The existing `main.c` control loop at `CONTROL_LOOP_MS = 4` is the right place. Add
IMU read and filter update at the start of the tick, before speed controllers fire:

```c
/* Inside the 250 Hz tick (pseudocode) */
if ((now - last_control_ms) >= CONTROL_LOOP_MS) {
    float dt = ...;
    last_control_ms = now;

    /* 1. Read IMU (SPI + I2C, blocking, ~50µs total) */
    IMU_Read(&gyro_raw, &accel_raw);

    /* 2. Update complementary filter */
    g_tilt_angle = Filter_Update(gyro_raw, accel_raw, dt);

    /* 3. Balance controller → sets speed targets */
    if (g_balance_active) {
        Balance_Tick(&g_balance, g_tilt_angle, dt);
    }

    /* 4. Existing speed/position controllers */
    for (int i = 0; i < NUM_MOTORS; i++) { Speed_Tick(...); }
}
```

The SPI5 L3GD20 read (6 bytes at ~5 MHz) takes ~10 µs. The I2C3 LSM303DLHC read
(6 bytes at 400 kHz) takes ~120 µs. Combined budget: ~130 µs out of the 4ms tick.
This is 3.25% CPU — well within budget at 180 MHz.

**Do not run IMU at 1 kHz.** Some projects sample IMU at 1 kHz and run PID at 250 Hz.
This adds double-buffering complexity with no meaningful benefit for a balance robot
(the mechanical system cannot respond faster than ~20 Hz anyway). Keep both at 250 Hz.

### UART Protocol Extension

**Recommendation: Add BALANCE command namespace to existing protocol.**

```
BALANCE ON              — start balance mode
BALANCE OFF             — stop balance mode (motors stop)
BALANCE STATUS          — report tilt angle, speed targets, mode
BALANCE TRIM <deg_x100> — set trim angle (e.g., BALANCE TRIM -220 for -2.20°)
BALANCE GAINS <kp_x1000> <ki_x1000> <kd_x1000>
BALANCE DRIVE <cps>     — add forward/back drive overlay while balancing
BALANCE TURN <cps>      — add differential turn overlay while balancing
```

This follows the existing command pattern exactly. No changes to the existing command
handler structure — add a new `cmd_balance()` function following the same pattern as
`cmd_ctrl()`.

### Host Tools Extensions

No new external libraries needed. The existing Python host tools
(`serial_link.py`, `protocol.py`, gate runner) can be extended:

- Add `IMU` telemetry frame type to `protocol.py`
- Add balance gates (Gate 11: IMU read, Gate 12: balance stability)
- Extend dashboard WebSocket to render tilt angle time series

---

## Alternatives Considered

| Category | Recommended | Alternative | Why Not |
|----------|-------------|-------------|---------|
| Sensor | L3GD20 + LSM303DLHC (on-board) | MPU6050 (external) | Requires wiring; I2C contention risk; on-board sensors are sufficient |
| Filter | Complementary filter | Kalman filter | 5× more code, tuning parameters (Q, R matrices), no observable balance improvement before mechanical tuning |
| Filter | Complementary filter | Madgwick/Mahony | Designed for full 3D orientation; overkill for 2D tilt; additional beta tuning |
| Control | Cascaded PID (balance→speed) | LQR (Linear Quadratic Regulator) | Requires system identification (state-space model); significant theory overhead; PID is tunable empirically |
| Concurrency | Bare metal main loop (existing) | FreeRTOS | RTOS adds context-switch overhead and deadlock risk; the current super-loop handles timing correctly already |
| IMU read | Polling at 250 Hz | DMA circular | DMA I2C on STM32 HAL has documented first-read corruption bugs; polling is deterministic |
| Gyro full scale | 500 dps | 250 dps | 250 dps saturates during aggressive corrections; 500 dps has acceptable noise for complementary filter |

---

## Bus Configuration Summary

| Peripheral | Bus | Pins | Clock | Notes |
|------------|-----|------|-------|-------|
| L3GD20 gyro | SPI5 | CS=PC1, SCK=PF7, MISO=PF8, MOSI=PF9 | APB2 (90MHz) | Existing BSP, no conflict with motor pins |
| LSM303DLHC accel | I2C3 | SCL=PA8, SDA=PC9 | APB1 (45MHz) | Verify these pins are free (not used by motors) |
| USART1 uart | APB2 | TX=PA9, RX=PA10 | 115200 baud | Existing |
| TIM3 motor1 PWM | APB1 | PB4 | 90MHz timer | Existing |
| TIM4 motor2 PWM | APB1 | PB7 | 90MHz timer | Existing |

**Pin conflict check for I2C3:** PA8 and PC9 are the standard I2C3 pins on STM32F429.
Verify these are not claimed by other peripherals before enabling. The existing
`board_config.h` does not list these — they should be free.

---

## What NOT to Use

**Do not use STM32CubeIDE auto-generated I2C/SPI with DMA for IMU reads.**
The HAL DMA circular mode for I2C has a known bug where the first read returns garbage
(community reports from ST forum, LOW confidence on exact scope but widely documented).
Use `HAL_I2C_Mem_Read()` and `HAL_SPI_Transmit/Receive()` in blocking mode at 250 Hz.
The latency is acceptable and the code is debuggable.

**Do not use the LSM303DLHC magnetometer for balance.**
Magnetic field noise from motor currents (the motors are inches from the sensor) will
corrupt mag readings. The mag is useful only if you need heading/yaw, which is out of
scope for v1 balance.

**Do not attempt balance tuning via auto-tune pipeline.**
The existing `Autotune_Speed()` pipeline does open-loop step identification. A balance
system is closed-loop from the start (it falls if open-loop). PID gains for balance must
be tuned manually: start with small Kp (0.5–2.0), zero Ki, zero Kd; get it oscillating;
then add Kd to damp; finally add small Ki (0.01–0.1) to eliminate steady-state offset.

**Do not run balance at lower than 200 Hz.**
At 100 Hz, the gyro integration error per tick doubles compared to 250 Hz, making the
complementary filter significantly less accurate. The existing 250 Hz loop is correct.

---

## Sources

- [STMicroelectronics stm32-l3gd20 BSP driver (official)](https://github.com/STMicroelectronics/stm32-l3gd20)
- [STMicroelectronics stm32-lsm303dlhc BSP driver (official)](https://github.com/STMicroelectronics/stm32-lsm303dlhc)
- [STM32F429I-Discovery BSP gyroscope driver (community mirror)](https://github.com/ryankurte/stm32-base/blob/master/drivers/BSP/STM32F429I-Discovery/stm32f429i_discovery_gyroscope.c)
- [STM32F429I DISC1 SPI5/L3GD20 community thread (ST forum)](https://community.st.com/t5/stm32-mcus-products/stm32f429i-disc1-board-and-spi-com-with-l3gd20-onboard-gyroscope/td-p/181169)
- [IMU Data Fusing: Complementary, Kalman, and Mahony Filter (OlliW)](https://www.olliw.eu/2013/imu-data-fusing/)
- [IMU Filter TEST on STM32 — Kalman/Complementary/Mahony/Madgwick (GitHub)](https://github.com/taejin-seong/IMU-Filter-TEST)
- [RT-Thread Complementary Filter STM32 + 6-axis IMU (Medium)](https://rt-thread.medium.com/rt-thread-complementary-filter-stm32-6-axis-imu-edeead4d8eb7)
- [Self-balancing robot IEEE paper: complementary filter analysis](https://ieeexplore.ieee.org/document/7755240/)
- [Cascaded PID for two-wheel balancing robot (IEEE)](https://ieeexplore.ieee.org/document/7380821/)
- [Fuzzy Kalman vs Kalman vs Complementary filter comparison (MDPI 2024)](https://www.mdpi.com/2076-3417/14/12/5296)
- [L3GD20 noise discussion (Pololu forum)](https://forum.pololu.com/t/l3gd20-noise/5218)
- [L3GD20 datasheet full-scale specs (Pololu/ST)](https://www.pololu.com/file/0J563/L3GD20.pdf)

---

## Confidence Assessment

| Area | Confidence | Reasoning |
|------|------------|-----------|
| L3GD20 SPI5 pins (PC1/PF7/PF8/PF9) | HIGH | Confirmed by multiple ST community threads and BSP source code |
| LSM303DLHC I2C3 address and API | HIGH | Official ST BSP component driver exists and is confirmed |
| I2C3 pins (PA8/PC9) conflict-free | MEDIUM | Standard F429 I2C3 pins; not in board_config.h so likely free, but must verify |
| Complementary filter sufficiency | HIGH | Confirmed by multiple published STM32 balance robot projects |
| 500 dps full-scale selection | MEDIUM | Derived from noise/saturation tradeoff analysis; exact threshold is empirical |
| Cascade PID architecture | HIGH | Standard approach confirmed by IEEE publications and community projects |
| DMA avoid recommendation | MEDIUM | ST community reports of first-read corruption; blocking polling is safe |
| α=0.98 starting value | MEDIUM | Community consensus for 250 Hz loops; will need empirical tuning |
| Balance PID initial gains | LOW | No prior characterization of this specific chassis; tuning required |
| I2C3 read latency ~120µs | MEDIUM | Derived from 400 kHz I2C timing for 6 bytes; should be measured in practice |
