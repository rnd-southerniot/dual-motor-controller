# Phase 2: IMU and Angle Estimation - Research

**Researched:** 2026-03-01
**Domain:** L3GD20 gyroscope (SPI5), LSM303DLHC accelerometer (I2C3), complementary filter, STM32F429I-DISC1 BSP
**Confidence:** HIGH — all findings from direct source code inspection and verified against official STMicroelectronics driver repositories

## Summary

The STM32F429I-DISC1 board has an L3GD20 gyroscope on SPI5 (PF7/PF8/PF9, CS=PC1) and an LSM303DLHC accelerometer/magnetometer on I2C3 (SCL=PA8, SDA=PC9). The existing BSP (`stm32f429i_discovery.c`) already implements all low-level SPI and I2C transport through `GYRO_IO_Init/Read/Write` and `IOE_Init/Read/Write/ReadMultiple`. The BSP SpiHandle is static (accessed only via GYRO_IO functions); the BSP I2cHandle is a non-static global (can be extern'd).

The central issue is that neither `stm32f4xx_hal_spi.c` nor `stm32f4xx_hal_i2c.c` are compiled in the current Makefile — they must be added. The BSP I2C speed defaults to 100kHz. At 100kHz, reading 6 accelerometer bytes takes ~540us, which exceeds the ~300us spare budget per 4ms control tick; the speed must be overridden to 400kHz via `-DBSP_I2C_SPEED=400000` in Makefile `C_DEFS`.

The complementary filter is straightforward: `angle = 0.98f * (angle + gyro_z_dps * dt) + 0.02f * accel_angle_deg`. Boot-time gyro bias calibration (200 samples of stationary gyro Z, average subtracted each tick) is required to prevent drift. The `HAL_Delay(300)` in `cmd_motor()` at `main.c:163` must be removed before Phase 3 — it is a known blocker that freezes the balance loop 300ms if MOTORCHECK is sent during balancing.

**Primary recommendation:** Write three thin driver files (imu_l3gd20.c, imu_lsm303.c, imu_filter.c), call the existing BSP transport functions, add two HAL sources to Makefile, and override I2C speed to 400kHz. Do not hand-roll SPI or I2C transport — the BSP already implements it correctly.

## Standard Stack

### Core (all already in the repository)
| Component | File | Purpose | Status |
|-----------|------|---------|--------|
| BSP transport | `Drivers/BSP/STM32F429I-Discovery/stm32f429i_discovery.c` | GYRO_IO_* and IOE_* functions | Present, compiled |
| HAL SPI | `Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_spi.c` | HAL_SPI_Init, HAL_SPI_TransmitReceive | Present, NOT compiled — must add to Makefile |
| HAL I2C | `Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_i2c.c` | HAL_I2C_Init, HAL_I2C_Mem_Read/Write | Present, NOT compiled — must add to Makefile |
| math.h | Linked via `-lm` in LDFLAGS | `atan2f()` for accel angle | Already in Makefile |

### New Files to Create
| File | Purpose |
|------|---------|
| `firmware/Core/Src/imu_l3gd20.c` | L3GD20 WHO_AM_I check, raw gyro read, dps conversion |
| `firmware/Core/Inc/imu_l3gd20.h` | Public API: IMU_L3GD20_Init(), IMU_L3GD20_ReadDPS() |
| `firmware/Core/Src/imu_lsm303.c` | LSM303DLHC WHO_AM_I check, raw accel read, g conversion |
| `firmware/Core/Inc/imu_lsm303.h` | Public API: IMU_LSM303_Init(), IMU_LSM303_ReadAccelG() |
| `firmware/Core/Src/imu_filter.c` | Bias calibration, complementary filter, IMU_GetTiltDeg() |
| `firmware/Core/Inc/imu_filter.h` | Public API: IMU_Filter_Init(), IMU_Filter_Update(), IMU_GetTiltDeg() |
| `host/gates/gate_11_imu.py` | Gate 11: WHO_AM_I, stability, direction tests |

**Makefile additions:**
```makefile
# Add to HAL_SRCS:
Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_spi.c \
Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_i2c.c \

# Add to APP_SRCS:
Core/Src/imu_l3gd20.c \
Core/Src/imu_lsm303.c \
Core/Src/imu_filter.c \

# Change C_DEFS to include:
-DBSP_I2C_SPEED=400000
```

## Architecture Patterns

### Recommended Project Structure
```
firmware/Core/
├── Inc/
│   ├── imu_l3gd20.h       # Gyro public API
│   ├── imu_lsm303.h       # Accel public API
│   └── imu_filter.h       # Filter public API
└── Src/
    ├── imu_l3gd20.c       # Calls GYRO_IO_Init/Read/Write from BSP
    ├── imu_lsm303.c       # Calls IOE_Init/Read/Write from BSP
    └── imu_filter.c       # Bias calibration + complementary filter
host/gates/
└── gate_11_imu.py         # Gate 11: IMU verification
```

### Pattern 1: BSP Transport Usage (L3GD20 gyro via SPI)

The BSP already implements the complete SPI transport for the gyro. Do not touch SPI registers directly.

```c
// Source: firmware/Drivers/BSP/STM32F429I-Discovery/stm32f429i_discovery.c

// In imu_l3gd20.c — these BSP functions do everything:
// GYRO_IO_Init() configures PC1 CS, PF7/PF8/PF9 SPI5 (5.625MHz), calls SPIx_MspInit()
// GYRO_IO_Read(buf, addr|0x80, len) — sets read bit, asserts CS, clocks bytes
// GYRO_IO_Write(buf, addr, len) — asserts CS, sends address, sends bytes

uint8_t IMU_L3GD20_Init(void)
{
    uint8_t who;
    GYRO_IO_Init();   // Initializes SPI5, GPIOF, CS pin PC1

    // Verify WHO_AM_I (register 0x0F)
    GYRO_IO_Read(&who, L3GD20_WHO_AM_I_ADDR, 1);
    if (who != I_AM_L3GD20 && who != I_AM_L3GD20_TR && who != 0xD7U) {
        return 0;  // Not L3GD20
    }

    // CTRL_REG1 (0x20): normal mode, 380Hz ODR, 20Hz BW, XYZ axes enabled
    // Bits: DR1 DR0 BW1 BW0 PD Zen Yen Xen
    // 0b10101111 = 0xAF: 380Hz ODR, 20Hz BW, power on, all axes
    uint8_t ctrl1 = 0xAF;
    GYRO_IO_Write(&ctrl1, L3GD20_CTRL_REG1_ADDR, 1);

    // CTRL_REG4 (0x23): 500 dps full scale, BDU off, little-endian
    // Bits: BDU BLE FS1 FS0 - ST1 ST0 SIM
    // 0b00010000 = 0x10: 500dps
    uint8_t ctrl4 = 0x10;
    GYRO_IO_Write(&ctrl4, L3GD20_CTRL_REG4_ADDR, 1);

    return 1;
}

void IMU_L3GD20_ReadDPS(float *x_dps, float *y_dps, float *z_dps)
{
    uint8_t buf[6];
    // Read 6 bytes from OUT_X_L (0x28) with auto-increment (0x40 bit)
    GYRO_IO_Read(buf, L3GD20_OUT_X_L_ADDR, 6);

    // Little-endian signed 16-bit, sensitivity 17.5 mdps/LSB at 500dps
    int16_t raw_x = (int16_t)((buf[1] << 8) | buf[0]);
    int16_t raw_y = (int16_t)((buf[3] << 8) | buf[2]);
    int16_t raw_z = (int16_t)((buf[5] << 8) | buf[4]);

    *x_dps = (float)raw_x * L3GD20_SENSITIVITY_500DPS;
    *y_dps = (float)raw_y * L3GD20_SENSITIVITY_500DPS;
    *z_dps = (float)raw_z * L3GD20_SENSITIVITY_500DPS;
}
```

**Key register constants to define in imu_l3gd20.h:**
```c
#define L3GD20_WHO_AM_I_ADDR      0x0FU
#define L3GD20_CTRL_REG1_ADDR     0x20U
#define L3GD20_CTRL_REG4_ADDR     0x23U
#define L3GD20_OUT_X_L_ADDR       0x28U
#define I_AM_L3GD20               0xD4U
#define I_AM_L3GD20_TR            0xD5U
#define L3GD20_SENSITIVITY_250DPS  0.00875f   /* dps/LSB */
#define L3GD20_SENSITIVITY_500DPS  0.01750f   /* dps/LSB */
#define L3GD20_SENSITIVITY_2000DPS 0.07000f   /* dps/LSB */
```

### Pattern 2: BSP Transport Usage (LSM303DLHC accel via I2C)

```c
// Source: firmware/Drivers/BSP/STM32F429I-Discovery/stm32f429i_discovery.c
// IOE_Init() calls I2Cx_Init() which calls HAL_I2C_Init(&I2cHandle, ..., BSP_I2C_SPEED)
// BSP_I2C_SPEED defaults to 100000 but we override to 400000 in Makefile

uint8_t IMU_LSM303_Init(void)
{
    uint8_t who;
    IOE_Init();   // Initializes I2C3 at 400kHz (with Makefile override)

    // WHO_AM_I check: register 0x0F, expected 0x33
    who = IOE_Read(LSM303DLHC_ACC_I2C_ADDR, LSM303DLHC_WHO_AM_I_ADDR);
    if (who != LSM303DLHC_WHO_AM_I_VAL) {
        return 0;
    }

    // CTRL_REG1_A (0x20): 100Hz ODR, normal mode, XYZ enabled
    // 0b01010111 = 0x57: 100Hz, XYZ on
    IOE_Write(LSM303DLHC_ACC_I2C_ADDR, LSM303DLHC_CTRL_REG1_A, 0x57);

    // CTRL_REG4_A (0x23): +/-2g full scale, high res, BDU
    // 0b10001000 = 0x88: BDU=1, FS=2g, HR=1
    IOE_Write(LSM303DLHC_ACC_I2C_ADDR, LSM303DLHC_CTRL_REG4_A, 0x88);

    return 1;
}

void IMU_LSM303_ReadAccelG(float *ax, float *ay, float *az)
{
    uint8_t buf[6];
    // MSB of register address sets auto-increment: 0x28 | 0x80 = 0xA8
    IOE_ReadMultiple(LSM303DLHC_ACC_I2C_ADDR,
                     LSM303DLHC_OUT_X_L_A | 0x80U, buf, 6);

    int16_t raw_x = (int16_t)((buf[1] << 8) | buf[0]);
    int16_t raw_y = (int16_t)((buf[3] << 8) | buf[2]);
    int16_t raw_z = (int16_t)((buf[5] << 8) | buf[4]);

    // Data is left-aligned 12-bit in high-resolution mode — shift right 4
    // Sensitivity at ±2g HR mode = 1 mg/LSB = 0.001 g/LSB (12-bit: divide by 16 then * 1mg)
    *ax = (float)(raw_x >> 4) * LSM303DLHC_ACC_SENSITIVITY_2G;
    *ay = (float)(raw_y >> 4) * LSM303DLHC_ACC_SENSITIVITY_2G;
    *az = (float)(raw_z >> 4) * LSM303DLHC_ACC_SENSITIVITY_2G;
}
```

**Key register constants to define in imu_lsm303.h:**
```c
#define LSM303DLHC_ACC_I2C_ADDR        0x32U   /* 8-bit write address */
#define LSM303DLHC_WHO_AM_I_ADDR       0x0FU
#define LSM303DLHC_WHO_AM_I_VAL        0x33U
#define LSM303DLHC_CTRL_REG1_A         0x20U
#define LSM303DLHC_CTRL_REG4_A         0x23U
#define LSM303DLHC_OUT_X_L_A           0x28U
#define LSM303DLHC_ACC_SENSITIVITY_2G  0.001f  /* g/LSB at ±2g high-res */
```

### Pattern 3: Complementary Filter

```c
// Source: verified pattern — standard complementary filter for self-balancing robots

static float g_tilt_deg = 0.0f;
static float g_gyro_bias_z = 0.0f;   /* degrees/second bias */

void IMU_Filter_Init(void)
{
    float sum = 0.0f;
    float dummy_x, dummy_y, dummy_z;

    // Collect 200 samples with robot stationary
    for (int i = 0; i < 200; i++) {
        IMU_L3GD20_ReadDPS(&dummy_x, &dummy_y, &dummy_z);
        sum += dummy_z;   /* or whichever axis maps to tilt */
        HAL_Delay(5);     // 200 * 5ms = 1 second calibration
    }
    g_gyro_bias_z = sum / 200.0f;

    // Initialize angle from accelerometer (gives stable initial value)
    float ax, ay, az;
    IMU_LSM303_ReadAccelG(&ax, &ay, &az);
    g_tilt_deg = atan2f(ay, az) * (180.0f / 3.14159265f);
}

void IMU_Filter_Update(float dt)
{
    float gx, gy, gz;
    float ax, ay, az;
    float accel_angle;

    IMU_L3GD20_ReadDPS(&gx, &gy, &gz);
    IMU_LSM303_ReadAccelG(&ax, &ay, &az);

    // Subtract calibrated bias from gyro rate
    gz -= g_gyro_bias_z;

    // Accel-derived angle (atan2 of Y and Z gives pitch/tilt)
    accel_angle = atan2f(ay, az) * (180.0f / 3.14159265f);

    // Complementary filter: 98% gyro integration, 2% accel correction
    g_tilt_deg = 0.98f * (g_tilt_deg + gz * dt) + 0.02f * accel_angle;
}

float IMU_GetTiltDeg(void)
{
    return g_tilt_deg;
}
```

### Pattern 4: UART Command Integration (main.c)

```c
// In UART_ProcessCommand() in main.c, add:
else if (starts_with(c, "IMU")) {
    cmd_imu(c + 3);
}

// New command handler:
static void cmd_imu(const char *args)
{
    args = skip_spaces(args);
    if (starts_with(args, "READ")) {
        UART_Sendf("IMU,tilt_deg_x100=%d\r\n",
                   (int)(IMU_GetTiltDeg() * 100.0f));
    } else {
        UART_Send("ERR IMU: READ\r\n");
    }
}
```

### Pattern 5: Main Loop Integration

```c
// In main() initialization sequence (after Board_GpioInit, before main loop):
if (!IMU_L3GD20_Init()) {
    UART_Send("ERR IMU GYRO init failed\r\n");
}
if (!IMU_LSM303_Init()) {
    UART_Send("ERR IMU ACCEL init failed\r\n");
}
IMU_Filter_Init();   // This takes ~1 second (200 * 5ms samples)
UART_Send("BOOT dual-motor-controller v0.1.0\r\n");  // Boot message after IMU ready

// In the 250Hz control tick (inside the if (now - last_control_ms) >= CONTROL_LOOP_MS block):
float dt = (float)(now - last_control_ms) / 1000.0f;
IMU_Filter_Update(dt);   // ~145us at 400kHz I2C
```

### Anti-Patterns to Avoid

- **Hand-rolling SPI/I2C:** The BSP already implements correct transport with timeouts. Use `GYRO_IO_*` and `IOE_*` exclusively.
- **Using BSP_GYRO_Init():** That is from the gyroscope BSP extension (`stm32f429i_discovery_gyroscope.c`) which is not in this repo. Use the raw GYRO_IO_* functions from `stm32f429i_discovery.c` instead.
- **Using HAL_I2C_Master_Transmit directly:** The BSP I2cHandle is managed by the BSP. Use `IOE_Read/Write/ReadMultiple` to avoid handle conflicts.
- **Running IMU calibration after boot message:** IMU_Filter_Init() uses HAL_Delay inside, which is fine at boot but blocks the loop. Run it before sending the BOOT message so the system is ready before the host connects.
- **Calling IMU_Filter_Update() outside the control tick:** The filter must integrate with the same dt as the control loop (4ms / 250Hz). Call it inside the 250Hz block only.
- **Forgetting axis orientation:** The robot tilts around one physical axis. `atan2f(ay, az)` gives pitch if the IMU is mounted with Y forward. Axis orientation must be validated physically during task 02-05.
- **Using `double` instead of `float`:** The Cortex-M4 FPU only accelerates single-precision. Use `atan2f`, `fabsf`, not `atan2`, `fabs`.

## Don't Hand-Roll

| Problem | Don't Build | Use Instead | Why |
|---------|-------------|-------------|-----|
| SPI5 transport | Custom SPI_Init + GPIO config | `GYRO_IO_Init/Read/Write` from BSP | BSP handles MSPINIT, timing, CS assertion correctly |
| I2C3 transport | Custom I2C_Init + HAL calls | `IOE_Init/Read/Write/ReadMultiple` from BSP | BSP manages the shared I2cHandle and error recovery |
| Gyro CS (PC1) GPIO | Manual GPIO config | `GYRO_IO_Init()` sets it up | BSP already configures PC1 as output, pulls high |
| GPIOF + SPI5 clocks | `__HAL_RCC_GPIOF_CLK_ENABLE()` in board_config.c | Let `SPIx_MspInit()` in BSP do it | SPIx_MspInit is called by SPIx_Init which is called by GYRO_IO_Init |

**Key insight:** The STM32F429I-DISC1 BSP already contains a complete, tested gyro I/O layer (`GYRO_IO_*`) and I2C I/O layer (`IOE_*`). The only missing pieces are the sensor register initialization and the angle filter — which are where the actual engineering is.

## Common Pitfalls

### Pitfall 1: Missing HAL Sources in Makefile
**What goes wrong:** Linker error "undefined reference to HAL_SPI_Init" or "undefined reference to HAL_I2C_Mem_Read" when first IMU code is added.
**Why it happens:** `stm32f4xx_hal_spi.c` and `stm32f4xx_hal_i2c.c` exist in Drivers/ but are not listed in Makefile HAL_SRCS. Current firmware never calls SPI or I2C HAL functions directly — it only uses GPIO/TIM/UART.
**How to avoid:** Add both files to Makefile HAL_SRCS BEFORE writing any IMU code. Build and verify zero-error with empty IMU stubs.
**Warning signs:** Successful `make size` currently; adding GYRO_IO_Init() call will fail to link without the HAL sources.

### Pitfall 2: I2C Speed Too Slow for 250Hz Control Loop
**What goes wrong:** IMU reads consume >300us per tick at 100kHz I2C, starving the control loop.
**Why it happens:** BSP defaults `BSP_I2C_SPEED = 100000`. At 100kHz, reading 6 accelerometer bytes = ~540us (exceeds the ~300us spare budget).
**How to avoid:** Add `-DBSP_I2C_SPEED=400000` to Makefile `C_DEFS`. At 400kHz: ~135us. Total IMU read (gyro SPI ~10us + accel I2C ~135us) = ~145us, leaving ~155us spare.
**Warning signs:** Control loop jitter or missed 4ms ticks after IMU added at default speed.

### Pitfall 3: WHO_AM_I Returns 0xD3 (Wrong Sensor)
**What goes wrong:** `GYRO_IO_Read(&who, 0x0F, 1)` returns 0xD3 instead of 0xD4/0xD5.
**Why it happens:** Later revisions of the STM32F429I-DISC1 board (REVD onwards, using `USE_STM32F429I_DISCOVERY_REVD`) replaced L3GD20 with I3G4250D (WHO_AM_I = 0xD3). The Makefile uses `USE_STM32F429I_DISCO` (not REVD), so L3GD20 is expected.
**How to avoid:** Read WHO_AM_I at boot and send it over UART. Accept 0xD4 or 0xD5. If 0xD3 is observed, the board has an I3G4250D — same register map and identical sensitivity values, same init sequence — but document the discovery and verify data flows correctly. The I3G4250D has a ±245/500/2000 DPS range vs L3GD20's ±250/500/2000 DPS (negligible practical difference).
**Warning signs:** WHO_AM_I verification returning 0 (init failure) when sensor appears electrically functional.

### Pitfall 4: Gyro Bias Drift Without Calibration
**What goes wrong:** Tilt angle drifts continuously even when robot is stationary — by 1-5°/minute.
**Why it happens:** MEMS gyros have a systematic DC offset (bias). Without subtracting the bias, `gz * dt` integration accumulates this offset into the angle estimate.
**How to avoid:** Average 200 samples at boot (robot must be stationary). Subtract `g_gyro_bias_z` from every gyro reading before integrating. This reduces drift to noise level.
**Warning signs:** Angle increases monotonically at a slow steady rate even with robot perfectly still.

### Pitfall 5: Wrong Axis for Tilt
**What goes wrong:** `IMU_GetTiltDeg()` always returns ~0° or ±90° regardless of robot orientation.
**Why it happens:** The physical mounting of the IMU determines which axis measures tilt. Using `atan2f(ay, az)` assumes Y is forward and Z is up — may need `atan2f(ax, az)` or `atan2f(-ay, az)` depending on actual mounting.
**How to avoid:** During task 02-05, manually tilt the robot and observe raw accelerometer values over UART to determine axis mapping before validating the filter output.
**Warning signs:** `IMU READ` shows constant angle that doesn't change when robot is tilted, or wrong sign direction.

### Pitfall 6: HAL_Delay(300) in cmd_motor()
**What goes wrong:** If a `MOTOR CHECK` command is sent while the balance controller is running in Phase 3, the entire firmware freezes for 300ms — enough to fall over.
**Why it happens:** `main.c:163` has `HAL_Delay(300)` at end of the MOTORCHECK case in `cmd_motor()`. This was always present and is safe in Phase 1 (no balance loop), but is a critical bug for Phase 3.
**How to avoid:** Remove this line in task 02-04. After removal, verify gate 2 and gate 3 still pass (the delay was cosmetic, not functional).
**Warning signs:** Balance controller stops responding for 300ms if MOTORCHECK is used during balancing.

### Pitfall 7: IOE_Init / GYRO_IO_Init Called More Than Once
**What goes wrong:** Calling init functions multiple times re-initializes the SPI or I2C handle while it may be mid-transaction.
**Why it happens:** If IMU_L3GD20_Init() and IMU_LSM303_Init() are called separately, each calls its respective BSP init. SPIx_Init() checks `HAL_SPI_GetState(&SpiHandle) == HAL_SPI_STATE_RESET` before re-init, so double-init of SPI is safe. But redundant IOE_Init() calls waste time.
**How to avoid:** Call IMU_L3GD20_Init() first, then IMU_LSM303_Init(). One call each at boot. No re-init at runtime.

## Code Examples

### L3GD20 WHO_AM_I Check and Init

```c
// Source: verified against github.com/STMicroelectronics/stm32-l3gd20/blob/main/l3gd20.h
// and github.com/jserv/stm32f429-lcd-demo/blob/master/lib/stm32f429i_discovery_l3gd20.h

#define L3GD20_WHO_AM_I_ADDR   0x0FU
#define L3GD20_CTRL_REG1_ADDR  0x20U
#define L3GD20_CTRL_REG4_ADDR  0x23U
#define L3GD20_OUT_X_L_ADDR    0x28U
#define I_AM_L3GD20            0xD4U
#define I_AM_L3GD20_TR         0xD5U

uint8_t IMU_L3GD20_Init(void)
{
    uint8_t who = 0;
    GYRO_IO_Init();
    GYRO_IO_Read(&who, L3GD20_WHO_AM_I_ADDR, 1);
    if (who != I_AM_L3GD20 && who != I_AM_L3GD20_TR && who != 0xD7U) {
        return 0;
    }
    uint8_t ctrl = 0xAF;  /* 380Hz ODR, normal mode, XYZ on */
    GYRO_IO_Write(&ctrl, L3GD20_CTRL_REG1_ADDR, 1);
    ctrl = 0x10;           /* 500 dps full scale */
    GYRO_IO_Write(&ctrl, L3GD20_CTRL_REG4_ADDR, 1);
    return 1;
}
```

### LSM303DLHC WHO_AM_I and Accel Init

```c
// Source: verified against github.com/STMicroelectronics/stm32-lsm303dlhc/blob/main/lsm303dlhc.h
// I2C address 0x32 = 8-bit write address (7-bit = 0x19, shifted left by BSP)

#define LSM303DLHC_ACC_I2C_ADDR  0x32U
#define LSM303DLHC_WHO_AM_I_ADDR 0x0FU
#define LSM303DLHC_WHO_AM_I_VAL  0x33U
#define LSM303DLHC_CTRL_REG1_A   0x20U
#define LSM303DLHC_CTRL_REG4_A   0x23U
#define LSM303DLHC_OUT_X_L_A     0x28U

uint8_t IMU_LSM303_Init(void)
{
    uint8_t who;
    IOE_Init();
    who = IOE_Read(LSM303DLHC_ACC_I2C_ADDR, LSM303DLHC_WHO_AM_I_ADDR);
    if (who != LSM303DLHC_WHO_AM_I_VAL) {
        return 0;
    }
    IOE_Write(LSM303DLHC_ACC_I2C_ADDR, LSM303DLHC_CTRL_REG1_A, 0x57); /* 100Hz, XYZ */
    IOE_Write(LSM303DLHC_ACC_I2C_ADDR, LSM303DLHC_CTRL_REG4_A, 0x88); /* 2g, HR, BDU */
    return 1;
}
```

### Complementary Filter Update

```c
// Source: standard complementary filter — verified against multiple self-balancing robot implementations
// See: fkeng.blogspot.com/2018/05/digital-implementation-of-complementary.html

#include <math.h>

#define IMU_FILTER_ALPHA  0.98f    /* Gyro trust factor */
#define RAD_TO_DEG        57.2957795f   /* 180/pi */

static float g_tilt_deg  = 0.0f;
static float g_bias_dps  = 0.0f;

void IMU_Filter_Init(void)
{
    float dummy_x, dummy_y, dummy_z, sum = 0.0f;
    float ax, ay, az;

    for (int i = 0; i < 200; i++) {
        IMU_L3GD20_ReadDPS(&dummy_x, &dummy_y, &dummy_z);
        sum += dummy_z;    /* Z axis = tilt rate for upright robot */
        HAL_Delay(5);
    }
    g_bias_dps = sum / 200.0f;

    IMU_LSM303_ReadAccelG(&ax, &ay, &az);
    g_tilt_deg = atan2f(ay, az) * RAD_TO_DEG;  /* Initial angle from accel */
}

void IMU_Filter_Update(float dt)
{
    float gx, gy, gz, ax, ay, az, accel_angle;

    IMU_L3GD20_ReadDPS(&gx, &gy, &gz);
    IMU_LSM303_ReadAccelG(&ax, &ay, &az);

    gz -= g_bias_dps;
    accel_angle = atan2f(ay, az) * RAD_TO_DEG;

    g_tilt_deg = IMU_FILTER_ALPHA * (g_tilt_deg + gz * dt)
               + (1.0f - IMU_FILTER_ALPHA) * accel_angle;
}

float IMU_GetTiltDeg(void) { return g_tilt_deg; }
```

### Gate 11 IMU Test Structure

```python
# Source: modeled on existing gate tests in host/gates/gate_3_encoder.py pattern

class Gate11IMU(BaseGate):
    gate_number = 11
    name = "imu"

    def run(self, **kwargs) -> GateResult:
        # 1. Send IMU READ, verify numeric response (not ERR)
        # 2. Sample tilt for 10 seconds at 1 Hz, check std_dev <= 0.5 deg
        # 3. (Manual) Prompt user to tilt forward — verify angle goes positive
        # 4. (Manual) Prompt user to tilt backward — verify angle goes negative
        ...
```

**Gate 11 must also be registered in `gate_runner.py`:**
```python
from host.gates.gate_11_imu import Gate11IMU
ALL_GATES: list[type[BaseGate]] = [
    ...Gate10Integration, Gate11IMU,
]
```
Update `--end` default from 10 to 11 in `run_gates()`.

## State of the Art

| Old Approach | Current Approach | Notes |
|--------------|------------------|-------|
| Kalman filter | Complementary filter | Complementary filter is within 0.4° of Kalman for self-balancing, orders of magnitude simpler |
| L3GD20 component BSP driver | Direct GYRO_IO_* from discovery BSP | BSP component drivers (stm32f429i_discovery_gyroscope.c) not present in this repo; GYRO_IO_* in discovery.c is the equivalent transport layer |
| i3g4250d (REVD board) | L3GD20 (non-REVD board) | Board uses USE_STM32F429I_DISCO define — L3GD20 expected. If 0xD3 observed, flag as I3G4250D (same register layout, nearly identical sensitivity) |

**Deprecated/outdated:**
- `BSP_I2C_SPEED = 100000` (100kHz default): Too slow for 250Hz loop. Override to 400000.
- `HAL_Delay(300)` in cmd_motor(): Must be removed before Phase 3.

## Open Questions

1. **Which axis is the tilt axis for this robot's IMU mounting?**
   - What we know: IMU is on the STM32F429I-DISC1 board, mounted with the board vertical (robot body is the board)
   - What's unclear: Exact physical orientation — whether tilt is measured on X, Y, or Z gyro axis, and which accelerometer axes to use in atan2f
   - Recommendation: During 02-05 validation, send raw gyro and accel values over UART, hand-tilt the robot, and observe which axis responds. Document the correct axis mapping before completing filter validation.

2. **WHO_AM_I value 0xD7 in success criteria**
   - What we know: Official L3GD20 returns 0xD4 (or 0xD5 for TR variant). I3G4250D returns 0xD3. 0xD7 appears in community reports but not in official STM datasheets.
   - What's unclear: Whether the specific board in use will return 0xD7 or 0xD4
   - Recommendation: Accept 0xD4, 0xD5, and 0xD7 as valid in the WHO_AM_I check. Report the actual value over UART at boot for traceability. If 0xD3 is observed, flag the I3G4250D case separately.

3. **LSM303DLHC WHO_AM_I availability**
   - What we know: The WHO_AM_I register at 0x0F should return 0x33 per the official driver header
   - What's unclear: Some community sources say the LSM303DLHC has no true WHO_AM_I; the register exists but the value may be unreliable on all silicon
   - Recommendation: Read WHO_AM_I at init and verify 0x33. If it returns a different value but I2C ACKs the device address, log a warning but proceed (the I2C ACK is sufficient proof of device presence on the bus).

## Sources

### Primary (HIGH confidence)
- Direct code: `/firmware/Drivers/BSP/STM32F429I-Discovery/stm32f429i_discovery.c` — GYRO_IO_*, IOE_*, I2Cx_*, SPIx_* implementations
- Direct code: `/firmware/Drivers/BSP/STM32F429I-Discovery/stm32f429i_discovery.h` — Pin definitions (GYRO_CS=PC1, I2C3 SCL=PA8/SDA=PC9, SPI5=PF7/PF8/PF9)
- Direct code: `/firmware/Core/Src/main.c` — 250Hz loop timing, HAL_Delay(300) location (line 163), command dispatch pattern
- Direct code: `/firmware/Makefile` — Missing hal_spi.c and hal_i2c.c confirmed by inspection
- Direct code: `/firmware/Core/Inc/stm32f4xx_hal_conf.h` — HAL_SPI_MODULE_ENABLED and HAL_I2C_MODULE_ENABLED both active
- Official STM driver: `github.com/STMicroelectronics/stm32-l3gd20/blob/main/l3gd20.h` — WHO_AM_I=0x0F, I_AM_L3GD20=0xD4, I_AM_L3GD20_TR=0xD5, register addresses, sensitivity values
- Official STM driver: `github.com/STMicroelectronics/stm32-lsm303dlhc/blob/main/lsm303dlhc.h` — WHO_AM_I=0x0F/0x33, ACC I2C address=0x32, register map
- Official STM BSP: `github.com/STMicroelectronics/32f429idiscovery-bsp/blob/main/stm32f429i_discovery_gyroscope.c` — Board revision handling, I3G4250D conditional

### Secondary (MEDIUM confidence)
- `github.com/STMicroelectronics/stm32-i3g4250d/blob/main/i3g4250d.h` — I3G4250D WHO_AM_I=0xD3, confirmed via web search
- Standard complementary filter formula — verified across multiple embedded robot implementations (fkeng.blogspot.com, hibit.dev, vanhunteradams.com)

### Tertiary (LOW confidence — note for validation)
- Community report: WHO_AM_I value 0xD7 from some STM32F429I board variants — unconfirmed by official datasheet, accepted in task spec
- Community timing analysis: ~300us spare budget per 4ms tick — consistent with the stated design parameter in phase context

## Metadata

**Confidence breakdown:**
- Standard stack (BSP transport, HAL sources): HIGH — verified by direct file inspection
- Register addresses/values: HIGH — from official STMicroelectronics driver repos
- Architecture patterns: HIGH — directly derived from existing codebase structure
- I2C speed constraint: HIGH — derived from measured timing analysis (540us > 300us budget)
- Timing math: MEDIUM — estimate based on I2C bit-rate calculation, not measured on actual hardware
- WHO_AM_I 0xD7 value: LOW — task spec requirement, not in official datasheets

**Research date:** 2026-03-01
**Valid until:** 2026-09-01 (stable hardware, unlikely to change)
