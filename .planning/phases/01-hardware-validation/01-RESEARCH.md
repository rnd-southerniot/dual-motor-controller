# Phase 1: Hardware Validation - Research

**Researched:** 2026-03-01
**Domain:** STM32F429I-DISC1 firmware pin configuration, gate test infrastructure, IMU peripheral conflict audit
**Confidence:** HIGH — all findings from direct firmware source code inspection

## Summary

This phase has a single physical action (rewire Motor 2) and three verification/audit actions. The firmware pin configuration for Motor 2 is already correct in firmware — only the physical Dupont wires need moving. The I2C3 pins PA8/PC9 are confirmed conflict-free in the current firmware. The SPI5/GPIOF clock gap is a real gap but it is deferred to Phase 2 (when IMU code is written). The `HAL_Delay(300)` in `cmd_motor()` is real and noted but is only a problem during Phase 3 motor control, not Phase 1 gate tests.

The gate 3 test infrastructure is fully understood and prescribes exactly what "pass" means: `MOTOR CHECK 600 1500` must return `MOTORCHECK` with `delta > 50` and `delta > 0` for forward, `abs(delta) > 50` and `delta < 0` for reverse. Gate 3 runs both motors in sequence.

**Primary recommendation:** Rewire Motor 2 physical wires first, then re-run Gate 3 to confirm, then do the pin audit and chassis build in sequence.

## Standard Stack

### Verification Commands
| Tool | Command | Purpose |
|------|---------|---------|
| Gate runner | `python3 -m host.gate_runner --port /dev/cu.usbmodem1103 --gate 3` | Motor 2 encoder delta test |
| Gate runner | `python3 -m host.gate_runner --port /dev/cu.usbmodem1103 --gate 2` | Motor protocol + CHECK response |
| Serial manual | `MOTOR 1 CHECK 600 1500` via any serial terminal | Single motor direction check |
| Serial manual | `ENCODER 1 READ` | Read encoder count directly |

### No New Libraries Needed
Phase 1 is hardware verification only. No new firmware code is required unless a defect is found. The existing `gate_runner`, `serial_link`, and `protocol` modules are complete.

## Architecture Patterns

### Motor 2 Pin Configuration — Current State

The firmware in `board_config.h` is **already correct** with the new pins:

```c
// Source: firmware/Core/Inc/board_config.h lines 22-55
/* Motor 2 PWM (TIM4 CH2 on PB7) */
#define MOTOR2_PWM_GPIO_PORT    GPIOB
#define MOTOR2_PWM_PIN          GPIO_PIN_7
#define MOTOR2_PWM_AF           GPIO_AF2_TIM4
#define MOTOR2_PWM_TIMER        TIM4
#define MOTOR2_PWM_CHANNEL      TIM_CHANNEL_2

/* Motor 2 direction (PD4=IN1, PD5=IN2) */
#define MOTOR2_DIR_GPIO_PORT    GPIOD
#define MOTOR2_DIR_A_PIN        GPIO_PIN_4
#define MOTOR2_DIR_B_PIN        GPIO_PIN_5

/* Motor 2 encoder (PD7=ChA, PD11=ChB) */
#define MOTOR2_ENC_GPIO_PORT    GPIOD
#define MOTOR2_ENC_A_PIN        GPIO_PIN_7
#define MOTOR2_ENC_B_PIN        GPIO_PIN_11
```

GPIOD is clock-enabled in `board_config.c` (`__HAL_RCC_GPIOD_CLK_ENABLE()`). TIM4 is clock-enabled (`__HAL_RCC_TIM4_CLK_ENABLE()`). Everything is correct in firmware — only the physical wires are wrong.

**STALE COMMENT BUG:** `motor_config.c` line 19 has an outdated comment (`/* Motor 2: PD12 PWM (TIM4_CH1), PD14/PD15 dir, PE9/PE11 encoder */`) referencing the old conflicting pins. The struct fields below it are correct (they pull from board_config.h macros). This comment does not affect runtime behavior but should be corrected.

### I2C3 Pin Conflict Audit — CLEAR

From `stm32f429i_discovery.h` (the authoritative BSP header):

```c
// Source: firmware/Drivers/BSP/STM32F429I-Discovery/stm32f429i_discovery.h lines 143-158
#define DISCOVERY_I2Cx                          I2C3
#define DISCOVERY_I2Cx_SCL_PIN                  GPIO_PIN_8   // PA8
#define DISCOVERY_I2Cx_SCL_GPIO_PORT            GPIOA
#define DISCOVERY_I2Cx_SCL_SDA_AF               GPIO_AF4_I2C3
#define DISCOVERY_I2Cx_SDA_PIN                  GPIO_PIN_9   // PC9
#define DISCOVERY_I2Cx_SDA_GPIO_PORT            GPIOC
```

The board's own BSP defines I2C3 SCL=PA8, SDA=PC9. Cross-checking against all pins in `board_config.h`:
- PA8: Not claimed by any current peripheral (UART uses PA9/PA10, Motor 1 dir uses PA5/PA7, button uses PA0)
- PC9: Not claimed by any current peripheral (Motor 1 encoder uses PC4/PC5, gyro CS uses PC1, LCD NCS uses PC2)

**Finding:** PA8 and PC9 are confirmed conflict-free in the current firmware.

### SPI5 / GPIOF Clock Gap

The current `board_config.c` does NOT enable `__HAL_RCC_GPIOF_CLK_ENABLE()` or `__HAL_RCC_SPI5_CLK_ENABLE()`. The BSP stm32f429i_discovery.c `SPIx_MspInit()` calls `DISCOVERY_SPIx_CLK_ENABLE()` and `DISCOVERY_SPIx_GPIO_CLK_ENABLE()` internally when `SPIx_Init()` is called — so these clocks are only enabled on demand (when gyro or LCD IO is initialized). Since Phase 1 does not call any BSP gyro/LCD init functions, SPI5 and GPIOF remain un-clocked.

**Impact on Phase 1:** None. Phase 1 does not use SPI5 or GPIOF. This gap must be fixed in Phase 2 when IMU initialization code is written.

**Critical detail:** `DATA_IN_ExtSDRAM` is commented out (`/* #define DATA_IN_ExtSDRAM */`) and not defined in the Makefile (`C_DEFS` has no ExtSDRAM flag). Therefore `SystemInit_ExtMemCtl()` is never called. The GPIOF/GPIOD MODER register overwrites in that function (which would have reclaimed PF7/PF8/PF9 and various PD pins) do NOT execute. Motor 2 pins PD4, PD5, PD7, PD11 are safe.

### Gate 3 Pass Criteria — Exact

```python
# Source: host/gates/gate_3_encoder.py lines 36-65
# Forward test: MOTOR {id} CHECK 600 1500
#   MOTORCHECK line: parse_motor_check() returns mc.delta
#   PASS conditions: mc.delta > 50 AND mc.delta > 0
# Reverse test: MOTOR {id} CHECK -600 1500
#   PASS conditions: abs(mc.delta) > 50 AND mc.delta < 0
```

Gate 3 sends `MOTOR CHECK 600 1500` (PWM=600, duration=1500ms) for each motor. A delta of > 50 counts is required, which at 2231 CPR and 251 RPM no-load is easily achievable in 1.5 seconds if the motor actually spins. PWM 300 is explicitly noted in CLAUDE.md as below deadzone — Gate 3 correctly uses 600.

The `MOTORCHECK` response format (from `main.c` `cmd_motor()` line 161):
```
MOTORCHECK,{motor_id},pwm={pwm},dur_ms={dur_ms},delta={delta},speed_cps={speed_cps}
```

### HAL_Delay(300) in cmd_motor()

```c
// Source: firmware/Core/Src/main.c line 163
// Inside the MOTOR CHECK handler, after UART send:
HAL_Delay(300);
```

This is a 300ms blocking delay after the `MOTORCHECK` response is sent. It blocks the main loop (including encoder polling and UART RX) for 300ms after each CHECK command. Gate 3 sends two CHECK commands per motor (forward + reverse), so this adds ~1.2 seconds of blocked time during Gate 3.

**Impact on Phase 1 Gate 3:** The gate's `wait_s=2.5` timeout accounts for this — the gate waits 2.5 seconds for the response. Gate 3 will pass correctly despite the delay.

**Impact on Phase 3 balance controller:** This delay is fatal — a 300ms stall would cause the robot to fall. It MUST be removed before writing balance code. Phase 1 should note the location but not remove it yet (it may serve as inter-command settling time that gate tests accidentally depend on).

### Motor Direction Convention

From `motor_driver.c` `Motor_SetOutput()`:
```c
// Source: firmware/Core/Src/motor_driver.c lines 77-86
if (bounded > 0) {
    // IN1 = SET, IN2 = RESET -> this is "forward" in firmware
    HAL_GPIO_WritePin(drv->dir_port, drv->dir_a_pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(drv->dir_port, drv->dir_b_pin, GPIO_PIN_RESET);
} else if (bounded < 0) {
    // IN1 = RESET, IN2 = SET -> this is "reverse" in firmware
    HAL_GPIO_WritePin(drv->dir_port, drv->dir_a_pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(drv->dir_port, drv->dir_b_pin, GPIO_PIN_SET);
}
```

Positive PWM = IN1 high, IN2 low = physical rotation direction for that H-bridge. Whether positive PWM produces vehicle-forward depends on physical motor mounting orientation on the chassis.

Gate 3 REQUIRES positive PWM produces positive encoder delta for both motors (after Gate 3's forward test with PWM=600). If one motor is mounted reversed relative to the other, its encoder will produce negative delta for positive PWM — Gate 3 will fail for that motor's direction check.

**Resolution:** Motor direction convention is determined during chassis assembly (task 01-04). If a motor is mounted reversed, either (a) swap the two DIR wires on the H-bridge, or (b) negate the speed setpoint in software for that motor. Option (a) is preferred as it keeps firmware symmetric.

### Board Clock Enables — Current Coverage

From `board_config.c`:
```c
// Source: firmware/Core/Src/board_config.c lines 44-52
__HAL_RCC_GPIOA_CLK_ENABLE();   // UART TX/RX, Motor 1 dir, button
__HAL_RCC_GPIOB_CLK_ENABLE();   // Motor 1 and Motor 2 PWM
__HAL_RCC_GPIOC_CLK_ENABLE();   // Motor 1 encoder, gyro CS, LCD NCS
__HAL_RCC_GPIOD_CLK_ENABLE();   // Motor 2 dir + encoder
__HAL_RCC_GPIOG_CLK_ENABLE();   // LEDs
__HAL_RCC_TIM3_CLK_ENABLE();    // Motor 1 PWM timer
__HAL_RCC_TIM4_CLK_ENABLE();    // Motor 2 PWM timer
```

Missing for future phases (Phase 2 IMU work):
- `__HAL_RCC_GPIOF_CLK_ENABLE()` — SPI5 data pins PF7/PF8/PF9
- `__HAL_RCC_SPI5_CLK_ENABLE()` — L3GD20 gyro interface
- `__HAL_RCC_I2C3_CLK_ENABLE()` — LSM303DLHC accel/mag (called internally by BSP I2Cx_MspInit, but not in board_config)

## Don't Hand-Roll

| Problem | Don't Build | Use Instead | Why |
|---------|-------------|-------------|-----|
| Motor encoder check | Custom serial script | Gate 3 (`host/gates/gate_3_encoder.py`) | Already handles reset, forward/reverse, delta parse, pass criteria |
| Motor spin check | Manual PWM and observe | Gate 2 + Gate 3 in sequence | Gate 2 checks protocol, Gate 3 checks encoder response |
| Pin conflict analysis | Manual STM32 AF table lookup | Read `board_config.h` + `stm32f429i_discovery.h` directly | Both files enumerate all pin assignments in one place |
| I2C bus wiring for LSM303DLHC | New wiring harness | On-board BSP I2C3 (PA8/PC9 already on discovery PCB) | I2C3 is a fixed on-board bus to the LSM303DLHC — no external wiring needed |

## Common Pitfalls

### Pitfall 1: Assuming DATA_IN_ExtSDRAM overwrites GPIOD/GPIOF
**What goes wrong:** Reading `system_stm32f4xx.c` shows `SystemInit_ExtMemCtl()` configuring PD0/PD1/PD8-10/PD14/PD15 as AF (SDRAM). This would conflict with Motor 2 direction (PD4/PD5) and encoder (PD7/PD11) if it ran.
**Why it happens:** The function looks active in the source.
**How to avoid:** `DATA_IN_ExtSDRAM` is commented out on line 1 of system_stm32f4xx.c AND not in Makefile `C_DEFS`. `SystemInit_ExtMemCtl()` is never compiled in. PD4, PD5, PD7, PD11 are safe.
**Warning signs:** If Gate 3 Motor 2 still returns delta=0 after physical rewire, re-check for this define.

### Pitfall 2: Confusing `motor_config.c` comment with actual pin assignment
**What goes wrong:** Line 19 of `motor_config.c` says "PD12 PWM (TIM4_CH1), PD14/PD15 dir, PE9/PE11 encoder" — these are the OLD conflicting pins.
**Why it happens:** Comment was not updated when `board_config.h` was updated.
**How to avoid:** The struct fields use macros from `board_config.h`, which are correct. The comment is wrong, the code is right. Update the comment during Phase 1 firmware fixes.
**Warning signs:** Anyone reading the comment will think the old pins are still used.

### Pitfall 3: Testing motor direction before chassis is assembled
**What goes wrong:** Gate 3 requires both motors to produce positive delta for positive PWM. But which physical spin direction is "forward" for vehicle motion cannot be known until motors are mounted on chassis.
**Why it happens:** The gate test conflates "encoder works" with "direction is correct."
**How to avoid:** Gate 3 forward/reverse checks test that encoder responds to motor spin correctly — this passes as long as the encoder wiring is correct. The vehicle-forward direction check (HW-02) is a separate observation made with chassis assembled (task 01-04), done visually by spinning each motor and observing which vehicle direction results.

### Pitfall 4: HAL_Delay(300) breaking future motor commands during tests
**What goes wrong:** After a `MOTOR CHECK` response is sent, the MCU blocks for 300ms. If a second command is sent during this window, it is queued in the ISR ring buffer (256 bytes) and processed after the delay ends.
**Why it happens:** The delay was presumably added as post-test settling time.
**How to avoid:** Gate 3 already has `time.sleep(0.5)` between forward and reverse tests (line 52). The existing timing is fine for Phase 1. Do NOT remove `HAL_Delay(300)` in Phase 1 — defer to Phase 3.

### Pitfall 5: SPI5 pins reclaimed by board SDRAM (only if ExtSDRAM enabled)
**What goes wrong:** PF7/PF8/PF9 are set to AF (FMC) by `SystemInit_ExtMemCtl()`.
**Why it happens:** The STM32F429I-DISC1 has on-board SDRAM and the file conditionally configures it.
**How to avoid:** `DATA_IN_ExtSDRAM` is not defined. PF7/PF8/PF9 remain free for SPI5. This only becomes relevant when adding IMU code in Phase 2.

## Code Examples

### Running Gate 3 for Motor 2 Only (manual verification approach)
```bash
# Source: host/gates/gate_3_encoder.py — gate always runs both motors
# To test Motor 2 quickly via serial terminal:
python3 -c "
import serial, time
s = serial.Serial('/dev/cu.usbmodem1103', 115200, timeout=2)
time.sleep(0.5)
s.write(b'ENCODER 2 RESET\n')
time.sleep(0.3)
s.write(b'MOTOR 2 CHECK 600 1500\n')
time.sleep(3)
print(s.read(s.in_waiting).decode())
s.close()
"
```

### Checking Direction Convention (after chassis assembly)
```
# Send via serial terminal (115200 8N1):
MOTOR 1 RUN 500     -> observe physical spin direction
MOTOR 1 STOP
MOTOR 2 RUN 500     -> observe physical spin direction
MOTOR 2 STOP
# If one motor spins opposite to expected vehicle-forward:
# swap IN1/IN2 wires on that motor's H-bridge
```

### Confirming I2C3 Pin Availability (grep audit)
```bash
# From project root:
grep -r "PIN_8\|GPIO_PIN_8\|PA8" firmware/Core/Inc/board_config.h
grep -r "PIN_9\|GPIO_PIN_9\|PC9" firmware/Core/Inc/board_config.h
# Both should return NO matches -> pins are free
```

## State of the Art

| Old Configuration | Current Configuration | When Changed | Impact |
|-------------------|----------------------|--------------|--------|
| Motor 2: PD12/PD14/PD15/PE9/PE11 | Motor 2: PB7/PD4/PD5/PD7/PD11 | 2026-03-01 commit 882a7ba | Eliminates SDRAM/LCD conflicts |
| Single motor controller | Dual motor controller | commit a6ade1a | Adds g_motor[2] arrays, NUM_MOTORS=2 |

**Known stale artifacts:**
- `motor_config.c` line 19 comment: references old pins — update to PB7/PD4/PD5/PD7/PD11
- Physical Motor 2 wires: still on old pins — must be rerouted before gate 3 retest

## Open Questions

1. **Motor mounting orientation on chassis (HW-02)**
   - What we know: positive PWM=IN1 high, IN2 low; encoder polarity matches motor direction
   - What's unclear: which physical direction produces vehicle-forward for each motor — depends on how motors are mounted
   - Recommendation: Observe during chassis assembly (task 01-04); swap H-bridge IN1/IN2 wires if a motor's sign is wrong

2. **Balance point angle (HW-04)**
   - What we know: balance point is not 0 degrees — depends on center of mass position
   - What's unclear: exact trim angle before IMU is running
   - Recommendation: Measure by hand-hold during task 01-04; record rough angle (e.g., "tilts ~5 degrees forward when upright") for Phase 2 use

## Sources

### Primary (HIGH confidence)
- `firmware/Core/Inc/board_config.h` — all Motor 1/Motor 2 pin definitions, clock settings
- `firmware/Core/Src/board_config.c` — GPIO and timer clocks enabled at init
- `firmware/Core/Src/motor_config.c` — MotorConfig structs (structs are correct; comment on line 19 is stale)
- `firmware/Core/Src/motor_driver.c` — Motor_SetOutput direction logic (lines 77-86)
- `firmware/Core/Src/encoder.c` — Encoder_Poll software quadrature decode
- `firmware/Core/Src/main.c` — cmd_motor() MOTOR CHECK handler, HAL_Delay(300) at line 163
- `firmware/Core/Src/system_stm32f4xx.c` — DATA_IN_ExtSDRAM commented out at line 55
- `firmware/Makefile` — C_DEFS confirms no DATA_IN_ExtSDRAM, no ExtSRAM
- `firmware/Drivers/BSP/STM32F429I-Discovery/stm32f429i_discovery.h` — I2C3 PA8/PC9, SPI5 PF7/PF8/PF9
- `firmware/Drivers/BSP/STM32F429I-Discovery/stm32f429i_discovery.c` — SPIx_MspInit enables GPIOF/SPI5 clocks on demand
- `host/gates/gate_3_encoder.py` — Gate 3 exact pass criteria (delta > 50, direction check)
- `host/gates/gate_2_motor.py` — Gate 2 protocol check

## Metadata

**Confidence breakdown:**
- Motor 2 pin config (firmware): HIGH — read directly from board_config.h and motor_config.c
- I2C3 PA8/PC9 conflict status: HIGH — cross-checked all current pin assignments vs I2C3 pins
- SPI5/GPIOF clock gap: HIGH — confirmed absent in board_config.c, confirmed BSP enables on demand
- DATA_IN_ExtSDRAM safety: HIGH — confirmed commented out in source and absent from Makefile C_DEFS
- HAL_Delay(300) location and impact: HIGH — read directly from main.c line 163
- Gate 3 pass criteria: HIGH — read directly from gate_3_encoder.py
- Motor direction convention after chassis assembly: LOW — physically unknowable until motors are mounted

**Research date:** 2026-03-01
**Valid until:** Indefinite for firmware facts; re-verify if any new commits change board_config.h or motor_config.c
