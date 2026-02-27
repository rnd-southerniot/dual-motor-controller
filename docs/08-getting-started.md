# Getting Started

## Prerequisites

- STM32F429I-DISC1 board
- 2x DBH-12V motor drivers
- 2x GB37Y3530 / FIT0186 class motors (12V, 251 RPM, 700 CPR encoder)
- 12V DC power supply (sufficient for both motors)
- USB-Serial adapter (FTDI/CH340/CP2102)
- Jumper wires

## Software Requirements

- `arm-none-eabi-gcc` (ARM GCC toolchain)
- `st-flash` (stlink tools)
- Python 3.10+
- `pip install -r host/requirements.txt`

## Hardware Setup

### Motor 1
1. Connect motor 1 to DBH-12V driver #1 (OUT_A, OUT_B)
2. Connect 12V supply to DBH-12V #1 VIN
3. Wire STM32 to DBH-12V #1:
   - PB4 → PWM/EN
   - PA5 → IN1
   - PA7 → IN2
4. Wire encoder 1 to STM32:
   - Encoder A → PC4
   - Encoder B → PC5
   - Encoder VCC → 5V, GND → GND

### Motor 2
5. Connect motor 2 to DBH-12V driver #2 (OUT_A, OUT_B)
6. Connect 12V supply to DBH-12V #2 VIN
7. Wire STM32 to DBH-12V #2:
   - PD12 → PWM/EN
   - PD14 → IN1
   - PD15 → IN2
8. Wire encoder 2 to STM32:
   - Encoder A → PE9
   - Encoder B → PE11
   - Encoder VCC → 5V, GND → GND

### Common
9. Wire UART (USB-Serial):
   - PA9 (TX) → RX on adapter
   - PA10 (RX) → TX on adapter
   - GND → GND
10. Common ground between MCU, both drivers, supply, both encoders

## Build & Flash

```bash
cd firmware
make          # Build
make flash    # Flash to board
```

## Verify

```bash
# Quick UART check
screen /dev/cu.usbmodem1403 115200
# Type: PING
# Expect: PONG

# Test motor 1
# Type: MOTOR 1 RUN 300 → motor 1 spins
# Type: MOTOR 1 STOP

# Test motor 2
# Type: MOTOR 2 RUN 300 → motor 2 spins
# Type: MOTOR 2 STOP

# Test sync
# Type: SYNC SPEED 500 → both motors track 500 cps
# Type: SYNC STOP

# Full gate verification (all 11 gates)
python -m host.gate_runner --port /dev/cu.usbmodem1403

# Web dashboard
python -m host.dashboard.server --port 8080 --serial-port /dev/cu.usbmodem1403
```

## Auto-Tune

```bash
# Tune motor 1 (default)
python agents/run_autotune.py --port /dev/cu.usbmodem1403

# Tune motor 2
python agents/run_autotune.py --port /dev/cu.usbmodem1403 --motor 2

# Tune both motors + sync validation
python agents/run_autotune.py --port /dev/cu.usbmodem1403 --motor all
```

This runs the full pipeline: system identification → initial gains → iterative refinement → cross-validation → position tuning → final report. With `--motor all`, it also validates sync performance.
