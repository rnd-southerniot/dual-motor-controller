# Getting Started

## Prerequisites

- STM32F429I-DISC1 board
- DBH-12V motor driver
- GB37Y3530 / FIT0186 class motor (12V, 251 RPM, 700 CPR encoder)
- 12V DC power supply
- USB-Serial adapter (FTDI/CH340/CP2102)
- Jumper wires

## Software Requirements

- `arm-none-eabi-gcc` (ARM GCC toolchain)
- `st-flash` (stlink tools)
- Python 3.10+
- `pip install -r host/requirements.txt`

## Hardware Setup

1. Connect motor to DBH-12V driver (OUT_A, OUT_B)
2. Connect 12V supply to DBH-12V VIN
3. Wire STM32 to DBH-12V:
   - PB4 → PWM/EN
   - PA5 → IN1
   - PA7 → IN2
4. Wire encoder to STM32:
   - Encoder A → PC4
   - Encoder B → PC5
   - Encoder VCC → 5V
   - Encoder GND → GND
5. Wire UART (USB-Serial):
   - PA9 (TX) → RX on adapter
   - PA10 (RX) → TX on adapter
   - GND → GND
6. Common ground between MCU, driver, supply, encoder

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

# Full gate verification
python -m host.gate_runner --port /dev/cu.usbmodem1403

# Web dashboard
python -m host.dashboard.server --port 8080 --serial-port /dev/cu.usbmodem1403
```

## Auto-Tune

```bash
python agents/run_autotune.py --port /dev/cu.usbmodem1403
```

This runs the full pipeline: system identification → initial gains → iterative refinement → cross-validation → position tuning → final report.
