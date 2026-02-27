# Speed-Position Controller - Agent Instructions

## Project Overview

This repository implements precision DC motor speed and position control for the STM32F429I-DISC1 board with DBH-12V motor driver and GB37Y3530 motor (700 CPR encoder, 251 RPM).

## Architecture

- **firmware/**: STM32 C firmware with modular architecture (board_config, motor_driver, encoder, pid_controller, speed_controller, position_controller, autotune, telemetry, safety)
- **host/**: Python host tools (serial_link, protocol parser, gate verification, web dashboard, tuning)
- **agents/**: Multi-agent auto-tuning pipeline (orchestrator, speed_tuner, position_tuner, validator)

## Key Patterns

### Firmware Build
```bash
cd firmware && make clean && make && make flash
```

### UART Protocol
All communication is text-based over USART1 at 115200 baud. Commands are newline-terminated. Responses prefixed with OK, ERR, or data type (TEL, MOTORCHECK, ENCODER, PLANT, GAINS).

### Telemetry Format
```
TEL,<ms>,<mode>,<target_x100>,<actual_x100>,<err_x100>,<pwm>,<count>,<speed_x100>,<iterm_x100>
```
Mode: IDL, SPD, POS, ATN, OPN

### Gate Verification
Gates run sequentially (0-9). Each gate validates prerequisites before proceeding. Run with:
```bash
python -m host.gate_runner --port /dev/cu.usbmodem1403
```

### Auto-Tune Pipeline
```bash
python agents/run_autotune.py --port /dev/cu.usbmodem1403
```

## Default Gains (Proven Baselines)

- Speed: Kp=0.50, Ki=1.75, Kd=0.00
- Position: Kp=1.45, Ki=0.00, Kd=0.12

## Gain Safety Bounds

- Speed: kp=[0.05, 2.0], ki=[0.10, 8.0], kd=[0.00, 0.50]
- Position: kp=[0.40, 3.0], ki=[0.00, 1.0], kd=[0.02, 0.50]

## Hardware Notes

- Motor PWM on PB4 (TIM3_CH1), ~20 kHz
- Direction via PA5 (IN1) and PA7 (IN2)
- Encoder on PC4/PC5 with pull-ups, GPIO-polled at 500Hz
- Control loop at 250Hz, telemetry at 50Hz
- UART on PA9/PA10 (USART1), 115200 8N1
