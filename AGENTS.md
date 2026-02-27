# Dual Motor Controller - Agent Instructions

## Project Overview

This repository implements precision dual DC motor speed and position control with synchronized operation for the STM32F429I-DISC1 board with two DBH-12V motor drivers and two GB37Y3530 motors (700 CPR encoder, 251 RPM each).

## Architecture

- **firmware/**: STM32 C firmware with modular architecture (board_config, motor_config, motor_driver, encoder, pid_controller, speed_controller, position_controller, sync_controller, autotune, telemetry, safety)
- **host/**: Python host tools (serial_link, protocol parser, 11-gate verification, web dashboard, tuning)
- **agents/**: Multi-agent auto-tuning pipeline (orchestrator, speed_tuner, position_tuner, validator)

## Key Patterns

### Firmware Build
```bash
cd firmware && make clean && make && make flash
```

### Dual Motor Design
All motor-specific hardware is parameterized via `MotorConfig` structs. Global arrays:
`g_motor[2]`, `g_encoder[2]`, `g_speed[2]`, `g_position[2]`, `g_safety[2]`

### UART Protocol
All communication is text-based over USART1 at 115200 baud. Commands are newline-terminated.
Motor-addressed commands include motor ID: `MOTOR 1 RUN 300`, `CTRL 2 SPEED 500`.
Sync commands: `SYNC SPEED 500`, `SYNC POSITION 350`, `SYNC RATIO 0.5 500`.

### Telemetry Format
```
TEL,<motor_id>,<ms>,<mode>,<target_x100>,<actual_x100>,<err_x100>,<pwm>,<count>,<speed_x100>,<iterm_x100>
SYN,<ms>,<mode>,<target_x100>,<m1_actual_x100>,<m2_actual_x100>,<err_x100>,<coupling_x100>
```
Mode: IDL, SPD, POS, ATN, OPN

### Gate Verification
Gates run sequentially (0-10). Each gate validates prerequisites before proceeding.
Gates 2-8 test both motors. Gate 9 tests sync modes. Gate 10 is full integration.
```bash
python -m host.gate_runner --port /dev/cu.usbmodem1403
```

### Auto-Tune Pipeline
```bash
python agents/run_autotune.py --port /dev/cu.usbmodem1403 --motor 1
python agents/run_autotune.py --port /dev/cu.usbmodem1403 --motor all
```

## Default Gains (Proven Baselines)

- Speed: Kp=0.50, Ki=1.75, Kd=0.00
- Position: Kp=1.45, Ki=0.00, Kd=0.12

## Gain Safety Bounds

- Speed: kp=[0.05, 2.0], ki=[0.10, 8.0], kd=[0.00, 0.50]
- Position: kp=[0.40, 3.0], ki=[0.00, 1.0], kd=[0.02, 0.50]

## Hardware Notes

### Motor 1
- PWM on PB4 (TIM3_CH1), ~20 kHz
- Direction via PA5 (IN1) and PA7 (IN2)
- Encoder on PC4/PC5 with pull-ups, GPIO-polled at 500Hz

### Motor 2
- PWM on PD12 (TIM4_CH1), ~20 kHz
- Direction via PD14 (IN1) and PD15 (IN2)
- Encoder on PE9/PE11 with pull-ups, GPIO-polled at 500Hz

### Shared
- Control loop at 250Hz per motor, telemetry at 50Hz per motor
- UART on PA9/PA10 (USART1), 115200 8N1
- Sync controller cross-coupling PID at 250Hz (when active)
