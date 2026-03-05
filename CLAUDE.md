# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project

Precision dual DC motor speed/position controller with synchronized operation. STM32F429I-DISC1 + 2x DBH-12V drivers + 2x GB37Y3530 motors (700 CPR encoder, 251 RPM).

## Build & Flash

```bash
cd firmware && make clean && make          # Build (output: build/dual-motor-controller.bin)
cd firmware && make flash                  # Flash via ST-Link
cd firmware && make size                   # Check binary size
```

Toolchain: `arm-none-eabi-gcc`, flash tool: `st-flash`. Target: Cortex-M4 with FPU, 180 MHz.

## Gate Verification

```bash
python3 -m host.gate_runner --port /dev/cu.usbmodem1103              # All 11 gates
python3 -m host.gate_runner --port /dev/cu.usbmodem1103 --gate 5     # Single gate
python3 -m host.gate_runner --port /dev/cu.usbmodem1103 --start 2 --end 6  # Range
```

Use `python3` (not `python`). Reports saved to `host/reports/`.

Gates 0-1: environment/comms, 2-4: motor/encoder/open-loop, 5-8: speed/position/autotune/dashboard, 9-10: sync/integration, 11: IMU.

## Auto-Tune Pipeline

```bash
python3 agents/run_autotune.py --port /dev/cu.usbmodem1103 --motor 1    # Single motor
python3 agents/run_autotune.py --port /dev/cu.usbmodem1103 --motor all  # Both + sync
```

## Web Dashboard

```bash
python3 -m host.dashboard.server --port /dev/cu.usbmodem1103
```

## Balance Test

```bash
python3 -m host.balance_test --port /dev/cu.usbmodem1103              # All 5 stages
python3 -m host.balance_test --port /dev/cu.usbmodem1103 --stage 3    # Single stage
```

Stages: 1=forward-only, 2=backward-only, 3=full balance (30s), 4=nudge recovery, 5=fall detection.

## Architecture

Three layers: **firmware/** (STM32 C), **host/** (Python tools), **agents/** (auto-tuning pipeline).

### Firmware

All motor hardware parameterized via `MotorConfig` structs. Per-motor global arrays: `g_motor[2]`, `g_encoder[2]`, `g_speed[2]`, `g_position[2]`, `g_safety[2]`.

Control hierarchy: `main.c` orchestrates → `uart_protocol.c` parses commands → dispatches to `motor_driver`, `speed_controller`, `position_controller`, `sync_controller`, `balance_controller`, or `autotune`. Position control cascades through speed control (PD generates speed setpoint for inner PI loop). Balance controller is a 3-loop cascade: velocity PI (50Hz, station-keeping) → balance PID (250Hz, tilt→speed) → speed PID (250Hz, speed→PWM). Includes slew-rate limiter and danger-zone Kp boost.

IMU: `imu_l3gd20.c` (on-board gyro via SPI5), `imu_lsm303d.c` (external accelerometer via I2C3), `imu_filter.c` (complementary filter, alpha=0.98 with accel, pure gyro fallback). LCD: `lcd_display.c` (ILI9341 via LTDC+SDRAM, 10Hz update).

Key rates: encoder poll 1kHz, control loop 250Hz, velocity loop 50Hz, telemetry 50Hz, LCD update 10Hz.

### Host

- `serial_link.py` — Thread-safe serial with background reader, queue-based polling
- `protocol.py` — Parses TEL/SYN/MOTORCHECK/PLANT frames into dataclasses
- `gates/base_gate.py` — Abstract base; gates inherit and implement `run(link, firmware_dir)`
- `dashboard/server.py` — FastAPI + WebSocket for real-time telemetry visualization
- `balance_test.py` — 5-stage incremental balance test (forward/backward/full/nudge/fall)

### Agents

`orchestrator.py` runs 7-stage pipeline per motor: system ID → initial gains → speed refinement (max 15 iterations) → speed validation → position tuning → final validation → sync tuning. Convergence: ITAE improvement <2% for 3 consecutive iterations.

## UART Protocol

Text-based, newline-terminated, 115200 8N1. Motor commands include ID: `MOTOR 1 RUN 300`, `CTRL 2 SPEED 500`. Sync commands: `SYNC SPEED 500`, `SYNC POSITION 350`, `SYNC RATIO 0.5 500`. Responses: `OK <echo>` or `ERR <description>`.

Telemetry values scaled x100 (divide by 100 for real value). Modes: IDL, SPD, POS, ATN, OPN.

## Default Gains

| Loop | Kp | Ki | Kd |
|------|-----|------|------|
| Speed | 0.50 | 1.75 | 0.00 |
| Position | 1.45 | 0.00 | 0.12 |
| Sync | 0.30 | 0.10 | 0.02 |
| Balance | 350 (CPS/deg) | 50 (CPS/deg·s) | 15 (CPS/deg/s gyro rate) |
| Balance Speed | 0.80 | 5.00 | 0.00 |
| Velocity Loop | 0.005 (deg/CPS) | 0.002 (deg/CPS·s) | — |

Balance architecture: 3-loop cascade — velocity (50Hz) → balance PID (250Hz) → speed PID (250Hz). Slew limiter: 15000 CPS/s. Danger zone at 25° (Kp×1.5). Fall threshold: 35°. See `docs/04-controller-design.md`.

Safety bounds — Speed: kp=[0.05,2.0], ki=[0.10,8.0], kd=[0.00,0.50]. Position: kp=[0.40,3.0], ki=[0.00,1.0], kd=[0.02,0.50].

## Hardware Pin Map

| | Motor 1 | Motor 2 |
|---|---------|---------|
| PWM | PB4 (TIM3_CH1) | PB7 (TIM4_CH2) |
| DIR | PA7/PA5 (A/B swapped for forward) | PD5/PD4 (A/B swapped for forward) |
| Encoder | PC4/PC5 (swapped to match dir) | PB8/PB9 (swapped to match dir) |
| UART | PA9 TX, PA10 RX (shared USART1) | |
| Gyro (SPI5) | PC1 (CS), PF7 (SCK), PF8 (MISO), PF9 (MOSI) | I3G4250D on-board |
| I2C3 | PA8 (SCL), PC9 (SDA) | External LSM303D accel |
| LCD | SPI5 shared, LTDC, SDRAM | ILI9341 on-board |
