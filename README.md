# motor-dual-controller

Dual independent DC motor controller for differential-drive robots. Synchronized speed control with per-channel PID and deadband compensation.

## Overview

| Attribute | Value |
|-----------|-------|
| Platform  | RP2040 |
| Language  | MicroPython |
| Channels  | 2 independent |
| Group     | `hw-motors` |

## Features

- Independent PWM + direction per channel
- Per-channel PID velocity control
- Deadband compensation for low-speed accuracy
- Synchronized speed commands for straight-line drive
- UART command interface

## Hardware

- RP2040 Pico
- Dual H-bridge (L298N or TB6612FNG)
- 2× DC gear motors with encoders
- 7.4V LiPo or 2S battery pack

## Pin Assignment

| Signal | Channel A | Channel B |
|--------|-----------|-----------|
| PWM    | GP0 | GP2 |
| DIR1   | GP1 | GP3 |
| DIR2   | GP4 | GP5 |
| ENC_A  | GP6 | GP8 |
| ENC_B  | GP7 | GP9 |

## Getting Started

```bash
git clone https://github.com/rnd-southerniot/motor-dual-controller
cd motor-dual-controller
mpremote cp -r src/ :
```

## Commands

| Command | Description |
|---------|-------------|
| `DRIVE 80 80` | Both motors 80% forward |
| `TURN 60 -60` | Spin in place |
| `STOP` | Emergency stop |

## License

MIT
