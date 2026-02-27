# Gate-Based Verification System

## Overview

Gates are sequential verification steps that validate hardware, firmware, and software in order. Each gate must pass before proceeding to the next.

## Gate Definitions

| Gate | Name | What It Verifies | Pass Criteria |
|------|------|------------------|---------------|
| 0 | Environment | Toolchain, venv, firmware build | All tools found, firmware compiles |
| 1 | Board | PING→PONG, LED toggle, UART echo | PONG received within 1s |
| 2 | Motor | PWM sweep (+300, -300), direction | Motor spins both directions |
| 3 | Encoder | MOTOR CHECK → delta > 50, direction match | Encoder counts in correct direction |
| 4 | Open-Loop | Step response at 5 PWM levels, dead-zone | Plant gain K identified |
| 5 | Speed | AUTOTUNE SPEED → CTRL SPEED ±500 cps | SS error < 5%, no oscillation |
| 6 | Position | AUTOTUNE POSITION → CTRL POSITION ±350 | Position within ±5 counts, overshoot < 10% |
| 7 | Auto-Tune | All 3 autotune methods, cross-validate | All methods produce viable gains |
| 8 | Dashboard | Start server, WebSocket connect, receive telemetry | 10+ frames received in 2s |
| 9 | Integration | Full composite profile: speed + position steps | All segments meet criteria |

## Usage

```bash
# Run all gates
python -m host.gate_runner --port /dev/cu.usbmodem1403

# Run single gate
python -m host.gate_runner --port /dev/cu.usbmodem1403 --gate 5

# Resume from gate
python -m host.gate_runner --port /dev/cu.usbmodem1403 --start 4 --end 6
```

## Reports

Each gate generates a JSON report in `host/reports/`:
```
host/reports/gate_0_environment_20260228_143022.json
```

Report contains: pass/fail, duration, metrics, serial log, errors.

## Manual Verification

After each gate, you can manually verify using the UART terminal:
```bash
screen /dev/cu.usbmodem1403 115200
# Type: PING → expect PONG
# Type: MOTOR RUN 300 → motor should spin
# Type: MOTOR STOP
# Type: ENCODER READ → see count and speed
```
