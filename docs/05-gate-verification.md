# Gate-Based Verification System

## Overview

Gates are sequential verification steps that validate hardware, firmware, and software in order. Each gate must pass before proceeding to the next. Gates 2-8 test both motors independently.

## Gate Definitions

| Gate | Name | What It Verifies | Pass Criteria |
|------|------|------------------|---------------|
| 0 | Environment | Toolchain, venv, firmware build | All tools found, firmware compiles |
| 1 | Board | PING→PONG, LED toggle, UART echo | PONG received within 1s |
| 2 | Motor | PWM sweep both motors (+300, -300) | Both motors spin both directions |
| 3 | Encoder | MOTOR CHECK for M1 & M2 → delta > 50 | Both encoders count correctly |
| 4 | Open-Loop | Step response at 5 PWM levels per motor | Plant gain K identified for both |
| 5 | Speed | AUTOTUNE + CTRL SPEED ±500 per motor | SS error < 5% for both motors |
| 6 | Position | AUTOTUNE + CTRL POSITION ±350 per motor | Within ±5 counts, overshoot < 10% |
| 7 | Auto-Tune | All 3 methods for both motors | All methods produce viable gains |
| 8 | Dashboard | Start server, WebSocket, receive telemetry | 10+ frames received in 2s |
| 9 | Sync | Speed sync, position sync, ratio sync | Speed sync < 25 cps, pos sync < 30 counts |
| 10 | Integration | Full dual-motor composite profile | All segments meet criteria |
| 11 | IMU | WHO_AM_I, 10s tilt stability | IMU responds, std_dev < 0.5 deg |

## Usage

```bash
# Run all gates (0-10)
python -m host.gate_runner --port /dev/cu.usbmodem1403

# Run single gate
python -m host.gate_runner --port /dev/cu.usbmodem1403 --gate 5

# Resume from gate
python -m host.gate_runner --port /dev/cu.usbmodem1403 --start 4 --end 6

# Run just the sync gate
python -m host.gate_runner --port /dev/cu.usbmodem1403 --gate 9
```

## Gate 9: Sync Tests

1. Autotune both motors (speed)
2. SYNC SPEED 500 → measure M1/M2 speed difference < 25 cps
3. Autotune both motors (position)
4. SYNC POSITION 350 → measure M1/M2 position difference < 30 counts
5. SYNC RATIO 0.5 500 → M2 tracks 50% of M1 speed, error < 50 cps

## Gate 10: Integration Test

1. Autotune both motors (speed + position)
2. Independent speed segments: M1 ±500 cps, M2 ±500 cps (SS error < 5%)
3. Sync speed segment: SYNC SPEED 500 (inter-motor diff < 25 cps)
4. Position segments: M1 +350, M2 +350 (within ±30 counts)

## Reports

Each gate generates a JSON report in `host/reports/`:
```
host/reports/gate_0_environment_20260301_143022.json
host/reports/gate_9_sync_20260301_150122.json
```

Report contains: pass/fail, duration, metrics, serial log, errors.

## Manual Verification

After each gate, you can manually verify using the UART terminal:
```bash
screen /dev/cu.usbmodem1403 115200
# Type: PING → expect PONG
# Type: MOTOR 1 RUN 300 → motor 1 should spin
# Type: MOTOR 2 RUN 300 → motor 2 should spin
# Type: MOTOR 1 STOP
# Type: MOTOR 2 STOP
# Type: ENCODER 1 READ → see count and speed for motor 1
# Type: ENCODER 2 READ → see count and speed for motor 2
# Type: SYNC SPEED 500 → both motors track 500 cps
# Type: SYNC STOP
```
