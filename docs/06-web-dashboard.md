# Web Dashboard

## Architecture

```
STM32 --UART--> serial_bridge.py --async queue--> FastAPI server
                                                      |
                                           WebSocket /ws (JSON frames)
                                                      |
                                              Browser (uPlot charts)
```

## Running

```bash
python -m host.dashboard.server --port 8080 --serial-port /dev/cu.usbmodem1403
# Open http://localhost:8080
```

## Dashboard Layout

Dual-column chart layout with per-motor visualization:

```
┌─────────────────────────────────────────────────────────┐
│  Dual Motor Controller          [REC 0]  ● Connected    │
├────────────────────────┬────────────────────────────────┤
│       MOTOR 1          │         MOTOR 2                │
├────────────────────────┼────────────────────────────────┤
│  Speed (counts/s)      │  Speed                         │
│  [chart: actual+target]│  [chart: actual+target]        │
├────────────────────────┼────────────────────────────────┤
│  Position (counts)     │  Position                      │
│  [chart: count]        │  [chart: count]                │
├────────────────────────┼────────────────────────────────┤
│  PWM Output            │  PWM Output                    │
│  [chart: pwm]          │  [chart: pwm]                  │
├────────────────────────┼────────────────────────────────┤
│  Error                 │  Error                         │
│  [chart: error]        │  [chart: error]                │
├────────────────────────┴────────────────────────────────┤
│  Sync (M1 vs M2)                                        │
│  [chart: M1 actual, M2 actual, sync error]              │
├─────────┬───────────┬──────────────┬────────────────────┤
│Connect  │Control    │PID Gains     │Sync Control        │
│[port]   │[motor 1/2]│[Kp Ki Kd]   │[speed/pos/ratio]   │
│[baud]   │[speed/pos]│[Apply]       │[target] [ratio]    │
│[connect]│[target]   │[Autotune]    │[Start] [Stop]      │
│[record] │[start]    │              │                    │
│[stream] │[stop]     │              │                    │
└─────────┴───────────┴──────────────┴────────────────────┘
│  Ready                                                   │
└──────────────────────────────────────────────────────────┘
```

### Controls

- **Motor selector**: Choose Motor 1 or Motor 2 for targeted commands
- **Control mode**: Speed or Position with target input and unit selector
- **PID Gains**: Per-motor Kp/Ki/Kd with Apply and Autotune buttons
- **Sync controls**: Sync mode (speed/position/ratio), target, ratio input
- **Connection**: Port selector, baud, connect/disconnect, stream, record

## WebSocket API

**Endpoint**: `ws://host:port/ws`

**Telemetry Frame (JSON)** — one per motor per cycle:
```json
{
  "type": "tel",
  "motor_id": 1,
  "timestamp_ms": 12345,
  "mode": "SPD",
  "target": 5.00,
  "actual": 4.85,
  "error": 0.15,
  "pwm": 245,
  "count": 1234,
  "speed_cps": 485.0,
  "iterm": 23.5
}
```

**Sync Frame (JSON)** — when sync mode is active:
```json
{
  "type": "syn",
  "timestamp_ms": 12345,
  "mode": "SPD",
  "target": 5.00,
  "m1_actual": 4.85,
  "m2_actual": 4.90,
  "error": 0.05,
  "coupling": 1.20
}
```

## REST API

| Method | Path | Description |
|--------|------|-------------|
| GET | /api/ports | List serial ports |
| POST | /api/connect | Connect `{port, baud}` |
| POST | /api/disconnect | Disconnect |
| GET | /api/status | Connection state |
| POST | /api/command | Send raw UART command |
| POST | /api/record/start | Start CSV recording |
| POST | /api/record/stop | Stop recording |
| GET | /api/recordings | List saved CSVs |

## Technology

- Backend: FastAPI + uvicorn
- Serial: pyserial with threading
- Frontend: Vanilla JS + uPlot (MIT, ~35KB)
- No build step required
