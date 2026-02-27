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

- 4 real-time charts: Speed, Position, PWM, Error
- Controls: mode selector, target input, start/stop
- Gains: Kp/Ki/Kd inputs with Apply and Autotune buttons
- Connection: port selector and connect/disconnect
- Recording: start/stop CSV recording

## WebSocket API

**Endpoint**: `ws://host:port/ws`

**Telemetry Frame (JSON)**:
```json
{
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
