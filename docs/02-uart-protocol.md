# UART Protocol Specification

## Physical Layer

- Interface: USART1 (PA9 TX, PA10 RX)
- Baud: 115200, 8N1
- Framing: newline-terminated ASCII strings (\n or \r\n)

## Host → Firmware Commands

### System Commands

| Command | Description | Example |
|---------|-------------|---------|
| `PING` | Health check | `PING` → `PONG` |
| `HELP` | List all commands | `HELP` → command list |

### Motor Commands

| Command | Description | Example |
|---------|-------------|---------|
| `MOTOR RUN <pwm>` | Open-loop run (-1000..+1000 permille) | `MOTOR RUN 500` |
| `MOTOR STOP` | Stop motor (coast) | `MOTOR STOP` |
| `MOTOR CHECK <pwm> <ms>` | Run motor, report encoder delta | `MOTOR CHECK 400 1500` |

### Encoder Commands

| Command | Description | Example |
|---------|-------------|---------|
| `ENCODER READ` | Read count + speed | `ENCODER READ` |
| `ENCODER RESET` | Zero encoder count | `ENCODER RESET` |

### Control Commands

| Command | Description | Example |
|---------|-------------|---------|
| `CTRL SPEED <cps>` | Start speed control (counts/sec) | `CTRL SPEED 500` |
| `CTRL POSITION <counts>` | Start position control | `CTRL POSITION 350` |
| `CTRL STOP` | Stop controller | `CTRL STOP` |
| `CTRL STATUS` | Report current state | `CTRL STATUS` |
| `CTRL GAINS SPEED <kp_x1000> <ki_x1000> [<kd_x1000>]` | Set speed gains | `CTRL GAINS SPEED 500 1750` |
| `CTRL GAINS POSITION <kp_x1000> [<ki_x1000>] <kd_x1000>` | Set position gains | `CTRL GAINS POSITION 1450 120` |

### Autotune Commands

| Command | Description | Example |
|---------|-------------|---------|
| `AUTOTUNE SPEED [method] [pwm] [ms]` | Auto-tune speed loop | `AUTOTUNE SPEED STEP 400 2000` |
| `AUTOTUNE POSITION` | Auto-tune position loop | `AUTOTUNE POSITION` |

Methods: `STEP` (default), `RELAY`, `COHENCOON`

### Streaming Commands

| Command | Description | Example |
|---------|-------------|---------|
| `STREAM START [period_ms]` | Start telemetry (min 20ms) | `STREAM START 20` |
| `STREAM STOP` | Stop streaming | `STREAM STOP` |

### LED Commands

| Command | Description |
|---------|-------------|
| `LED3 ON` | Turn on status LED |
| `LED3 OFF` | Turn off status LED |

## Firmware → Host Responses

### Acknowledgements

| Response | Description |
|----------|-------------|
| `OK <echo>` | Command succeeded |
| `ERR <description>` | Command failed |
| `PONG` | Ping response |
| `BOOT speed-position-controller v0.1.0` | Boot message |

### Telemetry Stream

```
TEL,<timestamp_ms>,<mode>,<target_x100>,<actual_x100>,<error_x100>,<pwm>,<count>,<speed_cps_x100>,<iterm_x100>
```

- Fields are integers (x100 = multiply by 100, decode by dividing by 100)
- Mode: `IDL`, `SPD`, `POS`, `ATN`, `OPN`
- Rate: configurable, minimum 20ms (50Hz)

### Data Responses

```
MOTORCHECK,pwm=<int>,dur_ms=<int>,delta=<int>,speed_cps=<int>
ENCODER,count=<int>,speed_cps_x100=<int>
PLANT,K=<float>,T=<float>,L=<float>,deadzone=<float>
GAINS,speed_kp=<int>,ki=<int>,kd=<int>
GAINS,pos_kp=<int>,ki=<int>,kd=<int>
STATUS,mode=<str>,speed_target=<int>,pos_target=<int>,count=<int>,speed_cps_x100=<int>,pwm=<int>,fault=<int>
ERR FAULT <code>
```

### Fault Codes

| Code | Meaning |
|------|---------|
| 0 | No fault |
| 1 | Encoder stall (motor running, no movement for 500ms) |
| 2 | Command timeout (no command for 10s) |
| 3 | Integral windup (saturated for 2s) |
