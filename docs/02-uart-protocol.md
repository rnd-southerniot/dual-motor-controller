# UART Protocol Specification

## Physical Layer

- Interface: USART1 (PA9 TX, PA10 RX)
- Baud: 115200, 8N1
- Framing: newline-terminated ASCII strings (\n or \r\n)

## Motor Addressing

All motor-specific commands include a motor ID (1 or 2) after the command group.
Commands without a motor ID default to motor 1 for backward compatibility.

## Host → Firmware Commands

### System Commands

| Command | Description | Example |
|---------|-------------|---------|
| `PING` | Health check | `PING` → `PONG` |
| `HELP` | List all commands | `HELP` → command list |

### Motor Commands

| Command | Description | Example |
|---------|-------------|---------|
| `MOTOR <id> RUN <pwm>` | Open-loop run (-1000..+1000 permille) | `MOTOR 1 RUN 500` |
| `MOTOR <id> STOP` | Stop motor (coast) | `MOTOR 2 STOP` |
| `MOTOR <id> CHECK <pwm> <ms>` | Run motor, report encoder delta | `MOTOR 1 CHECK 400 1500` |

### Encoder Commands

| Command | Description | Example |
|---------|-------------|---------|
| `ENCODER <id> READ` | Read count + speed | `ENCODER 1 READ` |
| `ENCODER <id> RESET` | Zero encoder count | `ENCODER 2 RESET` |

### Control Commands

| Command | Description | Example |
|---------|-------------|---------|
| `CTRL <id> SPEED <cps>` | Start speed control (counts/sec) | `CTRL 1 SPEED 500` |
| `CTRL <id> POSITION <counts>` | Start position control | `CTRL 2 POSITION 350` |
| `CTRL <id> STOP` | Stop controller | `CTRL 1 STOP` |
| `CTRL <id> STATUS` | Report current state | `CTRL 1 STATUS` |
| `CTRL <id> GAINS SPEED <kp> <ki> [<kd>]` | Set speed gains (x1000) | `CTRL 1 GAINS SPEED 500 1750` |
| `CTRL <id> GAINS POSITION <kp> [<ki>] <kd>` | Set position gains (x1000) | `CTRL 2 GAINS POSITION 1450 120` |

### Autotune Commands

| Command | Description | Example |
|---------|-------------|---------|
| `AUTOTUNE <id> SPEED [method] [pwm] [ms]` | Auto-tune speed loop | `AUTOTUNE 1 SPEED STEP 400 2000` |
| `AUTOTUNE <id> POSITION` | Auto-tune position loop | `AUTOTUNE 2 POSITION` |

Methods: `STEP` (default), `RELAY`, `COHENCOON`

### Sync Commands

| Command | Description | Example |
|---------|-------------|---------|
| `SYNC SPEED <cps>` | Both motors track same speed | `SYNC SPEED 500` |
| `SYNC POSITION <counts>` | Both motors go to same position | `SYNC POSITION 350` |
| `SYNC RATIO <ratio> <cps>` | M1 at speed, M2 at ratio * speed | `SYNC RATIO 0.5 500` |
| `SYNC STOP` | Return to independent mode | `SYNC STOP` |
| `SYNC STATUS` | Report sync state | `SYNC STATUS` |

### Streaming Commands

| Command | Description | Example |
|---------|-------------|---------|
| `STREAM START [period_ms]` | Start telemetry (min 20ms) | `STREAM START 20` |
| `STREAM STOP` | Stop streaming | `STREAM STOP` |

### Balance Commands

| Command | Description | Example |
|---------|-------------|---------|
| `BAL START` | Start balance controller | `BAL START` |
| `BAL STOP` | Stop balance controller | `BAL STOP` |
| `BAL STATUS` | Report balance state, tilt, velocity setpoint | `BAL STATUS` |
| `BAL TRIM <deg_x100>` | Set manual tilt offset | `BAL TRIM 50` (0.5 deg) |
| `BAL GAINS <kp> [<ki>] <kd>` | Set balance PID gains (x1000) | `BAL GAINS 350000 50000 15000` |
| `BAL VEL <kp_x1000> [<ki_x1000>]` | Set velocity loop gains (x1000) | `BAL VEL 5 2` (Kp=0.005, Ki=0.002) |

### IMU Commands

| Command | Description | Example |
|---------|-------------|---------|
| `IMU READ` | Read tilt angle | `IMU READ` → `IMU,tilt_deg_x100=150` |
| `IMU RAW` | Raw sensor data (gyro + accel) | `IMU RAW` |
| `IMU RECAL` | Recalibrate gyro bias (~1s) | `IMU RECAL` |
| `IMU SCAN` | I2C bus scan | `IMU SCAN` → `I2C_SCAN: 0x3A 0x82` |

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
| `BOOT dual-motor-controller v0.2.0` | Boot message |

### Telemetry Stream

Per-motor telemetry (two lines per cycle when streaming):
```
TEL,<motor_id>,<timestamp_ms>,<mode>,<target_x100>,<actual_x100>,<error_x100>,<pwm>,<count>,<speed_cps_x100>,<iterm_x100>
```

Sync telemetry (when sync mode is active):
```
SYN,<timestamp_ms>,<mode>,<target_x100>,<m1_actual_x100>,<m2_actual_x100>,<error_x100>,<coupling_x100>
```

- Fields are integers (x100 = multiply by 100, decode by dividing by 100)
- Mode: `IDL`, `SPD`, `POS`, `ATN`, `OPN`
- motor_id: 1 or 2
- Rate: configurable, minimum 20ms (50Hz)

Balance telemetry (when balance mode active):
```
BAL,<timestamp_ms>,<state>,<tilt_x100>,<rate_x100>,<setpoint_x100>,<speed_cmd_x100>,<speed0_x100>,<speed1_x100>,<pwm0>,<pwm1>
```

- State: `IDL`, `ARM`, `BAL`, `FLN`
- rate_x100: gyro rate (deg/s x100) — D-term input
- speed_cmd_x100: balance PID output (CPS x100) — before split to motors
- pwm0, pwm1: actual PWM permille (-1000..+1000)

IMU data response (`IMU RAW`):
```
IMU_RAW,gwho=0xD3,awho=0x00,gx=<x100>,gy=<x100>,gz=<x100>,ax=<x1000>,ay=<x1000>,az=<x1000>,tilt=<x100>
LSM303D,who=0x49,ax=<x1000>,ay=<x1000>,az=<x1000>
```

### Data Responses

```
MOTORCHECK,<motor_id>,pwm=<int>,dur_ms=<int>,delta=<int>,speed_cps=<int>
ENCODER,<motor_id>,count=<int>,speed_cps_x100=<int>
PLANT,K=<float>,T=<float>,L=<float>,deadzone=<float>
GAINS,speed_kp=<int>,ki=<int>,kd=<int>
GAINS,pos_kp=<int>,ki=<int>,kd=<int>
STATUS,<motor_id>,mode=<str>,speed_target=<int>,pos_target=<int>,count=<int>,speed_cps_x100=<int>,pwm=<int>,fault=<int>
ERR FAULT <code>
```

### Fault Codes

| Code | Meaning |
|------|---------|
| 0 | No fault |
| 1 | Encoder stall (motor running, no movement for 500ms) |
| 2 | Command timeout (no command for 10s) |
| 3 | Integral windup (saturated for 2s) |
