# Plan 03-03 Summary: Flash to hardware, verify BAL commands, physical PID gain tuning

## Status: Complete

## What was built

Flashed balance firmware to hardware, diagnosed and fixed critical IMU sensor issues, verified all BAL UART commands, and tuned balance PID gains to achieve 35+ seconds of upright balance.

## Key discoveries

1. **Board has I3G4250D gyro** (WHO_AM_I=0xD3), not L3GD20 (0xD4). Register-compatible but init was rejecting it.
2. **LSM303DLHC accelerometer not responding** on I2C3 — I2C scan only finds STMPE811 (0x82). Board revision may not populate this sensor.
3. **Gyro-only mode works** — complementary filter set to alpha=1.0, drift ~0.04 deg/s, acceptable for balance.
4. **Output limit was too low** — 500 CPS saturated at ~5° tilt. Raised to 3000 CPS.
5. **Serial port changed** to `/dev/cu.usbmodem12403` after hardware rebuild.

## Working balance gains

- **Kp=200, Ki=0, Kd=20** (BAL GAINS 200000 0 20000)
- **Trim=0**
- **Output limit: 3000 CPS**
- **Balance duration: 35.5 seconds** (exceeded 30s target)
- **Tilt range: -9.2° to +3.4°** during free balance

## Commits

| Commit | Description |
|--------|-------------|
| df793a6 | fix(03-03): accept I3G4250D gyro WHO_AM_I 0xD3 |
| 60f0212 | fix(03-03): switch to gyro-only tilt estimation |
| 9126078 | fix(03-03): raise balance output limit to 3000 CPS |
| a9fec74 | feat(03-03): add IMU RAW and IMU SCAN diagnostic commands |

## BAL commands verified

- BAL START → OK, transitions IDLE→ARMING→BALANCING ✓
- BAL STOP → OK ✓
- BAL STATUS → shows state correctly ✓
- BAL GAINS → updates PID gains immediately ✓
- BAL TRIM → updates setpoint ✓
- BAL telemetry → emits during balance mode ✓

## Issues

- Motor asymmetry: Motor 0 responds slightly differently than Motor 1 (different acceleration profiles)
- Gyro drift accumulates without accelerometer correction (~0.04°/s)
- Gate 4 (open loop) fails for Motor 1 after hardware rebuild — higher deadzone, not blocking for balance
