# Requirements: Self-Balancing Two-Wheeler Robot

**Defined:** 2026-03-01
**Core Value:** The robot must stand upright on two wheels without falling over

## v1 Requirements

### Hardware Validation

- [ ] **HW-01**: Motor 2 encoder returns non-zero delta after pin rewire
- [ ] **HW-02**: Motor 2 direction convention matches Motor 1 (forward = positive)
- [ ] **HW-03**: I2C3 pins PA8/PC9 confirmed free from conflicts
- [ ] **HW-04**: Chassis assembled with motors, board, and battery mounted

### IMU Sensors

- [x] **IMU-01**: L3GD20 gyroscope initialized on SPI5 with WHO_AM_I verification
- [x] **IMU-02**: LSM303DLHC accelerometer initialized on I2C3 with WHO_AM_I verification
- [x] **IMU-03**: Gyro bias calibration runs at boot (200-sample static average)
- [x] **IMU-04**: Complementary filter fuses gyro + accel into stable tilt angle
- [x] **IMU-05**: IMU READ UART command returns current tilt angle

### Balance Control

- [x] **BAL-01**: Balance PID controller outputs speed setpoint from tilt angle error
- [x] **BAL-02**: Fall detection cuts motors when tilt exceeds ±35° from setpoint
- [x] **BAL-03**: Balance state machine: IDLE → ARMING → BALANCING → FALLEN
- [x] **BAL-04**: Balance setpoint adjustable via UART command (BAL TRIM, BAL VEL)
- [ ] **BAL-05**: Robot stands upright for 30+ seconds without falling

### Driving

- [ ] **DRV-01**: Forward/backward driving via tilt setpoint offset while balanced
- [ ] **DRV-02**: Turning via differential speed between motors while balanced
- [x] **DRV-03**: Velocity drift correction outer loop prevents positional drift (implemented as velocity loop in controller redesign)
- [ ] **DRV-04**: UART commands: BALANCE DRIVE, BALANCE TURN, BALANCE STOP

### Tooling

- [ ] **TOOL-01**: Gate tests for IMU initialization and angle estimation
- [ ] **TOOL-02**: Balance telemetry streams tilt angle, PID output, motor speeds
- [ ] **TOOL-03**: Web dashboard panel for real-time balance visualization
- [ ] **TOOL-04**: Auto-tune pipeline extended for balance PID gain optimization

## v2 Requirements

### Navigation (Future Milestone)

- **NAV-01**: Raspberry Pi integration as navigation computer
- **NAV-02**: LiDAR sensor integration for obstacle detection
- **NAV-03**: Camera integration for visual navigation
- **NAV-04**: Communication bridge between RPi and STM32

### Wireless

- **WIRE-01**: Bluetooth remote control
- **WIRE-02**: WiFi telemetry streaming
- **WIRE-03**: Mobile app for control and monitoring

## Out of Scope

| Feature | Reason |
|---------|--------|
| Swing-up from ground | High complexity, not needed — just hold robot upright to start |
| Kalman/Madgwick filter | Complementary filter sufficient for single-axis balance |
| Sync controller in balance mode | Conflicts with steering differential — sync is for non-balance modes |
| Wireless communication | Serial is sufficient for v1; wireless deferred to v2 |
| Autonomous navigation | Requires RPi + sensors — separate milestone |
| RTOS | Bare metal is sufficient at current complexity; adds risk |

## Traceability

| Requirement | Phase | Status |
|-------------|-------|--------|
| HW-01 | Phase 1 — Hardware Validation | Pending |
| HW-02 | Phase 1 — Hardware Validation | Pending |
| HW-03 | Phase 1 — Hardware Validation | Pending |
| HW-04 | Phase 1 — Hardware Validation | Pending |
| IMU-01 | Phase 2 — IMU and Angle Estimation | Complete |
| IMU-02 | Phase 2 — IMU and Angle Estimation | Complete |
| IMU-03 | Phase 2 — IMU and Angle Estimation | Complete |
| IMU-04 | Phase 2 — IMU and Angle Estimation | Complete |
| IMU-05 | Phase 2 — IMU and Angle Estimation | Complete |
| BAL-01 | Phase 3 — Balance Control Core | Complete |
| BAL-02 | Phase 3 — Balance Control Core | Complete |
| BAL-03 | Phase 3 — Balance Control Core | Complete |
| BAL-04 | Phase 3 — Balance Control Core | Complete |
| BAL-05 | Phase 3 — Balance Control Core | Pending (validation) |
| DRV-01 | Phase 4 — Drive and Steer | Pending |
| DRV-02 | Phase 4 — Drive and Steer | Pending |
| DRV-03 | Phase 4 — Drive and Steer | Complete (velocity loop) |
| DRV-04 | Phase 4 — Drive and Steer | Pending |
| TOOL-01 | Phase 5 — Tooling and Polish | Pending |
| TOOL-02 | Phase 5 — Tooling and Polish | Pending |
| TOOL-03 | Phase 5 — Tooling and Polish | Pending |
| TOOL-04 | Phase 5 — Tooling and Polish | Pending |

**Coverage:**
- v1 requirements: 22 total
- Mapped to phases: 22
- Unmapped: 0

---
*Requirements defined: 2026-03-01*
*Last updated: 2026-03-06 — BAL-01..04 complete (controller implemented + redesigned), DRV-03 complete (velocity loop), BAL-05 pending validation*
