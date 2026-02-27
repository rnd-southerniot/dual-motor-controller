# Roadmap: Self-Balancing Two-Wheeler Robot

## Overview

This roadmap extends the existing dual-motor controller into a self-balancing two-wheeled robot. The work proceeds in five strictly sequential phases — hardware verification, IMU bring-up, balance stabilization, directional driving, and tooling — where each phase is the prerequisite for the next. A broken angle estimate invalidates all balance tuning; unverified motor direction invalidates all balance architecture; an unstable robot invalidates all drive/steer work. The phases are not organizational artifacts — they are the dependency chain.

## Phases

**Phase Numbering:**
- Integer phases (1, 2, 3): Planned milestone work
- Decimal phases (2.1, 2.2): Urgent insertions (marked with INSERTED)

Decimal phases appear between their surrounding integers in numeric order.

- [ ] **Phase 1: Hardware Validation** - Motor 2 verified, chassis assembled, foundation confirmed for all downstream work
- [ ] **Phase 2: IMU and Angle Estimation** - L3GD20 and LSM303DLHC initialized, complementary filter producing stable tilt angle
- [ ] **Phase 3: Balance Control Core** - Robot stands upright for 30+ seconds under PID control
- [ ] **Phase 4: Drive and Steer** - Balanced robot drives forward/backward and turns on command
- [ ] **Phase 5: Tooling and Polish** - Dashboard balance panel, diagnostic telemetry, gate tests

## Phase Details

### Phase 1: Hardware Validation
**Goal**: All hardware is verified and physically assembled so that balance software can be written correctly the first time
**Depends on**: Nothing (first phase)
**Requirements**: HW-01, HW-02, HW-03, HW-04
**Success Criteria** (what must be TRUE):
  1. Gate 3 re-run returns Motor 2 encoder delta > 0 after physical rewire to PB7/PD4/PD5/PD7/PD11 pins
  2. Both motors spin in the correct relative directions — Motor 1 forward and Motor 2 forward produce vehicle forward motion
  3. I2C3 pins PA8/PC9 are confirmed conflict-free (no other peripheral claims them in board_config.h)
  4. Chassis is physically assembled with motors, board, and battery mounted, and robot can be held upright by hand
**Plans**: TBD

Plans:
- [ ] 01-01: Re-run Gate 3 (encoder delta test) after physical rewire of Motor 2 to confirm encoder response
- [ ] 01-02: Run motor direction verification — spin each motor individually and verify direction convention (which CPS sign = vehicle forward)
- [ ] 01-03: Audit board_config.h for I2C3 pin conflicts (PA8/PC9) and confirm SPI5 GPIOF clock gap in board_config.c
- [ ] 01-04: Chassis assembly — mount motors, board, battery; measure and record rough balance point by hand

### Phase 2: IMU and Angle Estimation
**Goal**: The firmware produces a stable, accurate tilt angle estimate that the balance controller can rely on
**Depends on**: Phase 1 (chassis must exist to verify axis orientation; Motor 2 must work before any new firmware is deployed)
**Requirements**: IMU-01, IMU-02, IMU-03, IMU-04, IMU-05
**Success Criteria** (what must be TRUE):
  1. UART command `IMU READ` returns a tilt angle value; L3GD20 WHO_AM_I responds 0xD4 or 0xD7 at boot
  2. Tilt angle is stable within ±0.5° when the robot is held stationary for 10 seconds
  3. Tilt angle tracks correctly when robot is tilted by hand — forward tilt produces positive angle, backward tilt produces negative angle
  4. HAL_Delay(300) removed from cmd_motor() so the control loop cannot be frozen during balance operation
**Plans**: TBD

Plans:
- [ ] 02-01: Enable GPIOF and SPI5 clocks in board_config.c; implement imu_l3gd20.c with WHO_AM_I verify and raw gyro read
- [ ] 02-02: Implement imu_lsm303.c — I2C3 at 400 kHz, WHO_AM_I verify, raw accelerometer read, g conversion
- [ ] 02-03: Implement imu_filter.c — gyro bias calibration at boot (200 samples), complementary filter (0.98/0.02), IMU_GetTiltDeg()
- [ ] 02-04: Add IMU READ UART command to uart_protocol.c; remove HAL_Delay(300) from cmd_motor(); add Gate 11 IMU test
- [ ] 02-05: Validate angle estimate — hold robot stationary (±0.5° stability), tilt by hand (correct tracking direction)

### Phase 3: Balance Control Core
**Goal**: The robot stands upright on two wheels for 30 or more consecutive seconds without falling
**Depends on**: Phase 2 (balance PID is meaningless without a valid tilt angle)
**Requirements**: BAL-01, BAL-02, BAL-03, BAL-04, BAL-05
**Success Criteria** (what must be TRUE):
  1. `BAL START` command transitions robot from IDLE to ARMING to BALANCING state; motors engage
  2. Robot self-corrects when nudged — a 5-10 degree hand nudge is recovered within 2 seconds without falling
  3. Fall detection triggers when tilt exceeds ±35° — motors cut immediately and state transitions to FALLEN
  4. `BAL TRIM <deg_x100>` command adjusts the balance setpoint and takes effect without restart
  5. Robot stands upright for 30 or more consecutive seconds in a single run
**Plans**: TBD

Plans:
- [ ] 03-01: Add MODE_BALANCE to ControlMode enum; implement balance_controller.c skeleton with state machine (IDLE/ARMING/ACTIVE/FALLEN)
- [ ] 03-02: Integrate balance PID — Balance_Tick() calls Speed_SetTarget() with correct motor sign convention; gate position controller exclusion
- [ ] 03-03: Implement fall detection (±35° threshold), motor kill on fall, Speed_Stop() flush on mode transitions, deadband reduction in balance mode
- [ ] 03-04: Add BAL UART commands — START, STOP, TRIM, GAINS, STATUS — following existing uart_protocol.c patterns
- [ ] 03-05: Add BAL telemetry frame (tilt angle, setpoint, PID output, motor speeds, state) at 50 Hz
- [ ] 03-06: Hardware tuning sessions — Kp first (5-20 range), then Kd (0.5-5), then small Ki last; tune trim angle to chassis center of mass
- [ ] 03-07: Validate 30-second stand — 3 consecutive successful runs without fall

### Phase 4: Drive and Steer
**Goal**: A balanced robot can be driven forward, backward, and through turns using UART commands
**Depends on**: Phase 3 (must have stable balance before adding locomotion complexity)
**Requirements**: DRV-01, DRV-02, DRV-03, DRV-04
**Success Criteria** (what must be TRUE):
  1. `BAL DRIVE 50` causes robot to move forward; `BAL DRIVE -50` causes robot to move backward; robot does not fall during movement
  2. `BAL TURN 40` causes robot to turn in place or arc while remaining balanced
  3. Robot driven in a figure-8 path from serial terminal completes the path without falling
  4. Velocity drift correction prevents the robot from continuously accelerating away when DRIVE command is held
**Plans**: TBD

Plans:
- [ ] 04-01: Implement tilt setpoint offset for forward/backward — BAL DRIVE applies signed offset to balance trim
- [ ] 04-02: Implement differential CPS steering — BAL TURN applies signed CPS delta between Motor 1 and Motor 2
- [ ] 04-03: Implement velocity drift correction outer loop — slow P-only encoder loop adjusting trim, clamped to ±5 degree offset, 10-20 Hz update
- [ ] 04-04: Add BAL DRIVE, BAL TURN, BAL STOP commands to uart_protocol.c
- [ ] 04-05: Write host/remote_control.py — keyboard-driven serial remote control script for drive/steer

### Phase 5: Tooling and Polish
**Goal**: The balance system has full diagnostic visibility through gate tests, telemetry, and dashboard
**Depends on**: Phase 4 (tooling is only valuable once the system it instruments is working)
**Requirements**: TOOL-01, TOOL-02, TOOL-03, TOOL-04
**Success Criteria** (what must be TRUE):
  1. Gate runner includes a new IMU gate — WHO_AM_I check and angle stability test pass as part of the automated gate suite
  2. Web dashboard shows a real-time tilt angle chart and balance state indicator that updates live during balancing
  3. Auto-tune pipeline has a balance PID tuning mode (or a documented rationale for why it is deferred)
  4. Balance telemetry frame is visible in the dashboard and in gate reports
**Plans**: TBD

Plans:
- [ ] 05-01: Implement Gate 11 (IMU initialization) and Gate 12 (angle stability) in the host gate runner
- [ ] 05-02: Verify TOOL-02 (balance telemetry frame) is fully consumed by protocol.py and exposed via existing telemetry pipeline
- [ ] 05-03: Extend web dashboard with balance panel — real-time tilt angle time series, state indicator, PID output display
- [ ] 05-04: Evaluate TOOL-04 auto-tune extension — implement if feasible within v1 or document deferral rationale to v2

## Progress

**Execution Order:**
Phases execute strictly in order: 1 → 2 → 3 → 4 → 5. No phase can begin until the previous phase's success criteria are verified.

| Phase | Plans Complete | Status | Completed |
|-------|----------------|--------|-----------|
| 1. Hardware Validation | 0/4 | Not started | - |
| 2. IMU and Angle Estimation | 0/5 | Not started | - |
| 3. Balance Control Core | 0/7 | Not started | - |
| 4. Drive and Steer | 0/5 | Not started | - |
| 5. Tooling and Polish | 0/4 | Not started | - |

---
*Roadmap created: 2026-03-01*
*Last updated: 2026-03-01 after initial creation*
