# Self-Balancing Two-Wheeler Robot

## What This Is

A self-balancing two-wheeled robot built on the STM32F429I-DISC1 platform with dual GB37Y3530 DC motors. The project extends an existing precision dual-motor speed/position controller with IMU-based balance control, directional driving, and remote control. This is the drivetrain and balance foundation for a future navigating robot (LiDAR, camera, Raspberry Pi).

## Core Value

The robot must stand upright on two wheels without falling over — everything else (driving, remote control, navigation) depends on stable balance.

## Requirements

### Validated

- ✓ Dual motor PWM control with independent speed/direction — existing
- ✓ Quadrature encoder feedback (700 CPR) for both motors — existing
- ✓ PI speed control loop at 250Hz — existing
- ✓ PD position control loop cascading through speed controller — existing
- ✓ Synchronized motor control (ratio, speed, position sync) — existing
- ✓ UART command protocol (text-based, 115200 baud) — existing
- ✓ Auto-tune pipeline for PID gain optimization — existing
- ✓ Host tools: gate runner, serial link, protocol parser — existing
- ✓ Web dashboard with real-time telemetry visualization — existing
- ✓ Safety bounds and parameter validation — existing

### Active

- [x] Motor 2 hardware verification (rewired pins, encoder test)
- [x] IMU sensor integration (I3G4250D gyro, LSM303D external accel optional)
- [x] Complementary filter for tilt angle estimation (gyro-only mode works)
- [x] Balance PID control loop (3-loop cascade: velocity → tilt → speed)
- [ ] Balance tuning and stabilization (controller redesigned, awaiting hardware test)
- [ ] Directional driving while balanced (forward/back/turn)
- [ ] Remote control interface (serial commands for drive/steer)
- [x] Chassis design and assembly

### Out of Scope

- Raspberry Pi integration — future milestone
- LiDAR sensor integration — future milestone
- Camera / computer vision — future milestone
- Mobile app — future milestone, serial/terminal remote is sufficient for v1
- Wireless communication (Bluetooth/WiFi) — future milestone, wired serial for v1
- Autonomous navigation — future milestone

## Context

- **Existing codebase**: Fully functional dual-motor controller with speed, position, and sync control. Copied and extended from a single-motor speed-position-controller project.
- **Motor 2 pin conflict**: Original Motor 2 pins conflicted with on-board SDRAM/LCD peripherals. Remapped to PB7/PD4/PD5/PB9/PB8. Firmware updated, awaiting physical rewire and retest.
- **IMU availability**: STM32F429I-DISC1 has on-board L3GD20 (gyro) and LSM303DLHC (accel+mag) on I2C3/SPI5. External MPU6050 also available as alternative.
- **Control rates**: Encoder poll 500Hz, control loop 250Hz, telemetry 50Hz. Balance loop will need to run at control loop rate or faster.
- **Gate test status**: Gates 0-2 PASS, Gate 3 FAIL (Motor 2 encoder — pin conflict now fixed, awaiting retest).

## Constraints

- **MCU**: STM32F429I-DISC1 (Cortex-M4, 180MHz, FPU) — all balance computation must run on this chip
- **Motors**: GB37Y3530 (251 RPM max, 700 CPR encoder) — gear ratio limits max speed
- **Drivers**: DBH-12V H-bridge — PWM frequency and deadzone already characterized
- **Real-time**: Balance loop must maintain consistent timing (250Hz minimum) — no blocking operations
- **No chassis yet**: Physical assembly is a dependency for balance testing

## Key Decisions

| Decision | Rationale | Outcome |
|----------|-----------|---------|
| Use on-board IMU (I3G4250D gyro) | Already on Discovery board; LSM303DLHC not responding, external LSM303D optional | Gyro-only mode works (~0.04 deg/s drift) |
| 3-loop cascade controller | Velocity (50Hz) → balance (250Hz) → speed PID (250Hz). Deadband removal + slew limiter + velocity loop address all observed failure modes | Implemented, awaiting test |
| STM32 handles balance loop directly | Real-time requirement, RPi adds latency | Working — 250Hz control loop |
| Serial remote control for v1 | Simplest path, existing UART infrastructure | BAL commands implemented |
| Balance first, then drive | Must prove stability before adding locomotion | In progress — Phase 3 |

---
*Last updated: 2026-03-06 after controller redesign*
