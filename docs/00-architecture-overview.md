# Architecture Overview

## System Architecture

```
┌─────────────────────────────────────────────────────────────┐
│                        Host PC                               │
│                                                              │
│  ┌──────────────┐  ┌────────────┐  ┌──────────────────┐     │
│  │ Gate Runner   │  │ Dashboard  │  │ Auto-Tune        │     │
│  │ (11 gates)   │  │ (web UI)   │  │ (multi-agent)    │     │
│  └──────┬───────┘  └─────┬──────┘  └──────┬───────────┘     │
│         │                │                │                  │
│  ┌──────┴────────────────┴────────────────┴──────────────┐   │
│  │              serial_link.py + protocol.py              │   │
│  └───────────────────────┬────────────────────────────────┘   │
│                          │ UART (115200 8N1)                 │
└──────────────────────────┼───────────────────────────────────┘
                           │
┌──────────────────────────┼───────────────────────────────────┐
│                    STM32F429I-DISC1                            │
│                          │                                    │
│  ┌───────────────────────┴──────────────────────────────┐    │
│  │                  uart_protocol.c                      │    │
│  │      (command parser + motor ID dispatch + sync)      │    │
│  └──┬──────┬──────┬──────┬──────┬──────┬──────┬────────┘    │
│     │      │      │      │      │      │      │              │
│  ┌──┴──┐┌──┴──┐┌──┴──┐┌──┴──┐┌──┴──┐┌──┴──┐┌──┴──┐        │
│  │motor││encdr││speed││postn││auto ││tele ││sync │        │
│  │drivr││     ││ctrl ││ctrl ││tune ││mtry ││ctrl │        │
│  └──┬──┘└──┬──┘└──┬──┘└──┬──┘└─────┘└─────┘└──┬──┘        │
│     │      │      │      │                     │            │
│  ┌──┴──────┴──────┴──────┴─────────────────────┴──────┐     │
│  │   motor_config.c / board_config.c / safety.c        │     │
│  │   (GPIO, TIM3+TIM4, USART1, per-motor config)      │     │
│  └────────────────────────┬────────────────────────────┘     │
│                           │                                  │
│  ┌────────────────────────┴────────────────────────────┐     │
│  │   balance_controller / imu_filter / lcd_display     │     │
│  │   (IMU: L3GD20 gyro + LSM303D accel, ILI9341 LCD)  │     │
│  └─────────────────────────────────────────────────────┘     │
└──────────────────────────────────────────────────────────────┘
                 │              │              │              │
          ┌──────┴──────┐ ┌───┴────┐  ┌──────┴──────┐ ┌───┴────┐
          │  DBH-12V #1 │ │ Motor  │  │  DBH-12V #2 │ │ Motor  │
          │  Driver     │─│  1     │  │  Driver     │─│  2     │
          │  PWM+DIR    │ │ +Enc   │  │  PWM+DIR    │ │ +Enc   │
          └─────────────┘ └────────┘  └─────────────┘ └────────┘
```

## Dual Motor Design

Both motors are identical GB37Y3530 units driven by separate DBH-12V drivers.
Each motor has its own:
- PWM timer channel (TIM3_CH1 for M1, TIM4_CH1 for M2)
- Direction GPIO pins
- Encoder GPIO pins
- PID controller instances (speed + position)
- Safety monitor instance

All per-motor hardware is abstracted through `MotorConfig` structs in `motor_config.c`,
enabling the same control code to run on both motors.

## Sync Controller

The sync controller coordinates both motors for matched operation:
- **SYNC_SPEED**: Both motors track the same speed target with a cross-coupling PID
- **SYNC_POSITION**: Both motors move to the same position with coupling correction
- **SYNC_RATIO**: Motor 2 runs at a configurable ratio of Motor 1's speed

The coupling PID trims Motor 2's setpoint to minimize the difference from Motor 1.

## Data Flow

1. **Command Path**: Host → UART → uart_protocol → motor ID dispatch → motor/speed/position controller
2. **Telemetry Path**: encoder/PID state → telemetry (per-motor) → UART → Host (50Hz per motor)
3. **Control Path**: speed/position setpoint → PID → motor PWM output (250Hz per motor)
4. **Safety Path**: safety monitor checks stall/timeout/windup every control tick (per motor)
5. **Sync Path**: sync controller reads both encoders, trims Motor 2 target via coupling PID

## Module Dependencies

```
main.c
├── board_config (clock, GPIO init for ports A-E)
├── motor_config (per-motor hardware config table)
├── uart_protocol (command I/O with motor ID parsing)
├── motor_driver[2] (PWM + direction, per-instance)
├── encoder[2] (quadrature + speed, per-instance)
├── speed_controller[2]
│   ├── pid_controller
│   ├── encoder
│   └── motor_driver
├── position_controller[2]
│   ├── speed_controller
│   ├── encoder
│   └── motor_driver
├── sync_controller
│   ├── speed_controller[2]
│   ├── position_controller[2]
│   └── encoder[2]
├── balance_controller
│   ├── imu_filter
│   │   ├── imu_l3gd20 (on-board gyro, SPI5)
│   │   └── imu_lsm303d (external accel, I2C3, optional)
│   └── speed_controller[2]
├── lcd_display (ILI9341 via LTDC+SDRAM, 10Hz)
├── autotune
│   ├── motor_driver
│   └── encoder
├── telemetry (motor_id in each frame)
│   └── uart_protocol
└── safety[2]
    ├── motor_driver
    └── encoder
```

## Timing

| Task | Rate | Period | Description |
|------|------|--------|-------------|
| Encoder poll (x2) | 500 Hz | 2 ms | Quadrature state machine + speed EMA |
| Control loop (x2) | 250 Hz | 4 ms | PID update + PWM output |
| Sync tick | 250 Hz | 4 ms | Cross-coupling PID (when active) |
| Telemetry (x2) | 50 Hz | 20 ms | Per-motor structured data to host |
| Sync telemetry | 50 Hz | 20 ms | SYN line (when sync active) |
| LCD update | 10 Hz | 100 ms | Tilt, state, motor speeds on ILI9341 |
| Heartbeat | 4 Hz | 250 ms | LED4 toggle |
| UART poll | Continuous | - | Non-blocking character receive |
