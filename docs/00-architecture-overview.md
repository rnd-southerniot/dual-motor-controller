# Architecture Overview

## System Architecture

```
┌─────────────────────────────────────────────────────────┐
│                      Host PC                            │
│                                                         │
│  ┌──────────────┐  ┌────────────┐  ┌────────────────┐  │
│  │ Gate Runner   │  │ Dashboard  │  │ Auto-Tune      │  │
│  │ (verification)│  │ (web UI)   │  │ (multi-agent)  │  │
│  └──────┬───────┘  └─────┬──────┘  └──────┬─────────┘  │
│         │                │                │             │
│  ┌──────┴────────────────┴────────────────┴──────────┐  │
│  │              serial_link.py + protocol.py          │  │
│  └───────────────────────┬────────────────────────────┘  │
│                          │ UART (115200 8N1)            │
└──────────────────────────┼──────────────────────────────┘
                           │
┌──────────────────────────┼──────────────────────────────┐
│                    STM32F429I-DISC1                      │
│                          │                               │
│  ┌───────────────────────┴────────────────────────────┐  │
│  │                  uart_protocol.c                    │  │
│  │              (command parser + dispatch)             │  │
│  └──┬──────┬──────┬──────┬──────┬──────┬─────────────┘  │
│     │      │      │      │      │      │                 │
│  ┌──┴──┐┌──┴──┐┌──┴──┐┌──┴──┐┌──┴──┐┌──┴──┐            │
│  │motor││encdr││speed││postn││auto ││tele │            │
│  │drivr││     ││ctrl ││ctrl ││tune ││mtry │            │
│  └──┬──┘└──┬──┘└──┬──┘└──┬──┘└─────┘└─────┘            │
│     │      │      │      │                               │
│  ┌──┴──────┴──────┴──────┴──────────────────────────┐   │
│  │              board_config.c / safety.c             │   │
│  │         (GPIO, TIM3, USART1, clock config)        │   │
│  └───────────────────────────────────────────────────┘   │
└──────────────────────────────────────────────────────────┘
                     │              │
              ┌──────┴──────┐  ┌───┴────┐
              │  DBH-12V    │  │ GB37Y  │
              │  Driver     │──│ Motor  │
              │  PWM+DIR    │  │ +Enc   │
              └─────────────┘  └────────┘
```

## Data Flow

1. **Command Path**: Host → UART → uart_protocol → command handler → motor/speed/position controller
2. **Telemetry Path**: encoder/PID state → telemetry → UART → Host (50Hz)
3. **Control Path**: speed/position setpoint → PID → motor PWM output (250Hz)
4. **Safety Path**: safety monitor checks stall/timeout/windup every control tick

## Module Dependencies

```
main.c
├── board_config (clock, GPIO init)
├── uart_protocol (command I/O)
├── motor_driver (PWM + direction)
├── encoder (quadrature + speed)
├── speed_controller
│   ├── pid_controller
│   ├── encoder
│   └── motor_driver
├── position_controller
│   ├── speed_controller
│   ├── encoder
│   └── motor_driver
├── autotune
│   ├── motor_driver
│   └── encoder
├── telemetry
│   └── uart_protocol
└── safety
    ├── motor_driver
    └── encoder
```

## Timing

| Task | Rate | Period | Description |
|------|------|--------|-------------|
| Encoder poll | 500 Hz | 2 ms | Quadrature state machine + speed EMA |
| Control loop | 250 Hz | 4 ms | PID update + PWM output |
| Telemetry | 50 Hz | 20 ms | Structured data to host |
| Heartbeat | 4 Hz | 250 ms | LED4 toggle |
| UART poll | Continuous | - | Non-blocking character receive |
