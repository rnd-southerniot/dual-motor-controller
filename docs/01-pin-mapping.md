# Pin Mapping

## STM32F429I-DISC1 Pin Assignments

### Motor 1

| Function | Pin | Peripheral | AF | Notes |
|----------|-----|-----------|-----|-------|
| Motor PWM | PB4 | TIM3_CH1 | AF2 | → DBH-12V #1 PWM/EN |
| Motor DIR A | PA5 | GPIO output | - | → DBH-12V #1 IN1 |
| Motor DIR B | PA7 | GPIO output | - | → DBH-12V #1 IN2 |
| Encoder A | PC4 | GPIO input | - | Pull-up, quadrature Ch A |
| Encoder B | PC5 | GPIO input | - | Pull-up, quadrature Ch B |

### Motor 2

| Function | Pin | Peripheral | AF | Notes |
|----------|-----|-----------|-----|-------|
| Motor PWM | PB7 | TIM4_CH2 | AF2 | → DBH-12V #2 PWM/EN |
| Motor DIR A | PD4 | GPIO output | - | → DBH-12V #2 IN1 |
| Motor DIR B | PD5 | GPIO output | - | → DBH-12V #2 IN2 |
| Encoder A | PB9 | GPIO input | - | Pull-up, quadrature Ch A |
| Encoder B | PB8 | GPIO input | - | Pull-up, quadrature Ch B |

### Shared

| Function | Pin | Peripheral | AF | Notes |
|----------|-----|-----------|-----|-------|
| UART TX | PA9 | USART1 | AF7 | 115200 8N1 |
| UART RX | PA10 | USART1 | AF7 | 115200 8N1 |
| LED3 | PG13 | GPIO output | - | Status LED (green) |
| LED4 | PG14 | GPIO output | - | Heartbeat LED (red) |
| USER Button | PA0 | GPIO/EXTI0 | - | Blue user button |
| I2C3 SCL | PA8 | I2C3 | AF4 | External IMU (LSM303D) — P1 header pin 43 |
| I2C3 SDA | PC9 | I2C3 | AF4 | External IMU (LSM303D) — P2 header pin 2 |

### On-Board Peripherals (SPI5)

| Function | Pin | Peripheral | AF | Notes |
|----------|-----|-----------|-----|-------|
| Gyro CS | PC1 | GPIO output | - | I3G4250D chip select |
| LCD CS | PC2 | GPIO output | - | ILI9341 chip select |
| SPI5 SCK | PF7 | SPI5 | AF5 | Shared: gyro + LCD |
| SPI5 MISO | PF8 | SPI5 | AF5 | Shared: gyro + LCD |
| SPI5 MOSI | PF9 | SPI5 | AF5 | Shared: gyro + LCD |
| LCD D/CX | PD13 | GPIO output | - | ILI9341 data/command |

## Wiring Diagram

```
              STM32F429I-DISC1              DBH-12V Driver #1      GB37Y Motor #1
             +------------------+          +------------------+   +----------------+
     PB4 o---| TIM3_CH1 PWM    |---> PWM >| PWM         OUTA|-->| Motor +        |
     PA5 o---| GPIO OUT        |---> IN1 >| IN1         OUTB|-->| Motor -        |
     PA7 o---| GPIO OUT        |---> IN2 >| IN2              |   | Encoder A o--->| PC4
             |                  |          | VIN  <--- 12V    |   | Encoder B o--->| PC5
             |                  |          | GND  <--- GND    |   | VCC (5V)      |
             |                  |          +------------------+   | GND           |
             |                  |                                  +----------------+
             |                  |
             |                  |          DBH-12V Driver #2      GB37Y Motor #2
             |                  |          +------------------+   +----------------+
     PB7 o---| TIM4_CH2 PWM    |---> PWM >| PWM         OUTA|-->| Motor +        |
     PD4 o---| GPIO OUT        |---> IN1 >| IN1         OUTB|-->| Motor -        |
     PD5 o---| GPIO OUT        |---> IN2 >| IN2              |   | Encoder A o--->| PB9
             |                  |          | VIN  <--- 12V    |   | Encoder B o--->| PB8
             |                  |          | GND  <--- GND    |   | VCC (5V)      |
             |                  |          +------------------+   | GND           |
             |                  |                                  +----------------+
     PA9 o---| USART1 TX       |---> USB-Serial --> Host PC
    PA10 o---| USART1 RX       |<--- USB-Serial <-- Host PC
     GND o---| GND (common)    |-----+--- Common GND (MCU + Drivers + Supply + Encoders)
             +------------------+
```

## Clock Configuration

- HSE: 8 MHz crystal → PLL → 180 MHz SYSCLK
- AHB: 180 MHz (HCLK)
- APB1: 45 MHz (PCLK1), timer clock: 90 MHz
- APB2: 90 MHz (PCLK2)

## Timer Configuration

| Timer | Channel | Function | Prescaler | Period | Frequency |
|-------|---------|----------|-----------|--------|-----------|
| TIM3 | CH1 | Motor 1 PWM | 0 | 4499 | 20 kHz |
| TIM4 | CH2 | Motor 2 PWM | 0 | 4499 | 20 kHz |

## GPIO Clocks Enabled

GPIOA, GPIOB, GPIOC, GPIOD, GPIOG
