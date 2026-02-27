# Pin Mapping

## STM32F429I-DISC1 Pin Assignments

| Function | Pin | Peripheral | AF | Notes |
|----------|-----|-----------|-----|-------|
| Motor PWM | PB4 | TIM3_CH1 | AF2 | → DBH-12V PWM/EN |
| Motor DIR A | PA5 | GPIO output | - | → DBH-12V IN1 |
| Motor DIR B | PA7 | GPIO output | - | → DBH-12V IN2 |
| Encoder A | PC4 | GPIO input | - | Pull-up, quadrature Ch A |
| Encoder B | PC5 | GPIO input | - | Pull-up, quadrature Ch B |
| UART TX | PA9 | USART1 | AF7 | 115200 8N1 |
| UART RX | PA10 | USART1 | AF7 | 115200 8N1 |
| LED3 | PG13 | GPIO output | - | Status LED (green) |
| LED4 | PG14 | GPIO output | - | Heartbeat LED (red) |
| USER Button | PA0 | GPIO/EXTI0 | - | Blue user button |

## Wiring Diagram

```
              STM32F429I-DISC1                    DBH-12V Motor Driver
             +------------------+                +------------------+
     PB4 o---| TIM3_CH1 PWM    |----> PWM/EN -->| PWM              |
     PA5 o---| GPIO OUT        |----> IN1 ----->| IN1              |
     PA7 o---| GPIO OUT        |----> IN2 ----->| IN2              |
             |                  |                | OUT_A o---+      |
             |                  |                | OUT_B o-+ |      |
             |                  |                | VIN   o-|-|-> 12V|
             |                  |                | GND   o-|-|-> GND|
             |                  |                +--------|-|------+
             |                  |                         | |
             |                  |              GB37Y3530 Motor
             |                  |              +----------|-|------+
     PC4 o---| GPIO IN (pull-up)|<---- Enc A <-| Encoder A o      |
     PC5 o---| GPIO IN (pull-up)|<---- Enc B <-| Encoder B o      |
             |                  |              | VCC (5V)  o -> 5V |
     PA9 o---| USART1 TX       |---> USB-Serial --> Host PC        |
    PA10 o---| USART1 RX       |<--- USB-Serial <-- Host PC        |
             |                  |              | Motor +   o-+     |
     GND o---| GND (common)    |-----+--------| Motor -   o-+     |
             +------------------+     |        | GND       o -> GND|
                                      |        +------------------+
                                      +--- Common GND (MCU + Driver + Supply + Encoder)
```

## Clock Configuration

- HSE: 8 MHz crystal → PLL → 180 MHz SYSCLK
- AHB: 180 MHz (HCLK)
- APB1: 45 MHz (PCLK1), timer clock: 90 MHz
- APB2: 90 MHz (PCLK2)

## Timer Configuration

| Timer | Channel | Function | Prescaler | Period | Frequency |
|-------|---------|----------|-----------|--------|-----------|
| TIM3 | CH1 | Motor PWM | 0 | 4499 | 20 kHz |
