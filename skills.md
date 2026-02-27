# Motor Control Skills & Troubleshooting

## Proven Motor/Encoder Patterns

### GB37Y3530 / FIT0186 Motor Class
- 12V DC, 251 RPM no-load, 700 CPR encoder
- Max speed: ~2928 counts/sec (251 RPM * 700 CPR / 60)
- Gear ratio: 30:1 (approx), shaft: 6mm D-shaft

### Encoder Quadrature Decoding (GPIO-Polled)
- Poll at 500Hz minimum (2ms interval)
- Two-bit state machine: raw = (ChA << 1) | ChB
- Forward: prev_a == curr_b AND prev_b != curr_a
- Reverse: prev_a != curr_b AND prev_b == curr_a
- Speed EMA filter: 0.80 * prev + 0.20 * instantaneous

### PWM Configuration
- TIM3 CH1 on PB4, AF2
- Prescaler=0, Period=4499 → 90MHz / 4500 = 20 kHz
- Signed permille: -1000 to +1000 maps to full reverse/forward
- Pulse = abs(permille) * (period+1) / 1000

### Direction Control (DBH-12V)
- Forward: IN1=HIGH, IN2=LOW
- Reverse: IN1=LOW, IN2=HIGH
- Coast stop: IN1=LOW, IN2=LOW
- Brake: IN1=HIGH, IN2=HIGH (active brake)

## Control Gain Baselines

### Speed Loop (PI Controller)
- Kp = 0.50, Ki = 1.75
- Integral limit = 900 / Ki (prevents windup)
- Output: PWM permille (-1000 to +1000)

### Position Loop (Cascaded PD over Speed PI)
- Kp = 1.45, Kd = 0.12
- Position error → speed setpoint (clamped to max speed)
- Derivative term damps speed (subtracts Kd * measured_speed)
- Deadband: 2 counts, settle speed: < 3 cps → "arrived"

### Autotune (Multi-Point Step Response)
1. Test at 3 PWM points: nominal ±120
2. Run each forward and reverse
3. Compute average motor gain K = speed_cps / permille
4. Kp = 2.4 / K (clamped 0.08–1.20)
5. Ki = Kp * 3.5 (clamped 0.20–6.00)
6. Position gains from speed: pos_Kp = speed_Kp * 2.9, pos_Kd = speed_Ki * 0.07

## Troubleshooting

### Motor doesn't spin
- Check 12V supply connected to DBH-12V VIN
- Verify PWM signal on PB4 with oscilloscope
- Check direction pins PA5/PA7 toggling
- Minimum PWM ~150 permille to overcome friction

### Encoder reads zero
- Verify 5V supply to encoder
- Check pull-up resistors on PC4/PC5 (internal pull-ups enabled)
- Verify encoder wiring (A→PC4, B→PC5)
- Hand-rotate motor shaft and check ENCODER READ

### Speed control oscillates
- Reduce Kp by 50%
- Check encoder speed filter (EMA alpha=0.20)
- Verify control loop rate is stable (250Hz = 4ms)
- Check integral windup limit

### Position overshoots
- Increase Kd (damping)
- Reduce Kp (less aggressive)
- Check deadband setting (default 2 counts)
- Verify cascaded speed loop is stable first

### UART communication fails
- Verify PA9(TX)/PA10(RX) connected correctly
- Baud rate: 115200, 8N1
- Check USB-serial adapter (FTDI/CH340/CP2102)
- Send PING, expect PONG within 1 second
