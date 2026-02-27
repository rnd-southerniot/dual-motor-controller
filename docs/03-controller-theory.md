# Controller Theory

## PI Speed Controller

The speed loop uses a PI controller with anti-windup:

```
error = target_cps - measured_cps
integral += error * dt
integral = clamp(integral, -limit, +limit)    // anti-windup
output = Kp * error + Ki * integral           // PWM permille
output = clamp(output, -1000, +1000)
```

**Integral limit** = 900 / Ki (prevents output saturation from integral term alone)

## Cascaded Position Controller

The position loop generates a speed setpoint for the inner speed loop:

```
pos_error = target_counts - measured_counts
speed_setpoint = Kp_pos * pos_error + Ki_pos * integral - Kd_pos * measured_speed
speed_setpoint = clamp(speed_setpoint, -max_speed, +max_speed)
// Then speed PI loop tracks speed_setpoint
```

**Arrival detection**: |pos_error| <= 2 counts AND |speed| < 3 cps → stop

## Anti-Windup Strategy

- **Integral clamping**: limits integral term to prevent saturation
- **Safety monitor**: detects if integral is saturated for >2 seconds → fault
- **Reset on mode change**: integral zeroed when switching modes or stopping

## Feedforward (Future Enhancement)

For improved step response, add feedforward from target to output:
```
ff = target_speed / motor_gain_K
output = ff + pid_output
```

## Tuning Guidelines

1. Start with speed loop: increase Kp until oscillation, back off 50%
2. Add Ki for steady-state error elimination
3. Then tune position: increase Kp_pos for responsiveness
4. Add Kd_pos for overshoot damping
5. Use autotune for automated gain selection
