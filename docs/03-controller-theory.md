# Controller Theory

## PI Speed Controller

The speed loop uses a PI controller with anti-windup (one instance per motor):

```
error = target_cps - measured_cps
integral += error * dt
integral = clamp(integral, -limit, +limit)    // anti-windup
output = Kp * error + Ki * integral           // PWM permille
output = clamp(output, -1000, +1000)
```

**Integral limit** = 900 / Ki (prevents output saturation from integral term alone)

## Cascaded Position Controller

The position loop generates a speed setpoint for the inner speed loop (one instance per motor):

```
pos_error = target_counts - measured_counts
speed_setpoint = Kp_pos * pos_error + Ki_pos * integral - Kd_pos * measured_speed
speed_setpoint = clamp(speed_setpoint, -max_speed, +max_speed)
// Then speed PI loop tracks speed_setpoint
```

**Arrival detection**: |pos_error| <= 2 counts AND |speed| < 3 cps → stop

## Sync Controller (Cross-Coupling PID)

The sync controller coordinates both motors using a coupling PID that trims Motor 2's setpoint:

### Speed Sync
```
coupling_error = speed_M1 - speed_M2
coupling_output = Kp_c * error + Ki_c * integral + Kd_c * derivative
M2_target = base_target + coupling_output
```

### Position Sync
```
coupling_error = count_M1 - count_M2
coupling_output = coupling PID on error
M2_speed_setpoint += coupling_output  (trimmed to match M1 position)
```

### Ratio Sync
```
desired_M2_speed = ratio * M1_speed
error = desired_M2_speed - actual_M2_speed
M2_target = desired_M2_speed + coupling PID output
```

**Default coupling gains**: Kp=0.30, Ki=0.10, Kd=0.02, output limit=200 cps

## Anti-Windup Strategy

- **Integral clamping**: limits integral term to prevent saturation
- **Safety monitor**: detects if integral is saturated for >2 seconds → fault
- **Reset on mode change**: integral zeroed when switching modes or stopping

## Tuning Guidelines

1. Tune Motor 1 speed loop: increase Kp until oscillation, back off 50%
2. Add Ki for steady-state error elimination
3. Tune Motor 1 position: increase Kp_pos for responsiveness, add Kd_pos for damping
4. Repeat for Motor 2 (gains may differ slightly)
5. Use autotune for automated gain selection per motor
6. Sync coupling gains are typically adequate at defaults; adjust if sync error > 25 cps
