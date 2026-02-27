# Autotune Algorithms

All autotune methods are per-motor. Specify motor ID: `AUTOTUNE <id> SPEED [method] [pwm] [ms]`

## Method 1: Multi-Point Step Response (Default)

1. Test at 3 PWM points: nominal, nominal-120, nominal+120
2. Run each forward and reverse for `run_ms` (default 1500ms)
3. Measure encoder delta → compute speed → compute gain K = speed_cps / permille
4. Average gain across all valid measurements
5. Compute gains:
   - Kp = 2.4 / K (clamped [0.08, 1.20])
   - Ki = Kp * 3.5 (clamped [0.20, 6.00])

**Pros**: Simple, robust, works with noisy measurements
**Cons**: Doesn't capture time constant or dead time

## Method 2: Relay Feedback (Astrom-Hagglund)

1. Apply bang-bang control around target speed: +relay_hi when below, -relay_lo when above
2. System oscillates in a limit cycle
3. Count zero crossings, measure period Tu and amplitude a
4. Compute ultimate gain: Ku = 4d / (pi * a) where d = relay amplitude
5. Compute gains via Ziegler-Nichols table:
   - PI: Kp = 0.45 * Ku, Ki = Kp / (0.83 * Tu)

**Pros**: Accurate Ku/Tu estimation, works well for linear plants
**Cons**: Requires stable oscillation (>4 crossings), takes longer (~8s)

## Method 3: Cohen-Coon

1. Apply step input, record response
2. Identify FOPDT model parameters: gain K, time constant T, dead time L
3. Compute delay ratio R = L/T
4. Apply Cohen-Coon PI formulas:
   - Kp = (1/K) * (T/L) * (0.9 + R/12)
   - Ti = L * (30 + 3R) / (9 + 20R)
   - Ki = Kp / Ti

**Pros**: Good for processes with significant dead time
**Cons**: Requires accurate FOPDT identification

## Comparison

| Method | Speed | Accuracy | Dead Time Handling |
|--------|-------|----------|-------------------|
| Step Response | Fast (~15s) | Good | None |
| Relay Feedback | Slow (~20s) | Very Good | Indirect |
| Cohen-Coon | Medium (~10s) | Good | Explicit |

## Position Gains from Speed Gains

Position outer loop gains are derived from the inner speed loop:
- pos_Kp = speed_Kp * 2.9 (clamped [0.40, 3.00])
- pos_Kd = speed_Ki * 0.07 (clamped [0.02, 0.50])

This ensures the outer loop is 3-5x slower than the inner loop.

## Per-Motor Tuning

Each motor can be tuned independently since they have separate PID instances.
Gains may differ between motors due to mechanical variations (friction, load, encoder alignment).
Use `--motor 1`, `--motor 2`, or `--motor all` with the auto-tune pipeline.
