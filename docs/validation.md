# Validation Workflow

## Purpose

Validation is the hard gate before any balancing or tuning work. Its purpose is to prove that the robot’s sensing, actuation, timing, and telemetry are reliable enough for supervised live operation.

## Modes

The host validation runner supports:

- `validate-all`
- `validate-motor`
- `validate-encoder`
- `validate-imu`
- `validate-timing`

Full validation runs the timing stage first, then IMU, motor, encoder, and finally pipeline scoring.

## PASS / WARNING / FAIL

- `PASS`: subsystem met expectations
- `WARNING`: subsystem is usable but showed a cautionary condition worth tracking
- `FAIL`: subsystem is not trustworthy enough to proceed

Overall rules:

- any `FAIL` blocks balancing and tuning
- `WARNING` may allow supervised continuation, but must be recorded

## Timing Validation

Timing uses firmware-reported `control_dt_us` and `telemetry_dt_us` values emitted in `VAL` frames.

Important detail:

- the control loop is scheduled from `HAL_GetTick()`
- loop timing is therefore millisecond-quantized
- the validator now distinguishes one-tick quantization from harmful timing faults

This avoids falsely treating a structured `4000 us / 5000 us` pattern as catastrophic jitter when it is really a scheduler-resolution effect. Timing still fails for real mean slowdown, excessive effective jitter, or long telemetry pauses.

## IMU Validation

The IMU stage checks:

- stationary drift
- stationary noise
- pitch axis and sign consistency
- forward/backward manual tilt response
- gyro responsiveness

Current expected pitch mapping:

- pitch accel axis: `X`
- pitch gyro axis: `Y`
- positive tilt: forward lean

Interactive IMU test:

1. hold the robot upright and still for recalibration
2. hold upright for the stationary capture
3. tilt forward and hold through the full capture window
4. tilt backward and hold through the full capture window

Common failure mode:

- moving correctly but returning upright too early
- this can produce strong gyro peaks with near-zero tilt deltas because the held tilt is not present at the end of the scored window

## Motor Validation

Motor validation does not assume linear behavior inside the dead zone. It explicitly separates:

- no-motion region
- breakaway region
- usable control region

Reported values include:

- `motor_1_start_pwm_forward`
- `motor_1_start_pwm_backward`
- `motor_2_start_pwm_forward`
- `motor_2_start_pwm_backward`
- `usable_pwm_min`

The validator scores continuity and symmetry in the usable region, not in the breakaway region.

## Encoder Validation

Encoder checks focus on:

- count sign consistency
- speed estimate stability
- missing pulses
- obvious scaling anomalies

## Pipeline Validation

Pipeline validation checks:

- validation telemetry was captured
- parse failures are absent
- frames are not being dropped or corrupted

## Artifacts

Each run should produce:

- `validation_report.json`
- `validation_summary.md`
- `motor_response.png`
- `motor_startup_threshold.png`
- `encoder_signal.png`
- `imu_signal.png`
- `imu_raw_axes.png`
- `timing_jitter.png`

## Latest Verified Full Run

Latest known clean full validation:

- artifact dir: `host/reports/validation_20260325_014433`
- overall: `PASS`
- timing: `PASS`
- IMU: `PASS`
- motor: `PASS`
- encoder: `PASS`
- pipeline: `PASS`

Key IMU metrics from that passing run:

- `gyro_peak_dps`: `18.68`
- `tilt_forward_delta`: `14.192717391304347`
- `tilt_backward_delta`: `-12.275888888888888`
- `pitch_accel_forward_delta`: `14.203260869565218`
- `pitch_accel_backward_delta`: `-12.461333333333334`

This run is the current validation reference point for Phase 1 balance-interface work.

## Command Reference

```bash
make -C firmware
make -C firmware flash
python3 -m host.validation_runner --port /dev/cu.usbmodem103 --mode validate-all
```
