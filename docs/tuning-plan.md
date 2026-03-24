# Tuning Plan

## Status

Phase 0 is closed for the current hardware state:

- fresh full `validate-all` PASS at `host/reports/validation_20260325_014433`

Early Phase 1 entry checks have also completed:

- observe-only `BAL` smoke PASS at `host/reports/balance_20260325_014918`
- short armed interface/state-machine check PASS at `host/reports/balance_20260325_015153`
- short baseline characterization PASS at `host/reports/balance_20260325_015422`

Phase 1 now moves from "gated" to "characterized but not tuned":

- live `BAL` telemetry is working
- gain inspection works
- staged PID tuning scaffolding exists
- current gains have baseline artifacts for later comparison
- no autotuning or gain search has been executed in this documented state

## Non-Goals For The Next Step

- no LQR-first rewrite
- no autonomous unsafe experimentation
- no bypass of validation or rollback protections

## Planned Tuning Order

1. balance-mode speed loop characterization
2. inner balance loop tuning
3. outer velocity loop tuning
4. trim refinement

This order keeps the most safety-critical inner behavior visible before outer-loop adjustments are layered on top.

## Trial Rules

Each live trial should be:

- time bounded
- logged
- scored
- abortable
- rollback-capable

Unsafe trials must immediately restore last-known-good gains.

## Required Metrics

The BAL telemetry pipeline should compute and retain:

- RMS tilt error
- peak tilt error
- settling time
- oscillation indicators
- zero crossings
- PWM RMS
- wheel-speed RMS
- symmetry difference
- saturation ratio
- danger-zone dwell
- drift velocity
- fall count
- abort count

## Safety Constraints

- validation must run before tuning modes
- any subsystem `FAIL` blocks tuning
- warnings must be logged into tuning artifacts
- host loss, IMU staleness, falls, or persistent saturation should abort the trial

## Expected Deliverables

Per tuning run:

- raw serial log
- parsed balance frames
- balance event log
- metrics JSON
- recommended gains JSON
- summary Markdown
- plots

## Recommended First Phase 1 Smoke Step

Before real tuning:

1. run a fresh full validation pass
2. use observe-only BAL telemetry
3. confirm BAL and BALEVENT frames parse cleanly
4. verify rollback and gain inspection commands work without applying tuning changes

## Completed Phase 1 Entry Sequence

The first supervised Phase 1 sequence has now been run in this order:

1. full validation PASS
2. observe-only BAL smoke PASS
3. short armed interface verification PASS
4. short baseline characterization PASS

Current baseline characterization metrics:

- frame count: `116`
- event count: `0`
- tilt range: `-7.52` to `+10.04 deg`
- gyro range: `-21.38` to `+24.92 dps`
- PWM range: left `-1000..1000`, right `-902..1000`
- saturation ratio: `0.14655172413793102`
- danger-zone dwell ratio: `0.0`
- score: `25.263835680757733`

Interpretation:

- the controller arms, streams telemetry, and stops cleanly
- balancing-state telemetry is believable enough for supervised comparison runs
- some saturation is present, so future tuning should stay conservative and evidence-driven
- this is a baseline characterization only, not a stability certification
