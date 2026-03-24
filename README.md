# Dual Motor Controller

Production-oriented STM32F429 firmware and host tooling for a two-wheel self-balancing robot. The repository contains the embedded control stack, serial protocol, validation pipeline, dashboard utilities, and the first-stage scaffolding for supervised balance tuning.

## Project Overview

The robot uses an `STM32F429I-DISC1` board to run the real-time motor, encoder, IMU, and balance-control firmware. A Python host layer handles:

- serial communications
- protocol parsing
- validation and diagnostics
- reports and plots
- dashboard and supervised tuning workflows

This repo is intentionally validation-first. No balancing or tuning workflow should run until hardware validation passes.

## Current Status

- Phase 0: hardware validation system is implemented and a fresh full `validate-all` run passed
- Phase 1 entry checks have been completed:
- observe-only `BAL` smoke PASS
- short armed interface/state-machine check PASS
- short baseline characterization run PASS
- supervised tuning is scaffolded, but no autotuning or gain search has been run in this repo state

## System Architecture

- `firmware/`: STM32F429 firmware in C
- `host/`: Python serial, protocol, validation, dashboard, and tuning tools
- `agents/`: orchestration entrypoints for validation and supervised tuning flows
- `docs/`: architecture, validation, workflow, and roadmap documentation

See [docs/architecture.md](/Users/arif/Developer/projects/prod/dual-motor-controller/docs/architecture.md) for the current high-level structure.

## Validation System

Validation is the hard safety gate before balance observation or tuning. It verifies that the robot’s core hardware and telemetry are trustworthy enough for live supervised work.

Subsystems:

- Timing: checks control-loop and telemetry timing consistency
- Encoder: checks count direction, speed stability, and scaling consistency
- Pipeline: checks serial framing, parser stability, and dropped-frame behavior
- IMU: checks stationary drift/noise, axis/sign mapping, and manual tilt response
- Motor: checks breakaway threshold, usable PWM region, continuity, and symmetry

Validation outcomes:

- `PASS`: safe to continue
- `WARNING`: continue only with caution and documented awareness
- `FAIL`: stop; balancing and tuning remain blocked

Detailed logic lives in [docs/validation.md](/Users/arif/Developer/projects/prod/dual-motor-controller/docs/validation.md).

## How To Run Validation

Build firmware:

```bash
make -C firmware
```

Flash firmware:

```bash
make -C firmware flash
```

Run full validation:

```bash
python3 -m host.validation_runner --port /dev/cu.usbmodem103 --mode validate-all
```

Optional guided prompt mode:

```bash
python3 -m host.validation_runner --port /dev/cu.usbmodem103 --mode validate-all --guided-delay-s 8
```

Latest passing validation artifact:

- `host/reports/validation_20260325_014433`

## Operator Steps During IMU Validation

Baseline:

- hold the robot upright and perfectly still
- do not move until prompted

Forward tilt:

- tilt forward quickly by about 10 to 15 degrees
- hold the tilt through the capture window
- do not return upright early

Backward tilt:

- tilt backward quickly by about 10 to 15 degrees
- hold the tilt through the capture window
- do not return upright early

## Safety Model

- No tuning without a fresh validation result that has no `FAIL`
- Validation is the gate, not a suggestion
- Supervised operation only for live robot work
- Candidate tuning changes must be bounded and reversible
- Last-known-good settings should always remain recoverable
- a passing armed characterization run is not the same thing as a stable balancing claim

## Rollback Philosophy

- prefer small, reviewable changes
- keep the existing control stack intact unless a defect is proven
- use validation artifacts and explicit reports before changing behavior
- never bypass the safety gate just to keep development moving

## Roadmap

- Phase 0: validation closed with a fresh passing `validate-all`
- Phase 1: BAL telemetry, armed interface verification, and baseline characterization are now available
- Phase 2: higher-confidence autonomous stabilization workflows

## Latest Verification Evidence

- Full validation PASS: `host/reports/validation_20260325_014433`
- Observe-only smoke PASS: `host/reports/balance_20260325_014918`
- Armed interface PASS: `host/reports/balance_20260325_015153`
- Baseline characterization PASS: `host/reports/balance_20260325_015422`

Baseline characterization notes:

- frame count: `116`
- event count: `0`
- tilt range: `-7.52` to `+10.04 deg`
- gyro range: `-21.38` to `+24.92 dps`
- saturation ratio: `0.1466`
- danger-zone dwell ratio: `0.0`
- fall count: `0`
- abort count: `0`

This evidence supports supervised Phase 1 work with current gains. It does not claim tuned or production-stable self-balancing performance.

## Documentation Index

- [docs/architecture.md](/Users/arif/Developer/projects/prod/dual-motor-controller/docs/architecture.md)
- [docs/validation.md](/Users/arif/Developer/projects/prod/dual-motor-controller/docs/validation.md)
- [docs/tuning-plan.md](/Users/arif/Developer/projects/prod/dual-motor-controller/docs/tuning-plan.md)
- [docs/08-getting-started.md](/Users/arif/Developer/projects/prod/dual-motor-controller/docs/08-getting-started.md)
