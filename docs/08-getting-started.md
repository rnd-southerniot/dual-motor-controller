# Getting Started

## Prerequisites

- STM32F429I-DISC1 board
- dual motor driver setup
- encoders connected and verified
- IMU connected and stable
- Python 3.10+
- ARM GCC toolchain
- `st-flash`

Install host dependencies:

```bash
pip install -r host/requirements.txt
```

## Build And Flash

```bash
make -C firmware
make -C firmware flash
```

## First Safe Step

Before any balance-related workflow, run validation:

```bash
python3 -m host.validation_runner --port /dev/cu.usbmodem103 --mode validate-all
```

If you want guided prompts for IMU motion windows:

```bash
python3 -m host.validation_runner --port /dev/cu.usbmodem103 --mode validate-all --guided-delay-s 8
```

## IMU Operator Checklist

During IMU validation:

- keep the robot upright and still during recalibration
- keep it upright and still during the stationary capture
- tilt forward quickly and hold through the capture window
- tilt backward quickly and hold through the capture window
- do not return upright early during the tilt windows

## Safety Rule

Do not run observe, balancing, or tuning workflows until validation completes with no subsystem in `FAIL`.

## Current Safe Sequence

Current known-good supervised sequence:

1. `validate-all`
2. observe-only `BAL` smoke
3. short armed interface check
4. short baseline characterization

Latest reference artifacts:

- validation PASS: `host/reports/validation_20260325_014433`
- observe PASS: `host/reports/balance_20260325_014918`
- armed interface PASS: `host/reports/balance_20260325_015153`
- baseline characterization PASS: `host/reports/balance_20260325_015422`

Treat the characterization run as measurement, not as proof of stable long-duration balancing.

## Next References

- [README.md](/Users/arif/Developer/projects/prod/dual-motor-controller/README.md)
- [docs/validation.md](/Users/arif/Developer/projects/prod/dual-motor-controller/docs/validation.md)
- [docs/architecture.md](/Users/arif/Developer/projects/prod/dual-motor-controller/docs/architecture.md)
- [docs/tuning-plan.md](/Users/arif/Developer/projects/prod/dual-motor-controller/docs/tuning-plan.md)
