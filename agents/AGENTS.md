# Multi-Agent Auto-Tuning Playbooks

## Overview

These playbooks guide Claude Code agents through the auto-tuning pipeline. Each agent has a specific role and communicates via JSON files in the workspace.

## Orchestrator Playbook

The orchestrator coordinates the pipeline. See `orchestrator.md` for the full playbook.

```bash
# Tune motor 1 (default)
python agents/run_autotune.py --port /dev/cu.usbmodem1403

# Tune motor 2
python agents/run_autotune.py --port /dev/cu.usbmodem1403 --motor 2

# Tune both motors + sync validation
python agents/run_autotune.py --port /dev/cu.usbmodem1403 --motor all
```

## Agent Roles

### Speed Tuner (`speed_tuner.py`)
- Proposes speed PI/PID gains based on plant model and metrics
- Uses gradient-free perturbation search
- Respects bounds: kp=[0.05, 2.0], ki=[0.10, 8.0], kd=[0.00, 0.50]

### Position Tuner (`position_tuner.py`)
- Proposes position PD/PID gains with speed gains locked
- Respects bounds: kp=[0.40, 3.0], ki=[0.00, 1.0], kd=[0.02, 0.50]

### Validator (`validator.py`)
- Tests gains at multiple operating points per motor
- Cross-validates speed at 25%, 50%, 75%, 100% max speed
- Tests position at multiple targets
- Generates final pass/fail report

## Convergence Criteria

- ITAE improvement < 2% for 3 consecutive iterations → converged
- Max 15 iterations → report best-so-far
- ITAE increases 50% from best → revert and try random perturbation

## Claude Code Interactive Tuning

For interactive tuning sessions, use these commands:

```
1. Connect: python -c "from host.serial_link import SerialLink; ..."
2. System ID: send AUTOTUNE 1 SPEED 400 2000, capture PLANT response
3. Apply gains: send CTRL 1 GAINS SPEED <kp_x1000> <ki_x1000>
4. Test: send STREAM START 20, then CTRL 1 SPEED 500, collect 3s data
5. Analyze: compute overshoot, settling time, SS error from telemetry
6. Iterate: adjust gains, re-test
7. Cross-validate: test at multiple operating points
8. Position: lock speed gains, AUTOTUNE 1 POSITION, test
9. Repeat steps 2-8 for motor 2
10. Sync: SYNC SPEED 500, verify inter-motor error < 25 cps
```

## Workspace Structure

```
agents/workspace/session_YYYYMMDD_HHMMSS/
├── motor_1/            # Motor 1 tuning data (when --motor all)
│   ├── profile_001.csv
│   └── record_002.csv
├── motor_2/            # Motor 2 tuning data
│   ├── profile_001.csv
│   └── record_002.csv
└── session_summary.json
```
