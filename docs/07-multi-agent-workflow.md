# Multi-Agent Auto-Tuning Workflow

## Pipeline Stages

### Stage 1: System Identification (per motor)
- Run firmware `AUTOTUNE <id> SPEED STEP` for the target motor
- Parse PLANT response: K, T, L, deadzone
- If unavailable, run open-loop step responses at 30%, 50%, 70% PWM
- Fit FOPDT model: K (gain), tau (time constant), L (dead time)

### Stage 2: Initial Gains (per motor)
- Compute gains via 3 methods (Ziegler-Nichols, Cohen-Coon, ITAE-optimal)
- Simulate each against FOPDT model, select lowest predicted ITAE

### Stage 3: Iterative Speed Refinement (max 15 iterations, per motor)
- Apply gains → run step profile → measure metrics
- Check convergence: ITAE improvement < 2% for 3 consecutive iterations
- If not converged: propose adjusted gains

### Stage 4: Cross-Validation (per motor)
- Test converged gains at 25%, 50%, 75%, 100% of max speed
- All operating points must pass acceptance criteria

### Stage 5: Position Tuning (per motor)
- Same iterative loop for position mode
- Speed gains locked from Stage 3/4

### Stage 6: Final Validation (per motor)
- Composite profile: steps + ramps + holds across both modes
- Full pass/fail report

### Stage 7: Sync Tuning (only with `--motor all`)
- Both motors already tuned independently
- Test SYNC SPEED: verify inter-motor speed difference < 25 cps
- Test SYNC POSITION: verify inter-motor position difference < 30 counts
- Default coupling gains (Kp=0.30, Ki=0.10, Kd=0.02) are typically adequate

## Motor Selection

```bash
# Tune motor 1 only (default)
python agents/run_autotune.py --port /dev/cu.usbmodem1403 --motor 1

# Tune motor 2 only
python agents/run_autotune.py --port /dev/cu.usbmodem1403 --motor 2

# Tune both motors + sync validation
python agents/run_autotune.py --port /dev/cu.usbmodem1403 --motor all
```

## Acceptance Criteria

| Metric | Speed | Position |
|--------|-------|----------|
| Overshoot | < 5% | < 5% |
| Settling time (2%) | < 500ms | < 1000ms |
| Steady-state error | < 1% | < 5 counts |
| ITAE | Minimize | Minimize |

### Sync Criteria

| Metric | Target |
|--------|--------|
| Speed sync difference | < 25 cps |
| Position sync difference | < 30 counts |

## Convergence Logic

- **Primary**: All metrics pass AND ITAE improvement < 2%
- **Early stop**: 3 consecutive iterations with < 2% improvement
- **Hard stop**: 15 iterations
- **Divergence**: ITAE increases 50% from best → revert, try perturbation

## Usage

### Standalone Pipeline
```bash
python agents/run_autotune.py --port /dev/cu.usbmodem1403
python agents/run_autotune.py --port /dev/cu.usbmodem1403 --motor all --verbose
```

### Claude Code Interactive
Follow the playbooks in `agents/AGENTS.md` and `agents/orchestrator.md`.

## Data Exchange

All agents communicate via JSON files in `agents/workspace/session_<timestamp>/`:
```
motor_1/                # When using --motor all
  profile_001.csv       # Recorded telemetry
  record_002.csv        # Trial data
motor_2/
  profile_001.csv
  record_002.csv
session_summary.json    # Final summary
```

## Gain Safety Bounds

```
Speed:    kp=[0.05, 2.0]  ki=[0.10, 8.0]  kd=[0.00, 0.50]
Position: kp=[0.40, 3.0]  ki=[0.00, 1.0]  kd=[0.02, 0.50]
```
