# Multi-Agent Auto-Tuning Workflow

## Pipeline Stages

### Stage 1: System Identification
- Run open-loop step responses at 30%, 50%, 70% PWM
- Fit FOPDT model: K (gain), tau (time constant), L (dead time)

### Stage 2: Initial Gains
- Compute gains via 3 methods (Ziegler-Nichols, Cohen-Coon, ITAE-optimal)
- Simulate each against FOPDT model, select lowest predicted ITAE

### Stage 3: Iterative Speed Refinement (max 15 iterations)
- Apply gains → run step profile → measure metrics
- Check convergence: ITAE improvement < 2% for 3 consecutive iterations
- If not converged: propose adjusted gains

### Stage 4: Cross-Validation
- Test converged gains at 25%, 50%, 75%, 100% of max speed
- All operating points must pass acceptance criteria

### Stage 5: Position Tuning
- Same iterative loop for position mode
- Speed gains locked from Stage 3/4

### Stage 6: Final Validation
- Composite profile: steps + ramps + holds across both modes
- Full pass/fail report

## Acceptance Criteria

| Metric | Speed | Position |
|--------|-------|----------|
| Overshoot | < 5% | < 5% |
| Settling time (2%) | < 500ms | < 1000ms |
| Steady-state error | < 1% | < 5 counts |
| ITAE | Minimize | Minimize |

## Convergence Logic

- **Primary**: All metrics pass AND ITAE improvement < 2%
- **Early stop**: 3 consecutive iterations with < 2% improvement
- **Hard stop**: 15 iterations
- **Divergence**: ITAE increases 50% from best → revert, try perturbation

## Usage

### Standalone Pipeline
```bash
python agents/run_autotune.py --port /dev/cu.usbmodem1403
```

### Claude Code Interactive
Follow the playbooks in `agents/AGENTS.md` and `agents/orchestrator.md`.

## Data Exchange

All agents communicate via JSON files in `agents/workspace/session_<timestamp>/`:
```
stage_N/
  profile.json     # Test profile definition
  raw_data.csv     # Recorded telemetry
  analysis.json    # Plant model or metrics
  gains.json       # Proposed gains
  metrics.json     # Pass/fail metrics
```

## Gain Safety Bounds

```
Speed:    kp=[0.05, 2.0]  ki=[0.10, 8.0]  kd=[0.00, 0.50]
Position: kp=[0.40, 3.0]  ki=[0.00, 1.0]  kd=[0.02, 0.50]
```
