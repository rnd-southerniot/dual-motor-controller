# Orchestrator Playbook

## Purpose
Coordinates the full auto-tuning pipeline from system identification through final validation.

## Prerequisites
- Board connected and firmware flashed (Gates 0-3 passed)
- Python environment with host dependencies installed
- Serial port identified (e.g., /dev/cu.usbmodem1403)

## Pipeline Steps

### Step 1: System Identification
```
1. Send AUTOTUNE SPEED 400 2000
2. Parse PLANT response: K, T, L, deadzone
3. Save to workspace/stage_1/plant_model.json
4. If K < 0.05: FAIL - motor/encoder not responding
```

### Step 2: Compute Initial Gains
```
1. Apply Ziegler-Nichols: kp = 2.4/K, ki = kp*3.5
2. Apply Cohen-Coon formulas
3. Apply ITAE-optimal formulas
4. Simulate each against FOPDT model
5. Select lowest predicted ITAE
6. Save to workspace/stage_2/initial_gains.json
```

### Step 3: Iterative Speed Refinement
```
For i in 1..15:
  1. Apply gains: CTRL GAINS SPEED <kp*1000> <ki*1000>
  2. Start streaming: STREAM START 20
  3. Run step: CTRL SPEED 500, wait 3s, collect telemetry
  4. Stop: CTRL STOP, STREAM STOP
  5. Compute: overshoot, settling_time, ss_error, ITAE
  6. Check convergence:
     - All metrics pass? Continue to cross-validation
     - ITAE improved < 2% for 3 rounds? Converged
     - ITAE diverged > 50% from best? Revert + perturbation
  7. If not converged: adjust gains and repeat
```

### Step 4: Cross-Validation
```
Test at 25%, 50%, 75%, 100% of max speed (732, 1464, 2196, 2928 cps):
  For each operating point:
    1. CTRL SPEED <target>, wait 3s, collect telemetry
    2. Check: ss_error < 1%, overshoot < 5%
  All must pass → speed tuning complete
```

### Step 5: Position Tuning
```
1. Lock speed gains (do not modify)
2. Derive initial position gains from speed gains
3. Iterative refinement loop (same as Step 3 but for position)
4. Test at ±175, ±350, ±700 counts
5. Check: position within ±5 counts, overshoot < 10%
```

### Step 6: Final Validation
```
Run composite profile:
  1. Speed +500 cps for 3s
  2. Speed -500 cps for 3s
  3. Stop for 1s
  4. Position +350 for 4s
  5. Position -350 for 4s
  6. Position 0 for 4s
All segments must meet acceptance criteria.
Generate final report.
```

## Error Handling

- **Serial timeout**: retry command up to 3 times
- **Motor fault**: clear fault (CTRL STOP), wait 1s, retry
- **Divergence**: revert to best known gains, apply 10% random perturbation
- **Hard failure**: save current state, report partial results
