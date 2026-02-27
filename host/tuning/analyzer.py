"""FOPDT system identification and closed-loop performance metrics.

Works on CSV files produced by a tuning session.  Expected columns::

    timestamp_ms, target, actual, error, pwm
"""

from __future__ import annotations

import csv
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Tuple


# ---------------------------------------------------------------------------
# Data structures
# ---------------------------------------------------------------------------

@dataclass
class PlantModel:
    """First-Order Plus Dead-Time model parameters.

    Transfer function:  G(s) = K * exp(-L*s) / (tau*s + 1)
    """
    K: float       # Static gain  (output_delta / input_delta)
    tau: float     # Time constant (seconds)
    L: float       # Dead time / transport delay (seconds)


@dataclass
class _Row:
    timestamp_ms: int
    target: float
    actual: float
    error: float
    pwm: int


# ---------------------------------------------------------------------------
# CSV loader
# ---------------------------------------------------------------------------

def _load_csv(csv_path: str | Path) -> List[_Row]:
    """Load a tuning CSV into a list of row objects."""
    rows: List[_Row] = []
    path = Path(csv_path)
    if not path.exists():
        raise FileNotFoundError(f"CSV not found: {path}")
    with path.open(newline="") as fh:
        reader = csv.DictReader(fh)
        for raw in reader:
            try:
                rows.append(_Row(
                    timestamp_ms=int(raw["timestamp_ms"]),
                    target=float(raw["target"]),
                    actual=float(raw["actual"]),
                    error=float(raw["error"]),
                    pwm=int(raw["pwm"]),
                ))
            except (KeyError, ValueError):
                continue
    if not rows:
        raise ValueError(f"No valid rows in {path}")
    return rows


# ---------------------------------------------------------------------------
# FOPDT identification via tangent (reaction-curve) method
# ---------------------------------------------------------------------------

def analyze_step_response(csv_path: str | Path) -> PlantModel:
    """Identify a FOPDT plant model from a step-response CSV.

    Uses the *tangent method* (Ziegler-Nichols reaction curve):

    1. Detect the step input change (largest jump in ``target``).
    2. Compute the maximum slope of the ``actual`` response.
    3. Draw the tangent at the point of maximum slope.
    4. Read off dead-time *L* (x-intercept of tangent vs step time) and
       time-constant *tau* (time from tangent-intercept to 63.2% of
       final value).
    5. Static gain *K* = delta_output / delta_input.

    Returns
    -------
    PlantModel
        Identified K, tau, L (all in seconds where applicable).
    """
    rows = _load_csv(csv_path)
    if len(rows) < 10:
        raise ValueError("Need at least 10 data points for identification")

    # --- detect the step ---
    step_idx = _find_step_index(rows)
    t_step_s = rows[step_idx].timestamp_ms / 1000.0
    input_before = rows[step_idx - 1].target if step_idx > 0 else rows[0].target
    input_after = rows[step_idx].target
    delta_input = input_after - input_before
    if abs(delta_input) < 1e-6:
        raise ValueError("No step detected in target column")

    # --- steady-state output ---
    # Use last 20% of data as steady-state estimate
    n_ss = max(1, len(rows) // 5)
    ss_output = sum(r.actual for r in rows[-n_ss:]) / n_ss
    baseline = rows[step_idx].actual
    delta_output = ss_output - baseline

    K = delta_output / delta_input if abs(delta_input) > 1e-9 else 0.0

    # --- maximum slope (tangent) ---
    max_slope = 0.0
    max_slope_idx = step_idx + 1
    for i in range(step_idx + 1, len(rows) - 1):
        dt = (rows[i + 1].timestamp_ms - rows[i].timestamp_ms) / 1000.0
        if dt <= 0:
            continue
        slope = (rows[i + 1].actual - rows[i].actual) / dt
        if abs(slope) > abs(max_slope):
            max_slope = slope
            max_slope_idx = i

    t_tangent = rows[max_slope_idx].timestamp_ms / 1000.0
    y_tangent = rows[max_slope_idx].actual

    # Tangent line: y = y_tangent + max_slope * (t - t_tangent)
    # x-intercept (y == baseline): t_intercept = t_tangent + (baseline - y_tangent) / max_slope
    if abs(max_slope) < 1e-9:
        L = 0.0
        tau = 0.0
    else:
        t_intercept = t_tangent + (baseline - y_tangent) / max_slope
        L = max(0.0, t_intercept - t_step_s)

        # Time from intercept to reaching 63.2% of final value
        target_63 = baseline + 0.632 * delta_output
        t_63 = _find_crossing_time(rows, step_idx, target_63)
        tau = max(0.0, t_63 - t_step_s - L) if t_63 is not None else 0.0

    return PlantModel(K=round(K, 6), tau=round(tau, 6), L=round(L, 6))


def _find_step_index(rows: List[_Row]) -> int:
    """Return the index of the largest jump in the target column."""
    best_idx = 1
    best_delta = 0.0
    for i in range(1, len(rows)):
        d = abs(rows[i].target - rows[i - 1].target)
        if d > best_delta:
            best_delta = d
            best_idx = i
    return best_idx


def _find_crossing_time(rows: List[_Row], start_idx: int, threshold: float) -> float | None:
    """Return the interpolated time (seconds) when ``actual`` first crosses *threshold*."""
    for i in range(start_idx, len(rows) - 1):
        y0 = rows[i].actual
        y1 = rows[i + 1].actual
        if (y0 <= threshold <= y1) or (y1 <= threshold <= y0):
            t0 = rows[i].timestamp_ms / 1000.0
            t1 = rows[i + 1].timestamp_ms / 1000.0
            dy = y1 - y0
            if abs(dy) < 1e-9:
                return t0
            frac = (threshold - y0) / dy
            return t0 + frac * (t1 - t0)
    return None


# ---------------------------------------------------------------------------
# Closed-loop performance metrics
# ---------------------------------------------------------------------------

def compute_metrics(csv_path: str | Path, target: float) -> Dict[str, float]:
    """Compute closed-loop quality metrics from a step-response CSV.

    Parameters
    ----------
    csv_path : path
        CSV with columns ``timestamp_ms, target, actual, error, pwm``.
    target : float
        The step-command value (used to normalise overshoot / SS-error).

    Returns
    -------
    dict with keys:
        overshoot_pct   -- peak overshoot as a percentage of *target*
        settling_time_ms -- time to enter and stay within 2% band (ms)
        ss_error_pct    -- steady-state error as percentage of *target*
        ss_error_abs    -- absolute steady-state error
        itae            -- Integral of Time-weighted Absolute Error
        rise_time_ms    -- 10%-to-90% rise time (ms)
    """
    rows = _load_csv(csv_path)

    # Trim trailing rows where target reverts to 0 (CTRL STOP cleanup
    # frames captured during the post-recording drain).  These confuse
    # step detection because the 350→0 drop looks like the biggest step.
    tol = max(1.0, abs(target) * 0.05)
    while len(rows) > 5 and abs(rows[-1].target - target) > tol:
        rows.pop()

    # Find the step onset
    step_idx = _find_step_index(rows)
    t_step = rows[step_idx].timestamp_ms

    # Only analyse data after the step
    data = [r for r in rows if r.timestamp_ms >= t_step]
    if len(data) < 5:
        raise ValueError("Insufficient post-step data")

    # --- overshoot ---
    if abs(target) > 1e-9:
        if target > 0:
            peak = max(r.actual for r in data)
        else:
            peak = min(r.actual for r in data)
        overshoot = abs(peak - target) / abs(target) * 100.0
        # Only count overshoot beyond target
        if (target > 0 and peak < target) or (target < 0 and peak > target):
            overshoot = 0.0
    else:
        overshoot = 0.0

    # --- steady-state error (last 20% of post-step data) ---
    n_ss = max(1, len(data) // 5)
    ss_actual = sum(r.actual for r in data[-n_ss:]) / n_ss
    ss_error_abs = abs(target - ss_actual)
    ss_error_pct = (ss_error_abs / abs(target) * 100.0) if abs(target) > 1e-9 else 0.0

    # --- settling time (2% band) ---
    band = abs(target) * 0.02 if abs(target) > 1e-9 else 1.0
    settling_time_ms = _compute_settling_time(data, target, band, t_step)

    # --- ITAE ---
    itae = _compute_itae(data, t_step)

    # --- rise time (10% to 90%) ---
    rise_time_ms = _compute_rise_time(data, target, t_step)

    return {
        "overshoot_pct": round(overshoot, 2),
        "settling_time_ms": round(settling_time_ms, 1),
        "ss_error_pct": round(ss_error_pct, 2),
        "ss_error_abs": round(ss_error_abs, 4),
        "itae": round(itae, 4),
        "rise_time_ms": round(rise_time_ms, 1),
    }


# ---------------------------------------------------------------------------
# Helper functions
# ---------------------------------------------------------------------------

def _compute_settling_time(
    data: List[_Row], target: float, band: float, t_step: int,
) -> float:
    """Time from step to when the smoothed response permanently enters +-band around target.

    A sliding-window average filters out single-sample noise spikes that
    would otherwise reset the settling time to nearly the full recording
    duration.  The window size adapts to the data length (~100-200 ms at
    typical 20 ms stream intervals).
    """
    n = len(data)
    if n < 5:
        return 0.0

    # Sliding window half-width: ~5 samples (100 ms at 20 ms interval)
    hw = max(2, min(5, n // 20))

    # Pre-compute windowed average of actual values
    smoothed = []
    for i in range(n):
        lo = max(0, i - hw)
        hi = min(n, i + hw + 1)
        avg = sum(data[j].actual for j in range(lo, hi)) / (hi - lo)
        smoothed.append(avg)

    # Walk backwards from the end to find the last time outside the band
    for i in range(n - 1, -1, -1):
        if abs(smoothed[i] - target) > band:
            if i < n - 1:
                return float(data[i + 1].timestamp_ms - t_step)
            return float(data[-1].timestamp_ms - t_step)
    # Never left the band (or was always inside)
    return 0.0


def _compute_itae(data: List[_Row], t_step: int) -> float:
    """Integral of Time-weighted Absolute Error using trapezoidal rule."""
    itae = 0.0
    for i in range(1, len(data)):
        dt = (data[i].timestamp_ms - data[i - 1].timestamp_ms) / 1000.0
        if dt <= 0:
            continue
        t_mid = ((data[i].timestamp_ms + data[i - 1].timestamp_ms) / 2.0 - t_step) / 1000.0
        err_mid = (abs(data[i].error) + abs(data[i - 1].error)) / 2.0
        itae += t_mid * err_mid * dt
    return itae


def _compute_rise_time(data: List[_Row], target: float, t_step: int) -> float:
    """10%-to-90% rise time in milliseconds."""
    if abs(target) < 1e-9:
        return 0.0
    baseline = data[0].actual
    delta = target - baseline
    thresh_10 = baseline + 0.10 * delta
    thresh_90 = baseline + 0.90 * delta

    t_10: float | None = None
    t_90: float | None = None

    for i in range(len(data) - 1):
        y0, y1 = data[i].actual, data[i + 1].actual
        t0, t1 = float(data[i].timestamp_ms), float(data[i + 1].timestamp_ms)

        if t_10 is None:
            if (delta > 0 and y0 <= thresh_10 <= y1) or (delta < 0 and y1 <= thresh_10 <= y0):
                dy = y1 - y0
                frac = (thresh_10 - y0) / dy if abs(dy) > 1e-9 else 0.0
                t_10 = t0 + frac * (t1 - t0)

        if t_10 is not None and t_90 is None:
            if (delta > 0 and y0 <= thresh_90 <= y1) or (delta < 0 and y1 <= thresh_90 <= y0):
                dy = y1 - y0
                frac = (thresh_90 - y0) / dy if abs(dy) > 1e-9 else 0.0
                t_90 = t0 + frac * (t1 - t0)
                break

    if t_10 is not None and t_90 is not None:
        return t_90 - t_10
    return 0.0
