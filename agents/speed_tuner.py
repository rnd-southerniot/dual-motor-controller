"""Speed loop tuner -- gradient-free perturbation-based optimisation.

This module proposes gain adjustments for the speed PID loop based on
measured closed-loop metrics.  It uses a coordinate-descent strategy
with random perturbation: one gain dimension is perturbed at a time,
the ITAE is measured, and the best direction is kept.

All proposed gains are clamped to the bounds specified in
``agent_config.json``.
"""

from __future__ import annotations

import json
import logging
import random
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional, Tuple

logger = logging.getLogger(__name__)

_CONFIG_PATH = Path(__file__).resolve().parent / "agent_config.json"


# ---------------------------------------------------------------------------
# Data structures
# ---------------------------------------------------------------------------

@dataclass
class SpeedGains:
    kp: float
    ki: float
    kd: float

    def as_dict(self) -> Dict[str, float]:
        return {
            "speed_kp": round(self.kp, 6),
            "speed_ki": round(self.ki, 6),
            "speed_kd": round(self.kd, 6),
        }

    @classmethod
    def from_dict(cls, d: Dict[str, float]) -> "SpeedGains":
        return cls(
            kp=d.get("speed_kp", d.get("kp", 0.0)),
            ki=d.get("speed_ki", d.get("ki", 0.0)),
            kd=d.get("speed_kd", d.get("kd", 0.0)),
        )


@dataclass
class TrialResult:
    gains: SpeedGains
    metrics: Dict[str, float]
    itae: float


# ---------------------------------------------------------------------------
# Configuration
# ---------------------------------------------------------------------------

def _load_config() -> dict:
    with _CONFIG_PATH.open() as fh:
        return json.load(fh)


def _speed_bounds() -> Dict[str, Tuple[float, float]]:
    cfg = _load_config()
    sb = cfg["speed_bounds"]
    return {k: (v[0], v[1]) for k, v in sb.items()}


def _acceptance_criteria() -> Dict[str, float]:
    cfg = _load_config()
    return cfg["acceptance"]["speed"]


def _convergence_config() -> Dict[str, float]:
    cfg = _load_config()
    return cfg["convergence"]


# ---------------------------------------------------------------------------
# Gain clamping
# ---------------------------------------------------------------------------

def clamp_gains(gains: SpeedGains) -> SpeedGains:
    """Clamp gains to configured bounds."""
    bounds = _speed_bounds()
    return SpeedGains(
        kp=max(bounds["kp"][0], min(bounds["kp"][1], gains.kp)),
        ki=max(bounds["ki"][0], min(bounds["ki"][1], gains.ki)),
        kd=max(bounds["kd"][0], min(bounds["kd"][1], gains.kd)),
    )


# ---------------------------------------------------------------------------
# Perturbation-based optimiser
# ---------------------------------------------------------------------------

class SpeedTuner:
    """Gradient-free speed-loop optimiser.

    Strategy:
    - Start from initial gains (e.g. from Ziegler-Nichols).
    - Each iteration perturbs one gain at a time by +/- a fraction
      of its range.
    - The perturbation that yields the lowest ITAE is kept.
    - The perturbation magnitude decays over iterations.
    """

    def __init__(
        self,
        initial_gains: SpeedGains,
        *,
        perturbation_frac: float = 0.10,
        decay: float = 0.85,
        seed: int | None = None,
    ) -> None:
        self.current = clamp_gains(initial_gains)
        self.perturbation_frac = perturbation_frac
        self.decay = decay
        self.bounds = _speed_bounds()
        self.acceptance = _acceptance_criteria()
        self.convergence = _convergence_config()
        self.history: List[TrialResult] = []
        self._rng = random.Random(seed)
        self._iteration = 0

    @property
    def max_iterations(self) -> int:
        return int(self.convergence["max_iterations"])

    def propose_candidates(self) -> List[SpeedGains]:
        """Generate candidate gain sets for the next iteration.

        Returns a list of perturbed gain sets.  The caller should
        evaluate each on the real plant and report back via
        :meth:`report_trial`.
        """
        candidates: List[SpeedGains] = []
        frac = self.perturbation_frac * (self.decay ** self._iteration)

        dims = ["kp", "ki", "kd"]
        for dim in dims:
            lo, hi = self.bounds[dim]
            delta = (hi - lo) * frac

            for sign in (+1, -1):
                new = SpeedGains(
                    kp=self.current.kp,
                    ki=self.current.ki,
                    kd=self.current.kd,
                )
                current_val = getattr(new, dim)
                setattr(new, dim, current_val + sign * delta)
                candidates.append(clamp_gains(new))

        # Also include the current gains as a baseline comparison
        candidates.append(SpeedGains(kp=self.current.kp,
                                      ki=self.current.ki,
                                      kd=self.current.kd))
        return candidates

    def report_trial(self, result: TrialResult) -> None:
        """Record the result of evaluating a candidate on the plant."""
        self.history.append(result)

    def select_best_and_advance(self, results: List[TrialResult]) -> SpeedGains:
        """From a batch of trial results, pick the best and advance.

        Updates internal state and increments the iteration counter.

        Returns the new current gains.
        """
        if not results:
            raise ValueError("No trial results provided")

        # Filter out results with NaN ITAE
        valid = [r for r in results if r.itae == r.itae]  # NaN != NaN
        if not valid:
            logger.warning("All trial results have NaN ITAE; keeping current gains")
            self._iteration += 1
            return self.current

        best = min(valid, key=lambda r: r.itae)
        self.current = best.gains
        self.history.extend(results)
        self._iteration += 1

        logger.info(
            "Iteration %d: best ITAE=%.4f gains=%s",
            self._iteration, best.itae, best.gains.as_dict(),
        )
        return self.current

    def check_acceptance(self, metrics: Dict[str, float]) -> bool:
        """Check whether metrics meet the acceptance criteria."""
        acc = self.acceptance
        if metrics.get("overshoot_pct", float("inf")) > acc["overshoot_pct"]:
            return False
        if metrics.get("settling_time_ms", float("inf")) > acc["settling_ms"]:
            return False
        if metrics.get("ss_error_pct", float("inf")) > acc["ss_error_pct"]:
            return False
        return True

    def check_convergence(self) -> bool:
        """Return True if the optimisation has converged.

        Convergence is declared when the ITAE improvement over the last
        N trials is below the threshold for ``consecutive_passes``
        consecutive iterations.
        """
        conv = self.convergence
        threshold = conv["itae_improvement_threshold"]
        n_passes = int(conv["consecutive_passes"])

        if len(self.history) < n_passes + 1:
            return False

        # Look at the last (n_passes + 1) best ITAEs
        recent_itaes = [r.itae for r in self.history[-(n_passes + 1):] if r.itae == r.itae]
        if len(recent_itaes) < n_passes + 1:
            return False

        for i in range(1, len(recent_itaes)):
            improvement = (recent_itaes[i - 1] - recent_itaes[i]) / max(abs(recent_itaes[i - 1]), 1e-9)
            if abs(improvement) > threshold:
                return False

        return True

    def check_divergence(self, current_itae: float, baseline_itae: float) -> bool:
        """Return True if performance has diverged beyond the threshold."""
        if baseline_itae <= 0:
            return False
        ratio = current_itae / baseline_itae
        return ratio > (1.0 + self.convergence["divergence_threshold"])
