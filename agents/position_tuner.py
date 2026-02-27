"""Position loop tuner -- adjusts position PID while speed gains are locked.

Mirrors the structure of ``speed_tuner.py`` but operates on the outer
position loop.  Speed gains are never modified; only ``pos_kp``,
``pos_ki``, and ``pos_kd`` are adjusted.

Uses the same perturbation-based gradient-free optimisation strategy.
"""

from __future__ import annotations

import json
import logging
import random
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Tuple

logger = logging.getLogger(__name__)

_CONFIG_PATH = Path(__file__).resolve().parent / "agent_config.json"


# ---------------------------------------------------------------------------
# Data structures
# ---------------------------------------------------------------------------

@dataclass
class PositionGains:
    kp: float
    ki: float
    kd: float

    def as_dict(self) -> Dict[str, float]:
        return {
            "pos_kp": round(self.kp, 6),
            "pos_ki": round(self.ki, 6),
            "pos_kd": round(self.kd, 6),
        }

    @classmethod
    def from_dict(cls, d: Dict[str, float]) -> "PositionGains":
        return cls(
            kp=d.get("pos_kp", d.get("kp", 0.0)),
            ki=d.get("pos_ki", d.get("ki", 0.0)),
            kd=d.get("pos_kd", d.get("kd", 0.0)),
        )


@dataclass
class TrialResult:
    gains: PositionGains
    metrics: Dict[str, float]
    itae: float


# ---------------------------------------------------------------------------
# Configuration
# ---------------------------------------------------------------------------

def _load_config() -> dict:
    with _CONFIG_PATH.open() as fh:
        return json.load(fh)


def _position_bounds() -> Dict[str, Tuple[float, float]]:
    cfg = _load_config()
    pb = cfg["position_bounds"]
    return {k: (v[0], v[1]) for k, v in pb.items()}


def _acceptance_criteria() -> Dict[str, float]:
    cfg = _load_config()
    return cfg["acceptance"]["position"]


def _convergence_config() -> Dict[str, float]:
    cfg = _load_config()
    return cfg["convergence"]


# ---------------------------------------------------------------------------
# Gain clamping
# ---------------------------------------------------------------------------

def clamp_gains(gains: PositionGains) -> PositionGains:
    """Clamp gains to configured position bounds."""
    bounds = _position_bounds()
    return PositionGains(
        kp=max(bounds["kp"][0], min(bounds["kp"][1], gains.kp)),
        ki=max(bounds["ki"][0], min(bounds["ki"][1], gains.ki)),
        kd=max(bounds["kd"][0], min(bounds["kd"][1], gains.kd)),
    )


# ---------------------------------------------------------------------------
# Perturbation-based optimiser
# ---------------------------------------------------------------------------

class PositionTuner:
    """Gradient-free position-loop optimiser.

    Identical strategy to :class:`speed_tuner.SpeedTuner` but restricted
    to the position gain dimensions.  Speed gains remain locked at whatever
    values the speed tuner converged on.
    """

    def __init__(
        self,
        initial_gains: PositionGains,
        *,
        locked_speed_gains: Dict[str, float] | None = None,
        perturbation_frac: float = 0.10,
        decay: float = 0.85,
        seed: int | None = None,
    ) -> None:
        self.current = clamp_gains(initial_gains)
        self.locked_speed_gains = locked_speed_gains or {}
        self.perturbation_frac = perturbation_frac
        self.decay = decay
        self.bounds = _position_bounds()
        self.acceptance = _acceptance_criteria()
        self.convergence = _convergence_config()
        self.history: List[TrialResult] = []
        self._rng = random.Random(seed)
        self._iteration = 0

    @property
    def max_iterations(self) -> int:
        return int(self.convergence["max_iterations"])

    def full_gains_dict(self, pos_gains: PositionGains | None = None) -> Dict[str, float]:
        """Return a combined dict of locked speed gains + position gains.

        This is what should be sent to the controller.
        """
        g = dict(self.locked_speed_gains)
        pg = (pos_gains or self.current).as_dict()
        g.update(pg)
        return g

    def propose_candidates(self) -> List[PositionGains]:
        """Generate candidate position gain sets for the next iteration."""
        candidates: List[PositionGains] = []
        frac = self.perturbation_frac * (self.decay ** self._iteration)

        dims = ["kp", "ki", "kd"]
        for dim in dims:
            lo, hi = self.bounds[dim]
            delta = (hi - lo) * frac

            for sign in (+1, -1):
                new = PositionGains(
                    kp=self.current.kp,
                    ki=self.current.ki,
                    kd=self.current.kd,
                )
                current_val = getattr(new, dim)
                setattr(new, dim, current_val + sign * delta)
                candidates.append(clamp_gains(new))

        # Baseline
        candidates.append(PositionGains(
            kp=self.current.kp,
            ki=self.current.ki,
            kd=self.current.kd,
        ))
        return candidates

    def report_trial(self, result: TrialResult) -> None:
        """Record the result of evaluating a candidate on the plant."""
        self.history.append(result)

    def select_best_and_advance(self, results: List[TrialResult]) -> PositionGains:
        """From a batch of trial results, pick the best and advance."""
        if not results:
            raise ValueError("No trial results provided")

        valid = [r for r in results if r.itae == r.itae]
        if not valid:
            logger.warning("All trial results have NaN ITAE; keeping current gains")
            self._iteration += 1
            return self.current

        best = min(valid, key=lambda r: r.itae)
        self.current = best.gains
        self.history.extend(results)
        self._iteration += 1

        logger.info(
            "Position iteration %d: best ITAE=%.4f gains=%s",
            self._iteration, best.itae, best.gains.as_dict(),
        )
        return self.current

    def check_acceptance(self, metrics: Dict[str, float]) -> bool:
        """Check whether metrics meet the position acceptance criteria."""
        acc = self.acceptance
        if metrics.get("overshoot_pct", float("inf")) > acc["overshoot_pct"]:
            return False
        if metrics.get("settling_time_ms", float("inf")) > acc["settling_ms"]:
            return False
        if metrics.get("ss_error_abs", float("inf")) > acc["ss_error_counts"]:
            return False
        return True

    def check_convergence(self) -> bool:
        """Return True if the optimisation has converged."""
        conv = self.convergence
        threshold = conv["itae_improvement_threshold"]
        n_passes = int(conv["consecutive_passes"])

        if len(self.history) < n_passes + 1:
            return False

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
