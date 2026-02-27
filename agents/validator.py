"""Cross-validation and final report generation.

Tests the tuned controller at multiple operating points and produces a
structured JSON report with all metrics, pass/fail verdicts, and the
final gain set.
"""

from __future__ import annotations

import json
import logging
import time
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path
from typing import Any, Dict, List

from host.serial_link import SerialLink
from host.tuning.session import TuningSession
from host.tuning.profiles import Mode, step_response

logger = logging.getLogger(__name__)

_CONFIG_PATH = Path(__file__).resolve().parent / "agent_config.json"


def _load_config() -> dict:
    with _CONFIG_PATH.open() as fh:
        return json.load(fh)


# ---------------------------------------------------------------------------
# Cross-validation
# ---------------------------------------------------------------------------

@dataclass
class ValidationResult:
    """Result of a single validation test point."""
    mode: str
    target: float
    metrics: Dict[str, float]
    passed: bool
    reason: str = ""


@dataclass
class ValidationReport:
    """Full validation report across all test points."""
    timestamp: str
    gains: Dict[str, float]
    speed_results: List[ValidationResult] = field(default_factory=list)
    position_results: List[ValidationResult] = field(default_factory=list)
    overall_pass: bool = False
    summary: str = ""

    def to_dict(self) -> Dict[str, Any]:
        return {
            "timestamp": self.timestamp,
            "gains": self.gains,
            "speed_results": [
                {
                    "mode": r.mode,
                    "target": r.target,
                    "metrics": r.metrics,
                    "passed": r.passed,
                    "reason": r.reason,
                }
                for r in self.speed_results
            ],
            "position_results": [
                {
                    "mode": r.mode,
                    "target": r.target,
                    "metrics": r.metrics,
                    "passed": r.passed,
                    "reason": r.reason,
                }
                for r in self.position_results
            ],
            "overall_pass": self.overall_pass,
            "summary": self.summary,
        }


class Validator:
    """Cross-validation test runner."""

    def __init__(
        self,
        session: TuningSession,
        *,
        max_speed_cps: float = 600.0,
        max_position_counts: int = 500,
    ) -> None:
        self.session = session
        self.max_speed = max_speed_cps
        self.max_position = max_position_counts
        self.config = _load_config()

    def validate_speed(
        self,
        gains: Dict[str, float],
        fractions: List[float] | None = None,
    ) -> List[ValidationResult]:
        """Test speed control at multiple operating points.

        Default fractions: 25%, 50%, 75%, 100% of max speed.
        Tests both positive and negative directions.
        """
        if fractions is None:
            fractions = [0.25, 0.50, 0.75, 1.00]

        acc = self.config["acceptance"]["speed"]
        results: List[ValidationResult] = []

        # Apply gains
        self.session.apply_gains(gains)
        time.sleep(0.3)

        for frac in fractions:
            for sign in [+1, -1]:
                target = round(sign * frac * self.max_speed)
                direction = "fwd" if sign > 0 else "rev"
                label = f"speed_{direction}_{int(frac * 100)}pct"

                logger.info("Validating %s: target=%d cps", label, target)

                try:
                    mid = self.session.motor_id
                    metrics = self.session.record_and_analyze(
                        f"CTRL {mid} SPEED {target}",
                        duration_s=4.0,
                        target=float(target),
                    )
                except Exception as e:
                    logger.error("Validation failed for %s: %s", label, e)
                    results.append(ValidationResult(
                        mode="speed",
                        target=float(target),
                        metrics={},
                        passed=False,
                        reason=f"Exception: {e}",
                    ))
                    continue

                # Check acceptance
                passed = True
                reasons: List[str] = []

                overshoot = metrics.get("overshoot_pct", float("inf"))
                if overshoot > acc["overshoot_pct"]:
                    passed = False
                    reasons.append(f"overshoot {overshoot:.1f}% > {acc['overshoot_pct']}%")

                settling = metrics.get("settling_time_ms", float("inf"))
                if settling > acc["settling_ms"]:
                    passed = False
                    reasons.append(f"settling {settling:.0f}ms > {acc['settling_ms']}ms")

                ss_err = metrics.get("ss_error_pct", float("inf"))
                if ss_err > acc["ss_error_pct"]:
                    passed = False
                    reasons.append(f"ss_error {ss_err:.2f}% > {acc['ss_error_pct']}%")

                results.append(ValidationResult(
                    mode="speed",
                    target=float(target),
                    metrics=metrics,
                    passed=passed,
                    reason="; ".join(reasons) if reasons else "OK",
                ))

                # Brief pause between tests
                time.sleep(0.5)

        return results

    def validate_position(
        self,
        gains: Dict[str, float],
        targets: List[int] | None = None,
    ) -> List[ValidationResult]:
        """Test position control at multiple target counts.

        Default targets: 25%, 50%, 75%, 100% of max position, both directions.
        """
        if targets is None:
            fracs = [0.25, 0.50, 0.75, 1.00]
            targets = []
            for frac in fracs:
                t = int(frac * self.max_position)
                targets.append(t)
                targets.append(-t)

        acc = self.config["acceptance"]["position"]
        results: List[ValidationResult] = []

        # Apply gains
        self.session.apply_gains(gains)
        time.sleep(0.3)

        mid = self.session.motor_id
        # Reset encoder before position tests
        self.session.link.send_and_collect(f"ENCODER {mid} RESET", wait_s=0.3)

        for target in targets:
            label = f"position_{target:+d}"
            logger.info("Validating %s", label)

            try:
                # Reset encoder for each test
                self.session.link.send_and_collect(f"ENCODER {mid} RESET", wait_s=0.3)
                time.sleep(0.2)

                metrics = self.session.record_and_analyze(
                    f"CTRL {mid} POSITION {target}",
                    duration_s=5.0,
                    target=float(target),
                )
            except Exception as e:
                logger.error("Validation failed for %s: %s", label, e)
                results.append(ValidationResult(
                    mode="position",
                    target=float(target),
                    metrics={},
                    passed=False,
                    reason=f"Exception: {e}",
                ))
                continue

            passed = True
            reasons: List[str] = []

            overshoot = metrics.get("overshoot_pct", float("inf"))
            if overshoot > acc["overshoot_pct"]:
                passed = False
                reasons.append(f"overshoot {overshoot:.1f}% > {acc['overshoot_pct']}%")

            settling = metrics.get("settling_time_ms", float("inf"))
            if settling > acc["settling_ms"]:
                passed = False
                reasons.append(f"settling {settling:.0f}ms > {acc['settling_ms']}ms")

            ss_err = metrics.get("ss_error_abs", float("inf"))
            if ss_err > acc["ss_error_counts"]:
                passed = False
                reasons.append(f"ss_error {ss_err:.1f} counts > {acc['ss_error_counts']}")

            results.append(ValidationResult(
                mode="position",
                target=float(target),
                metrics=metrics,
                passed=passed,
                reason="; ".join(reasons) if reasons else "OK",
            ))

            time.sleep(0.5)

        return results

    def run_full_validation(
        self,
        gains: Dict[str, float],
    ) -> ValidationReport:
        """Run complete cross-validation across speed and position.

        Returns a structured ValidationReport.
        """
        report = ValidationReport(
            timestamp=datetime.now().strftime("%Y%m%d_%H%M%S"),
            gains=dict(gains),
        )

        logger.info("=== Speed cross-validation ===")
        report.speed_results = self.validate_speed(gains)

        logger.info("=== Position cross-validation ===")
        report.position_results = self.validate_position(gains)

        # Determine overall pass
        speed_pass = all(r.passed for r in report.speed_results)
        pos_pass = all(r.passed for r in report.position_results)
        report.overall_pass = speed_pass and pos_pass

        n_speed_pass = sum(1 for r in report.speed_results if r.passed)
        n_speed_total = len(report.speed_results)
        n_pos_pass = sum(1 for r in report.position_results if r.passed)
        n_pos_total = len(report.position_results)

        report.summary = (
            f"Speed: {n_speed_pass}/{n_speed_total} passed, "
            f"Position: {n_pos_pass}/{n_pos_total} passed. "
            f"Overall: {'PASS' if report.overall_pass else 'FAIL'}"
        )
        logger.info(report.summary)

        return report

    def save_report(
        self,
        report: ValidationReport,
        output_dir: Path | None = None,
    ) -> Path:
        """Save the validation report as JSON."""
        if output_dir is None:
            output_dir = self.session.workspace
        output_dir.mkdir(parents=True, exist_ok=True)

        filename = f"validation_report_{report.timestamp}.json"
        path = output_dir / filename
        path.write_text(json.dumps(report.to_dict(), indent=2, default=str))
        logger.info("Validation report saved to %s", path)
        return path
