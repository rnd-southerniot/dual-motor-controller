"""Auto-tune orchestrator -- full pipeline from system identification to
final validation.

Pipeline stages
===============

1. **system_id**          -- Step-response identification of FOPDT plant model.
2. **initial_gains**      -- Compute starting gains via classical tuning rules.
3. **iterative_refinement** -- Perturbation-based speed-loop optimisation.
4. **cross_validation**   -- Speed validation at 25/50/75/100% of max.
5. **position_tuning**    -- Perturbation-based position-loop optimisation.
6. **final_validation**   -- Full cross-validation of both loops.

All data (CSVs, reports, logs) are saved into a timestamped session
directory under ``agents/workspace/``.
"""

from __future__ import annotations

import json
import logging
import sys
import time
from datetime import datetime
from pathlib import Path
from typing import Any, Dict, Optional

# ---------------------------------------------------------------------------
# Project imports -- assumes the repository root is on sys.path
# ---------------------------------------------------------------------------
from host.serial_link import SerialLink
from host.protocol import parse_plant, parse_gains, is_ok
from host.tuning.analyzer import PlantModel as AnalyzerPlantModel, analyze_step_response
from host.tuning.optimizer import (
    Gains as OptimizerGains,
    select_best,
    ziegler_nichols,
    cohen_coon,
    itae_optimal,
)
from host.tuning.session import TuningSession
from host.tuning.profiles import Mode, step_response

from agents.speed_tuner import SpeedTuner, SpeedGains, TrialResult as SpeedTrialResult
from agents.position_tuner import PositionTuner, PositionGains, TrialResult as PosTrialResult
from agents.validator import Validator

logger = logging.getLogger(__name__)

_AGENTS_DIR = Path(__file__).resolve().parent


# ---------------------------------------------------------------------------
# Orchestrator
# ---------------------------------------------------------------------------

class Orchestrator:
    """Top-level auto-tune pipeline controller.

    Parameters
    ----------
    motor_id : int or str
        Which motor(s) to tune: 1, 2, or "all" (both sequentially).
    """

    def __init__(
        self,
        port: str,
        baud: int = 115200,
        *,
        motor_id: int | str = 1,
        max_speed_cps: float = 600.0,
        max_position_counts: int = 500,
        step_pwm: float = 600.0,
        step_duration_ms: int = 3000,
    ) -> None:
        self.port = port
        self.baud = baud
        self.motor_id = motor_id
        self.max_speed = max_speed_cps
        self.max_position = max_position_counts
        self.step_pwm = step_pwm
        self.step_duration_ms = step_duration_ms

        # Session workspace
        ts = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.workspace = _AGENTS_DIR / "workspace" / f"session_{ts}"
        self.workspace.mkdir(parents=True, exist_ok=True)

        self.link = SerialLink()
        self.session: Optional[TuningSession] = None
        self.plant: Optional[AnalyzerPlantModel] = None
        self._autotune_gains: Optional[Dict[str, float]] = None
        self.final_gains: Dict[str, float] = {}
        self._stage_log: Dict[str, Any] = {}

    # ------------------------------------------------------------------
    # Full pipeline
    # ------------------------------------------------------------------

    def run(self) -> Dict[str, Any]:
        """Execute the complete auto-tune pipeline.

        When ``motor_id`` is ``"all"``, the pipeline runs for both motors
        sequentially.  Returns a summary dict with all stage results.
        """
        if self.motor_id == "all":
            return self._run_all_motors()

        mid = int(self.motor_id)
        return self._run_single_motor(mid)

    def _run_all_motors(self) -> Dict[str, Any]:
        """Run the pipeline for both motors sequentially."""
        logger.info("Auto-tune pipeline starting for ALL motors on %s", self.port)
        results: Dict[str, Any] = {"status": "complete", "motors": {}}

        try:
            self.link.connect(self.port, self.baud)
            time.sleep(1.0)
            self.link.poll_lines(timeout=0.5)

            for mid in [1, 2]:
                logger.info("\n=== Motor %d Pipeline ===", mid)
                self.plant = None
                self._autotune_gains = None
                self.final_gains = {}
                self._stage_log = {}

                self.session = TuningSession(
                    self.link, self.workspace / f"motor_{mid}",
                    motor_id=mid,
                )

                self._stage_system_id(mid)
                initial_speed = self._stage_initial_gains(mid)
                refined_speed = self._stage_speed_refinement(initial_speed)
                self._stage_speed_validation(refined_speed)
                position_gains = self._stage_position_tuning(refined_speed, mid)
                self.final_gains = {**refined_speed, **position_gains}
                report = self._stage_final_validation(mid)

                results["motors"][mid] = {
                    "plant": {
                        "K": self.plant.K if self.plant else None,
                        "tau": self.plant.tau if self.plant else None,
                        "L": self.plant.L if self.plant else None,
                    },
                    "final_gains": self.final_gains,
                    "validation_pass": report.get("overall_pass", False),
                    "stages": dict(self._stage_log),
                }

            # Sync tuning after both motors are tuned
            logger.info("\n=== Sync Tuning ===")
            sync_result = self._stage_sync_tuning()
            results["sync"] = sync_result

            self._save_summary(results)
            return results

        except Exception as e:
            logger.exception("Pipeline failed: %s", e)
            self._save_summary({"error": str(e)})
            return {"status": "error", "error": str(e)}
        finally:
            try:
                for mid in [1, 2]:
                    self.link.send(f"CTRL {mid} STOP")
                self.link.send("SYNC STOP")
                time.sleep(0.2)
                self.link.send("STREAM STOP")
            except Exception:
                pass
            self.link.disconnect()

    def _run_single_motor(self, mid: int) -> Dict[str, Any]:
        """Run the pipeline for a single motor."""
        logger.info("Auto-tune pipeline starting for motor %d on %s", mid, self.port)
        logger.info("Workspace: %s", self.workspace)

        try:
            self.link.connect(self.port, self.baud)
            time.sleep(1.0)
            self.link.poll_lines(timeout=0.5)

            self.session = TuningSession(
                self.link, self.workspace, motor_id=mid,
            )

            self._stage_system_id(mid)
            initial_speed = self._stage_initial_gains(mid)
            refined_speed = self._stage_speed_refinement(initial_speed)
            self._stage_speed_validation(refined_speed)
            position_gains = self._stage_position_tuning(refined_speed, mid)
            self.final_gains = {**refined_speed, **position_gains}
            report = self._stage_final_validation(mid)
            self._save_summary(report)

            return {
                "status": "complete",
                "motor_id": mid,
                "workspace": str(self.workspace),
                "plant": {
                    "K": self.plant.K if self.plant else None,
                    "tau": self.plant.tau if self.plant else None,
                    "L": self.plant.L if self.plant else None,
                },
                "final_gains": self.final_gains,
                "validation_pass": report.get("overall_pass", False),
                "stages": self._stage_log,
            }

        except Exception as e:
            logger.exception("Pipeline failed: %s", e)
            self._save_summary({"error": str(e)})
            return {"status": "error", "error": str(e), "stages": self._stage_log}

        finally:
            try:
                self.link.send(f"CTRL {mid} STOP")
                time.sleep(0.2)
                self.link.send("STREAM STOP")
            except Exception:
                pass
            self.link.disconnect()
            logger.info("Serial link disconnected")

    # ------------------------------------------------------------------
    # Stage 1: System identification
    # ------------------------------------------------------------------

    def _stage_system_id(self, motor_id: int = 1) -> None:
        """Run firmware AUTOTUNE and extract plant model and/or gains."""
        logger.info("=== Stage 1: System Identification (motor %d) ===", motor_id)

        # Ensure motor is idle before starting autotune
        self.link.send(f"CTRL {motor_id} STOP")
        time.sleep(0.5)
        self.link.poll_lines(timeout=0.2)

        # Use firmware autotune command — collect lines until OK or timeout.
        # Motor checks alone take ~12s (4 checks × 3s each), plus the step
        # response, so we need a generous timeout.
        self.link.poll_lines(timeout=0.05)  # drain
        self.link.send(
            f"AUTOTUNE {motor_id} SPEED STEP {int(self.step_pwm)} {self.step_duration_ms}"
        )
        lines: list[str] = []
        autotune_ok = False
        deadline = time.monotonic() + 30.0
        while time.monotonic() < deadline:
            for line in self.link.poll_lines(timeout=1.0):
                lines.append(line)
                logger.debug("  AUTOTUNE: %r", line)
                if "OK AUTOTUNE" in line:
                    autotune_ok = True
            if autotune_ok:
                break
        # Drain any trailing lines
        lines.extend(self.link.poll_lines(timeout=0.5))

        logger.info("AUTOTUNE response: OK=%s, %d lines", autotune_ok, len(lines))

        # Try to parse firmware-reported plant model (PLANT,K=...,T=...,L=...)
        for line in lines:
            plant = parse_plant(line)
            if plant is not None:
                self.plant = AnalyzerPlantModel(
                    K=plant.K,
                    tau=plant.T,
                    L=plant.L,
                )
                break

        # Parse firmware-computed gains (GAINS,speed_kp=...,ki=...)
        for line in lines:
            gains = parse_gains(line)
            if gains is not None:
                # Normalise keys: firmware may use "ki" not "speed_ki"
                self._autotune_gains = {
                    "speed_kp": gains.get("speed_kp", gains.get("kp", 0.0)),
                    "speed_ki": gains.get("speed_ki", gains.get("ki", 0.0)),
                    "speed_kd": gains.get("speed_kd", gains.get("kd", 0.0)),
                }
                logger.info("Firmware gains: %s", self._autotune_gains)
                break

        if self.plant is None and self._autotune_gains is None:
            # Neither plant nor gains — try manual step response
            logger.warning("No plant model or gains from firmware; running manual identification")
            profile = step_response(self.step_pwm, self.step_duration_ms, mode=Mode.SPEED)
            csv_path = self.session.run_profile(profile)
            self.plant = analyze_step_response(csv_path)

        if self.plant is not None:
            logger.info(
                "Plant model: K=%.4f, tau=%.4f, L=%.4f",
                self.plant.K, self.plant.tau, self.plant.L,
            )
            self._stage_log["system_id"] = {
                "K": self.plant.K,
                "tau": self.plant.tau,
                "L": self.plant.L,
            }
        else:
            logger.info("No plant model — using firmware-computed gains directly")
            self._stage_log["system_id"] = {
                "firmware_gains": self._autotune_gains,
            }

    # ------------------------------------------------------------------
    # Stage 2: Initial gains
    # ------------------------------------------------------------------

    def _stage_initial_gains(self, motor_id: int = 1) -> Dict[str, float]:
        """Compute initial speed gains from the plant model or firmware."""
        logger.info("=== Stage 2: Initial Gains (motor %d) ===", motor_id)

        # Prefer firmware-computed gains when we have no plant model
        if self._autotune_gains is not None and self.plant is None:
            speed_gains = dict(self._autotune_gains)
            method_name = "firmware_autotune"
            best_itae = float("nan")
            logger.info(
                "Using firmware gains: kp=%.4f ki=%.4f kd=%.4f",
                speed_gains["speed_kp"], speed_gains["speed_ki"], speed_gains["speed_kd"],
            )
        else:
            method_name, best_gains, best_itae = select_best(
                self.plant, target=self.step_pwm,
            )
            speed_gains = {
                "speed_kp": best_gains.kp,
                "speed_ki": best_gains.ki,
                "speed_kd": best_gains.kd,
            }
            logger.info(
                "Best method: %s  gains: kp=%.4f ki=%.4f kd=%.4f  sim ITAE=%.4f",
                method_name, best_gains.kp, best_gains.ki, best_gains.kd, best_itae,
            )

        # Apply to controller
        self.session.apply_gains(speed_gains)
        time.sleep(0.3)

        self._stage_log["initial_gains"] = {
            "method": method_name,
            "gains": speed_gains,
            "simulated_itae": best_itae,
        }
        return speed_gains

    # ------------------------------------------------------------------
    # Stage 3: Iterative speed refinement
    # ------------------------------------------------------------------

    def _stage_speed_refinement(self, initial_gains: Dict[str, float]) -> Dict[str, float]:
        """Perturbation-based speed gain optimisation on the real plant."""
        logger.info("=== Stage 3: Speed Loop Refinement ===")

        tuner = SpeedTuner(SpeedGains.from_dict(initial_gains))
        baseline_itae: float | None = None
        iteration_log: list = []

        for iteration in range(tuner.max_iterations):
            logger.info("--- Speed iteration %d/%d ---", iteration + 1, tuner.max_iterations)

            candidates = tuner.propose_candidates()
            results: list[SpeedTrialResult] = []

            for i, candidate in enumerate(candidates):
                gains_dict = candidate.as_dict()
                self.session.apply_gains(gains_dict)
                time.sleep(0.2)

                mid = self.session.motor_id
                metrics = self.session.record_and_analyze(
                    f"CTRL {mid} SPEED {int(self.step_pwm)}",
                    duration_s=4.0,
                    target=self.step_pwm,
                )

                time.sleep(0.5)  # motor settle between trials

                itae = metrics.get("itae", float("inf"))
                results.append(SpeedTrialResult(
                    gains=candidate, metrics=metrics, itae=itae,
                ))
                logger.debug(
                    "  Candidate %d: kp=%.4f ki=%.4f kd=%.4f ITAE=%.4f",
                    i, candidate.kp, candidate.ki, candidate.kd, itae,
                )

            best_gains = tuner.select_best_and_advance(results)
            best_result = min(results, key=lambda r: r.itae if r.itae == r.itae else float("inf"))

            if baseline_itae is None:
                baseline_itae = best_result.itae

            iteration_log.append({
                "iteration": iteration + 1,
                "best_itae": best_result.itae,
                "gains": best_gains.as_dict(),
                "accepted": tuner.check_acceptance(best_result.metrics),
            })

            # Check acceptance
            if tuner.check_acceptance(best_result.metrics):
                logger.info("Speed acceptance criteria met at iteration %d", iteration + 1)
                if tuner.check_convergence():
                    logger.info("Speed loop converged")
                    break

            # Check divergence
            if baseline_itae is not None and tuner.check_divergence(best_result.itae, baseline_itae):
                logger.warning("Speed loop diverging -- stopping early")
                break

        final = tuner.current.as_dict()
        self.session.apply_gains(final)

        self._stage_log["speed_refinement"] = {
            "iterations": len(iteration_log),
            "final_gains": final,
            "history": iteration_log,
        }
        return final

    # ------------------------------------------------------------------
    # Stage 4: Speed cross-validation
    # ------------------------------------------------------------------

    def _stage_speed_validation(self, speed_gains: Dict[str, float]) -> None:
        """Validate speed gains at multiple operating points."""
        logger.info("=== Stage 4: Speed Cross-Validation ===")

        validator = Validator(
            self.session,
            max_speed_cps=self.max_speed,
            max_position_counts=self.max_position,
        )
        results = validator.validate_speed(speed_gains)

        n_pass = sum(1 for r in results if r.passed)
        n_total = len(results)
        logger.info("Speed validation: %d/%d passed", n_pass, n_total)

        self._stage_log["speed_validation"] = {
            "passed": n_pass,
            "total": n_total,
            "results": [
                {"target": r.target, "passed": r.passed, "reason": r.reason}
                for r in results
            ],
        }

    # ------------------------------------------------------------------
    # Stage 5: Position tuning
    # ------------------------------------------------------------------

    def _stage_position_tuning(self, locked_speed_gains: Dict[str, float], motor_id: int = 1) -> Dict[str, float]:
        """Tune the position loop while keeping speed gains locked."""
        logger.info("=== Stage 5: Position Loop Tuning (motor %d) ===", motor_id)

        # Start with firmware's position autotune as initial guess
        lines = self.link.send_and_collect(f"AUTOTUNE {motor_id} POSITION", wait_s=3.0)
        initial_pos = PositionGains(kp=1.0, ki=0.0, kd=0.1)  # conservative default

        for line in lines:
            g = parse_gains(line)
            if g is not None:
                initial_pos = PositionGains(
                    kp=g.get("kp", g.get("pos_kp", initial_pos.kp)),
                    ki=g.get("ki", g.get("pos_ki", initial_pos.ki)),
                    kd=g.get("kd", g.get("pos_kd", initial_pos.kd)),
                )
                break

        tuner = PositionTuner(
            initial_pos,
            locked_speed_gains=locked_speed_gains,
        )
        baseline_itae: float | None = None
        iteration_log: list = []

        position_target = float(self.max_position) * 0.7  # 70% of max

        for iteration in range(tuner.max_iterations):
            logger.info("--- Position iteration %d/%d ---", iteration + 1, tuner.max_iterations)

            candidates = tuner.propose_candidates()
            results: list[PosTrialResult] = []

            for i, candidate in enumerate(candidates):
                full_gains = tuner.full_gains_dict(candidate)
                self.session.apply_gains(full_gains)
                time.sleep(0.2)

                # Reset encoder before each trial
                self.link.send_and_collect(f"ENCODER {motor_id} RESET", wait_s=0.3)
                time.sleep(0.1)

                metrics = self.session.record_and_analyze(
                    f"CTRL {motor_id} POSITION {int(position_target)}",
                    duration_s=5.0,
                    target=position_target,
                )

                time.sleep(0.5)  # motor settle between trials

                itae = metrics.get("itae", float("inf"))
                results.append(PosTrialResult(
                    gains=candidate, metrics=metrics, itae=itae,
                ))

            best_gains = tuner.select_best_and_advance(results)
            best_result = min(results, key=lambda r: r.itae if r.itae == r.itae else float("inf"))

            if baseline_itae is None:
                baseline_itae = best_result.itae

            iteration_log.append({
                "iteration": iteration + 1,
                "best_itae": best_result.itae,
                "gains": best_gains.as_dict(),
                "accepted": tuner.check_acceptance(best_result.metrics),
            })

            if tuner.check_acceptance(best_result.metrics):
                logger.info("Position acceptance criteria met at iteration %d", iteration + 1)
                if tuner.check_convergence():
                    logger.info("Position loop converged")
                    break

            if baseline_itae is not None and tuner.check_divergence(best_result.itae, baseline_itae):
                logger.warning("Position loop diverging -- stopping early")
                break

        final = tuner.current.as_dict()
        self.session.apply_gains({**locked_speed_gains, **final})

        self._stage_log["position_tuning"] = {
            "iterations": len(iteration_log),
            "final_gains": final,
            "history": iteration_log,
        }
        return final

    # ------------------------------------------------------------------
    # Stage 6: Final validation
    # ------------------------------------------------------------------

    def _stage_final_validation(self, motor_id: int = 1) -> Dict[str, Any]:
        """Run full cross-validation of both loops and save report."""
        logger.info("=== Stage 6: Final Validation (motor %d) ===", motor_id)

        validator = Validator(
            self.session,
            max_speed_cps=self.max_speed,
            max_position_counts=self.max_position,
        )
        report = validator.run_full_validation(self.final_gains)
        report_path = validator.save_report(report, self.workspace)

        self._stage_log["final_validation"] = {
            "overall_pass": report.overall_pass,
            "summary": report.summary,
            "report_path": str(report_path),
        }

        return report.to_dict()

    # ------------------------------------------------------------------
    # Stage 7: Sync tuning (only in "all" mode)
    # ------------------------------------------------------------------

    def _stage_sync_tuning(self) -> Dict[str, Any]:
        """Tune sync coupling PID by measuring cross-motor speed matching.

        Runs SYNC SPEED at the max speed target and measures the average
        speed difference between motor 1 and motor 2.  The firmware's
        default coupling gains are usually adequate, so this stage just
        validates sync performance rather than iterating.
        """
        logger.info("=== Stage 7: Sync Tuning ===")
        from host.protocol import parse_telemetry

        results: Dict[str, Any] = {}

        try:
            # Ensure both motors are stopped
            for mid in [1, 2]:
                self.link.send(f"CTRL {mid} STOP")
            time.sleep(0.5)
            self.link.poll_lines(timeout=0.2)

            # Start streaming and sync speed mode
            self.link.send(f"STREAM START 20")
            time.sleep(0.2)
            self.link.poll_lines(timeout=0.1)

            target_speed = int(self.max_speed * 0.8)  # 80% of max
            self.link.send(f"SYNC SPEED {target_speed}")
            time.sleep(0.5)
            self.link.poll_lines(timeout=0.1)  # drain transient

            # Collect steady-state data
            time.sleep(4.0)
            lines = self.link.poll_lines(timeout=0.5)

            m1_frames = [f for l in lines
                         if (f := parse_telemetry(l)) and f.motor_id == 1]
            m2_frames = [f for l in lines
                         if (f := parse_telemetry(l)) and f.motor_id == 2]

            if m1_frames and m2_frames:
                m1_ss = m1_frames[-25:]
                m2_ss = m2_frames[-25:]
                n = min(len(m1_ss), len(m2_ss))
                if n > 0:
                    diffs = [abs(m1_ss[i].actual - m2_ss[i].actual) for i in range(n)]
                    avg_diff = sum(diffs) / len(diffs)
                    results["speed_sync_avg_diff"] = round(avg_diff, 2)
                    results["speed_sync_pass"] = avg_diff < 25.0
                    logger.info("Sync speed avg diff: %.1f cps (pass=%s)",
                                avg_diff, avg_diff < 25.0)

            self.link.send("SYNC STOP")
            time.sleep(1.0)
            self.link.poll_lines(timeout=0.3)

            # Test position sync
            for mid in [1, 2]:
                self.link.send_and_collect(f"ENCODER {mid} RESET", wait_s=0.3)

            self.link.send(f"SYNC POSITION 350")
            time.sleep(8.0)
            lines = self.link.poll_lines(timeout=0.5)

            m1_frames = [f for l in lines
                         if (f := parse_telemetry(l)) and f.motor_id == 1]
            m2_frames = [f for l in lines
                         if (f := parse_telemetry(l)) and f.motor_id == 2]

            if m1_frames and m2_frames:
                m1_last = m1_frames[-1]
                m2_last = m2_frames[-1]
                pos_diff = abs(m1_last.count - m2_last.count)
                results["pos_sync_diff"] = pos_diff
                results["pos_sync_pass"] = pos_diff < 30
                logger.info("Sync position diff: %d counts (pass=%s)",
                            pos_diff, pos_diff < 30)

            self.link.send("SYNC STOP")
            self.link.send("STREAM STOP")
            time.sleep(0.5)
            self.link.poll_lines(timeout=0.1)

            results["overall_pass"] = (
                results.get("speed_sync_pass", False) and
                results.get("pos_sync_pass", False)
            )

        except Exception as e:
            logger.error("Sync tuning failed: %s", e)
            results["error"] = str(e)
            results["overall_pass"] = False
        finally:
            self.link.send("SYNC STOP")
            for mid in [1, 2]:
                self.link.send(f"CTRL {mid} STOP")
            self.link.send("STREAM STOP")
            time.sleep(0.2)
            self.link.poll_lines(timeout=0.1)

        self._stage_log["sync_tuning"] = results
        return results

    # ------------------------------------------------------------------
    # Helpers
    # ------------------------------------------------------------------

    def _save_summary(self, extra: Dict[str, Any] | None = None) -> Path:
        """Save a JSON summary of the entire session."""
        summary = {
            "timestamp": datetime.now().isoformat(),
            "port": self.port,
            "workspace": str(self.workspace),
            "plant": {
                "K": self.plant.K if self.plant else None,
                "tau": self.plant.tau if self.plant else None,
                "L": self.plant.L if self.plant else None,
            },
            "final_gains": self.final_gains,
            "stages": self._stage_log,
        }
        if extra:
            summary["extra"] = extra

        path = self.workspace / "session_summary.json"
        path.write_text(json.dumps(summary, indent=2, default=str))
        logger.info("Session summary saved to %s", path)
        return path
