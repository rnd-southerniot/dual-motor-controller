"""Tuning session manager.

Coordinates the serial connection, profile execution, CSV recording,
and post-experiment analysis into a single workflow.
"""

from __future__ import annotations

import csv
import logging
import math
import time
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path
from typing import Dict, List, Optional

from host.serial_link import SerialLink
from host.protocol import parse_telemetry, parse_gains, is_ok, TelemetryFrame
from host.tuning.analyzer import compute_metrics
from host.tuning.profiles import (
    CompositeProfile,
    Mode,
    RampProfile,
    RampSegment,
    SineProfile,
    SineSegment,
    StepProfile,
    StepSegment,
    evaluate_profile_at,
)

logger = logging.getLogger(__name__)

CSV_HEADER = ["timestamp_ms", "target", "actual", "error", "pwm"]


class TuningSession:
    """Manages a single tuning session over a serial link.

    Typical workflow::

        session = TuningSession(link, workspace=Path("agents/workspace/run_01"))
        csv_path = session.run_profile(step_response(400, 3000))
        metrics  = session.record_and_analyze("CTRL 1 SPEED 400", duration_s=4.0)
        ok       = session.apply_gains({"speed_kp": 0.35, "speed_ki": 2.1})

    The ``motor_id`` parameter (1 or 2) is used to prefix motor-addressed
    commands and to filter telemetry frames by motor ID.
    """

    def __init__(
        self,
        serial_link: SerialLink,
        workspace: Path,
        *,
        motor_id: int = 1,
        stream_interval_ms: int = 20,
    ) -> None:
        self.link = serial_link
        self.workspace = Path(workspace)
        self.workspace.mkdir(parents=True, exist_ok=True)
        self.motor_id = motor_id
        self.stream_interval_ms = stream_interval_ms
        self._csv_counter = 0
        self._last_gains: Dict[str, float] = {}

    # ------------------------------------------------------------------
    # Profile execution
    # ------------------------------------------------------------------

    def run_profile(
        self,
        profile: StepProfile | RampProfile | SineProfile | CompositeProfile,
    ) -> Path:
        """Execute a test profile and record telemetry to a CSV file.

        The method starts streaming, iterates through each segment,
        sends appropriate setpoint commands, collects telemetry, and
        writes a CSV.

        Returns the path to the resulting CSV file.
        """
        self._csv_counter += 1
        csv_path = self.workspace / f"profile_{self._csv_counter:03d}.csv"
        frames: List[TelemetryFrame] = []

        mid = self.motor_id

        try:
            # Start streaming
            self._send(f"CTRL {mid} STOP")
            time.sleep(0.2)
            self._send(f"STREAM START {self.stream_interval_ms}")
            time.sleep(0.2)
            self.link.poll_lines(timeout=0.1)  # drain

            total_ms = profile.total_duration_ms
            t_start = time.monotonic()

            # Iterate over time, sending setpoint updates every 50 ms
            update_interval_s = 0.05
            elapsed_ms = 0

            while elapsed_ms <= total_ms:
                sp = evaluate_profile_at(profile, elapsed_ms)
                if profile.mode == Mode.SPEED:
                    self._send(f"CTRL {mid} SPEED {int(round(sp))}")
                else:
                    self._send(f"CTRL {mid} POSITION {int(round(sp))}")

                # Collect telemetry
                time.sleep(update_interval_s)
                lines = self.link.poll_lines(timeout=0.01)
                for line in lines:
                    frame = parse_telemetry(line)
                    if frame is not None and frame.motor_id == mid:
                        frames.append(frame)

                elapsed_ms = int((time.monotonic() - t_start) * 1000)

            # Final data drain
            time.sleep(0.2)
            for line in self.link.poll_lines(timeout=0.2):
                frame = parse_telemetry(line)
                if frame is not None and frame.motor_id == mid:
                    frames.append(frame)

        finally:
            self._send(f"CTRL {mid} STOP")
            time.sleep(0.2)
            self._send("STREAM STOP")
            time.sleep(0.1)
            self.link.poll_lines(timeout=0.1)

        # Write CSV
        _write_csv(csv_path, frames)
        logger.info("Recorded %d frames to %s", len(frames), csv_path)
        return csv_path

    # ------------------------------------------------------------------
    # Record a simple command
    # ------------------------------------------------------------------

    def record_and_analyze(
        self,
        command: str,
        duration_s: float = 4.0,
        target: float | None = None,
    ) -> Dict[str, float]:
        """Send *command*, record telemetry for *duration_s*, analyse.

        If *target* is ``None`` it will be inferred from the command string
        (e.g. "CTRL SPEED 400" -> target = 400).

        Returns a metrics dict (same keys as ``analyzer.compute_metrics``).
        """
        if target is None:
            target = _parse_target_from_command(command)

        self._csv_counter += 1
        csv_path = self.workspace / f"record_{self._csv_counter:03d}.csv"
        frames: List[TelemetryFrame] = []

        mid = self.motor_id

        try:
            self._send(f"CTRL {mid} STOP")
            time.sleep(0.2)
            self._send(f"STREAM START {self.stream_interval_ms}")
            time.sleep(0.2)
            self.link.poll_lines(timeout=0.1)

            self._send(command)

            deadline = time.monotonic() + duration_s
            while time.monotonic() < deadline:
                time.sleep(0.05)
                for line in self.link.poll_lines(timeout=0.01):
                    frame = parse_telemetry(line)
                    if frame is not None and frame.motor_id == mid:
                        frames.append(frame)

            # Drain remaining
            time.sleep(0.2)
            for line in self.link.poll_lines(timeout=0.2):
                frame = parse_telemetry(line)
                if frame is not None and frame.motor_id == mid:
                    frames.append(frame)

        finally:
            self._send(f"CTRL {mid} STOP")
            time.sleep(0.2)
            self._send("STREAM STOP")
            time.sleep(0.1)
            self.link.poll_lines(timeout=0.1)

        _write_csv(csv_path, frames)
        logger.info("Recorded %d frames to %s", len(frames), csv_path)

        if len(frames) < 5:
            logger.warning("Too few frames (%d) for analysis", len(frames))
            return {
                "overshoot_pct": float("nan"),
                "settling_time_ms": float("nan"),
                "ss_error_pct": float("nan"),
                "ss_error_abs": float("nan"),
                "itae": float("nan"),
                "rise_time_ms": float("nan"),
                "csv_path": str(csv_path),
                "frame_count": len(frames),
            }

        metrics = compute_metrics(csv_path, target)
        metrics["csv_path"] = str(csv_path)
        metrics["frame_count"] = len(frames)
        return metrics

    # ------------------------------------------------------------------
    # Gain application
    # ------------------------------------------------------------------

    def apply_gains(self, gains: Dict[str, float]) -> bool:
        """Send PID gains to the controller.

        Accepts a dict with any combination of::

            speed_kp, speed_ki, speed_kd, pos_kp, pos_ki, pos_kd

        Sends batch commands matching the firmware protocol:
        - ``CTRL GAINS SPEED <kp_x1000> <ki_x1000> <kd_x1000>``
        - ``CTRL GAINS POSITION <kp_x1000> [<ki_x1000>] <kd_x1000>``

        Returns True if the controller acknowledged all commands.
        """
        ok = True
        mid = self.motor_id

        # --- Speed gains (batch) ---
        speed_kp = gains.get("speed_kp")
        speed_ki = gains.get("speed_ki")
        speed_kd = gains.get("speed_kd")
        if speed_kp is not None and speed_ki is not None:
            kp_i = int(round(speed_kp * 1000))
            ki_i = int(round(speed_ki * 1000))
            kd_i = int(round((speed_kd or 0.0) * 1000))
            cmd = f"CTRL {mid} GAINS SPEED {kp_i} {ki_i} {kd_i}"
            logger.debug("Sending: %s", cmd)
            lines = self.link.send_and_collect(cmd, wait_s=0.3)
            if not any(is_ok(l) for l in lines):
                logger.warning("No ACK for %s (response: %s)", cmd, lines)
                ok = False

        # --- Position gains (batch) ---
        pos_kp = gains.get("pos_kp")
        pos_kd = gains.get("pos_kd")
        if pos_kp is not None and pos_kd is not None:
            kp_i = int(round(pos_kp * 1000))
            ki_i = int(round((gains.get("pos_ki", 0.0)) * 1000))
            kd_i = int(round(pos_kd * 1000))
            if ki_i != 0:
                cmd = f"CTRL {mid} GAINS POSITION {kp_i} {ki_i} {kd_i}"
            else:
                cmd = f"CTRL {mid} GAINS POSITION {kp_i} {kd_i}"
            logger.debug("Sending: %s", cmd)
            lines = self.link.send_and_collect(cmd, wait_s=0.3)
            if not any(is_ok(l) for l in lines):
                logger.warning("No ACK for %s (response: %s)", cmd, lines)
                ok = False

        self._last_gains.update(gains)
        return ok

    def read_gains(self) -> Dict[str, float]:
        """Return the last-applied gains (tracked locally).

        The firmware has no command to query current gains, so we return
        the values most recently sent via :meth:`apply_gains`.
        """
        return dict(self._last_gains)

    # ------------------------------------------------------------------
    # Internal helpers
    # ------------------------------------------------------------------

    def _send(self, cmd: str) -> None:
        logger.debug("TX: %s", cmd)
        self.link.send(cmd)


# ---------------------------------------------------------------------------
# Module-level helpers
# ---------------------------------------------------------------------------

def _write_csv(path: Path, frames: List[TelemetryFrame]) -> None:
    with path.open("w", newline="") as fh:
        writer = csv.writer(fh)
        writer.writerow(CSV_HEADER)
        for f in frames:
            writer.writerow([
                f.timestamp_ms,
                round(f.target, 4),
                round(f.actual, 4),
                round(f.error, 4),
                f.pwm,
            ])


def _parse_target_from_command(cmd: str) -> float:
    """Best-effort extraction of a numeric target from a command string."""
    parts = cmd.strip().split()
    for part in reversed(parts):
        try:
            return float(part)
        except ValueError:
            continue
    return 0.0
