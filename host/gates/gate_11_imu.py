"""Gate 11: IMU Verification - WHO_AM_I via IMU READ, 10-second tilt stability."""

from __future__ import annotations

import math
import time

from .base_gate import BaseGate, GateResult

from host.serial_link import SerialLink


class Gate11IMU(BaseGate):
    gate_number = 11
    name = "imu"

    # Stability threshold: std_dev must be within this many degrees
    STABILITY_THRESHOLD_DEG = 0.5
    # Sampling duration in seconds
    SAMPLE_DURATION_S = 10.0
    # Sampling interval (~2 Hz)
    SAMPLE_INTERVAL_S = 0.5

    def _parse_tilt_response(self, lines: list[str]) -> float | None:
        """Parse tilt_deg from an IMU READ response.

        Expects a line of the form: IMU,tilt_deg_x100=<integer>
        Returns tilt in degrees, or None if not found / invalid.
        """
        for line in lines:
            if "IMU," in line and "tilt_deg_x100=" in line:
                try:
                    # Extract everything after 'tilt_deg_x100='
                    idx = line.index("tilt_deg_x100=") + len("tilt_deg_x100=")
                    raw = line[idx:].split()[0].rstrip(",")
                    return int(raw) / 100.0
                except (ValueError, IndexError):
                    return None
        return None

    def run(self, **kwargs) -> GateResult:
        port: str = kwargs["port"]
        baud: int = kwargs.get("baud", 115200)
        start = time.monotonic()
        all_ok = True

        link = SerialLink()
        try:
            link.connect(port, baud)
            time.sleep(0.5)
            link.poll_lines(timeout=0.3)  # drain boot noise

            # --- Step 1: Verify IMU READ responds (not ERR) ---
            lines = link.send_and_collect("IMU READ", wait_s=0.3)
            self.log(f"IMU READ response: {lines}")

            err_response = any("ERR" in l for l in lines)
            has_imu_line = any("IMU," in l and "tilt_deg_x100=" in l for l in lines)

            all_ok &= self.check("IMU READ not ERR", not err_response,
                                 lines[0] if lines else "no response")
            all_ok &= self.check("IMU READ returns tilt_deg_x100", has_imu_line,
                                 lines[0] if lines else "no response")

            if not has_imu_line:
                # Cannot continue without a valid response
                return self._make_result(False, time.monotonic() - start)

            # Record initial tilt
            initial_tilt = self._parse_tilt_response(lines)
            if initial_tilt is not None:
                self.metric("initial_tilt_deg", round(initial_tilt, 2))
                self.log(f"Initial tilt: {initial_tilt:.2f} deg")

            # --- Step 2: 10-second stability sampling at ~2 Hz ---
            self.log(f"Sampling tilt for {self.SAMPLE_DURATION_S:.0f} seconds at ~2 Hz...")
            samples: list[float] = []
            deadline = time.monotonic() + self.SAMPLE_DURATION_S

            while time.monotonic() < deadline:
                sample_lines = link.send_and_collect("IMU READ", wait_s=self.SAMPLE_INTERVAL_S)
                tilt = self._parse_tilt_response(sample_lines)
                if tilt is not None:
                    samples.append(tilt)

            sample_count = len(samples)
            self.metric("stability_samples", sample_count)
            self.log(f"Collected {sample_count} samples")

            all_ok &= self.check("stability sample count >= 10", sample_count >= 10,
                                 f"got {sample_count}")

            if sample_count >= 2:
                mean_deg = sum(samples) / sample_count
                variance = sum((s - mean_deg) ** 2 for s in samples) / sample_count
                std_dev = math.sqrt(variance)
                tilt_min = min(samples)
                tilt_max = max(samples)
                tilt_range = tilt_max - tilt_min

                self.metric("stability_mean_deg", round(mean_deg, 4))
                self.metric("stability_std_dev_deg", round(std_dev, 4))
                self.metric("stability_range_deg", round(tilt_range, 4))
                self.metric("stability_min_deg", round(tilt_min, 4))
                self.metric("stability_max_deg", round(tilt_max, 4))

                self.log(f"Stability: mean={mean_deg:.2f}°, std={std_dev:.4f}°, "
                         f"range={tilt_range:.4f}°")

                all_ok &= self.check(
                    f"stability std_dev <= {self.STABILITY_THRESHOLD_DEG} deg",
                    std_dev <= self.STABILITY_THRESHOLD_DEG,
                    f"std_dev={std_dev:.4f} deg"
                )
            else:
                all_ok &= self.check("stability samples sufficient", False,
                                     f"only {sample_count} valid samples")

        except Exception as e:
            all_ok = False
            self.check("connection", False, str(e))
        finally:
            link.disconnect()

        return self._make_result(all_ok, time.monotonic() - start)
