"""Gate 9: Integration Test - full composite profile with speed + position steps."""

from __future__ import annotations

import time

from .base_gate import BaseGate, GateResult

from host.serial_link import SerialLink
from host.protocol import parse_telemetry


class Gate9Integration(BaseGate):
    gate_number = 9
    name = "integration"

    def run(self, **kwargs) -> GateResult:
        port: str = kwargs["port"]
        baud: int = kwargs.get("baud", 115200)
        start = time.monotonic()
        all_ok = True
        segment_results: list[dict] = []

        link = SerialLink()
        try:
            link.connect(port, baud)
            time.sleep(0.5)
            link.poll_lines(timeout=0.3)

            # Autotune speed + position
            self.log("Setting up: autotuning speed...")
            lines = link.send_and_collect("AUTOTUNE SPEED 600 2000", wait_s=15.0)
            if not any("OK" in l for l in lines):
                return self._make_result(False, time.monotonic() - start)

            self.log("Setting up: autotuning position...")
            lines = link.send_and_collect("AUTOTUNE POSITION", wait_s=2.0)
            if not any("OK" in l for l in lines):
                return self._make_result(False, time.monotonic() - start)

            link.send_and_collect("ENCODER RESET", wait_s=0.3)
            link.send_and_collect("STREAM START 20", wait_s=0.2)

            # --- Speed segments ---
            speed_segments = [
                ("speed +500", "CTRL SPEED 500", 3.0),
                ("speed -500", "CTRL SPEED -500", 3.0),
            ]

            for seg_name, cmd, duration in speed_segments:
                self.log(f"Segment: {seg_name}")
                link.send_and_collect(cmd, wait_s=0.3)
                time.sleep(duration)
                tel_lines = link.poll_lines(timeout=0.5)
                frames = [f for l in tel_lines if (f := parse_telemetry(l))]

                seg = {"name": seg_name, "frames": len(frames), "passed": True}

                if frames:
                    ss_frames = frames[-30:]
                    errors = [abs(f.error) for f in ss_frames]
                    avg_err = sum(errors) / len(errors) if errors else 999
                    target = abs(ss_frames[0].target) if ss_frames else 500
                    err_pct = (avg_err / target * 100) if target > 0 else 0
                    seg["avg_error_pct"] = round(err_pct, 2)
                    seg_ok = err_pct < 5.0
                    seg["passed"] = seg_ok
                    all_ok &= self.check(
                        f"{seg_name} error < 5%", seg_ok,
                        f"{err_pct:.1f}%"
                    )

                segment_results.append(seg)

            # --- Transition: stop everything, reset for position ---
            link.send_and_collect("CTRL STOP", wait_s=0.3)
            link.send_and_collect("STREAM STOP", wait_s=0.2)
            time.sleep(1.5)  # let motor fully settle
            link.poll_lines(timeout=0.1)  # drain any remaining data
            link.send_and_collect("ENCODER RESET", wait_s=0.3)
            link.send_and_collect("STREAM START 20", wait_s=0.2)

            # --- Position segments (fresh streaming, like Gate 6) ---
            position_segments = [
                ("position +350", "CTRL POSITION 350", 350),
                ("position -350", "CTRL POSITION -350", -350),
                ("position 0", "CTRL POSITION 0", 0),
            ]

            for seg_name, cmd, target in position_segments:
                self.log(f"Segment: {seg_name}")

                # Check firmware state before issuing command
                status_lines = link.send_and_collect("CTRL STATUS", wait_s=0.3)
                for sl in status_lines:
                    if "STATUS" in sl or "ERR" in sl or "FAULT" in sl:
                        self.log(f"  pre-status: {sl}")

                link.send_and_collect(cmd, wait_s=0.3)
                time.sleep(8.0)
                tel_lines = link.poll_lines(timeout=0.5)
                frames = [f for l in tel_lines if (f := parse_telemetry(l))]

                seg = {"name": seg_name, "frames": len(frames), "passed": True}

                if frames:
                    last = frames[-1]
                    pos_err = abs(target - last.count)
                    seg["position_error"] = pos_err

                    # Diagnostic: log first/last frame info
                    f0 = frames[0]
                    self.log(f"  first: mode={f0.mode} count={f0.count} "
                             f"pwm={f0.pwm} speed={f0.speed_cps:.1f}")
                    self.log(f"  last:  mode={last.mode} count={last.count} "
                             f"pwm={last.pwm} speed={last.speed_cps:.1f}")
                    # Check for fault messages in raw telemetry
                    fault_lines = [l for l in tel_lines if "FAULT" in l or "ERR" in l]
                    if fault_lines:
                        self.log(f"  FAULTS: {fault_lines[:3]}")

                    seg_ok = pos_err <= 30
                    seg["passed"] = seg_ok
                    all_ok &= self.check(
                        f"{seg_name} within ±30", seg_ok,
                        f"err={pos_err} counts"
                    )

                segment_results.append(seg)

            link.send_and_collect("CTRL STOP", wait_s=0.3)
            link.send_and_collect("STREAM STOP", wait_s=0.2)

            self.metric("segments", segment_results)
            self.metric("total_segments", len(segment_results))
            self.metric("passed_segments",
                        sum(1 for s in segment_results if s["passed"]))

        except Exception as e:
            all_ok = False
            self.check("integration", False, str(e))
        finally:
            link.send_and_collect("CTRL STOP", wait_s=0.3)
            link.send_and_collect("STREAM STOP", wait_s=0.2)
            link.disconnect()

        return self._make_result(all_ok, time.monotonic() - start)
