"""Gate 10: Full Integration Test - dual-motor composite profile with sync."""

from __future__ import annotations

import time

from .base_gate import BaseGate, GateResult

from host.serial_link import SerialLink
from host.protocol import parse_telemetry, parse_sync


class Gate10Integration(BaseGate):
    gate_number = 10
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

            # Autotune both motors (speed + position)
            for mid in ["1", "2"]:
                self.log(f"Setting up: autotuning motor {mid} speed...")
                lines = link.send_and_collect(
                    f"AUTOTUNE {mid} SPEED 600 2000", wait_s=15.0
                )
                if not any("OK" in l for l in lines):
                    return self._make_result(False, time.monotonic() - start)

                self.log(f"Setting up: autotuning motor {mid} position...")
                lines = link.send_and_collect(
                    f"AUTOTUNE {mid} POSITION", wait_s=2.0
                )
                if not any("OK" in l for l in lines):
                    return self._make_result(False, time.monotonic() - start)

            for mid in ["1", "2"]:
                link.send_and_collect(f"ENCODER {mid} RESET", wait_s=0.3)
            link.send_and_collect("STREAM START 20", wait_s=0.2)

            # --- Independent speed segments (motor 1) ---
            for seg_name, cmd, motor_id in [
                ("m1 speed +500", "CTRL 1 SPEED 500", 1),
                ("m1 speed -500", "CTRL 1 SPEED -500", 1),
            ]:
                self.log(f"Segment: {seg_name}")
                link.send_and_collect(cmd, wait_s=0.3)
                time.sleep(3.0)
                tel_lines = link.poll_lines(timeout=0.5)
                frames = [f for l in tel_lines
                          if (f := parse_telemetry(l)) and f.motor_id == motor_id]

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

            # Stop motor 1
            link.send_and_collect("CTRL 1 STOP", wait_s=0.3)

            # --- Independent speed segments (motor 2) ---
            for seg_name, cmd, motor_id in [
                ("m2 speed +500", "CTRL 2 SPEED 500", 2),
                ("m2 speed -500", "CTRL 2 SPEED -500", 2),
            ]:
                self.log(f"Segment: {seg_name}")
                link.send_and_collect(cmd, wait_s=0.3)
                time.sleep(3.0)
                tel_lines = link.poll_lines(timeout=0.5)
                frames = [f for l in tel_lines
                          if (f := parse_telemetry(l)) and f.motor_id == motor_id]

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

            link.send_and_collect("CTRL 2 STOP", wait_s=0.3)

            # --- Sync speed segment ---
            self.log("Segment: sync speed 500")
            link.send_and_collect("SYNC SPEED 500", wait_s=0.3)
            time.sleep(4.0)
            tel_lines = link.poll_lines(timeout=0.5)

            m1_frames = [f for l in tel_lines
                         if (f := parse_telemetry(l)) and f.motor_id == 1]
            m2_frames = [f for l in tel_lines
                         if (f := parse_telemetry(l)) and f.motor_id == 2]

            seg = {"name": "sync speed 500", "passed": True}
            if m1_frames and m2_frames:
                m1_ss = m1_frames[-25:]
                m2_ss = m2_frames[-25:]
                n = min(len(m1_ss), len(m2_ss))
                if n > 0:
                    diffs = [abs(m1_ss[i].actual - m2_ss[i].actual) for i in range(n)]
                    avg_diff = sum(diffs) / len(diffs)
                    seg["sync_error"] = round(avg_diff, 1)
                    seg_ok = avg_diff < 25
                    seg["passed"] = seg_ok
                    all_ok &= self.check(
                        "sync speed error < 25 cps", seg_ok,
                        f"avg_diff={avg_diff:.1f}"
                    )
            segment_results.append(seg)

            link.send_and_collect("SYNC STOP", wait_s=0.3)
            link.send_and_collect("STREAM STOP", wait_s=0.2)
            time.sleep(1.5)
            link.poll_lines(timeout=0.1)

            # --- Position segments (both motors) ---
            for mid in ["1", "2"]:
                link.send_and_collect(f"ENCODER {mid} RESET", wait_s=0.3)
            link.send_and_collect("STREAM START 20", wait_s=0.2)

            for seg_name, cmd, motor_id, target in [
                ("m1 pos +350", "CTRL 1 POSITION 350", 1, 350),
                ("m2 pos +350", "CTRL 2 POSITION 350", 2, 350),
            ]:
                self.log(f"Segment: {seg_name}")

                status_lines = link.send_and_collect(
                    f"CTRL {motor_id} STATUS", wait_s=0.3
                )
                for sl in status_lines:
                    if "STATUS" in sl or "ERR" in sl or "FAULT" in sl:
                        self.log(f"  pre-status: {sl}")

                link.send_and_collect(cmd, wait_s=0.3)
                time.sleep(8.0)
                tel_lines = link.poll_lines(timeout=0.5)
                frames = [f for l in tel_lines
                          if (f := parse_telemetry(l)) and f.motor_id == motor_id]

                seg = {"name": seg_name, "frames": len(frames), "passed": True}

                if frames:
                    last = frames[-1]
                    pos_err = abs(target - last.count)
                    seg["position_error"] = pos_err

                    f0 = frames[0]
                    self.log(f"  first: mode={f0.mode} count={f0.count} "
                             f"pwm={f0.pwm} speed={f0.speed_cps:.1f}")
                    self.log(f"  last:  mode={last.mode} count={last.count} "
                             f"pwm={last.pwm} speed={last.speed_cps:.1f}")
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

            for mid in ["1", "2"]:
                link.send_and_collect(f"CTRL {mid} STOP", wait_s=0.3)
            link.send_and_collect("STREAM STOP", wait_s=0.2)

            self.metric("segments", segment_results)
            self.metric("total_segments", len(segment_results))
            self.metric("passed_segments",
                        sum(1 for s in segment_results if s["passed"]))

        except Exception as e:
            all_ok = False
            self.check("integration", False, str(e))
        finally:
            link.send_and_collect("SYNC STOP", wait_s=0.3)
            for mid in ["1", "2"]:
                link.send_and_collect(f"CTRL {mid} STOP", wait_s=0.3)
            link.send_and_collect("STREAM STOP", wait_s=0.2)
            link.disconnect()

        return self._make_result(all_ok, time.monotonic() - start)
