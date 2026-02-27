"""Gate 9: Sync Mode Tests - speed sync, position sync, ratio sync."""

from __future__ import annotations

import time

from .base_gate import BaseGate, GateResult

from host.serial_link import SerialLink
from host.protocol import parse_telemetry, parse_sync


class Gate9Sync(BaseGate):
    gate_number = 9
    name = "sync"

    def run(self, **kwargs) -> GateResult:
        port: str = kwargs["port"]
        baud: int = kwargs.get("baud", 115200)
        start = time.monotonic()
        all_ok = True

        link = SerialLink()
        try:
            link.connect(port, baud)
            time.sleep(0.5)
            link.poll_lines(timeout=0.3)

            # Autotune both motors first
            for mid in ["1", "2"]:
                self.log(f"Autotuning motor {mid} speed...")
                lines = link.send_and_collect(
                    f"AUTOTUNE {mid} SPEED 600 2000", wait_s=15.0
                )
                at_ok = any("OK AUTOTUNE" in l for l in lines)
                all_ok &= self.check(f"m{mid} autotune", at_ok,
                                     "success" if at_ok else "failed")
                if not at_ok:
                    return self._make_result(False, time.monotonic() - start)

            # --- Speed sync test ---
            self.log("Testing SYNC SPEED 500...")
            link.send_and_collect("STREAM START 20", wait_s=0.2)
            link.send_and_collect("SYNC SPEED 500", wait_s=0.3)
            time.sleep(4.0)
            tel_lines = link.poll_lines(timeout=0.5)

            # Parse sync frames
            sync_frames = [f for l in tel_lines if (f := parse_sync(l))]
            m1_frames = [f for l in tel_lines
                         if (f := parse_telemetry(l)) and f.motor_id == 1]
            m2_frames = [f for l in tel_lines
                         if (f := parse_telemetry(l)) and f.motor_id == 2]

            if m1_frames and m2_frames:
                # Compare last second of data
                m1_ss = m1_frames[-25:]
                m2_ss = m2_frames[-25:]
                n = min(len(m1_ss), len(m2_ss))
                if n > 0:
                    speed_diffs = [abs(m1_ss[i].actual - m2_ss[i].actual)
                                   for i in range(n)]
                    avg_diff = sum(speed_diffs) / len(speed_diffs)
                    self.metric("speed_sync_avg_diff", round(avg_diff, 1))
                    all_ok &= self.check(
                        "speed sync error < 25 cps", avg_diff < 25,
                        f"avg_diff={avg_diff:.1f} cps"
                    )

            link.send_and_collect("SYNC STOP", wait_s=0.3)
            time.sleep(1.0)
            link.poll_lines(timeout=0.3)  # drain

            # --- Position sync test ---
            self.log("Testing SYNC POSITION 350...")
            for mid in ["1", "2"]:
                link.send_and_collect(f"ENCODER {mid} RESET", wait_s=0.3)

            # Autotune position for both motors
            for mid in ["1", "2"]:
                lines = link.send_and_collect(
                    f"AUTOTUNE {mid} POSITION", wait_s=2.0
                )

            link.send_and_collect("SYNC POSITION 350", wait_s=0.3)
            time.sleep(8.0)
            tel_lines = link.poll_lines(timeout=0.5)

            m1_frames = [f for l in tel_lines
                         if (f := parse_telemetry(l)) and f.motor_id == 1]
            m2_frames = [f for l in tel_lines
                         if (f := parse_telemetry(l)) and f.motor_id == 2]

            if m1_frames and m2_frames:
                m1_last = m1_frames[-1]
                m2_last = m2_frames[-1]
                pos_diff = abs(m1_last.count - m2_last.count)
                self.metric("pos_sync_diff", pos_diff)
                all_ok &= self.check(
                    "position sync error < 30 counts", pos_diff < 30,
                    f"diff={pos_diff} counts"
                )

            link.send_and_collect("SYNC STOP", wait_s=0.3)
            time.sleep(1.0)
            link.poll_lines(timeout=0.3)

            # --- Ratio sync test ---
            self.log("Testing SYNC RATIO 0.5 500...")
            link.send_and_collect("SYNC RATIO 0.5 500", wait_s=0.3)
            time.sleep(4.0)
            tel_lines = link.poll_lines(timeout=0.5)

            m1_frames = [f for l in tel_lines
                         if (f := parse_telemetry(l)) and f.motor_id == 1]
            m2_frames = [f for l in tel_lines
                         if (f := parse_telemetry(l)) and f.motor_id == 2]

            if m1_frames and m2_frames:
                m1_ss = m1_frames[-25:]
                m2_ss = m2_frames[-25:]
                n = min(len(m1_ss), len(m2_ss))
                if n > 0:
                    ratio_errors = [abs(m1_ss[i].actual * 0.5 - m2_ss[i].actual)
                                    for i in range(n)]
                    avg_ratio_err = sum(ratio_errors) / len(ratio_errors)
                    self.metric("ratio_sync_avg_error", round(avg_ratio_err, 1))
                    all_ok &= self.check(
                        "ratio sync error < 50 cps", avg_ratio_err < 50,
                        f"avg_err={avg_ratio_err:.1f} cps"
                    )

            link.send_and_collect("SYNC STOP", wait_s=0.3)
            link.send_and_collect("STREAM STOP", wait_s=0.2)

        except Exception as e:
            all_ok = False
            self.check("connection", False, str(e))
        finally:
            link.send_and_collect("SYNC STOP", wait_s=0.3)
            for mid in ["1", "2"]:
                link.send_and_collect(f"CTRL {mid} STOP", wait_s=0.3)
            link.send_and_collect("STREAM STOP", wait_s=0.2)
            link.disconnect()

        return self._make_result(all_ok, time.monotonic() - start)
