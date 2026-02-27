"""Gate 6: Position Control - autotune position PD + validation at ±350 counts."""

from __future__ import annotations

import time

from .base_gate import BaseGate, GateResult

from host.serial_link import SerialLink
from host.protocol import parse_telemetry


class Gate6Position(BaseGate):
    gate_number = 6
    name = "position"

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

            # First autotune speed (prerequisite)
            self.log("Autotuning speed loop first...")
            lines = link.send_and_collect("AUTOTUNE SPEED 600 2000", wait_s=15.0)
            speed_ok = any("OK AUTOTUNE" in l for l in lines)
            self.check("speed autotune", speed_ok, "prerequisite")

            if not speed_ok:
                return self._make_result(False, time.monotonic() - start)

            # Autotune position
            self.log("Autotuning position loop...")
            lines = link.send_and_collect("AUTOTUNE POSITION", wait_s=2.0)
            pos_ok = any("OK AUTOTUNE" in l for l in lines)
            all_ok &= self.check("position autotune", pos_ok,
                                 next((l for l in lines if "GAINS" in l), "no gains"))

            if not pos_ok:
                return self._make_result(False, time.monotonic() - start)

            # Reset encoder and test +350 position
            link.send_and_collect("ENCODER RESET", wait_s=0.3)
            link.send_and_collect("STREAM START 20", wait_s=0.2)

            self.log("Testing position +350 counts...")
            link.send_and_collect("CTRL POSITION 350", wait_s=0.3)

            # Wait for position to settle (extra time for dead zone)
            time.sleep(8.0)
            tel_lines = link.poll_lines(timeout=0.5)
            frames = [f for l in tel_lines if (f := parse_telemetry(l))]

            if frames:
                last = frames[-1]
                pos_err = abs(350 - last.count)
                self.metric("fwd_final_count", last.count)
                self.metric("fwd_position_error", pos_err)

                # Check overshoot (max count during transient)
                max_count = max(f.count for f in frames)
                overshoot = max(0, max_count - 350)
                overshoot_pct = overshoot / 350 * 100 if 350 != 0 else 0
                self.metric("fwd_overshoot_pct", round(overshoot_pct, 1))

                all_ok &= self.check(
                    "fwd position within ±30", pos_err <= 30,
                    f"error={pos_err} counts"
                )
                all_ok &= self.check(
                    "fwd overshoot < 10%", overshoot_pct < 10,
                    f"overshoot={overshoot_pct:.1f}%"
                )

            # Test -350 position
            self.log("Testing position -350 counts...")
            link.send_and_collect("CTRL POSITION -350", wait_s=0.3)
            time.sleep(8.0)
            tel_lines = link.poll_lines(timeout=0.5)
            frames = [f for l in tel_lines if (f := parse_telemetry(l))]

            if frames:
                last = frames[-1]
                pos_err = abs(-350 - last.count)
                self.metric("rev_final_count", last.count)
                self.metric("rev_position_error", pos_err)

                all_ok &= self.check(
                    "rev position within ±30", pos_err <= 30,
                    f"error={pos_err} counts"
                )

            link.send_and_collect("CTRL STOP", wait_s=0.3)
            link.send_and_collect("STREAM STOP", wait_s=0.2)

        except Exception as e:
            all_ok = False
            self.check("connection", False, str(e))
        finally:
            link.send_and_collect("CTRL STOP", wait_s=0.3)
            link.send_and_collect("STREAM STOP", wait_s=0.2)
            link.disconnect()

        return self._make_result(all_ok, time.monotonic() - start)
