"""Gate 5: Speed Control - autotune speed PI + validation at ±500 cps."""

from __future__ import annotations

import time

from .base_gate import BaseGate, GateResult

from host.serial_link import SerialLink
from host.protocol import parse_telemetry


class Gate5Speed(BaseGate):
    gate_number = 5
    name = "speed"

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

            # Run speed autotune
            self.log("Running AUTOTUNE SPEED...")
            lines = link.send_and_collect("AUTOTUNE SPEED 600 2000", wait_s=15.0)
            autotune_ok = any("OK AUTOTUNE" in l for l in lines)
            all_ok &= self.check("speed autotune", autotune_ok,
                                 next((l for l in lines if "GAINS" in l), "no gains"))

            # Log all autotune output
            for l in lines:
                if "MOTORCHECK" in l or "PLANT" in l or "GAINS" in l:
                    self.log(f"  {l}")

            if not autotune_ok:
                return self._make_result(False, time.monotonic() - start)

            # Test forward speed control at 500 cps
            self.log("Testing speed control at +500 cps...")
            link.send_and_collect("STREAM START 20", wait_s=0.2)
            link.send_and_collect("CTRL SPEED 500", wait_s=0.3)

            # Collect telemetry for 3 seconds
            time.sleep(3.0)
            tel_lines = link.poll_lines(timeout=0.5)
            frames = [f for l in tel_lines if (f := parse_telemetry(l))]

            if frames:
                # Analyze last 1 second of data (steady state)
                ss_frames = frames[-50:]  # ~1 sec at 50Hz
                if ss_frames:
                    errors = [abs(f.error) for f in ss_frames]
                    avg_err = sum(errors) / len(errors)
                    max_err = max(errors)
                    avg_speed = sum(f.actual for f in ss_frames) / len(ss_frames)

                    self.metric("fwd_avg_error_pct", round(avg_err / 500 * 100, 2))
                    self.metric("fwd_avg_speed", round(avg_speed, 1))
                    self.metric("fwd_max_error", round(max_err, 1))

                    all_ok &= self.check(
                        "fwd SS error < 5%", avg_err / 500 < 0.05,
                        f"avg_err={avg_err:.1f} cps ({avg_err/500*100:.1f}%)"
                    )

            link.send_and_collect("CTRL STOP", wait_s=0.5)

            # Test reverse speed control at -500 cps
            self.log("Testing speed control at -500 cps...")
            link.send_and_collect("CTRL SPEED -500", wait_s=0.3)
            time.sleep(3.0)
            tel_lines = link.poll_lines(timeout=0.5)
            frames = [f for l in tel_lines if (f := parse_telemetry(l))]

            if frames:
                ss_frames = frames[-50:]
                if ss_frames:
                    errors = [abs(f.error) for f in ss_frames]
                    avg_err = sum(errors) / len(errors)

                    self.metric("rev_avg_error_pct", round(avg_err / 500 * 100, 2))
                    all_ok &= self.check(
                        "rev SS error < 5%", avg_err / 500 < 0.05,
                        f"avg_err={avg_err:.1f} cps ({avg_err/500*100:.1f}%)"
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
