"""Gate 7: Auto-Tune Validation - run all 3 methods, cross-validate."""

from __future__ import annotations

import time

from .base_gate import BaseGate, GateResult

from host.serial_link import SerialLink
from host.protocol import parse_gains


class Gate7Autotune(BaseGate):
    gate_number = 7
    name = "autotune"

    def run(self, **kwargs) -> GateResult:
        port: str = kwargs["port"]
        baud: int = kwargs.get("baud", 115200)
        start = time.monotonic()
        all_ok = True

        methods = [
            ("STEP", "AUTOTUNE SPEED STEP 600 2000"),
            ("RELAY", "AUTOTUNE SPEED RELAY 600 8000"),
            ("COHENCOON", "AUTOTUNE SPEED COHENCOON 600 2000"),
        ]
        results: dict[str, dict] = {}

        link = SerialLink()
        try:
            link.connect(port, baud)
            time.sleep(0.5)
            link.poll_lines(timeout=0.3)

            for method_name, cmd in methods:
                self.log(f"Running {method_name} autotune...")
                wait = 18.0 if method_name == "RELAY" else 15.0
                lines = link.send_and_collect(cmd, wait_s=wait)
                ok = any("OK AUTOTUNE" in l for l in lines)
                all_ok &= self.check(f"{method_name} autotune", ok,
                                     "success" if ok else "failed")

                # Extract gains
                gains_line = next((l for l in lines if "GAINS" in l), None)
                if gains_line:
                    gains = parse_gains(gains_line)
                    if gains:
                        results[method_name] = gains
                        self.metric(f"{method_name}_gains", gains)
                        self.log(f"  {method_name}: {gains}")

                time.sleep(1.0)

            # Cross-validate: all methods should produce viable gains
            all_ok &= self.check(
                "all methods produced gains",
                len(results) == len(methods),
                f"{len(results)}/{len(methods)}"
            )

            # Check gains are in reasonable range
            for name, gains in results.items():
                kp = gains.get("speed_kp", 0)
                ki = gains.get("ki", gains.get("speed_ki", 0))
                in_range = 0.05 < kp < 2.0 and 0.1 < ki < 8.0
                all_ok &= self.check(
                    f"{name} gains in range", in_range,
                    f"kp={kp:.3f}, ki={ki:.3f}"
                )

        except Exception as e:
            all_ok = False
            self.check("connection", False, str(e))
        finally:
            link.send_and_collect("CTRL STOP", wait_s=0.3)
            link.disconnect()

        return self._make_result(all_ok, time.monotonic() - start)
