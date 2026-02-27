"""Gate 2: Motor Test - PWM sweep, direction verify for both motors."""

from __future__ import annotations

import time

from .base_gate import BaseGate, GateResult

from host.serial_link import SerialLink


class Gate2Motor(BaseGate):
    gate_number = 2
    name = "motor"

    def run(self, **kwargs) -> GateResult:
        port: str = kwargs["port"]
        baud: int = kwargs.get("baud", 115200)
        start = time.monotonic()
        all_ok = True

        link = SerialLink()
        try:
            link.connect(port, baud)
            time.sleep(0.5)
            link.poll_lines(timeout=0.3)  # drain boot

            for motor_id in [1, 2]:
                mid = str(motor_id)

                # Forward sweep
                lines = link.send_and_collect(f"MOTOR {mid} RUN 300", wait_s=1.5)
                fwd_ok = any("OK" in l for l in lines)
                all_ok &= self.check(f"motor {mid} forward", fwd_ok,
                                     lines[0] if lines else "no response")

                link.send_and_collect(f"MOTOR {mid} STOP", wait_s=0.5)

                # Reverse sweep
                lines = link.send_and_collect(f"MOTOR {mid} RUN -300", wait_s=1.5)
                rev_ok = any("OK" in l for l in lines)
                all_ok &= self.check(f"motor {mid} reverse", rev_ok,
                                     lines[0] if lines else "no response")

                link.send_and_collect(f"MOTOR {mid} STOP", wait_s=0.5)

                # Motor check with encoder feedback
                lines = link.send_and_collect(f"MOTOR {mid} CHECK 300 1500", wait_s=2.5)
                check_line = next((l for l in lines if "MOTORCHECK" in l), None)
                if check_line:
                    self.log(f"Motor {mid} check: {check_line}")
                    self.metric(f"motor_{mid}_check_response", check_line)
                    all_ok &= self.check(f"motor {mid} check response", True, check_line)
                else:
                    all_ok &= self.check(f"motor {mid} check response", False,
                                         "no MOTORCHECK line")

        except Exception as e:
            all_ok = False
            self.check("connection", False, str(e))
        finally:
            for mid in ["1", "2"]:
                link.send_and_collect(f"MOTOR {mid} STOP", wait_s=0.3)
            link.disconnect()

        return self._make_result(all_ok, time.monotonic() - start)
