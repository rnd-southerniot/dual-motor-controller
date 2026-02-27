"""Gate 3: Encoder Test - count verify, direction match for both motors."""

from __future__ import annotations

import time

from .base_gate import BaseGate, GateResult

from host.serial_link import SerialLink
from host.protocol import parse_motor_check


class Gate3Encoder(BaseGate):
    gate_number = 3
    name = "encoder"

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

            for motor_id in [1, 2]:
                mid = str(motor_id)

                # Reset encoder
                link.send_and_collect(f"ENCODER {mid} RESET", wait_s=0.3)

                # Forward motor check
                lines = link.send_and_collect(f"MOTOR {mid} CHECK 600 1500", wait_s=2.5)
                mc_line = next((l for l in lines if "MOTORCHECK" in l), None)
                if mc_line:
                    mc = parse_motor_check(mc_line)
                    if mc:
                        self.metric(f"m{mid}_fwd_delta", mc.delta)
                        self.metric(f"m{mid}_fwd_speed_cps", mc.speed_cps)
                        all_ok &= self.check(f"m{mid} fwd delta > 50", mc.delta > 50,
                                             f"delta={mc.delta}")
                        all_ok &= self.check(f"m{mid} fwd direction positive", mc.delta > 0,
                                             f"delta={mc.delta}")
                    else:
                        all_ok &= self.check(f"m{mid} fwd parse", False, mc_line)
                else:
                    all_ok &= self.check(f"m{mid} fwd motor check", False, "no response")

                time.sleep(0.5)

                # Reverse motor check
                lines = link.send_and_collect(f"MOTOR {mid} CHECK -600 1500", wait_s=2.5)
                mc_line = next((l for l in lines if "MOTORCHECK" in l), None)
                if mc_line:
                    mc = parse_motor_check(mc_line)
                    if mc:
                        self.metric(f"m{mid}_rev_delta", mc.delta)
                        self.metric(f"m{mid}_rev_speed_cps", mc.speed_cps)
                        all_ok &= self.check(f"m{mid} rev delta", abs(mc.delta) > 50,
                                             f"delta={mc.delta}")
                        all_ok &= self.check(f"m{mid} rev direction negative", mc.delta < 0,
                                             f"delta={mc.delta}")
                    else:
                        all_ok &= self.check(f"m{mid} rev parse", False, mc_line)
                else:
                    all_ok &= self.check(f"m{mid} rev motor check", False, "no response")

                # Read encoder
                lines = link.send_and_collect(f"ENCODER {mid} READ", wait_s=0.3)
                enc_line = next((l for l in lines if "ENCODER," in l), None)
                if enc_line:
                    self.log(f"Motor {mid} encoder state: {enc_line}")
                    self.metric(f"m{mid}_encoder_read", enc_line)

        except Exception as e:
            all_ok = False
            self.check("connection", False, str(e))
        finally:
            for mid in ["1", "2"]:
                link.send_and_collect(f"MOTOR {mid} STOP", wait_s=0.3)
            link.disconnect()

        return self._make_result(all_ok, time.monotonic() - start)
