"""Gate 3: Encoder Test - count verify, CPR calibration, direction match."""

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

            # Reset encoder
            link.send_and_collect("ENCODER RESET", wait_s=0.3)

            # Forward motor check (PWM 600 to overcome dead zone)
            lines = link.send_and_collect("MOTOR CHECK 600 1500", wait_s=2.5)
            mc_line = next((l for l in lines if "MOTORCHECK" in l), None)
            if mc_line:
                mc = parse_motor_check(mc_line)
                if mc:
                    self.metric("fwd_delta", mc.delta)
                    self.metric("fwd_speed_cps", mc.speed_cps)
                    all_ok &= self.check("fwd encoder delta > 50", mc.delta > 50,
                                         f"delta={mc.delta}")
                    all_ok &= self.check("fwd direction positive", mc.delta > 0,
                                         f"delta={mc.delta}")
                else:
                    all_ok &= self.check("fwd parse", False, mc_line)
            else:
                all_ok &= self.check("fwd motor check", False, "no response")

            time.sleep(0.5)

            # Reverse motor check (PWM 600 to overcome dead zone)
            lines = link.send_and_collect("MOTOR CHECK -600 1500", wait_s=2.5)
            mc_line = next((l for l in lines if "MOTORCHECK" in l), None)
            if mc_line:
                mc = parse_motor_check(mc_line)
                if mc:
                    self.metric("rev_delta", mc.delta)
                    self.metric("rev_speed_cps", mc.speed_cps)
                    all_ok &= self.check("rev encoder delta", abs(mc.delta) > 50,
                                         f"delta={mc.delta}")
                    all_ok &= self.check("rev direction negative", mc.delta < 0,
                                         f"delta={mc.delta}")
                else:
                    all_ok &= self.check("rev parse", False, mc_line)
            else:
                all_ok &= self.check("rev motor check", False, "no response")

            # Read encoder
            lines = link.send_and_collect("ENCODER READ", wait_s=0.3)
            enc_line = next((l for l in lines if "ENCODER," in l), None)
            if enc_line:
                self.log(f"Encoder state: {enc_line}")
                self.metric("encoder_read", enc_line)

        except Exception as e:
            all_ok = False
            self.check("connection", False, str(e))
        finally:
            link.send_and_collect("MOTOR STOP", wait_s=0.3)
            link.disconnect()

        return self._make_result(all_ok, time.monotonic() - start)
