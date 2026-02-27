"""Gate 1: Board Check - ST-LINK probe, PING/PONG, LED toggle."""

from __future__ import annotations

import time

from .base_gate import BaseGate, GateResult

from host.serial_link import SerialLink


class Gate1Board(BaseGate):
    gate_number = 1
    name = "board"

    def run(self, **kwargs) -> GateResult:
        port: str = kwargs["port"]
        baud: int = kwargs.get("baud", 115200)
        start = time.monotonic()
        all_ok = True

        link = SerialLink()
        try:
            link.connect(port, baud)
            self.check("serial connect", True, port)

            # Wait for boot message
            time.sleep(1.0)
            boot_lines = link.poll_lines(timeout=1.0)
            boot_msg = any("BOOT" in l for l in boot_lines)
            self.check("boot message", boot_msg,
                       boot_lines[0] if boot_lines else "no response")

            # PING/PONG
            lines = link.send_and_collect("PING", wait_s=0.5)
            pong = any("PONG" in l for l in lines)
            all_ok &= self.check("PING/PONG", pong,
                                 lines[0] if lines else "no response")

            # LED3 toggle
            lines = link.send_and_collect("LED3 ON", wait_s=0.3)
            led_ok = any("OK" in l for l in lines)
            all_ok &= self.check("LED3 ON", led_ok,
                                 lines[0] if lines else "no response")

            lines = link.send_and_collect("LED3 OFF", wait_s=0.3)
            led_ok = any("OK" in l for l in lines)
            all_ok &= self.check("LED3 OFF", led_ok,
                                 lines[0] if lines else "no response")

            # HELP command
            lines = link.send_and_collect("HELP", wait_s=0.5)
            help_ok = any("Commands:" in l for l in lines)
            all_ok &= self.check("HELP response", help_ok,
                                 f"got {len(lines)} lines")

            self.metric("response_lines", len(lines))

        except Exception as e:
            all_ok = False
            self.check("connection", False, str(e))
        finally:
            link.disconnect()

        return self._make_result(all_ok, time.monotonic() - start)
