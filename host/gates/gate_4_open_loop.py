"""Gate 4: Open-Loop Characterization - step response, dead-zone for both motors."""

from __future__ import annotations

import time

from .base_gate import BaseGate, GateResult

from host.serial_link import SerialLink
from host.protocol import parse_motor_check


class Gate4OpenLoop(BaseGate):
    gate_number = 4
    name = "open_loop"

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

                # Step response at multiple PWM levels
                pwm_levels = [400, 500, 600, 700, 800]
                gains: list[float] = []

                for pwm in pwm_levels:
                    link.send_and_collect(f"ENCODER {mid} RESET", wait_s=0.3)
                    lines = link.send_and_collect(
                        f"MOTOR {mid} CHECK {pwm} 1500", wait_s=2.5
                    )
                    mc_line = next((l for l in lines if "MOTORCHECK" in l), None)
                    if mc_line:
                        mc = parse_motor_check(mc_line)
                        if mc and mc.speed_cps != 0:
                            gain = abs(mc.speed_cps) / pwm
                            gains.append(gain)
                            self.metric(f"m{mid}_pwm_{pwm}_speed", mc.speed_cps)
                            self.metric(f"m{mid}_pwm_{pwm}_gain", round(gain, 4))
                            self.log(f"Motor {mid} PWM={pwm}: speed={mc.speed_cps} cps, "
                                     f"gain={gain:.4f}")
                    time.sleep(0.5)

                # Verify plant gain identified
                if gains:
                    avg_gain = sum(gains) / len(gains)
                    self.metric(f"m{mid}_avg_plant_gain", round(avg_gain, 4))
                    all_ok &= self.check(
                        f"m{mid} plant gain identified", avg_gain > 0.05,
                        f"K={avg_gain:.4f}"
                    )
                    all_ok &= self.check(
                        f"m{mid} multiple PWM points", len(gains) >= 3,
                        f"{len(gains)} points"
                    )
                else:
                    all_ok &= self.check(f"m{mid} plant gain", False, "no valid measurements")

                # Dead-zone identification
                deadzone_pwm = 0
                for pwm in [100, 200, 300, 350, 400, 450, 500]:
                    link.send_and_collect(f"ENCODER {mid} RESET", wait_s=0.3)
                    lines = link.send_and_collect(
                        f"MOTOR {mid} CHECK {pwm} 1000", wait_s=1.5
                    )
                    mc_line = next((l for l in lines if "MOTORCHECK" in l), None)
                    if mc_line:
                        mc = parse_motor_check(mc_line)
                        if mc and abs(mc.delta) > 20:
                            deadzone_pwm = pwm
                            break
                    time.sleep(0.3)

                self.metric(f"m{mid}_deadzone_pwm", deadzone_pwm)
                all_ok &= self.check(
                    f"m{mid} deadzone identified", deadzone_pwm > 0,
                    f"min_pwm={deadzone_pwm}"
                )

        except Exception as e:
            all_ok = False
            self.check("connection", False, str(e))
        finally:
            for mid in ["1", "2"]:
                link.send_and_collect(f"MOTOR {mid} STOP", wait_s=0.3)
            link.disconnect()

        return self._make_result(all_ok, time.monotonic() - start)
