"""Gate 8: Web Dashboard - start server, WebSocket connect, receive telemetry."""

from __future__ import annotations

import asyncio
import json
import subprocess
import sys
import time

from .base_gate import BaseGate, GateResult


class Gate8Dashboard(BaseGate):
    gate_number = 8
    name = "dashboard"

    def run(self, **kwargs) -> GateResult:
        port: str = kwargs["port"]
        baud: int = kwargs.get("baud", 115200)
        server_port: int = kwargs.get("server_port", 8765)
        start = time.monotonic()
        all_ok = True

        # Start dashboard server in background
        server_proc = None
        try:
            server_proc = subprocess.Popen(
                [sys.executable, "-m", "host.dashboard.server",
                 "--port", str(server_port),
                 "--serial-port", port,
                 "--serial-baud", str(baud)],
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
            )
            time.sleep(3.0)  # Wait for server startup

            # Check server is running
            all_ok &= self.check("server started", server_proc.poll() is None,
                                 f"PID={server_proc.pid}")

            # Try WebSocket connection
            frame_count = 0
            try:
                frame_count = asyncio.run(
                    self._ws_test(server_port, timeout=5.0)
                )
            except Exception as e:
                self.log(f"WebSocket test error: {e}")

            all_ok &= self.check(
                "received telemetry frames", frame_count >= 10,
                f"frames={frame_count}"
            )
            self.metric("ws_frames_received", frame_count)

        except Exception as e:
            all_ok = False
            self.check("dashboard test", False, str(e))
        finally:
            if server_proc and server_proc.poll() is None:
                server_proc.terminate()
                server_proc.wait(timeout=5)

        return self._make_result(all_ok, time.monotonic() - start)

    async def _ws_test(self, port: int, timeout: float) -> int:
        import websockets

        frames = 0
        try:
            async with websockets.connect(
                f"ws://localhost:{port}/ws", open_timeout=timeout
            ) as ws:
                deadline = time.monotonic() + timeout
                while time.monotonic() < deadline:
                    try:
                        msg = await asyncio.wait_for(ws.recv(), timeout=1.0)
                        data = json.loads(msg)
                        if "timestamp_ms" in data:
                            frames += 1
                    except asyncio.TimeoutError:
                        break
        except Exception:
            pass
        return frames
