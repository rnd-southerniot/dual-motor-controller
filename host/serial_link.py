"""Thread-safe serial abstraction for communicating with the STM32 firmware."""

from __future__ import annotations

import queue
import threading
import time

import serial


class SerialLink:
    """Thread-safe serial connection with background reader."""

    def __init__(self) -> None:
        self._serial: serial.Serial | None = None
        self._rx_queue: queue.Queue[str] = queue.Queue()
        self._stop_event = threading.Event()
        self._reader_thread: threading.Thread | None = None

    @property
    def connected(self) -> bool:
        return self._serial is not None and self._serial.is_open

    def connect(self, port: str, baud: int = 115200) -> None:
        if self.connected:
            self.disconnect()
        self._serial = serial.Serial(port=port, baudrate=baud, timeout=0.2)
        self._stop_event.clear()
        self._reader_thread = threading.Thread(target=self._reader_loop, daemon=True)
        self._reader_thread.start()

    def disconnect(self) -> None:
        self._stop_event.set()
        if self._reader_thread:
            self._reader_thread.join(timeout=2.0)
            self._reader_thread = None
        if self._serial:
            self._serial.close()
            self._serial = None

    def send(self, command: str) -> None:
        if not self._serial:
            raise RuntimeError("Not connected")
        payload = f"{command.strip()}\n".encode("utf-8")
        self._serial.write(payload)
        self._serial.flush()

    def poll_lines(self, timeout: float = 0.0) -> list[str]:
        lines: list[str] = []
        deadline = time.monotonic() + timeout
        while True:
            remaining = max(0.0, deadline - time.monotonic())
            try:
                lines.append(self._rx_queue.get(timeout=remaining if remaining > 0 else 0.001))
            except queue.Empty:
                if time.monotonic() >= deadline:
                    break
        return lines

    def send_and_collect(
        self, command: str, wait_s: float = 0.5, max_lines: int = 64
    ) -> list[str]:
        # Drain any pending data
        self.poll_lines(timeout=0.05)
        self.send(command)
        time.sleep(wait_s)
        return self.poll_lines(timeout=0.1)[:max_lines]

    def wait_for(
        self, prefix: str, timeout: float = 3.0
    ) -> str | None:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            remaining = max(0.01, deadline - time.monotonic())
            try:
                line = self._rx_queue.get(timeout=remaining)
                if line.startswith(prefix):
                    return line
            except queue.Empty:
                continue
        return None

    def _reader_loop(self) -> None:
        while not self._stop_event.is_set():
            try:
                if self._serial and self._serial.in_waiting:
                    raw = self._serial.readline()
                    if raw:
                        line = raw.decode("utf-8", errors="replace").strip()
                        if line:
                            self._rx_queue.put(line)
                else:
                    time.sleep(0.005)
            except (serial.SerialException, OSError):
                break
