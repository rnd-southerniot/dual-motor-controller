"""Async bridge between a pyserial port and an asyncio queue.

Uses a plain daemon thread for the blocking serial reads so that the only
required dependency is ``pyserial`` (no ``pyserial-asyncio``).

Usage::

    bridge = SerialBridge()
    bridge.open("/dev/cu.usbmodem1403", 115200)

    async for frame in bridge.frames():
        # frame is a parsed dict (or None for unrecognised lines)
        ...

    bridge.close()
"""

from __future__ import annotations

import asyncio
import logging
import threading
import time
from typing import AsyncIterator

import serial
import serial.tools.list_ports

from .telemetry_parser import parse_line

logger = logging.getLogger(__name__)


def list_serial_ports() -> list[dict[str, str]]:
    """Return a list of available serial ports with metadata."""
    ports = []
    for info in serial.tools.list_ports.comports():
        ports.append({
            "device": info.device,
            "description": info.description or "",
            "hwid": info.hwid or "",
        })
    return ports


class SerialBridge:
    """Thread-safe serial reader that feeds an asyncio queue."""

    def __init__(self, loop: asyncio.AbstractEventLoop | None = None) -> None:
        self._serial: serial.Serial | None = None
        self._loop: asyncio.AbstractEventLoop | None = loop
        self._queue: asyncio.Queue[str] = asyncio.Queue(maxsize=4096)
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._port: str = ""
        self._baud: int = 115200

    # -- Properties ----------------------------------------------------------

    @property
    def connected(self) -> bool:
        return self._serial is not None and self._serial.is_open

    @property
    def port(self) -> str:
        return self._port

    @property
    def baud(self) -> int:
        return self._baud

    # -- Open / close --------------------------------------------------------

    def open(self, port: str, baud: int = 115200) -> None:
        """Open the serial port and start the reader thread."""
        if self.connected:
            self.close()

        self._port = port
        self._baud = baud
        self._serial = serial.Serial(port=port, baudrate=baud, timeout=0.25)
        self._stop.clear()

        if self._loop is None:
            self._loop = asyncio.get_event_loop()

        self._thread = threading.Thread(
            target=self._reader_loop, name="serial-reader", daemon=True,
        )
        self._thread.start()
        logger.info("Serial bridge opened %s @ %d", port, baud)

    def close(self) -> None:
        """Stop the reader thread and close the serial port."""
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None
        if self._serial is not None:
            try:
                self._serial.close()
            except Exception:
                pass
            self._serial = None
        logger.info("Serial bridge closed")

    # -- Write ---------------------------------------------------------------

    def send(self, command: str) -> None:
        """Send a command string (newline is appended automatically)."""
        if self._serial is None or not self._serial.is_open:
            raise RuntimeError("Serial port is not open")
        payload = f"{command.strip()}\n".encode("utf-8")
        self._serial.write(payload)
        self._serial.flush()

    # -- Async iteration -----------------------------------------------------

    async def lines(self) -> AsyncIterator[str]:
        """Yield raw serial lines as they arrive."""
        while True:
            try:
                line = await asyncio.wait_for(self._queue.get(), timeout=1.0)
                yield line
            except asyncio.TimeoutError:
                if not self.connected:
                    return

    async def frames(self) -> AsyncIterator[dict]:
        """Yield parsed telemetry dicts, skipping unrecognised lines."""
        async for line in self.lines():
            frame = parse_line(line)
            if frame is not None:
                yield frame

    # -- Internal reader thread ----------------------------------------------

    def _reader_loop(self) -> None:
        """Blocking loop that runs on a daemon thread."""
        assert self._serial is not None
        assert self._loop is not None

        while not self._stop.is_set():
            try:
                if self._serial.in_waiting:
                    raw = self._serial.readline()
                    if raw:
                        line = raw.decode("utf-8", errors="replace").strip()
                        if line:
                            self._loop.call_soon_threadsafe(
                                self._queue.put_nowait, line,
                            )
                else:
                    time.sleep(0.005)
            except asyncio.QueueFull:
                # Drop oldest to keep up
                try:
                    self._queue.get_nowait()
                except asyncio.QueueEmpty:
                    pass
            except (serial.SerialException, OSError) as exc:
                logger.warning("Serial read error: %s", exc)
                break
