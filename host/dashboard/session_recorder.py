"""CSV session recorder for telemetry frames.

Records parsed telemetry dicts to CSV files with a metadata comment header.

Usage::

    recorder = SessionRecorder(output_dir="recordings")
    recorder.start(port="/dev/cu.usbmodem1403", baud=115200)
    recorder.write(frame)   # frame is a TEL dict
    path = recorder.stop()  # returns the file path
"""

from __future__ import annotations

import csv
import io
import logging
import os
from datetime import datetime, timezone
from pathlib import Path

logger = logging.getLogger(__name__)

_TEL_COLUMNS = [
    "timestamp_ms",
    "mode",
    "target",
    "actual",
    "error",
    "pwm",
    "count",
    "speed_cps",
    "iterm",
]


class SessionRecorder:
    """Write telemetry frames to a CSV file."""

    def __init__(self, output_dir: str | Path = "recordings") -> None:
        self._output_dir = Path(output_dir)
        self._file: io.TextIOWrapper | None = None
        self._writer: csv.DictWriter | None = None
        self._path: Path | None = None
        self._count: int = 0

    # -- Properties ----------------------------------------------------------

    @property
    def recording(self) -> bool:
        return self._file is not None

    @property
    def path(self) -> Path | None:
        return self._path

    @property
    def sample_count(self) -> int:
        return self._count

    # -- Start / stop --------------------------------------------------------

    def start(
        self,
        port: str = "",
        baud: int = 115200,
        label: str = "",
    ) -> Path:
        """Open a new CSV file and write the header.

        Returns the file path.
        """
        if self.recording:
            self.stop()

        self._output_dir.mkdir(parents=True, exist_ok=True)

        now = datetime.now(timezone.utc)
        stamp = now.strftime("%Y%m%d_%H%M%S")
        suffix = f"_{label}" if label else ""
        filename = f"session_{stamp}{suffix}.csv"
        self._path = self._output_dir / filename
        self._count = 0

        self._file = open(self._path, "w", newline="", encoding="utf-8")

        # Metadata comment line
        meta_parts = [
            f"date={now.isoformat()}",
            f"port={port}",
            f"baud={baud}",
        ]
        if label:
            meta_parts.append(f"label={label}")
        self._file.write(f"# {','.join(meta_parts)}\n")

        self._writer = csv.DictWriter(
            self._file,
            fieldnames=_TEL_COLUMNS,
            extrasaction="ignore",
        )
        self._writer.writeheader()
        self._file.flush()

        logger.info("Recording started: %s", self._path)
        return self._path

    def stop(self) -> Path | None:
        """Close the CSV file.  Returns the path of the finished recording."""
        path = self._path
        if self._file is not None:
            try:
                self._file.flush()
                self._file.close()
            except Exception:
                pass
            self._file = None
            self._writer = None
            logger.info("Recording stopped: %s  (%d samples)", path, self._count)
        return path

    # -- Write ---------------------------------------------------------------

    def write(self, frame: dict) -> None:
        """Append a single telemetry frame to the CSV."""
        if self._writer is None or self._file is None:
            return
        if frame.get("type") != "tel":
            return
        self._writer.writerow(frame)
        self._count += 1
        # Flush every 100 samples to balance performance and durability
        if self._count % 100 == 0:
            self._file.flush()

    # -- List recordings -----------------------------------------------------

    def list_recordings(self) -> list[dict]:
        """Return metadata for all session CSVs in the output directory."""
        results: list[dict] = []
        if not self._output_dir.exists():
            return results
        for p in sorted(self._output_dir.glob("session_*.csv"), reverse=True):
            stat = p.stat()
            info: dict = {
                "filename": p.name,
                "size_bytes": stat.st_size,
                "modified": datetime.fromtimestamp(
                    stat.st_mtime, tz=timezone.utc
                ).isoformat(),
            }
            # Try to read metadata comment
            try:
                with open(p, encoding="utf-8") as f:
                    first = f.readline()
                if first.startswith("# "):
                    for pair in first[2:].strip().split(","):
                        if "=" in pair:
                            k, v = pair.split("=", 1)
                            info[k.strip()] = v.strip()
            except Exception:
                pass
            results.append(info)
        return results
