"""Abstract base class for gate verification tests."""

from __future__ import annotations

import json
import time
from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path


@dataclass
class GateResult:
    gate_number: int
    name: str
    passed: bool
    duration_s: float = 0.0
    metrics: dict = field(default_factory=dict)
    serial_log: list[str] = field(default_factory=list)
    errors: list[str] = field(default_factory=list)
    timestamp: str = ""

    def save(self, report_dir: Path) -> Path:
        if not self.timestamp:
            self.timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        report_dir.mkdir(parents=True, exist_ok=True)
        filename = f"gate_{self.gate_number}_{self.name}_{self.timestamp}.json"
        path = report_dir / filename
        path.write_text(json.dumps(self.__dict__, indent=2, default=str))
        return path


class BaseGate(ABC):
    """Abstract gate test."""

    gate_number: int = -1
    name: str = "unnamed"

    def __init__(self) -> None:
        self._log: list[str] = []
        self._metrics: dict = {}
        self._errors: list[str] = []

    def log(self, msg: str) -> None:
        self._log.append(msg)
        print(f"  [{self.name}] {msg}")

    def check(self, label: str, ok: bool, detail: str = "") -> bool:
        status = "PASS" if ok else "FAIL"
        msg = f"[{status}] {label}"
        if detail:
            msg += f": {detail}"
        self.log(msg)
        if not ok:
            self._errors.append(f"{label}: {detail}")
        return ok

    def metric(self, key: str, value: object) -> None:
        self._metrics[key] = value

    @abstractmethod
    def run(self, **kwargs) -> GateResult:
        ...

    def _make_result(self, passed: bool, duration: float) -> GateResult:
        return GateResult(
            gate_number=self.gate_number,
            name=self.name,
            passed=passed,
            duration_s=round(duration, 2),
            metrics=self._metrics,
            serial_log=self._log,
            errors=self._errors,
        )
