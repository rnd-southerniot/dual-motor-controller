"""Parse and emit UART protocol messages for dual-motor controller."""

from __future__ import annotations

from dataclasses import dataclass, field


@dataclass
class TelemetryFrame:
    motor_id: int = 1
    timestamp_ms: int = 0
    mode: str = "IDL"
    target: float = 0.0
    actual: float = 0.0
    error: float = 0.0
    pwm: int = 0
    count: int = 0
    speed_cps: float = 0.0
    iterm: float = 0.0


@dataclass
class SyncFrame:
    timestamp_ms: int = 0
    mode: str = "OFF"
    target: float = 0.0
    m1_actual: float = 0.0
    m2_actual: float = 0.0
    error: float = 0.0
    coupling: float = 0.0


@dataclass
class MotorCheckResult:
    motor_id: int = 1
    pwm: int = 0
    dur_ms: int = 0
    delta: int = 0
    speed_cps: int = 0


@dataclass
class PlantModel:
    K: float = 0.0
    T: float = 0.0
    L: float = 0.0
    deadzone: float = 0.0


@dataclass
class GainsReport:
    speed_kp: float = 0.0
    speed_ki: float = 0.0
    speed_kd: float = 0.0
    pos_kp: float = 0.0
    pos_ki: float = 0.0
    pos_kd: float = 0.0


def parse_telemetry(line: str) -> TelemetryFrame | None:
    """Parse TEL,<motor_id>,<ms>,<mode>,... format."""
    if not line.startswith("TEL,"):
        return None
    parts = line[4:].split(",")
    if len(parts) < 10:
        return None
    try:
        return TelemetryFrame(
            motor_id=int(parts[0]),
            timestamp_ms=int(parts[1]),
            mode=parts[2],
            target=int(parts[3]) / 100.0,
            actual=int(parts[4]) / 100.0,
            error=int(parts[5]) / 100.0,
            pwm=int(parts[6]),
            count=int(parts[7]),
            speed_cps=int(parts[8]) / 100.0,
            iterm=int(parts[9]) / 100.0,
        )
    except (ValueError, IndexError):
        return None


def parse_sync(line: str) -> SyncFrame | None:
    """Parse SYN,<ms>,<mode>,<target>,<m1>,<m2>,<err>,<coupling> format."""
    if not line.startswith("SYN,"):
        return None
    parts = line[4:].split(",")
    if len(parts) < 7:
        return None
    try:
        return SyncFrame(
            timestamp_ms=int(parts[0]),
            mode=parts[1],
            target=int(parts[2]) / 100.0,
            m1_actual=int(parts[3]) / 100.0,
            m2_actual=int(parts[4]) / 100.0,
            error=int(parts[5]) / 100.0,
            coupling=int(parts[6]) / 100.0,
        )
    except (ValueError, IndexError):
        return None


def parse_motor_check(line: str) -> MotorCheckResult | None:
    """Parse MOTORCHECK,<motor_id>,pwm=...,dur_ms=...,delta=...,speed_cps=... format."""
    if not line.startswith("MOTORCHECK,"):
        return None
    try:
        rest = line[len("MOTORCHECK,"):]
        # First field is motor_id, rest are key=value pairs
        first_comma = rest.find(",")
        if first_comma == -1:
            return None
        motor_id = int(rest[:first_comma])
        kv = _parse_kv(rest[first_comma + 1:])
        return MotorCheckResult(
            motor_id=motor_id,
            pwm=int(kv.get("pwm", 0)),
            dur_ms=int(kv.get("dur_ms", 0)),
            delta=int(kv.get("delta", 0)),
            speed_cps=int(kv.get("speed_cps", 0)),
        )
    except (ValueError, KeyError):
        return None


def parse_plant(line: str) -> PlantModel | None:
    if not line.startswith("PLANT,"):
        return None
    try:
        kv = _parse_kv(line[6:])
        return PlantModel(
            K=float(kv.get("K", 0)),
            T=float(kv.get("T", 0)),
            L=float(kv.get("L", 0)),
            deadzone=float(kv.get("deadzone", 0)),
        )
    except (ValueError, KeyError):
        return None


def parse_gains(line: str) -> dict[str, float] | None:
    if not line.startswith("GAINS,"):
        return None
    try:
        kv = _parse_kv(line[6:])
        return {k: float(v) / 1000.0 for k, v in kv.items()}
    except (ValueError, KeyError):
        return None


def is_ok(line: str) -> bool:
    return line.startswith("OK")


def is_error(line: str) -> bool:
    return line.startswith("ERR")


def _parse_kv(s: str) -> dict[str, str]:
    result: dict[str, str] = {}
    for pair in s.split(","):
        if "=" in pair:
            k, v = pair.split("=", 1)
            result[k.strip()] = v.strip()
    return result
