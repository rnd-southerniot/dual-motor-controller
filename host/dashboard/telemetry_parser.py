"""Parse firmware UART lines into typed dictionaries.

Handles line prefixes: TEL, STATUS, GAINS, PLANT, CTRL, MOTORCHECK, ENCODER,
OK, ERR.  Returns ``None`` for lines that don't match any known prefix.
"""

from __future__ import annotations


def _parse_kv(raw: str) -> dict[str, str]:
    """Parse ``key=value,key=value,...`` into a dict of strings."""
    result: dict[str, str] = {}
    for pair in raw.split(","):
        if "=" in pair:
            k, v = pair.split("=", 1)
            result[k.strip()] = v.strip()
    return result


def parse_line(line: str) -> dict | None:
    """Return a typed dict for *line*, or ``None`` if unrecognised."""
    line = line.strip()
    if not line:
        return None

    if line.startswith("TEL,"):
        return _parse_tel(line)
    if line.startswith("STATUS,"):
        return _parse_status(line)
    if line.startswith("GAINS,"):
        return _parse_gains(line)
    if line.startswith("PLANT,"):
        return _parse_plant(line)
    if line.startswith("MOTORCHECK,"):
        return _parse_motorcheck(line)
    if line.startswith("ENCODER,"):
        return _parse_encoder(line)
    if line.startswith("OK"):
        return {"type": "ok", "message": line}
    if line.startswith("ERR"):
        return {"type": "error", "message": line}

    return None


# ---------------------------------------------------------------------------
# TEL,timestamp,mode,target_x100,actual_x100,error_x100,pwm,count,speed_x100,iterm_x100
# ---------------------------------------------------------------------------

def _parse_tel(line: str) -> dict | None:
    parts = line[4:].split(",")
    if len(parts) < 9:
        return None
    try:
        return {
            "type": "tel",
            "timestamp_ms": int(parts[0]),
            "mode": parts[1],
            "target": int(parts[2]) / 100.0,
            "actual": int(parts[3]) / 100.0,
            "error": int(parts[4]) / 100.0,
            "pwm": int(parts[5]),
            "count": int(parts[6]),
            "speed_cps": int(parts[7]) / 100.0,
            "iterm": int(parts[8]) / 100.0,
        }
    except (ValueError, IndexError):
        return None


# ---------------------------------------------------------------------------
# STATUS,mode=SPEED,speed_target=...,pos_target=...,count=...,
#        speed_cps_x100=...,pwm=...,fault=...
# ---------------------------------------------------------------------------

def _parse_status(line: str) -> dict | None:
    try:
        kv = _parse_kv(line[len("STATUS,"):])
        return {
            "type": "status",
            "mode": kv.get("mode", "IDLE"),
            "speed_target": int(kv.get("speed_target", 0)) / 100.0,
            "pos_target": int(kv.get("pos_target", 0)),
            "count": int(kv.get("count", 0)),
            "speed_cps": int(kv.get("speed_cps_x100", 0)) / 100.0,
            "pwm": int(kv.get("pwm", 0)),
            "fault": int(kv.get("fault", 0)),
        }
    except (ValueError, KeyError):
        return None


# ---------------------------------------------------------------------------
# GAINS,speed_kp=...,ki=...,kd=... (values are x1000 ints)
# ---------------------------------------------------------------------------

def _parse_gains(line: str) -> dict | None:
    try:
        kv = _parse_kv(line[6:])
        return {
            "type": "gains",
            **{k: float(v) / 1000.0 for k, v in kv.items()},
        }
    except (ValueError, KeyError):
        return None


# ---------------------------------------------------------------------------
# PLANT,K=...,T=...,L=...,deadzone=...
# ---------------------------------------------------------------------------

def _parse_plant(line: str) -> dict | None:
    try:
        kv = _parse_kv(line[6:])
        return {
            "type": "plant",
            "K": float(kv.get("K", 0)),
            "T": float(kv.get("T", 0)),
            "L": float(kv.get("L", 0)),
            "deadzone": float(kv.get("deadzone", 0)),
        }
    except (ValueError, KeyError):
        return None


# ---------------------------------------------------------------------------
# MOTORCHECK,pwm=...,dur_ms=...,delta=...,speed_cps=...
# ---------------------------------------------------------------------------

def _parse_motorcheck(line: str) -> dict | None:
    try:
        kv = _parse_kv(line[len("MOTORCHECK,"):])
        return {
            "type": "motorcheck",
            "pwm": int(kv.get("pwm", 0)),
            "dur_ms": int(kv.get("dur_ms", 0)),
            "delta": int(kv.get("delta", 0)),
            "speed_cps": int(kv.get("speed_cps", 0)),
        }
    except (ValueError, KeyError):
        return None


# ---------------------------------------------------------------------------
# ENCODER,count=...,speed_cps_x100=...
# ---------------------------------------------------------------------------

def _parse_encoder(line: str) -> dict | None:
    try:
        kv = _parse_kv(line[len("ENCODER,"):])
        return {
            "type": "encoder",
            "count": int(kv.get("count", 0)),
            "speed_cps": int(kv.get("speed_cps_x100", 0)) / 100.0,
        }
    except (ValueError, KeyError):
        return None
