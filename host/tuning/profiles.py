"""Test profile definitions for tuning experiments.

Profiles describe commanded setpoint trajectories that are sent to the
controller during a tuning session.  Each profile is a sequence of
*segments* that together exercise a specific aspect of the plant response
(step, ramp, sinusoidal, or a composite of all three).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from enum import Enum
from typing import List


class Mode(str, Enum):
    SPEED = "speed"
    POSITION = "position"


# ---------------------------------------------------------------------------
# Segment dataclasses
# ---------------------------------------------------------------------------

@dataclass(frozen=True)
class StepSegment:
    """Hold a constant setpoint for *duration_ms* milliseconds."""
    target: float
    duration_ms: int


@dataclass(frozen=True)
class RampSegment:
    """Linearly ramp from *start* to *end* over *duration_ms* milliseconds."""
    start: float
    end: float
    duration_ms: int


@dataclass(frozen=True)
class SineSegment:
    """Sinusoidal setpoint with given amplitude, frequency (Hz), and
    duration in milliseconds.  Offset shifts the centre of the wave."""
    amplitude: float
    frequency_hz: float
    duration_ms: int
    offset: float = 0.0


Segment = StepSegment | RampSegment | SineSegment


# ---------------------------------------------------------------------------
# Profile dataclasses
# ---------------------------------------------------------------------------

@dataclass
class StepProfile:
    """Profile consisting only of step segments."""
    mode: Mode
    segments: List[StepSegment] = field(default_factory=list)

    @property
    def total_duration_ms(self) -> int:
        return sum(s.duration_ms for s in self.segments)


@dataclass
class RampProfile:
    """Profile consisting only of ramp segments."""
    mode: Mode
    segments: List[RampSegment] = field(default_factory=list)

    @property
    def total_duration_ms(self) -> int:
        return sum(s.duration_ms for s in self.segments)


@dataclass
class SineProfile:
    """Profile consisting only of sinusoidal segments."""
    mode: Mode
    segments: List[SineSegment] = field(default_factory=list)

    @property
    def total_duration_ms(self) -> int:
        return sum(s.duration_ms for s in self.segments)


@dataclass
class CompositeProfile:
    """Profile built from a mix of different segment types."""
    mode: Mode
    segments: List[Segment] = field(default_factory=list)

    @property
    def total_duration_ms(self) -> int:
        return sum(s.duration_ms for s in self.segments)


# ---------------------------------------------------------------------------
# Factory helpers
# ---------------------------------------------------------------------------

def step_response(
    target: float,
    duration_ms: int = 3000,
    *,
    mode: Mode = Mode.SPEED,
    settle_ms: int = 500,
) -> StepProfile:
    """Generate a standard step-response profile.

    The profile starts with a brief zero-hold (settle_ms) so the controller
    is at rest, then steps to *target* for *duration_ms*.
    """
    return StepProfile(
        mode=mode,
        segments=[
            StepSegment(target=0.0, duration_ms=settle_ms),
            StepSegment(target=target, duration_ms=duration_ms),
            StepSegment(target=0.0, duration_ms=settle_ms),
        ],
    )


def ramp_profile(
    start: float,
    end: float,
    duration_ms: int = 3000,
    *,
    mode: Mode = Mode.SPEED,
    settle_ms: int = 500,
) -> RampProfile:
    """Generate a ramp profile from *start* to *end*."""
    return RampProfile(
        mode=mode,
        segments=[
            RampSegment(start=0.0, end=0.0, duration_ms=settle_ms),
            RampSegment(start=start, end=end, duration_ms=duration_ms),
            RampSegment(start=end, end=0.0, duration_ms=settle_ms),
        ],
    )


def sine_profile(
    amplitude: float,
    frequency_hz: float = 0.5,
    duration_ms: int = 5000,
    *,
    mode: Mode = Mode.SPEED,
    offset: float = 0.0,
) -> SineProfile:
    """Generate a sinusoidal tracking profile."""
    return SineProfile(
        mode=mode,
        segments=[
            SineSegment(
                amplitude=amplitude,
                frequency_hz=frequency_hz,
                duration_ms=duration_ms,
                offset=offset,
            ),
        ],
    )


def composite_profile(
    target: float = 400.0,
    *,
    mode: Mode = Mode.SPEED,
) -> CompositeProfile:
    """Generate a composite profile that exercises step, ramp, and sine
    behaviour in a single run.  Useful for cross-validation."""
    return CompositeProfile(
        mode=mode,
        segments=[
            # Quiet period
            StepSegment(target=0.0, duration_ms=500),
            # Step up
            StepSegment(target=target, duration_ms=3000),
            # Ramp down
            RampSegment(start=target, end=target * 0.25, duration_ms=2000),
            # Sine tracking
            SineSegment(
                amplitude=target * 0.5,
                frequency_hz=0.5,
                duration_ms=4000,
                offset=target * 0.5,
            ),
            # Step to zero
            StepSegment(target=0.0, duration_ms=1000),
        ],
    )


def evaluate_profile_at(profile: CompositeProfile | StepProfile | RampProfile | SineProfile,
                         elapsed_ms: int) -> float:
    """Return the commanded setpoint value at a given elapsed time (ms)."""
    remaining = elapsed_ms
    for seg in profile.segments:
        if remaining < seg.duration_ms:
            if isinstance(seg, StepSegment):
                return seg.target
            elif isinstance(seg, RampSegment):
                frac = remaining / seg.duration_ms
                return seg.start + (seg.end - seg.start) * frac
            elif isinstance(seg, SineSegment):
                t = remaining / 1000.0
                return seg.offset + seg.amplitude * math.sin(
                    2.0 * math.pi * seg.frequency_hz * t
                )
        remaining -= seg.duration_ms
    # Past the end -- return last segment's final value
    last = profile.segments[-1] if profile.segments else None
    if last is None:
        return 0.0
    if isinstance(last, StepSegment):
        return last.target
    if isinstance(last, RampSegment):
        return last.end
    return 0.0
