"""PID gain calculation from FOPDT plant models.

Provides three classical tuning rules and a simulated-response evaluator
so the caller can pick the gains that minimise ITAE on a first-order
model.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict, List, Tuple

from host.tuning.analyzer import PlantModel


# ---------------------------------------------------------------------------
# Gain dataclass
# ---------------------------------------------------------------------------

@dataclass
class Gains:
    kp: float
    ki: float
    kd: float

    def as_dict(self) -> Dict[str, float]:
        return {"kp": round(self.kp, 6), "ki": round(self.ki, 6), "kd": round(self.kd, 6)}


# ---------------------------------------------------------------------------
# Tuning rules
# ---------------------------------------------------------------------------

def ziegler_nichols(plant: PlantModel) -> Gains:
    """Ziegler-Nichols open-loop (reaction curve) PID tuning.

    Uses the classical formulas based on K, tau, and L from a step-response
    identification.

    Requires L > 0.  Falls back to a conservative P-only controller if
    dead time is negligible.
    """
    K, tau, L = plant.K, plant.tau, plant.L
    if abs(K) < 1e-9 or L < 1e-6:
        # Degenerate case -- fall back to conservative proportional gain
        kp = 0.5 / max(abs(K), 1e-6)
        return Gains(kp=kp, ki=0.0, kd=0.0)

    r = tau / L  # controllability ratio

    kp = 1.2 * r / K
    ti = 2.0 * L        # integral time
    td = 0.5 * L        # derivative time

    ki = kp / ti if ti > 1e-9 else 0.0
    kd = kp * td

    return Gains(kp=kp, ki=ki, kd=kd)


def cohen_coon(plant: PlantModel) -> Gains:
    """Cohen-Coon PID tuning rule.

    Better suited than Ziegler-Nichols when the dead-time-to-time-constant
    ratio is significant (L/tau > 0.25).
    """
    K, tau, L = plant.K, plant.tau, plant.L
    if abs(K) < 1e-9 or L < 1e-6 or tau < 1e-6:
        kp = 0.5 / max(abs(K), 1e-6)
        return Gains(kp=kp, ki=0.0, kd=0.0)

    r = L / tau

    kp = (1.0 / (K * r)) * (16.0 * r + 3.0) / (12.0)
    ti = L * (32.0 + 6.0 * r) / (13.0 + 8.0 * r)
    td = L * 4.0 / (11.0 + 2.0 * r)

    ki = kp / ti if ti > 1e-9 else 0.0
    kd = kp * td

    return Gains(kp=kp, ki=ki, kd=kd)


def itae_optimal(plant: PlantModel) -> Gains:
    """ITAE-optimal PID gains for a setpoint step (Rovira correlations).

    These correlations minimise the Integral of Time-weighted Absolute
    Error for a unit step change in setpoint on a FOPDT plant.
    """
    K, tau, L = plant.K, plant.tau, plant.L
    if abs(K) < 1e-9 or L < 1e-6 or tau < 1e-6:
        kp = 0.5 / max(abs(K), 1e-6)
        return Gains(kp=kp, ki=0.0, kd=0.0)

    r = L / tau

    # Rovira correlations (setpoint step, ITAE criterion)
    kp = (0.965 / K) * (r ** (-0.85))
    ti = tau / (0.796 - 0.1465 * r)
    td = tau * 0.308 * (r ** 0.929)

    # Guard against pathological integral times
    if ti < 1e-9:
        ti = tau

    ki = kp / ti
    kd = kp * td

    return Gains(kp=kp, ki=ki, kd=kd)


# ---------------------------------------------------------------------------
# FOPDT simulation
# ---------------------------------------------------------------------------

@dataclass
class SimPoint:
    t: float
    target: float
    actual: float
    error: float


def simulate_response(
    plant: PlantModel,
    gains: Gains,
    target: float,
    dt: float = 0.001,
    duration: float = 5.0,
) -> List[SimPoint]:
    """Simulate a PID controller driving a FOPDT plant on a step to *target*.

    Uses a discrete approximation of the FOPDT model with Euler integration.
    The dead time is implemented as a ring buffer.

    Parameters
    ----------
    plant : PlantModel
    gains : Gains
    target : step setpoint
    dt : simulation time-step (seconds)
    duration : total simulation time (seconds)

    Returns
    -------
    List of SimPoint at each time step.
    """
    K, tau, L = plant.K, plant.tau, plant.L

    # Dead-time buffer length
    delay_steps = max(1, int(round(L / dt)))
    u_buf: List[float] = [0.0] * delay_steps
    buf_idx = 0

    y = 0.0           # plant output
    integral = 0.0     # integral accumulator
    prev_error = 0.0

    result: List[SimPoint] = []

    n_steps = int(duration / dt)
    for step in range(n_steps):
        t = step * dt
        # Setpoint: step at t = 0
        sp = target

        error = sp - y
        integral += error * dt
        derivative = (error - prev_error) / dt if step > 0 else 0.0
        prev_error = error

        u = gains.kp * error + gains.ki * integral + gains.kd * derivative

        # Delayed control input
        u_delayed = u_buf[buf_idx % delay_steps]
        u_buf[buf_idx % delay_steps] = u
        buf_idx += 1

        # FOPDT plant dynamics: tau * dy/dt + y = K * u_delayed
        if tau > 1e-9:
            dydt = (K * u_delayed - y) / tau
        else:
            dydt = K * u_delayed - y  # fast plant
        y += dydt * dt

        result.append(SimPoint(t=t, target=sp, actual=y, error=error))

    return result


def compute_itae_from_sim(response: List[SimPoint]) -> float:
    """Compute ITAE from a simulated response."""
    itae = 0.0
    for i in range(1, len(response)):
        dt = response[i].t - response[i - 1].t
        t_mid = (response[i].t + response[i - 1].t) / 2.0
        err_mid = (abs(response[i].error) + abs(response[i - 1].error)) / 2.0
        itae += t_mid * err_mid * dt
    return itae


# ---------------------------------------------------------------------------
# Method selector
# ---------------------------------------------------------------------------

def select_best(
    plant: PlantModel,
    target: float = 400.0,
    dt: float = 0.001,
    duration: float = 5.0,
) -> Tuple[str, Gains, float]:
    """Evaluate all three tuning methods and return the one with lowest ITAE.

    Returns
    -------
    (method_name, best_gains, itae_value)
    """
    methods: Dict[str, Gains] = {
        "ziegler_nichols": ziegler_nichols(plant),
        "cohen_coon": cohen_coon(plant),
        "itae_optimal": itae_optimal(plant),
    }

    best_name = ""
    best_gains = Gains(0, 0, 0)
    best_itae = float("inf")

    for name, gains in methods.items():
        resp = simulate_response(plant, gains, target, dt=dt, duration=duration)
        itae = compute_itae_from_sim(resp)
        if itae < best_itae:
            best_itae = itae
            best_gains = gains
            best_name = name

    return best_name, best_gains, best_itae
