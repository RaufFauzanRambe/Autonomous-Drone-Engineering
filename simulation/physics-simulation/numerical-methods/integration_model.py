"""Numerical integrators: explicit Euler and classic RK4, fixed-step."""

from __future__ import annotations

from typing import Callable

import numpy as np


def euler_step(f: Callable[[np.ndarray], np.ndarray], x: np.ndarray,
               dt: float) -> np.ndarray:
    """One explicit Euler step."""
    return np.asarray(x) + dt * np.asarray(f(x))


def rk4_step(f: Callable[[np.ndarray], np.ndarray], x: np.ndarray,
             dt: float) -> np.ndarray:
    """One classic Runge-Kutta 4 step."""
    x = np.asarray(x)
    k1 = np.asarray(f(x))
    k2 = np.asarray(f(x + 0.5 * dt * k1))
    k3 = np.asarray(f(x + 0.5 * dt * k2))
    k4 = np.asarray(f(x + dt * k3))
    return x + (dt / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4)


def integrate(f: Callable[[np.ndarray], np.ndarray], x0: np.ndarray, t0: float,
              t1: float, dt: float,
              method: str = "rk4") -> tuple[list[float], list[np.ndarray]]:
    """Integrate f from t0 to t1 with fixed steps.

    Returns (times, states). The last step is shortened to land exactly
    on t1. Raises ValueError on invalid arguments.
    """
    if dt <= 0:
        raise ValueError("dt must be positive")
    if t1 < t0:
        raise ValueError("t1 must be >= t0")
    step = euler_step if method == "euler" else rk4_step
    times = [t0]
    states = [np.asarray(x0, dtype=float)]
    t = t0
    while t < t1 - 1e-12:
        h = min(dt, t1 - t)
        states.append(step(f, states[-1], h))
        t += h
        times.append(t)
    return times, states


def stability_step_limit(stiffness: float) -> float:
    """Explicit-Euler stability hint for a decay rate lambda = -stiffness."""
    if stiffness <= 0:
        return float("inf")
    return 2.0 / stiffness


def halve_until_stable(f: Callable[[np.ndarray], np.ndarray], x0: np.ndarray,
                       dt0: float, tolerance: float,
                       max_halvings: int = 8) -> float:
    """Halve dt until the Euler step stays within tolerance of RK4's."""
    dt = dt0
    for _ in range(max_halvings):
        euler = euler_step(f, x0, dt)
        reference = rk4_step(f, x0, dt)
        if np.max(np.abs(euler - reference)) <= tolerance:
            return dt
        dt *= 0.5
    return dt
