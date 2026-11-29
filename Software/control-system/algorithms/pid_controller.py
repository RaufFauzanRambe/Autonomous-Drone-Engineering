"""Discrete PID controller with anti-windup and derivative filtering.

Features:
  * derivative on measurement (avoids set-point kick), low-pass filtered
  * conditional-integration anti-windup plus optional integral clamping
  * output saturation with back-calculation disabled by default (simple clamp)
  * feed-forward input summed into the output

Usage:
    pid = PidController(kp=0.3, ki=0.6, kd=0.003, sample_time=0.001)
    output = pid.update(setpoint=1.0, measurement=0.98, dt=0.001)
"""

from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass
class PidGains:
    kp: float = 0.0
    ki: float = 0.0
    kd: float = 0.0


class PidController:
    """Single-axis PID controller (SI units in, normalised output)."""

    def __init__(self, kp: float, ki: float, kd: float,
                 output_limits: tuple[float, float] = (-1.0, 1.0),
                 integral_limit: float | None = None,
                 derivative_filter_tau: float = 0.02,
                 sample_time: float | None = None) -> None:
        self.gains = PidGains(kp, ki, kd)
        self.output_limits = output_limits
        self.integral_limit = integral_limit
        self.derivative_filter_tau = max(derivative_filter_tau, 1e-6)
        self.sample_time = sample_time

        self.integral = 0.0
        self._prev_measurement: float | None = None
        self._prev_derivative = 0.0
        self._last_error = 0.0
        self._last_output = 0.0
        self._terms = (0.0, 0.0, 0.0)

    # -- core ------------------------------------------------------------

    def update(self, setpoint: float, measurement: float, dt: float | None = None,
               feedforward: float = 0.0) -> float:
        """Compute one PID step; returns saturated output."""
        if dt is None:
            dt = self.sample_time
        if dt is None or dt <= 0.0:
            raise ValueError("dt must be positive (given or via sample_time)")

        error = setpoint - measurement
        kp, ki, kd = self.gains.kp, self.gains.ki, self.gains.kd

        # Proportional term.
        p_term = kp * error

        # Integral term with conditional integration anti-windup.
        saturated = self._saturated(self._last_output)
        driving_out = (error > 0.0) == (self._last_output > 0.0)
        if not (saturated and driving_out) or ki == 0.0:
            self.integral += ki * error * dt
        if self.integral_limit is not None:
            self.integral = clamp(self.integral, -self.integral_limit, self.integral_limit)
        i_term = self.integral

        # Derivative on measurement, first-order low-pass filtered.
        d_term = 0.0
        if self._prev_measurement is not None and kd != 0.0:
            raw = -(measurement - self._prev_measurement) / dt
            alpha = self._derivative_alpha(dt)
            self._prev_derivative = alpha * raw + (1.0 - alpha) * self._prev_derivative
            d_term = kd * self._prev_derivative
        if self._prev_measurement is None:
            self._prev_measurement = measurement

        output = p_term + i_term + d_term + feedforward
        output = clamp(output, *self.output_limits)

        self._terms = (p_term, i_term, d_term)
        self._last_error = error
        self._last_output = output
        self._prev_measurement = measurement
        return output

    def reset(self) -> None:
        """Clear integral and derivative memory."""
        self.integral = 0.0
        self._prev_measurement = None
        self._prev_derivative = 0.0
        self._last_error = 0.0
        self._last_output = 0.0
        self._terms = (0.0, 0.0, 0.0)

    # -- introspection ---------------------------------------------------

    def last_error(self) -> float:
        return self._last_error

    def last_output(self) -> float:
        return self._last_output

    def last_terms(self) -> tuple[float, float, float]:
        """(P, I, D) contributions of the last update; for telemetry."""
        return self._terms

    # -- internals --------------------------------------------------------

    def _saturated(self, value: float) -> bool:
        lo, hi = self.output_limits
        return value <= lo or value >= hi

    def _derivative_alpha(self, dt: float) -> float:
        """Low-pass smoothing factor in [0, 1] for the derivative path."""
        tau = self.derivative_filter_tau
        return dt / (tau + dt)


def clamp(value: float, lower: float, upper: float) -> float:
    return max(lower, min(upper, value))
