"""First-order digital low-pass filter (exponential form, cutoff in Hz)."""

from __future__ import annotations

import math


class LowPassFilter:
    """y[n] = y[n-1] + alpha * (x[n] - y[n-1]) with alpha from the cutoff.

    ``alpha = 1 - exp(-2*pi*fc*dt)`` guarantees the exact -3 dB point of the
    continuous first-order system for any ``dt`` (no bilinear approximation).
    """

    def __init__(self, cutoff_hz: float, initial_value: float = 0.0) -> None:
        if cutoff_hz <= 0:
            raise ValueError("cutoff_hz must be positive")
        self.cutoff_hz = cutoff_hz
        self._state = initial_value
        self._initialised = initial_value != 0.0

    def update(self, value: float, dt: float) -> float:
        """Filter one sample; ``dt`` in seconds."""
        if dt <= 0:
            raise ValueError("dt must be positive")
        if not self._initialised:
            self._state = value       # first sample passes through
            self._initialised = True
            return self._state
        alpha = 1.0 - math.exp(-2.0 * math.pi * self.cutoff_hz * dt)
        self._state += alpha * (value - self._state)
        return self._state

    @property
    def value(self) -> float:
        return self._state

    def reset(self, initial_value: float = 0.0) -> None:
        self._state = initial_value
        self._initialised = initial_value != 0.0

    def static_alpha(self, dt: float) -> float:
        """Smoothing factor for a given dt (exposed for tests/tuning)."""
        return 1.0 - math.exp(-2.0 * math.pi * self.cutoff_hz * dt)
