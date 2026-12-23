"""Moving-average filter with an O(1) ring buffer."""

from __future__ import annotations

from collections import deque


class MovingAverage:
    """Simple moving average over the last ``window`` samples."""

    def __init__(self, window: int = 8) -> None:
        if window <= 0:
            raise ValueError("window must be >= 1")
        self.window = window
        self._buffer: deque[float] = deque(maxlen=window)
        self._sum = 0.0

    def update(self, value: float) -> float:
        """Add a sample; returns the current average."""
        if len(self._buffer) == self._buffer.maxlen:
            self._sum -= self._buffer[0]
        self._buffer.append(value)
        self._sum += value
        return self.average

    @property
    def average(self) -> float:
        return self._sum / len(self._buffer) if self._buffer else 0.0

    @property
    def full(self) -> bool:
        return len(self._buffer) == self.window

    @property
    def count(self) -> int:
        return len(self._buffer)

    def reset(self) -> None:
        self._buffer.clear()
        self._sum = 0.0
