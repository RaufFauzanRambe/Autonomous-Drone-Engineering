"""Host resource monitoring (CPU, memory) with psutil or /proc fallback."""

from __future__ import annotations

import time
from collections import deque
from dataclasses import dataclass


@dataclass
class ResourceSample:
    timestamp_s: float
    cpu_percent: float
    memory_percent: float
    available_mb: float


class ResourceMonitor:
    """Samples host resource usage into a bounded history."""

    def __init__(self, history: int = 120) -> None:
        self._history: deque[ResourceSample] = deque(maxlen=history)
        self._last_cpu: tuple[float, float] | None = None
        try:
            import psutil  # type: ignore
            self._psutil = psutil
        except ImportError:
            self._psutil = None

    # -- sampling ----------------------------------------------------------

    def sample(self) -> ResourceSample:
        """Take one sample; psutil when available, /proc fallback otherwise."""
        now = time.time()
        if self._psutil is not None:
            cpu = self._psutil.cpu_percent(interval=None)
            mem = self._psutil.virtual_memory()
            sample = ResourceSample(now, float(cpu), float(mem.percent),
                                    float(mem.available / 1e6))
        else:
            cpu = self._cpu_from_proc()
            memory_percent, available_mb = self._memory_from_proc()
            sample = ResourceSample(now, cpu, memory_percent, available_mb)
        self._history.append(sample)
        return sample

    # -- queries ------------------------------------------------------------

    @property
    def history(self) -> list[ResourceSample]:
        return list(self._history)

    @property
    def latest(self) -> ResourceSample | None:
        return self._history[-1] if self._history else None

    def mean_cpu(self) -> float:
        return (sum(s.cpu_percent for s in self._history) / len(self._history)
                if self._history else 0.0)

    # -- fallbacks ------------------------------------------------------------

    def _cpu_from_proc(self) -> float:
        with open("/proc/stat") as handle:
            fields = handle.readline().split()[1:]
        values = [float(v) for v in fields]
        idle = values[3] + (values[4] if len(values) > 4 else 0.0)
        total = sum(values)
        if self._last_cpu is None:
            self._last_cpu = (idle, total)
            return 0.0
        prev_idle, prev_total = self._last_cpu
        self._last_cpu = (idle, total)
        if total == prev_total:
            return 0.0
        idle_delta = idle - prev_idle
        total_delta = total - prev_total
        return max(0.0, min(100.0, (1.0 - idle_delta / total_delta) * 100.0))

    @staticmethod
    def _memory_from_proc() -> tuple[float, float]:
        info = {}
        with open("/proc/meminfo") as handle:
            for line in handle:
                key, _, value = line.partition(":")
                info[key.strip()] = float(value.strip().split()[0]) / 1024.0  # MiB
        total = info.get("MemTotal", 1.0)
        available = info.get("MemAvailable", info.get("MemFree", 0.0))
        return (max(0.0, (total - available) / total * 100.0), available)
