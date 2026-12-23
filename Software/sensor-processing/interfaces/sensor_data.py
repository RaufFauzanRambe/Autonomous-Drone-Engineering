"""Sensor sample data types shared across the processing pipeline.

All values SI, all frames follow the project conventions (FRD body for
inertial sensors, NED world for navigation solutions).
"""

from __future__ import annotations

import time
from dataclasses import dataclass, field
from enum import Enum
from typing import Any


class SensorType(Enum):
    IMU = "imu"
    ACCELEROMETER = "accelerometer"
    GYROSCOPE = "gyroscope"
    MAGNETOMETER = "magnetometer"
    BAROMETER = "barometer"
    GPS = "gps"
    RANGEFINDER = "rangefinder"


@dataclass
class SensorSample:
    """Generic timestamped sensor sample."""

    sensor: SensorType
    timestamp_s: float          # seconds since epoch (or sim time)
    values: dict[str, float] = field(default_factory=dict)
    valid: bool = True
    meta: dict[str, Any] = field(default_factory=dict)

    def age_s(self, now: float | None = None) -> float:
        """Seconds since this sample was taken."""
        now = time.time() if now is None else now
        return max(0.0, now - self.timestamp_s)


@dataclass
class ImuSample(SensorSample):
    """IMU sample: accelerometer [m/s^2] and gyroscope [rad/s], body FRD."""

    def __post_init__(self) -> None:
        if self.sensor is not None and self.sensor not in (SensorType.IMU,):
            self.sensor = SensorType.IMU

    @property
    def accel(self) -> tuple[float, float, float]:
        return (self.values.get("ax", 0.0), self.values.get("ay", 0.0),
                self.values.get("az", 0.0))

    @property
    def gyro(self) -> tuple[float, float, float]:
        return (self.values.get("gx", 0.0), self.values.get("gy", 0.0),
                self.values.get("gz", 0.0))


@dataclass
class BaroSample(SensorSample):
    """Barometer sample: pressure [Pa], temperature [degC], ISA altitude [m]."""

    def __post_init__(self) -> None:
        self.sensor = SensorType.BAROMETER

    @property
    def pressure_pa(self) -> float:
        return self.values.get("pressure", 0.0)

    @property
    def temperature_c(self) -> float:
        return self.values.get("temperature", 0.0)


@dataclass
class GpsSample(SensorSample):
    """GPS sample: latitude/longitude [deg], altitude MSL [m], NED velocity [m/s]."""

    def __post_init__(self) -> None:
        self.sensor = SensorType.GPS

    @property
    def latitude(self) -> float:
        return self.values.get("latitude", 0.0)

    @property
    def longitude(self) -> float:
        return self.values.get("longitude", 0.0)

    @property
    def altitude(self) -> float:
        return self.values.get("altitude_msl", 0.0)

    @property
    def fix_type(self) -> str:
        return self.meta.get("fix", "no_fix")


def make_imu_sample(ax: float, ay: float, az: float,
                    gx: float, gy: float, gz: float,
                    timestamp_s: float | None = None) -> ImuSample:
    """Convenience constructor for IMU samples."""
    return ImuSample(
        sensor=SensorType.IMU,
        timestamp_s=time.time() if timestamp_s is None else timestamp_s,
        values={"ax": ax, "ay": ay, "az": az, "gx": gx, "gy": gy, "gz": gz},
    )
