"""Shared simulation data types (reference listing).

NOTE: this file name contains a hyphen, so it cannot be imported with a
regular import statement; load it via importlib when needed, or copy the
dataclass you need. The definitions below mirror the runtime types used by
the models (see rigid_body_model.py / sensor models).
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Optional


@dataclass
class Vec3:
    """Three-component vector (m, m/s, rad/s depending on context)."""
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0

    def as_tuple(self) -> tuple[float, float, float]:
        return (self.x, self.y, self.z)


@dataclass
class Quaternion:
    """Hamilton quaternion [w, x, y, z], body-to-world rotation."""
    w: float = 1.0
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0

    def norm(self) -> float:
        return (self.w ** 2 + self.x ** 2 + self.y ** 2 + self.z ** 2) ** 0.5


@dataclass
class Euler:
    """Intrinsic ZYX Euler angles: roll (x), pitch (y), yaw (z) [rad]."""
    roll: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0


@dataclass
class DroneState:
    """12-DoF vehicle state (NED world, FRD body)."""
    position_ned: Vec3 = field(default_factory=Vec3)
    velocity_ned: Vec3 = field(default_factory=Vec3)
    attitude: Quaternion = field(default_factory=Quaternion)
    body_rates: Vec3 = field(default_factory=Vec3)


@dataclass
class MotorCommand:
    """Per-motor speed command [rad/s], motors 0..3 = FR, BR, BL, FL."""
    omegas: tuple = (0.0, 0.0, 0.0, 0.0)


@dataclass
class ImuReading:
    """IMU output: specific force [m/s^2] and body rates [rad/s]."""
    accel: Vec3 = field(default_factory=Vec3)
    gyro: Vec3 = field(default_factory=Vec3)
    timestamp_s: float = 0.0
    valid: bool = True


@dataclass
class GpsReading:
    """GNSS output: LLA [deg], NED velocity [m/s], quality."""
    latitude_deg: float = 0.0
    longitude_deg: float = 0.0
    altitude_msl_m: float = 0.0
    velocity_ned: Vec3 = field(default_factory=Vec3)
    hdop: float = 1.0
    satellites: int = 0
    fix_type: str = "no_fix"


@dataclass
class BaroReading:
    """Barometer output: pressure [Pa], temperature [degC], ISA altitude [m]."""
    pressure_pa: float = 101325.0
    temperature_c: float = 15.0
    altitude_m: float = 0.0


@dataclass
class WorldConditions:
    """Instantaneous environment at the vehicle position."""
    wind_ned_mps: Vec3 = field(default_factory=Vec3)
    temperature_c: float = 15.0
    visibility_m: float = 10000.0
    raining: bool = False


def summary() -> dict:
    """Programmatic description of the types above (for tooling)."""
    return {
        "frames": {"world": "NED", "body": "FRD", "quaternion": "[w, x, y, z]"},
        "motor_order": ["front-right", "rear-right", "rear-left", "front-left"],
        "units": {"angles": "rad", "positions": "m", "speeds": "m/s",
                  "rates": "rad/s", "pressure": "Pa"},
    }
