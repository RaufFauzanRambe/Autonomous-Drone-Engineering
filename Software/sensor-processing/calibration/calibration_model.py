"""Sensor calibration: affine bias/scale/misalignment model.

Accelerometer calibration uses the classical 6-position method: the sensor
is placed in six known orientations (+x, -x, +y, -y, +z, -z aligned with
gravity); bias and scale per axis follow in closed form.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

GRAVITY_MPS2 = 9.80665


@dataclass
class SensorCalibration:
    """affine model: calibrated = M @ (raw - bias); M = diag(scale) default."""

    name: str = "unnamed"
    bias: np.ndarray = field(default_factory=lambda: np.zeros(3))
    scale: np.ndarray = field(default_factory=lambda: np.ones(3))
    misalignment: np.ndarray = field(default_factory=lambda: np.eye(3))
    temperature_offset: np.ndarray = field(default_factory=lambda: np.zeros(3))
    reference_temperature_c: float = 25.0

    def apply(self, raw: np.ndarray, temperature_c: float | None = None) -> np.ndarray:
        """Convert one raw triple to calibrated units."""
        raw = np.asarray(raw, dtype=float)
        corrected = raw - self.bias
        if temperature_c is not None:
            dt = temperature_c - self.reference_temperature_c
            corrected = corrected - self.temperature_offset * dt
        return self.misalignment @ (self.scale * corrected)

    def to_dict(self) -> dict:
        return {
            "name": self.name,
            "bias": self.bias.tolist(),
            "scale": self.scale.tolist(),
            "misalignment": self.misalignment.tolist(),
            "temperature_offset": self.temperature_offset.tolist(),
            "reference_temperature_c": self.reference_temperature_c,
        }

    @classmethod
    def from_dict(cls, data: dict) -> SensorCalibration:
        return cls(
            name=data.get("name", "unnamed"),
            bias=np.asarray(data.get("bias", [0, 0, 0]), dtype=float),
            scale=np.asarray(data.get("scale", [1, 1, 1]), dtype=float),
            misalignment=np.asarray(data.get("misalignment", np.eye(3).tolist()),
                                    dtype=float).reshape(3, 3),
            temperature_offset=np.asarray(
                data.get("temperature_offset", [0, 0, 0]), dtype=float),
            reference_temperature_c=float(data.get("reference_temperature_c", 25.0)),
        )


def calibrate_accelerometer(samples: dict[str, np.ndarray],
                             reference_g: float = GRAVITY_MPS2) -> SensorCalibration:
    """6-position accelerometer calibration.

    ``samples`` maps "+x", "-x", "+y", "-y", "+z", "-z" to raw mean readings
    with that axis aligned with gravity (up or down). Returns the affine
    calibration; raises ValueError when a key is missing.
    """
    required = {"+x", "-x", "+y", "-y", "+z", "-z"}
    if not required.issubset(samples.keys()):
        raise ValueError(f"samples must contain keys {sorted(required)}")

    bias = np.zeros(3)
    scale = np.ones(3)
    for axis, (plus_key, minus_key) in enumerate(
            (("+x", "-x"), ("+y", "-y"), ("+z", "-z"))):
        plus = np.asarray(samples[plus_key], dtype=float)
        minus = np.asarray(samples[minus_key], dtype=float)
        if plus[axis] < minus[axis]:      # +axis down reads +g, up reads -g
            plus, minus = minus, plus
        bias[axis] = 0.5 * (plus[axis] + minus[axis])
        span = plus[axis] - minus[axis]   # = 2 * g * scale
        scale[axis] = span / (2.0 * reference_g)
        if abs(scale[axis]) < 1e-6:
            raise ValueError(f"degenerate span on axis {axis}")
    return SensorCalibration(name="accelerometer-6pos", bias=bias, scale=scale)


def calibrate_gyroscope(samples: np.ndarray, duration_s: float) -> SensorCalibration:
    """Still-position gyroscope bias from mean rates over ``duration_s``."""
    samples = np.asarray(samples, dtype=float)
    if samples.size == 0:
        raise ValueError("no samples")
    bias = samples.mean(axis=0)
    return SensorCalibration(name="gyroscope-still", bias=bias)
