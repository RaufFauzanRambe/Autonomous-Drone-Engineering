"""Scenario/config dataclass with YAML loading, validation and path resolution."""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

import yaml


@dataclass
class SimulationConfig:
    """One simulation run, mirroring the scenario schema."""

    name: str = "unnamed"
    description: str = ""
    duration_s: float = 5.0
    dt: float = 0.002
    seed: int = 42
    world_path: Path = None            # type: ignore[assignment]
    drone_path: Path = None            # type: ignore[assignment]
    initial_position_ned_m: tuple = (0.0, 0.0, -2.0)
    initial_velocity_ned_mps: tuple = (0.0, 0.0, 0.0)
    initial_attitude_euler_rad: tuple = (0.0, 0.0, 0.0)
    motor_omegas_rps: object = "hover"    # "hover" or a 4-tuple
    sensors: dict = field(default_factory=dict)
    validation: dict = field(default_factory=dict)
    output: dict = field(default_factory=dict)
    source_path: Path = None            # type: ignore[assignment]

    # -- validation ------------------------------------------------------

    def validate(self) -> None:
        """Raise ValueError on out-of-range settings."""
        if not self.name or not str(self.name).strip():
            raise ValueError("name must be a non-empty string")
        if not (0.0 < self.duration_s <= 600.0):
            raise ValueError(f"duration_s out of range (0, 600]: {self.duration_s}")
        if not (1.0e-4 < self.dt <= 0.05):
            raise ValueError(f"dt out of range (1e-4, 0.05]: {self.dt}")
        if self.world_path is None or self.drone_path is None:
            raise ValueError("world_path and drone_path must be resolved")

    def resolve(self) -> None:
        """Turn referenced paths into absolute, existing files."""
        if self.source_path is None:
            raise ValueError("source_path required for resolution")
        base = self.source_path.parent
        if self.world_path and not Path(self.world_path).is_absolute():
            self.world_path = (base / self.world_path).resolve()
        if self.drone_path and not Path(self.drone_path).is_absolute():
            self.drone_path = (base / self.drone_path).resolve()
        for path in (self.world_path, self.drone_path):
            if path is not None and not Path(path).is_file():
                raise FileNotFoundError(f"referenced file missing: {path}")

    # -- serialisation ------------------------------------------------------

    def to_dict(self) -> dict:
        return {
            "name": self.name,
            "description": self.description,
            "duration_s": self.duration_s,
            "dt": self.dt,
            "seed": self.seed,
            "world": str(self.world_path) if self.world_path else None,
            "drone": str(self.drone_path) if self.drone_path else None,
            "initial_state": {
                "position_ned_m": list(self.initial_position_ned_m),
                "velocity_ned_mps": list(self.initial_velocity_ned_mps),
                "attitude_euler_rad": list(self.initial_attitude_euler_rad),
                "motor_omegas_rps": (self.motor_omegas_rps
                                     if isinstance(self.motor_omegas_rps, str)
                                     else list(self.motor_omegas_rps)),
            },
            "sensors": self.sensors,
            "validation": self.validation,
            "output": self.output,
        }

    # -- loading ---------------------------------------------------------------

    @classmethod
    def from_dict(cls, data: dict, source_path: str | Path | None = None
                  ) -> SimulationConfig:
        state = data.get("initial_state", {})
        omegas = state.get("motor_omegas_rps", "hover")
        if isinstance(omegas, list):
            omegas = tuple(float(v) for v in omegas)
        config = cls(
            name=str(data.get("name", "unnamed")),
            description=str(data.get("description", "")),
            duration_s=float(data.get("duration_s", 5.0)),
            dt=float(data.get("dt", 0.002)),
            seed=int(data.get("seed", 42)),
            world_path=Path(data["world"]) if data.get("world") else None,
            drone_path=Path(data["drone"]) if data.get("drone") else None,
            initial_position_ned_m=tuple(
                float(v) for v in state.get("position_ned_m", (0.0, 0.0, -2.0))),
            initial_velocity_ned_mps=tuple(
                float(v) for v in state.get("velocity_ned_mps", (0.0, 0.0, 0.0))),
            initial_attitude_euler_rad=tuple(
                float(v) for v in state.get("attitude_euler_rad", (0.0, 0.0, 0.0))),
            motor_omegas_rps=omegas,
            sensors=dict(data.get("sensors", {})),
            validation=dict(data.get("validation", {})),
            output=dict(data.get("output", {})),
            source_path=Path(source_path) if source_path else None,
        )
        config.validate()
        return config

    @classmethod
    def from_yaml(cls, path: str | Path) -> SimulationConfig:
        data = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
        return cls.from_dict(data, source_path=path)
