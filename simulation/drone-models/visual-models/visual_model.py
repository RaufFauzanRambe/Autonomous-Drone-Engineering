"""Visual model proxy: mesh/material references for renderers (no 3D deps)."""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

ASSETS_BASE = Path(__file__).resolve().parents[2] / "environments" / "assets"

DEFAULTS = {
    "meshes": {
        "body": "models/ade450_body.stl",
        "propeller": "models/prop12x45.stl",
        "battery": "models/battery_4s6000.stl",
    },
    "materials": {
        "body": { "base_color": [0.12, 0.12, 0.14], "metallic": 0.8, "roughness": 0.35 },
        "propeller": { "base_color": [0.05, 0.05, 0.05], "metallic": 0.1, "roughness": 0.5 },
        "battery": { "base_color": [0.75, 0.75, 0.78], "metallic": 0.0, "roughness": 0.6 },
    },
    "scale": 1.0,
    "collision_simplification": "aabb",
}


@dataclass
class VisualModel:
    """Asset references and material parameters for visualisation."""

    config: dict | None = None
    asset_base: Path = None       # type: ignore[assignment]

    def __post_init__(self) -> None:
        cfg = dict(DEFAULTS)
        if self.config:
            for key, value in self.config.items():
                if isinstance(value, dict) and isinstance(cfg.get(key), dict):
                    cfg[key].update(value)
                else:
                    cfg[key] = value
        self.meshes = cfg["meshes"]
        self.materials = cfg["materials"]
        self.scale = float(cfg["scale"])
        self.collision_simplification = cfg["collision_simplification"]
        self.asset_base = ASSETS_BASE if self.asset_base is None else self.asset_base

    # -- asset resolution ------------------------------------------------

    def mesh_path(self, part: str) -> Path:
        return self.asset_base / self.meshes[part]

    def mesh_exists(self, part: str) -> bool:
        return self.mesh_path(part).is_file()

    def missing_assets(self) -> list:
        return [part for part in self.meshes if not self.mesh_exists(part)]

    def to_dict(self) -> dict:
        return {
            "meshes": self.meshes,
            "materials": self.materials,
            "scale": self.scale,
            "collision_simplification": self.collision_simplification,
        }
