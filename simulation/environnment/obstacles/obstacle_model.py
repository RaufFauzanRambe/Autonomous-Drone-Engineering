"""Axis-aligned obstacle field with AABB collision queries."""

from __future__ import annotations

import json
from dataclasses import dataclass, field
from pathlib import Path

CATALOG_PATH = Path(__file__).resolve().parent / "obstacle_catalog.json"


@dataclass
class Obstacle:
    """One axis-aligned box obstacle (NED coordinates).

    ``position_m`` is the box centre; ``half_extents_m`` its half sizes.
    Vertical extent grows downward from the top by convention: an
    obstacle with centre z = -h and half extent h sits on the ground.
    """

    id: str
    kind: str
    position_m: list[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])
    half_extents_m: list[float] = field(default_factory=lambda: [0.5, 0.5, 0.5])
    rotation_yaw_rad: float = 0.0

    def contains(self, point, margin_m: float = 0.0) -> bool:
        """AABB containment test with an optional safety margin."""
        for axis, value in enumerate(point):
            half = self.half_extents_m[axis] + margin_m
            if abs(value - self.position_m[axis]) > half:
                return False
        return True

    def aabb(self) -> tuple[list[float], list[float]]:
        lo = [self.position_m[i] - self.half_extents_m[i] for i in range(3)]
        hi = [self.position_m[i] + self.half_extents_m[i] for i in range(3)]
        return lo, hi


class ObstacleField:
    """Collection of obstacles with collision and proximity queries."""

    def __init__(self, obstacles: list[Obstacle] | None = None) -> None:
        self.obstacles: list[Obstacle] = list(obstacles or [])

    # -- construction ------------------------------------------------------

    @classmethod
    def from_list(cls, entries: list[dict]) -> ObstacleField:
        obstacle_field = cls()
        for entry in entries or []:
            obstacle_field.add(Obstacle(
                id=str(entry["id"]),
                kind=entry.get("kind", "unknown"),
                position_m=[float(v) for v in entry["position_m"]],
                half_extents_m=[float(v) for v in entry["half_extents_m"]],
                rotation_yaw_rad=float(entry.get("rotation_yaw_rad", 0.0)),
            ))
        return obstacle_field

    @classmethod
    def from_catalog(cls, path: str | Path = CATALOG_PATH) -> ObstacleField:
        data = json.loads(Path(path).read_text(encoding="utf-8"))
        return cls.from_list(data.get("obstacles", []))

    @classmethod
    def from_world(cls, world_config: dict) -> ObstacleField:
        return cls.from_list(world_config.get("obstacles", []))

    def add(self, obstacle: Obstacle) -> None:
        self.obstacles.append(obstacle)

    # -- queries ------------------------------------------------------------

    def collide(self, point, margin_m: float = 0.0) -> Obstacle | None:
        """First obstacle containing the point (with margin), if any."""
        for obstacle in self.obstacles:
            if obstacle.contains(point, margin_m):
                return obstacle
        return None

    def nearest(self, point) -> tuple[Obstacle | None, float]:
        """Nearest obstacle by AABB surface distance (0 when inside)."""
        best, best_distance = None, float("inf")
        for obstacle in self.obstacles:
            if obstacle.contains(point):
                return obstacle, 0.0
            distance = sum(
                max(abs(point[i] - obstacle.position_m[i]) - obstacle.half_extents_m[i], 0.0)
                ** 2 for i in range(3)) ** 0.5
            if distance < best_distance:
                best, best_distance = obstacle, distance
        return best, (best_distance if best is not None else float("inf"))

    def __len__(self) -> int:
        return len(self.obstacles)
