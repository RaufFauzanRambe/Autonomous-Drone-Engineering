"""2.5D occupancy grid model for low-altitude navigation.

Grid convention: cell (0,0) is the south-west (minimum north/east) corner
of the map; indices grow north and east. Height data is optional per cell.
"""

from __future__ import annotations

import json
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np


@dataclass
class MapOrigin:
    latitude_deg: float
    longitude_deg: float
    altitude_m: float


class OccupancyGrid:
    """Occupancy grid with world<->grid transforms, inflation and I/O."""

    FREE = 0
    OCCUPIED = 100
    UNKNOWN = -1

    def __init__(self, origin: MapOrigin, resolution_m: float,
                 cells_north: int, cells_east: int) -> None:
        if resolution_m <= 0:
            raise ValueError("resolution_m must be positive")
        if cells_north <= 0 or cells_east <= 0:
            raise ValueError("grid dimensions must be positive")
        self.origin = origin
        self.resolution_m = float(resolution_m)
        self.cells_north = int(cells_north)
        self.cells_east = int(cells_east)
        self.data = np.full((self.cells_north, self.cells_east), self.UNKNOWN,
                            dtype=np.int8)

    # -- indexing ---------------------------------------------------------

    def world_to_grid(self, north_m: float, east_m: float) -> tuple[int, int]:
        """NED north/east metres -> (row, col) cell index."""
        row = int(np.floor(north_m / self.resolution_m + 1e-9))
        col = int(np.floor(east_m / self.resolution_m + 1e-9))
        return row, col

    def grid_to_world(self, row: int, col: int) -> tuple[float, float]:
        """Cell centre in NED north/east metres."""
        return (row + 0.5) * self.resolution_m, (col + 0.5) * self.resolution_m

    def in_bounds(self, row: int, col: int) -> bool:
        return 0 <= row < self.cells_north and 0 <= col < self.cells_east

    def at(self, north_m: float, east_m: float) -> int:
        row, col = self.world_to_grid(north_m, east_m)
        if not self.in_bounds(row, col):
            return self.OCCUPIED   # outside map = occupied (conservative)
        return int(self.data[row, col])

    def set(self, north_m: float, east_m: float, value: int) -> None:
        row, col = self.world_to_grid(north_m, east_m)
        if self.in_bounds(row, col):
            self.data[row, col] = np.int8(value)

    # -- operations ---------------------------------------------------------

    def inflate(self, radius_m: float) -> OccupancyGrid:
        """Dilate occupied cells by radius (safety margin around obstacles)."""
        radius_cells = int(radius_m / self.resolution_m)
        result = OccupancyGrid(self.origin, self.resolution_m,
                               self.cells_north, self.cells_east)
        result.data = self.data.copy()
        if radius_cells <= 0:
            return result
        occupied = (self.data == self.OCCUPIED)
        for dr in range(-radius_cells, radius_cells + 1):
            for dc in range(-radius_cells, radius_cells + 1):
                if dr * dr + dc * dc > radius_cells * radius_cells:
                    continue
                shifted = np.roll(np.roll(occupied, dr, axis=0), dc, axis=1)
                result.data = np.where(shifted, np.int8(self.OCCUPIED), result.data)
        return result

    def occupancy_ratio(self) -> float:
        known = self.data != self.UNKNOWN
        if known.sum() == 0:
            return 0.0
        return float((self.data == self.OCCUPIED).sum() / known.sum())

    # -- I/O -----------------------------------------------------------------

    def to_dict(self) -> dict:
        return {
            "origin": {
                "latitude_deg": self.origin.latitude_deg,
                "longitude_deg": self.origin.longitude_deg,
                "altitude_m": self.origin.altitude_m,
            },
            "resolution_m": self.resolution_m,
            "cells": {"north": self.cells_north, "east": self.cells_east},
            "data": self.data.tolist(),
        }

    def save(self, path: str | Path) -> None:
        Path(path).write_text(json.dumps(self.to_dict()), encoding="utf-8")

    @classmethod
    def from_dict(cls, data: dict) -> OccupancyGrid:
        origin = MapOrigin(**data["origin"])
        grid = cls(origin, data["resolution_m"], data["cells"]["north"],
                   data["cells"]["east"])
        grid.data = np.asarray(data["data"], dtype=np.int8).reshape(
            grid.cells_north, grid.cells_east)
        return grid

    @classmethod
    def load(cls, path: str | Path) -> OccupancyGrid:
        return cls.from_dict(json.loads(Path(path).read_text(encoding="utf-8")))
