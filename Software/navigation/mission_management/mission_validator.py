"""Mission file validation against mission_schema.json.

Uses ``jsonschema`` when available; otherwise falls back to structural
checks that mirror the schema. Either way the semantic checks (geofence
containment, ordering, battery feasibility) always run.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from pathlib import Path

SCHEMA_PATH = Path(__file__).resolve().parent / "mission_schema.json"

ACTIONS = {"fly", "takeoff", "land", "loiter", "photo", "scan"}


@dataclass
class ValidationIssue:
    level: str          # "error" or "warning"
    message: str


@dataclass
class MissionValidation:
    ok: bool = True
    errors: list = field(default_factory=list)
    warnings: list = field(default_factory=list)

    def error(self, message: str) -> None:
        self.errors.append(ValidationIssue("error", message))
        self.ok = False

    def warning(self, message: str) -> None:
        self.warnings.append(ValidationIssue("warning", message))


def great_circle_distance_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    """Haversine distance between two LLA points [m]."""
    phi1, phi2 = math.radians(lat1), math.radians(lat2)
    dphi = math.radians(lat2 - lat1)
    dlambda = math.radians(lon2 - lon1)
    a = math.sin(dphi / 2) ** 2 + math.cos(phi1) * math.cos(phi2) * math.sin(dlambda / 2) ** 2
    return 2.0 * 6371000.0 * math.asin(math.sqrt(a))


class MissionValidator:
    """Structural + semantic validation of a mission document."""

    def __init__(self) -> None:
        self.schema = json.loads(SCHEMA_PATH.read_text(encoding="utf-8"))
        self._use_jsonschema = False
        try:
            import jsonschema  # type: ignore
            self._jsonschema = jsonschema
            self._use_jsonschema = True
        except ImportError:
            pass

    # -- public API -----------------------------------------------------------

    def validate(self, mission: dict) -> MissionValidation:
        result = MissionValidation()
        self._validate_structure(mission, result)
        if not result.ok:
            return result
        self._validate_semantics(mission, result)
        return result

    def validate_file(self, path: str | Path) -> MissionValidation:
        try:
            mission = json.loads(Path(path).read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError) as exc:
            result = MissionValidation()
            result.error(f"cannot read mission file: {exc}")
            return result
        return self.validate(mission)

    # -- checks ------------------------------------------------------------------

    def _validate_structure(self, mission: dict, result: MissionValidation) -> None:
        if self._use_jsonschema:
            try:
                self._jsonschema.validate(mission, self.schema)
            except self._jsonschema.ValidationError as exc:
                result.error(f"schema: {exc.message}")
            return
        # Manual fallback mirroring the schema.
        for key in ("mission_id", "home", "waypoints"):
            if key not in mission:
                result.error(f"missing required field '{key}'")
        if result.ok is False:
            return
        home = mission["home"]
        for key in ("latitude_deg", "longitude_deg", "altitude_msl_m"):
            if key not in home or not isinstance(home[key], (int, float)):
                result.error(f"home.{key} must be a number")
        if not isinstance(mission["waypoints"], list) or not mission["waypoints"]:
            result.error("waypoints must be a non-empty list")
            return
        for i, wp in enumerate(mission["waypoints"]):
            for key in ("index", "latitude_deg", "longitude_deg", "altitude_msl_m"):
                if key not in wp:
                    result.error(f"waypoint {i}: missing '{key}'")
            if "action" in wp and wp["action"] not in ACTIONS:
                result.error(f"waypoint {i}: unknown action '{wp['action']}'")

    def _validate_semantics(self, mission: dict, result: MissionValidation) -> None:
        home = mission["home"]
        waypoints = mission["waypoints"]

        # Indexing and ordering.
        indices = [wp.get("index", -1) for wp in waypoints]
        if indices != sorted(indices):
            result.warning("waypoint indices are not monotonically increasing")
        if len(set(indices)) != len(indices):
            result.error("duplicate waypoint indices")

        # Geofence containment.
        fence = mission.get("geofence_m")
        if fence:
            max_radius = fence.get("max_radius_m", float("inf"))
            min_alt = fence.get("min_altitude_msl_m", -float("inf"))
            max_alt = fence.get("max_altitude_msl_m", float("inf"))
            for i, wp in enumerate(waypoints):
                radius = great_circle_distance_m(
                    home["latitude_deg"], home["longitude_deg"],
                    wp["latitude_deg"], wp["longitude_deg"])
                if radius > max_radius:
                    result.error(f"waypoint {i} is {radius:.0f} m from home, "
                                 f"geofence allows {max_radius:.0f} m")
                if not (min_alt <= wp["altitude_msl_m"] <= max_alt):
                    result.error(f"waypoint {i} altitude "
                                 f"{wp['altitude_msl_m']:.0f} m outside geofence band")

        # Battery feasibility.
        speed = mission.get("cruise_speed_mps", 8.0)
        endurance_s = mission.get("endurance_min", 8.0) * 60.0
        distance = great_circle_distance_m(
            home["latitude_deg"], home["longitude_deg"],
            waypoints[0]["latitude_deg"], waypoints[0]["longitude_deg"])
        for prev, cur in zip(waypoints, waypoints[1:]):
            distance += great_circle_distance_m(
                prev["latitude_deg"], prev["longitude_deg"],
                cur["latitude_deg"], cur["longitude_deg"])
        if speed > 0 and distance / speed > endurance_s:
            result.error(f"mission needs {distance / speed / 60:.1f} min at "
                         f"{speed:.1f} m/s, endurance is {endurance_s / 60:.1f} min")


def main() -> int:
    import argparse

    parser = argparse.ArgumentParser(description="Validate an ADE mission file")
    parser.add_argument("mission", help="path to mission JSON")
    args = parser.parse_args()

    validation = MissionValidator().validate_file(args.mission)
    for issue in validation.errors:
        print(f"ERROR: {issue.message}")
    for issue in validation.warnings:
        print(f"warning: {issue.message}")
    print("mission:", "VALID" if validation.ok else "INVALID")
    return 0 if validation.ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
