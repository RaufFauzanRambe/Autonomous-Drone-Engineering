"""Component catalog model: parts with mass, power and part numbers."""

from __future__ import annotations

import json
from dataclasses import dataclass, field
from pathlib import Path

CATALOG_PATH = Path(__file__).resolve().parent / "component_catalog.json"


@dataclass
class Component:
    id: str
    category: str
    part_number: str
    mass_kg: float
    power_w: float
    quantity: int = 1
    notes: str = ""
    specs: dict = field(default_factory=dict)


class ComponentCatalog:
    """Loadable catalog of vehicle components."""

    def __init__(self, components: list[Component] | None = None) -> None:
        self.components: list[Component] = list(components or [])

    @classmethod
    def from_json(cls, path: str | Path = CATALOG_PATH) -> ComponentCatalog:
        data = json.loads(Path(path).read_text(encoding="utf-8"))
        catalog = cls()
        for entry in data.get("components", []):
            catalog.add(Component(
                id=entry["id"],
                category=entry.get("category", "unknown"),
                part_number=entry.get("part_number", ""),
                mass_kg=float(entry["mass_kg"]),
                power_w=float(entry.get("power_w", 0.0)),
                quantity=int(entry.get("quantity", 1)),
                notes=entry.get("notes", ""),
                specs=entry.get("specs", {}),
            ))
        return catalog

    def add(self, component: Component) -> None:
        self.components.append(component)

    # -- queries ------------------------------------------------------------

    def by_category(self, category: str) -> list[Component]:
        return [c for c in self.components if c.category == category]

    def get(self, component_id: str) -> Component | None:
        for component in self.components:
            if component.id == component_id:
                return component
        return None

    def total_mass_kg(self) -> float:
        return sum(c.mass_kg * c.quantity for c in self.components)

    def total_power_w(self) -> float:
        return sum(c.power_w * c.quantity for c in self.components)

    def __len__(self) -> int:
        return len(self.components)
