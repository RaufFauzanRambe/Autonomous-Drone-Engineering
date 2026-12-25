"""CLI physics sanity checks: free fall, hover stability, energy drift.

Exit code 0 = all checks pass, 1 otherwise.
"""

from __future__ import annotations

import sys
from pathlib import Path

BASE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(BASE / "physics-engine"))
sys.path.insert(0, str(BASE / "rigid-body"))
sys.path.insert(0, str(BASE / "numerical-methods"))
sys.path.insert(0, str(BASE / "environment-physics"))

import numpy as np  # noqa: E402

from physics_model import PhysicsEngine                    # noqa: E402
from rigid_body_model import RigidBodyState                # noqa: E402
from air_density_model import density_kgm3                 # noqa: E402


def check_free_fall(engine: PhysicsEngine) -> bool:
    """Zero thrust, zero drag for 2 s: vertical speed must reach g*t."""
    ideal = PhysicsEngine({"linear_drag_n_per_mps": 0.0})
    state = RigidBodyState(position=np.array([0.0, 0.0, -100.0]))
    dt = 0.002
    for _ in range(int(2.0 / dt)):
        state = ideal.step(state, np.zeros(4), dt)
    expected = ideal.p["gravity_mps2"] * 2.0
    if abs(state.velocity[2] - expected) > 0.01:
        print(f"  FAIL free fall: vz={state.velocity[2]:.4f}, expected {expected:.4f}")
        return False
    print(f"  ok free fall: vz={state.velocity[2]:.3f} m/s "
          f"(expected {expected:.3f})")
    return True


def check_hover_stability(engine: PhysicsEngine) -> bool:
    """Exact hover thrust for 5 s: position drift must stay tiny."""
    state = RigidBodyState(position=np.array([0.0, 0.0, -10.0]))
    omegas = engine.hover_motor_omegas()
    dt = 0.002
    for _ in range(int(5.0 / dt)):
        state = engine.step(state, omegas, dt)
    drift = float(np.linalg.norm(state.position - np.array([0.0, 0.0, -10.0])))
    if drift > 1e-3:
        print(f"  FAIL hover: drift {drift:.6f} m over 5 s")
        return False
    print(f"  ok hover: drift {drift:.2e} m over 5 s")
    return True


def check_energy_drift(engine: PhysicsEngine) -> bool:
    """Drag-free free fall for 10 s: total energy conserved to < 1%."""
    ideal = PhysicsEngine({"linear_drag_n_per_mps": 0.0})
    state = RigidBodyState(position=np.array([0.0, 0.0, -500.0]))
    dt = 0.002
    initial = ideal.total_energy(state)
    for _ in range(int(10.0 / dt)):
        state = ideal.step(state, np.zeros(4), dt)
    final = ideal.total_energy(state)
    relative_drift = abs(final - initial) / abs(initial)
    if relative_drift > 0.01:
        print(f"  FAIL energy: {relative_drift * 100:.4f}% drift over 10 s")
        return False
    print(f"  ok energy: {relative_drift * 100:.5f}% drift over 10 s")
    return True


def check_isa() -> bool:
    """ISA sea-level density must be 1.225 kg/m^3."""
    density = density_kgm3(0.0)
    if abs(density - 1.225) > 0.001:
        print(f"  FAIL ISA: sea-level density {density}")
        return False
    print(f"  ok ISA: sea-level density {density:.4f} kg/m^3, "
          f"rho(1000 m)={density_kgm3(1000.0):.4f}")
    return True


def main() -> int:
    print("physics validation")
    engine = PhysicsEngine()
    results = [
        check_free_fall(engine),
        check_hover_stability(engine),
        check_energy_drift(engine),
        check_isa(),
    ]
    if all(results):
        print("RESULT: PASS")
        return 0
    print("RESULT: FAIL")
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
