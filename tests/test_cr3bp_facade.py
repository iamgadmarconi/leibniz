import numpy as np
import pytest
from hiten import System as HitenSystem

from leibniz.dynamics.cr3bp import (
    cr3bp_mu_for_system,
    cr3bp_state_geometry,
    generate_cr3bp_center_manifold,
    generate_cr3bp_initial_condition,
    generate_cr3bp_libration_points,
    generate_cr3bp_manifold,
    generate_cr3bp_orbit_family,
)


def _earth_moon_hiten_system():
    return HitenSystem.from_mu(cr3bp_mu_for_system("earth_moon"))


def _hiten_initial_condition(req):
    point = _earth_moon_hiten_system().get_libration_point(req["libration_point"])
    family = req["family"]
    if family == "halo":
        orbit = point.create_orbit("halo", amplitude_z=req["amplitude_z"], zenith=req.get("zenith", "northern"))
        orbit.correct()
    elif family == "lyapunov":
        orbit = point.create_orbit("lyapunov", amplitude_x=req["amplitude_x"])
        orbit.correct()
    elif family == "vertical":
        orbit = point.create_orbit("vertical", amplitude_z=req["amplitude_z"])
        orbit.correct()
    elif family == "lissajous":
        orbit = point.create_orbit(
            "lissajous",
            amplitude_y=req["amplitude_y"],
            amplitude_z=req["amplitude_z"],
            phi=req.get("phi", 0.0),
            psi=req.get("psi", 0.0),
        )
    else:
        raise AssertionError(f"unexpected family {family}")
    return orbit


def test_libration_points_include_all_five_points():
    out = generate_cr3bp_libration_points({"system": "earth_moon"})
    hiten = _earth_moon_hiten_system()
    assert out["system"] == "earth_moon"
    assert len(out["points"]) == 5
    assert [point["id"] for point in out["points"]] == ["L1", "L2", "L3", "L4", "L5"]
    for idx, point in enumerate(out["points"], start=1):
        ref = hiten.get_libration_point(idx)
        np.testing.assert_allclose(point["position_rot_nd"], ref.position, rtol=0.0, atol=1e-10)
        assert point["jacobi"] == pytest.approx(float(ref.jacobi), abs=1e-10)

@pytest.mark.parametrize(
    "case",
    [
        {"system": "earth_moon", "family": "lyapunov", "libration_point": 1, "amplitude_x": 0.01},
        {"system": "earth_moon", "family": "halo", "libration_point": 1, "amplitude_z": 0.01, "zenith": "northern"},
        {"system": "earth_moon", "family": "vertical", "libration_point": 1, "amplitude_z": 0.01},
        {
            "system": "earth_moon",
            "family": "lissajous",
            "libration_point": 1,
            "amplitude_y": 0.01,
            "amplitude_z": 0.01,
            "phi": 0.0,
            "psi": 0.0,
        },
    ],
)
def test_initial_condition_matches_hiten(case):
    native = generate_cr3bp_initial_condition(case)
    ref = _hiten_initial_condition(case)
    assert native["family"] == case["family"]
    assert native["libration_point"] == case["libration_point"]
    assert len(native["initial_state"]) == 6
    np.testing.assert_allclose(native["initial_state"], ref.initial_state, rtol=0.0, atol=1e-8)
    expected_period = getattr(ref, "period", None)
    if expected_period is None:
        assert native["period_nd"] is None
    else:
        assert native["period_nd"] == pytest.approx(float(expected_period), abs=1e-8)
    assert native["jacobi"] == pytest.approx(float(ref.jacobi), abs=1e-8)


def test_center_manifold_seed_and_state_geometry_are_available():
    manifold = generate_cr3bp_center_manifold(
        {"system": "earth_moon", "libration_point": 1, "degree": 4}
    )
    seed = manifold["seed_state"]
    geometry = cr3bp_state_geometry("earth_moon", seed)
    assert len(seed) == 6
    assert geometry["r1"] > 0.0
    assert geometry["r2"] > 0.0


def test_native_halo_family_and_manifold_paths_run():
    family = generate_cr3bp_orbit_family(
        {
            "system": "earth_moon",
            "family": "halo",
            "libration_point": 1,
            "amplitude_z": 0.01,
            "max_members": 3,
            "propagation_steps": 200,
        }
    )
    manifold = generate_cr3bp_manifold(
        {
            "system": "earth_moon",
            "family": "halo",
            "libration_point": 1,
            "amplitude_z": 0.01,
            "propagation_steps": 200,
        }
    )
    assert family["accepted_count"] >= 1
    assert family["trajectories"]
    assert manifold["trajectories"]
