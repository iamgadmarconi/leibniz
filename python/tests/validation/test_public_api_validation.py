"""GMAT/Orekit-style validation checks through the public Python API."""

import math

import numpy as np
import pytest

from leibniz.api.dynamics.cr3bp import CR3BP
from leibniz.api.dynamics.elements import KeplerianElements, to_cartesian, to_keplerian
from leibniz.api.mission.scenario import Scenario
from leibniz.api.mission.simulation import IntegratorConfig, run_simulation
from leibniz.api.mission.spacecraft import Spacecraft, SpacecraftState
from leibniz.api.runtime.context import Context


pytestmark = pytest.mark.validation


def _ctx() -> Context:
    return Context()


def _earth_two_body_scenario() -> Scenario:
    return (
        Scenario(epoch=0.0).add_body("earth", central=True).set_two_body(body="earth")
    )


def _harmonic_oscillator_payload() -> tuple[list[list[list[float]]], list[list[int]]]:
    return (
        [
            [[0.0], [1.0, 0.0, 0.0, 0.0, 0.0, 0.0]],
            [[0.0], [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]],
            [[0.0], [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]],
            [[0.0], [0.0, 0.0, 0.0, 1.0, 0.0, 0.0]],
            [[0.0], [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]],
            [[0.0], [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]],
        ],
        [[0], [0, 1, 64, 4096, 262144, 16777216]],
    )


def _angle_delta_deg(actual: float, expected: float) -> float:
    return (actual - expected + 180.0) % 360.0 - 180.0


def test_orekit_style_two_body_one_period_closure_through_public_api():
    ctx = _ctx()
    earth = ctx.bodies().get("earth")
    radius_km = earth.radius_km + 400.0
    speed_km_s = math.sqrt(earth.mu / radius_km)
    period_s = 2.0 * math.pi * math.sqrt(radius_km**3 / earth.mu)
    state = SpacecraftState.translational(
        [radius_km, 0.0, 0.0, 0.0, speed_km_s, 0.0],
        frame="J2000",
        epoch=0.0,
    )

    result = run_simulation(
        _earth_two_body_scenario(),
        [(Spacecraft("validation-sat", mass_kg=500.0), state)],
        time_span=(0.0, period_s),
        num_points=240,
        ctx=ctx,
        config=IntegratorConfig(
            method="dop853", rtol=1.0e-12, atol=1.0e-12, max_step=120.0
        ),
    )["validation-sat"]

    states = np.asarray(result.trajectory.states)
    position_error = np.linalg.norm(states[-1, :3] - states[0, :3])
    velocity_error = np.linalg.norm(states[-1, 3:6] - states[0, 3:6])
    assert position_error < 1.0e-3
    assert velocity_error < 1.0e-6


def test_hamiltonian_oscillator_public_api_closed_form_matches_solution():
    jac_h, clmo = _harmonic_oscillator_payload()
    scenario = Scenario(frame="CANONICAL").set_hamiltonian(jac_h, clmo)
    state = SpacecraftState.hamiltonian(
        [1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        frame="CANONICAL",
        time_value=0.0,
        time_tag="relative_seconds",
    )

    result = run_simulation(
        scenario,
        [(Spacecraft("canonical-sat", mass_kg=500.0), state)],
        time_span=(0.0, math.pi / 2.0),
        num_points=80,
        ctx=_ctx(),
        config=IntegratorConfig(
            method="dop853", rtol=1.0e-12, atol=1.0e-12, max_step=0.1
        ),
    )["canonical-sat"]

    final = result.trajectory.state_at(math.pi / 2.0)
    assert final.q[0] == pytest.approx(0.0, abs=1.0e-10)
    assert final.p[0] == pytest.approx(-1.0, abs=1.0e-10)


def test_keplerian_cartesian_round_trip_matches_classical_elements():
    ctx = _ctx()
    earth = ctx.bodies().get("earth")
    elements = KeplerianElements(
        a=12_000.0,
        e=0.35,
        i_deg=56.0,
        raan_deg=120.0,
        aop_deg=87.0,
        ta_deg=45.0,
    )

    cartesian = to_cartesian(elements, earth.mu)
    actual = to_keplerian(cartesian, earth.mu)

    assert actual.a == pytest.approx(elements.a, rel=0.0, abs=1.0e-8)
    assert actual.e == pytest.approx(elements.e, rel=0.0, abs=1.0e-12)
    assert _angle_delta_deg(actual.i_deg, elements.i_deg) == pytest.approx(
        0.0, abs=1.0e-10
    )
    assert _angle_delta_deg(actual.raan_deg, elements.raan_deg) == pytest.approx(
        0.0, abs=1.0e-10
    )
    assert _angle_delta_deg(actual.aop_deg, elements.aop_deg) == pytest.approx(
        0.0, abs=1.0e-10
    )
    assert _angle_delta_deg(actual.ta_deg, elements.ta_deg) == pytest.approx(
        0.0, abs=1.0e-10
    )


def test_cr3bp_triangular_libration_geometry_earth_moon_points():
    model = CR3BP("earth_moon")
    mu = model.mu
    points = {point.index: point for point in model.libration_points()}

    np.testing.assert_allclose(
        points[4].position_rot_nd,
        [0.5 - mu, math.sqrt(3.0) / 2.0, 0.0],
        atol=1.0e-12,
        rtol=0.0,
    )
    np.testing.assert_allclose(
        points[5].position_rot_nd,
        [0.5 - mu, -math.sqrt(3.0) / 2.0, 0.0],
        atol=1.0e-12,
        rtol=0.0,
    )
