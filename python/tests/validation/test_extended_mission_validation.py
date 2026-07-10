"""Extended GMAT/Orekit-style mission validation coverage."""

from __future__ import annotations

import math

import numpy as np
import pytest

from leibniz.api.analysis.coverage import CoverageAnalyzer
from leibniz.api.dynamics.elements import (
    CartesianElements,
    KeplerianElements,
    to_cartesian,
    to_keplerian,
)
from leibniz.api.environment.frames import Frames
from leibniz.api.mission.ground_stations import GroundStation
from leibniz.api.mission.planner import Planner
from leibniz.api.mission.scenario import Scenario
from leibniz.api.mission.simulation import IntegratorConfig, run_simulation
from leibniz.api.mission.spacecraft import Spacecraft, SpacecraftState
from leibniz.api.runtime.context import Context


pytestmark = pytest.mark.validation


def _ctx() -> Context:
    return Context.analytic()


def _earth(ctx: Context):
    return ctx.bodies().get("earth")


def _earth_two_body(epoch: float = 0.0) -> Scenario:
    return (
        Scenario(epoch=epoch).add_body("earth", central=True).set_two_body(body="earth")
    )


def _state_from_elements(ctx: Context, elements: KeplerianElements) -> list[float]:
    return to_cartesian(elements, _earth(ctx).mu).to_list()


def _spacecraft(**kwargs) -> Spacecraft:
    return Spacecraft("validation-sat", **kwargs)


def _propagate_final_state(
    scenario: Scenario,
    state_vector: list[float],
    *,
    ctx: Context,
    span_s: float,
    spacecraft: Spacecraft | None = None,
    num_points: int = 80,
    max_step: float = 120.0,
):
    sc = spacecraft or _spacecraft()
    result = run_simulation(
        scenario,
        [(sc, SpacecraftState.translational(state_vector, frame="J2000", epoch=0.0))],
        time_span=(0.0, span_s),
        num_points=num_points,
        ctx=ctx,
        config=IntegratorConfig(
            method="dop853", rtol=1.0e-10, atol=1.0e-10, max_step=max_step
        ),
    )[sc.name]
    return np.asarray(result.trajectory.states, dtype=np.float64)[-1, :6], result


def _specific_energy(state: np.ndarray, mu: float) -> float:
    radius = np.linalg.norm(state[:3])
    speed = np.linalg.norm(state[3:6])
    return float(0.5 * speed * speed - mu / radius)


def _angle_delta_deg(actual: float, expected: float) -> float:
    return float((actual - expected + 180.0) % 360.0 - 180.0)


def test_j2_zonal_gravity_raan_regression_matches_secular_sign_and_scale():
    ctx = Context.spice()
    earth = _earth(ctx)
    elements = KeplerianElements(
        a=7_000.0,
        e=0.001,
        i_deg=63.4,
        raan_deg=40.0,
        aop_deg=20.0,
        ta_deg=10.0,
    )
    state = _state_from_elements(ctx, elements)

    two_body_final, _ = _propagate_final_state(
        _earth_two_body(),
        state,
        ctx=ctx,
        span_s=86_400.0,
        num_points=240,
    )
    j2_final, _ = _propagate_final_state(
        _earth_two_body().add_gravity("earth", degree=2),
        state,
        ctx=ctx,
        span_s=86_400.0,
        num_points=240,
    )

    two_body_elements = to_keplerian(
        CartesianElements.from_list(two_body_final.tolist()), earth.mu
    )
    j2_elements = to_keplerian(CartesianElements.from_list(j2_final.tolist()), earth.mu)
    two_body_raan_delta = _angle_delta_deg(
        two_body_elements.raan_deg, elements.raan_deg
    )
    j2_raan_delta = _angle_delta_deg(j2_elements.raan_deg, elements.raan_deg)

    p = elements.a * (1.0 - elements.e * elements.e)
    mean_motion = math.sqrt(earth.mu / elements.a**3)
    expected_raan_deg_per_day = math.degrees(
        -1.5
        * mean_motion
        * earth.j2
        * (earth.radius_km / p) ** 2
        * math.cos(math.radians(elements.i_deg))
        * 86_400.0
    )

    assert abs(two_body_raan_delta) < 1.0e-6
    assert j2_raan_delta < -1.0
    assert j2_raan_delta == pytest.approx(expected_raan_deg_per_day, abs=0.7)


def test_degree_four_zonal_gravity_short_arc_differs_from_j2_only_case():
    ctx = Context.spice()
    state = _state_from_elements(
        ctx,
        KeplerianElements(
            a=7_000.0,
            e=0.01,
            i_deg=50.0,
            raan_deg=20.0,
            aop_deg=30.0,
            ta_deg=40.0,
        ),
    )

    j2_final, _ = _propagate_final_state(
        _earth_two_body().add_gravity("earth", degree=2),
        state,
        ctx=ctx,
        span_s=3_600.0,
        num_points=40,
    )
    degree_four_final, _ = _propagate_final_state(
        _earth_two_body().add_gravity("earth", degree=4),
        state,
        ctx=ctx,
        span_s=3_600.0,
        num_points=40,
    )

    position_delta_km = np.linalg.norm(degree_four_final[:3] - j2_final[:3])
    velocity_delta_km_s = np.linalg.norm(degree_four_final[3:6] - j2_final[3:6])
    assert 1.0e-3 < position_delta_km < 1.0
    assert 1.0e-7 < velocity_delta_km_s < 1.0e-3


def test_srp_conical_eclipse_shadow_suppression():
    ctx = Context.spice()
    earth = _earth(ctx)
    sun = ctx.bodies().get("sun")
    sun_state = np.asarray(
        sun.state_at(0.0, earth, ctx.native, "J2000")[:3], dtype=np.float64
    )
    sun_direction = sun_state / np.linalg.norm(sun_state)
    transverse = np.cross([0.0, 0.0, 1.0], sun_direction)
    transverse = transverse / np.linalg.norm(transverse)

    radius_km = earth.radius_km + 700.0
    speed_km_s = math.sqrt(earth.mu / radius_km)
    sunlight_state = [*(sun_direction * radius_km), *(transverse * speed_km_s)]
    shadow_state = [*(-sun_direction * radius_km), *(transverse * speed_km_s)]
    sailcraft = _spacecraft(mass_kg=1.0, area_m2=1_000.0, cr=2.0)
    two_body = _earth_two_body()
    srp = _earth_two_body().add_srp("earth", eclipse="conical")

    sunlight_two_body, _ = _propagate_final_state(
        two_body,
        sunlight_state,
        ctx=ctx,
        span_s=1_200.0,
        spacecraft=sailcraft,
        max_step=60.0,
    )
    sunlight_srp, _ = _propagate_final_state(
        srp,
        sunlight_state,
        ctx=ctx,
        span_s=1_200.0,
        spacecraft=sailcraft,
        max_step=60.0,
    )
    shadow_two_body, _ = _propagate_final_state(
        two_body,
        shadow_state,
        ctx=ctx,
        span_s=1_200.0,
        spacecraft=sailcraft,
        max_step=60.0,
    )
    shadow_srp, _ = _propagate_final_state(
        srp, shadow_state, ctx=ctx, span_s=1_200.0, spacecraft=sailcraft, max_step=60.0
    )

    sunlight_position_delta = np.linalg.norm(sunlight_srp[:3] - sunlight_two_body[:3])
    shadow_position_delta = np.linalg.norm(shadow_srp[:3] - shadow_two_body[:3])
    assert sunlight_position_delta > 1.0e-6
    assert shadow_position_delta < sunlight_position_delta / 10.0


def test_exponential_drag_low_orbit_energy_decay_exceeds_two_body_case():
    ctx = Context.spice()
    earth = _earth(ctx)
    radius_km = earth.radius_km + 200.0
    state = [radius_km, 0.0, 0.0, 0.0, math.sqrt(earth.mu / radius_km), 0.0]
    high_area_spacecraft = _spacecraft(mass_kg=100.0, area_m2=100.0, cd=2.5)

    two_body_final, _ = _propagate_final_state(
        _earth_two_body(),
        state,
        ctx=ctx,
        span_s=600.0,
        spacecraft=high_area_spacecraft,
        max_step=30.0,
    )
    drag_final, _ = _propagate_final_state(
        _earth_two_body().add_drag("earth", atmosphere="exponential"),
        state,
        ctx=ctx,
        span_s=600.0,
        spacecraft=high_area_spacecraft,
        max_step=30.0,
    )

    assert (
        _specific_energy(drag_final, earth.mu)
        < _specific_energy(two_body_final, earth.mu) - 1.0e-3
    )


def test_nbody_third_body_moon_sun_perturbation_departs_from_earth_only_case():
    ctx = Context.spice()
    earth = _earth(ctx)
    radius_km = earth.radius_km + 700.0
    state = [radius_km, 0.0, 0.0, 0.0, math.sqrt(earth.mu / radius_km), 0.0]

    two_body_final, _ = _propagate_final_state(
        _earth_two_body(),
        state,
        ctx=ctx,
        span_s=21_600.0,
        num_points=120,
    )
    earth_only_nbody_final, _ = _propagate_final_state(
        Scenario(epoch=0.0).add_body("earth", central=True).set_nbody(),
        state,
        ctx=ctx,
        span_s=21_600.0,
        num_points=120,
    )
    moon_sun_nbody_final, _ = _propagate_final_state(
        Scenario(epoch=0.0)
        .add_body("earth", central=True)
        .add_body("moon")
        .add_body("sun")
        .set_nbody(),
        state,
        ctx=ctx,
        span_s=21_600.0,
        num_points=120,
    )

    np.testing.assert_allclose(
        earth_only_nbody_final, two_body_final, rtol=0.0, atol=1.0e-12
    )
    assert np.linalg.norm(moon_sun_nbody_final[:3] - two_body_final[:3]) > 1.0e-3


def test_spice_time_utc_round_trip_preserves_epoch_string():
    ctx = Context.spice()

    j2000_et = ctx.native.epoch_to_et("2000-01-01T12:00:00")
    utc_et = ctx.native.epoch_to_et("2026-05-15T00:00:00")

    assert j2000_et == pytest.approx(64.183927, abs=1.0e-3)
    assert ctx.native.et_to_utc(utc_et).startswith("2026-05-15T00:00:00.000")


def test_lvlh_basis_orthonormal_public_api_tracks_radial_axis():
    ctx = _ctx()
    earth = _earth(ctx)
    radius_km = earth.radius_km + 500.0
    state = [radius_km, 0.0, 0.0, 0.0, math.sqrt(earth.mu / radius_km), 0.0]
    _, result = _propagate_final_state(
        _earth_two_body(),
        state,
        ctx=ctx,
        span_s=60.0,
        num_points=3,
    )

    basis = np.asarray(
        Frames("earth").lvlh_basis(result.trajectory).basis, dtype=np.float64
    )
    positions = np.asarray(result.trajectory.positions, dtype=np.float64)

    for idx, matrix in enumerate(basis):
        np.testing.assert_allclose(matrix @ matrix.T, np.eye(3), rtol=0.0, atol=1.0e-12)
        radial = positions[idx] / np.linalg.norm(positions[idx])
        np.testing.assert_allclose(matrix[0], radial, rtol=0.0, atol=1.0e-12)


def test_impulsive_maneuver_epoch_delta_v_changes_along_track_state():
    ctx = _ctx()
    earth = _earth(ctx)
    radius_km = earth.radius_km + 500.0
    state = [radius_km, 0.0, 0.0, 0.0, math.sqrt(earth.mu / radius_km), 0.0]
    scenario = _earth_two_body()
    burn_plan = (
        Planner()
        .add_impulsive_burn(0.01, 0.0, 0.0, frame="vnb", epoch=0.0)
        .maneuver_plan
    )

    unburned, _ = _propagate_final_state(
        scenario,
        state,
        ctx=ctx,
        span_s=10.0,
        num_points=2,
        max_step=60.0,
    )
    burned_result = run_simulation(
        scenario,
        [
            (
                _spacecraft(),
                SpacecraftState.translational(state, frame="J2000", epoch=0.0),
            )
        ],
        time_span=(0.0, 10.0),
        num_points=2,
        ctx=ctx,
        config=IntegratorConfig(
            method="dop853", rtol=1.0e-10, atol=1.0e-10, max_step=60.0
        ),
        maneuver_plans={"validation-sat": burn_plan},
    )["validation-sat"]
    burned = np.asarray(burned_result.trajectory.states, dtype=np.float64)[-1, :6]

    assert burned_result.maneuver_report.executed_delta_v_mps == pytest.approx(
        10.0, abs=1.0e-12
    )
    assert burned[4] - unburned[4] == pytest.approx(0.01, abs=1.0e-5)
    assert burned[1] - unburned[1] == pytest.approx(0.1, abs=1.0e-3)


def test_access_elevation_geometry_raw_matches_spherical_horizon_cases():
    body_radius_km = 6_378.137
    station = GroundStation(
        name="equator-zero",
        lat_deg=0.0,
        lon_deg=0.0,
        min_elevation_deg=0.0,
        body_radius_km=body_radius_km,
    )
    positions = np.asarray(
        [
            [body_radius_km + 500.0, 0.0, 0.0],
            [0.0, body_radius_km + 500.0, 0.0],
            [-(body_radius_km + 500.0), 0.0, 0.0],
        ],
        dtype=np.float64,
    )

    elevations = CoverageAnalyzer(body_radius_km=body_radius_km).elevation_series_raw(
        positions,
        station,
    )

    assert elevations[0] == pytest.approx(90.0, abs=1.0e-12)
    assert elevations[1] < 0.0
    assert elevations[2] == pytest.approx(-90.0, abs=1.0e-12)
