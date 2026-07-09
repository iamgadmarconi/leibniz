"""Frame-consistency discriminator for third-body (n-body) dynamics.

Regression test for the ECLIPJ2000-vs-J2000 frame confusion: the engine
propagates states in the scenario frame (J2000 for mission scenarios) but
historically sampled third-body ephemerides in ECLIPJ2000, tilting every
third-body acceleration by the 23.44 deg obliquity.

The discriminator: propagate a 48 h Earth-centered GEO arc twice through
leibniz (n-body earth+moon vs pure two-body earth) and form the lunar-effect
vector ``delta(t) = r_nbody(t) - r_twobody(t)``. Compare it against an
independent RK4 reference whose only external input is the SPICE moon table:

* sampled in **J2000** (correct, matches the propagated J2000 state), and
* sampled in **ECLIPJ2000 but treated as J2000** (the historical bug).

A frame-consistent engine must track the J2000 reference closely and sit far
from the mislabeled-ecliptic reference. Before the fix, leibniz's
lunar-effect vector was ~120 deg away from the correct J2000 physics and
~22 deg from the ecliptic-mislabel reference.
"""

from __future__ import annotations

import math

import numpy as np

import leibniz._native as _native
from leibniz.api.mission.scenario import Scenario
from leibniz.api.mission.simulation import Simulation
from leibniz.api.mission.spacecraft import Spacecraft, SpacecraftState
from leibniz.api.runtime.context import Context

# A realistic absolute mission epoch (TDB seconds past J2000, ~2026),
# comfortably inside de440s coverage.
ET0 = 8.35e8
DURATION_S = 48.0 * 3600.0
# GEO radius (km).
R_GEO = 42164.0
# RK4 reference step (s). GEO dynamics at 60 s steps integrate far below the
# tolerances asserted here.
DT_S = 60.0
N_STEPS = int(DURATION_S / DT_S)


def _geo_state(mu_earth: float, *, epoch: float) -> SpacecraftState:
    speed = math.sqrt(mu_earth / R_GEO)
    return SpacecraftState.translational(
        [R_GEO, 0.0, 0.0, 0.0, speed, 0.0],
        frame="J2000",
        epoch=epoch,
    )


def _run_leibniz(scenario: Scenario, mu_earth: float) -> np.ndarray:
    """Propagate the GEO state and return positions (n_steps+1, 3) on the
    RK4 comparison grid."""
    simulation = Simulation(scenario, ctx=Context())
    simulation.add_spacecraft(
        Spacecraft("geo-sat", mass_kg=1000.0), _geo_state(mu_earth, epoch=ET0)
    )
    run = simulation.run(
        time_span=(ET0, ET0 + DURATION_S), num_points=N_STEPS + 1
    )
    states = np.asarray(run["geo-sat"].trajectory.states)
    return states[:, :3]


def _rk4_positions(
    mu_earth: float,
    mu_moon: float,
    moon_half_grid: np.ndarray | None,
    r0: np.ndarray,
    v0: np.ndarray,
) -> np.ndarray:
    """RK4-propagate two-body (+ optional third-body moon) dynamics.

    ``moon_half_grid`` holds moon positions relative to Earth at times
    ``ET0 + k * DT_S / 2`` so every RK4 stage time hits a table entry
    exactly (no interpolation error in the reference).
    """

    def accel(idx_half: int, r: np.ndarray) -> np.ndarray:
        a = -mu_earth * r / np.linalg.norm(r) ** 3
        if moon_half_grid is not None:
            s = moon_half_grid[idx_half]
            d = s - r
            a = a + mu_moon * (
                d / np.linalg.norm(d) ** 3 - s / np.linalg.norm(s) ** 3
            )
        return a

    positions = np.empty((N_STEPS + 1, 3))
    r, v = r0.copy(), v0.copy()
    positions[0] = r
    for n in range(N_STEPS):
        i0, i1, i2 = 2 * n, 2 * n + 1, 2 * n + 2
        k1r, k1v = v, accel(i0, r)
        k2r, k2v = v + 0.5 * DT_S * k1v, accel(i1, r + 0.5 * DT_S * k1r)
        k3r, k3v = v + 0.5 * DT_S * k2v, accel(i1, r + 0.5 * DT_S * k2r)
        k4r, k4v = v + DT_S * k3v, accel(i2, r + DT_S * k3r)
        r = r + DT_S / 6.0 * (k1r + 2.0 * k2r + 2.0 * k3r + k4r)
        v = v + DT_S / 6.0 * (k1v + 2.0 * k2v + 2.0 * k3v + k4v)
        positions[n + 1] = r
    return positions


def _angle_deg(a: np.ndarray, b: np.ndarray) -> float:
    cosang = np.dot(a, b) / (np.linalg.norm(a) * np.linalg.norm(b))
    return math.degrees(math.acos(np.clip(cosang, -1.0, 1.0)))


def test_geo_lunar_effect_matches_j2000_reference():
    ctx = Context()
    registry = ctx.bodies()
    earth = registry.get("earth")
    moon = registry.get("moon")
    mu_earth = earth.mu
    mu_moon = moon.mu

    # --- leibniz lunar-effect vector -----------------------------------
    nbody_scenario = (
        Scenario(epoch=ET0)
        .add_body("earth", central=True)
        .add_body("moon")
        .set_nbody()
    )
    twobody_scenario = (
        Scenario(epoch=ET0).add_body("earth", central=True).set_two_body(body="earth")
    )
    pos_nbody = _run_leibniz(nbody_scenario, mu_earth)
    pos_twobody = _run_leibniz(twobody_scenario, mu_earth)
    delta_leibniz = pos_nbody[-1] - pos_twobody[-1]

    # --- independent RK4 references ------------------------------------
    half_grid_ets = [ET0 + 0.5 * DT_S * k for k in range(2 * N_STEPS + 1)]
    native_ctx = ctx.native
    moon_j2000 = np.asarray(
        moon.states_at(half_grid_ets, earth, native_ctx, frame="J2000")
    )[:, :3]
    # The historical bug: positions sampled in ECLIPJ2000 but consumed as if
    # they were J2000 components.
    moon_ecliptic_mislabel = np.asarray(
        moon.states_at(half_grid_ets, earth, native_ctx, frame="ECLIPJ2000")
    )[:, :3]

    speed = math.sqrt(mu_earth / R_GEO)
    r0 = np.array([R_GEO, 0.0, 0.0])
    v0 = np.array([0.0, speed, 0.0])

    ref_twobody = _rk4_positions(mu_earth, mu_moon, None, r0, v0)
    ref_nbody_j2000 = _rk4_positions(mu_earth, mu_moon, moon_j2000, r0, v0)
    ref_nbody_ecl = _rk4_positions(
        mu_earth, mu_moon, moon_ecliptic_mislabel, r0, v0
    )

    delta_ref = ref_nbody_j2000[-1] - ref_twobody[-1]
    delta_ecl = ref_nbody_ecl[-1] - ref_twobody[-1]

    # --- assertions ------------------------------------------------------
    angle_to_j2000 = _angle_deg(delta_leibniz, delta_ref)
    angle_to_mislabel = _angle_deg(delta_leibniz, delta_ecl)
    mag_leibniz = float(np.linalg.norm(delta_leibniz))
    mag_ref = float(np.linalg.norm(delta_ref))
    residual_km = float(np.linalg.norm(delta_leibniz - delta_ref))

    # The lunar effect must be a signal, not noise, for the test to mean
    # anything (historically ~3-5 km over 48 h at GEO).
    assert mag_ref > 1.0, f"reference lunar effect suspiciously small: {mag_ref} km"

    # Direction: leibniz must track the correct J2000 physics.
    assert angle_to_j2000 < 5.0, (
        f"lunar-effect vector is {angle_to_j2000:.2f} deg from the J2000 "
        f"reference (mislabel reference is {angle_to_mislabel:.2f} deg away)"
    )
    # Magnitude within 10%.
    assert abs(mag_leibniz - mag_ref) <= 0.10 * mag_ref, (
        f"lunar-effect magnitude {mag_leibniz:.3f} km differs from reference "
        f"{mag_ref:.3f} km by more than 10%"
    )
    # Absolute residual: integration/interpolation-level only.
    assert residual_km < 0.5, (
        f"lunar-effect residual vs J2000 reference is {residual_km * 1e3:.1f} m"
    )
    # Discriminator sanity: the ecliptic-mislabel reference must be clearly
    # distinguishable, otherwise this test could not catch the bug.
    assert angle_to_mislabel > 10.0, (
        "ecliptic-mislabel reference is too close to the J2000 reference for "
        "this discriminator to be meaningful"
    )
