"""Tests for CoverageAnalyzer.inter_satellite_access.

Two circular co-planar satellites at different altitudes orbit Earth. The phase
sweep between them means the line of sight periodically passes through Earth,
which the OcclusionConstraint should detect as gaps.
"""

from __future__ import annotations

import math

import numpy as np
import pytest

import leibniz._native as _native
from leibniz.api.runtime.context import Context
from leibniz.api.mission.scenario import Scenario
from leibniz.api.analysis.coverage import CoverageAnalyzer


MU_EARTH = 398600.4418
EARTH_RADIUS_KM = 6378.137
MU_MOON = 4902.800066


def _ctx() -> Context:
    return Context.from_environment()


def _circular_trajectory(
    radius_km: float,
    *,
    phase_rad: float,
    n_points: int,
    duration_s: float,
    epoch_et: float = 0.0,
    central_body: str = "earth",
    mu_km3_s2: float = MU_EARTH,
) -> _native.Trajectory:
    """Build a circular equatorial trajectory at the given radius and phase.

    The orbit lives in the X-Y plane (body-centered J2000). Returns a
    translational6 trajectory with epoch_et set, so it can be consumed by
    AccessEndpointSpec::Trajectory.
    """
    # Mean motion (rad/s).
    n = math.sqrt(mu_km3_s2 / radius_km**3)
    speed = radius_km * n

    times = np.linspace(0.0, duration_s, n_points, dtype=np.float64)
    states = np.zeros((n_points, 6), dtype=np.float64)
    for i, t in enumerate(times):
        theta = phase_rad + n * t
        c, s = math.cos(theta), math.sin(theta)
        # Position in X-Y plane
        states[i, 0] = radius_km * c
        states[i, 1] = radius_km * s
        states[i, 2] = 0.0
        # Velocity is tangential
        states[i, 3] = -speed * s
        states[i, 4] = speed * c
        states[i, 5] = 0.0

    return _native.Trajectory(
        times,
        states,
        central_body=central_body,
        epoch_et=epoch_et,
        state_layout="translational6",
    )


@pytest.fixture(scope="module")
def earth_scenario() -> Scenario:
    return (
        Scenario(epoch=0.0).add_body("earth", central=True).set_two_body(body="earth")
    )


def _occulting_pair():
    """Two low-altitude co-planar sats 180 deg apart — always occluded.

    Both at ~7000 km (just above Earth), one at phase 0 and the other at pi.
    Earth sits squarely between them for the whole orbit. Occlusion constraint
    must flag every sample as blocked, so zero windows come back.
    """
    radius_a = 7000.0
    radius_b = 7000.0
    # One orbital period (both satellites have the same period).
    period_s = 2.0 * math.pi * math.sqrt(radius_a**3 / MU_EARTH)
    duration = period_s
    n_points = 200

    sat_a = _circular_trajectory(
        radius_a,
        phase_rad=0.0,
        n_points=n_points,
        duration_s=duration,
    )
    sat_b = _circular_trajectory(
        radius_b,
        phase_rad=math.pi,
        n_points=n_points,
        duration_s=duration,
    )
    return sat_a, sat_b, duration


def _visible_pair():
    """Two co-planar sats with 90 deg offset — always visible.

    Line-of-sight chord distance from origin is r·sin(45°) = 7000·0.707 ≈ 4950
    km < earth radius 6378 km? Actually 4950 < 6378 — would be blocked! Use a
    bigger radius.

    At 12000 km (both): closest approach of chord to origin is
    12000·cos(45°) ≈ 8485 km > 6378 km → visible the whole time.
    """
    radius = 12000.0
    period_s = 2.0 * math.pi * math.sqrt(radius**3 / MU_EARTH)
    duration = period_s
    n_points = 200

    sat_a = _circular_trajectory(
        radius,
        phase_rad=0.0,
        n_points=n_points,
        duration_s=duration,
    )
    sat_b = _circular_trajectory(
        radius,
        phase_rad=math.pi / 2.0,
        n_points=n_points,
        duration_s=duration,
    )
    return sat_a, sat_b, duration


class TestInterSatelliteAccess:
    def test_target_trajectory_must_cover_the_complete_requested_span(
        self, earth_scenario
    ):
        analyzer = CoverageAnalyzer()
        observer = _circular_trajectory(
            7000.0,
            phase_rad=0.0,
            n_points=20,
            duration_s=100.0,
        )
        target = _circular_trajectory(
            7000.0,
            phase_rad=0.1,
            n_points=10,
            duration_s=50.0,
        )

        with pytest.raises(ValueError, match="target provider bounds"):
            analyzer.inter_satellite_access(
                observer,
                target,
                scenario=earth_scenario,
                ctx=_ctx(),
                occluder_bodies=[],
                time_span=(0.0, 100.0),
                sample_step_s=10.0,
            )

    def test_cr3bp_without_central_body_uses_observer_frame_not_earth_fallback(self):
        scenario = (
            Scenario(epoch=0.0)
            .add_body("earth")
            .add_body("moon")
            .set_cr3bp("earth_moon")
        )
        radius_km = 2000.0
        duration_s = 2.0 * math.pi * math.sqrt(radius_km**3 / MU_MOON)
        observer = _circular_trajectory(
            radius_km,
            phase_rad=0.0,
            n_points=200,
            duration_s=duration_s,
            central_body="moon",
            mu_km3_s2=MU_MOON,
        )
        target = _circular_trajectory(
            radius_km,
            phase_rad=math.pi,
            n_points=200,
            duration_s=duration_s,
            central_body="moon",
            mu_km3_s2=MU_MOON,
        )

        windows = CoverageAnalyzer().inter_satellite_access(
            observer,
            target,
            scenario=scenario,
            ctx=_ctx(),
            occluder_bodies=["moon"],
            sample_step_s=30.0,
        )

        assert windows == [], (
            "opposing low lunar orbits must be blocked by the Moon; interpreting their "
            "states through an implicit Earth origin would incorrectly make them visible"
        )

    def test_occluder_bodies_empty_yields_full_visibility(self, earth_scenario):
        """With no occluders, pure geometry → one window spanning the full range."""
        analyzer = CoverageAnalyzer()
        sat_a, sat_b, duration = _occulting_pair()

        windows = analyzer.inter_satellite_access(
            sat_a,
            sat_b,
            scenario=earth_scenario,
            ctx=_ctx(),
            occluder_bodies=[],
            sample_step_s=30.0,
        )

        # No occlusion constraint: the whole span is a single access window.
        assert len(windows) == 1, (
            f"expected one window covering the full span, got {len(windows)}"
        )
        w = windows[0]
        span = w.end_epoch_et - w.start_epoch_et
        assert span >= 0.99 * duration, (
            f"expected near-full-span window, got {span}s vs duration {duration}s"
        )

    def test_earth_occludes_opposing_low_orbits(self, earth_scenario):
        """Two low-altitude sats 180 deg apart → Earth always between them → no access."""
        analyzer = CoverageAnalyzer()
        sat_a, sat_b, duration = _occulting_pair()

        windows = analyzer.inter_satellite_access(
            sat_a,
            sat_b,
            scenario=earth_scenario,
            ctx=_ctx(),
            occluder_bodies=["earth"],
            sample_step_s=30.0,
        )

        # Contrast: with earth as occluder, sats on opposite sides are always blocked.
        # This proves an occultation "gap" was detected (the entire pass is a gap).
        assert len(windows) == 0, (
            f"expected zero windows (Earth always between sats), got {len(windows)}"
        )

    def test_occlusion_gap_appears_when_sats_swing_behind_earth(self, earth_scenario):
        """Visible + occluding pairs differ: the gap came from occlusion, not geometry."""
        analyzer = CoverageAnalyzer()

        # With visible pair + Earth occlusion, should still see full span.
        sat_a, sat_b, duration = _visible_pair()
        visible_windows = analyzer.inter_satellite_access(
            sat_a,
            sat_b,
            scenario=earth_scenario,
            ctx=_ctx(),
            occluder_bodies=["earth"],
            sample_step_s=30.0,
        )
        assert len(visible_windows) == 1, (
            f"90-deg offset at 12000 km should be continuously visible, "
            f"got {len(visible_windows)} windows"
        )

        # With opposite-side pair + Earth occlusion, no windows at all (all gap).
        sat_a, sat_b, duration = _occulting_pair()
        occluded_windows = analyzer.inter_satellite_access(
            sat_a,
            sat_b,
            scenario=earth_scenario,
            ctx=_ctx(),
            occluder_bodies=["earth"],
            sample_step_s=30.0,
        )

        # The contrast proves occlusion logic actually fires: same geometry
        # with zero occluders would yield a window, with earth as occluder it
        # does not.
        baseline_windows = analyzer.inter_satellite_access(
            sat_a,
            sat_b,
            scenario=earth_scenario,
            ctx=_ctx(),
            occluder_bodies=[],
            sample_step_s=30.0,
        )
        assert len(baseline_windows) == 1
        assert len(occluded_windows) < len(baseline_windows), (
            "expected earth occlusion to remove visibility that pure geometry allows"
        )
