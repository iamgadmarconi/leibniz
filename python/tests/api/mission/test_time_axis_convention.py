"""Regression tests for the FROZEN trajectory time-axis convention.

Convention (single home: ``native/bindings/src/support/time_span.rs`` and the
core input normalization ``native/core/src/dynamics/propagation/time_axis.rs``):
trajectory sample times are RELATIVE to ``trajectory.epoch_et`` when that
anchor is set; absolute TDB seconds past J2000 are ``epoch_et + times``.

The engine accepts the requested output grid on either axis. When callers
with a real (non-zero) scenario epoch pass an ABSOLUTE ``time_span``
(``time_span[0] == epoch``), the kernel rebases the run onto the
epoch-relative axis at the input boundary. Before that fix the kernel echoed
the absolute grid into ``trajectory.times`` while also setting ``epoch_et``,
which double-anchored every ``epoch_et + times`` consumer — the user-visible
symptom was ``CoverageAnalyzer.inter_satellite_access`` returning windows at
``2 * epoch + t`` instead of inside the simulated span.
"""

from __future__ import annotations

import math

import numpy as np

from leibniz.api.analysis.coverage import CoverageAnalyzer
from leibniz.api.mission.objectives import set_apoapsis
from leibniz.api.mission.scenario import Scenario
from leibniz.api.mission.planner import Planner
from leibniz.api.mission.simulation import Simulation, run_simulation
from leibniz.api.mission.spacecraft import Spacecraft, SpacecraftState
from leibniz.api.runtime.context import Context


MU_EARTH = 398600.4418
RADIUS_KM = 7000.0
# One circular orbital period at 7000 km (s).
PERIOD_S = 2.0 * math.pi * math.sqrt(RADIUS_KM**3 / MU_EARTH)
# A realistic absolute mission epoch (TDB seconds past J2000, ~2025).
ET0 = 8.0e8


def _circular_state(phase_rad: float, *, epoch: float) -> SpacecraftState:
    speed = math.sqrt(MU_EARTH / RADIUS_KM)
    c, s = math.cos(phase_rad), math.sin(phase_rad)
    return SpacecraftState.translational(
        [RADIUS_KM * c, RADIUS_KM * s, 0.0, -speed * s, speed * c, 0.0],
        frame="J2000",
        epoch=epoch,
    )


def _run_absolute_span(*, num_points: int = 200):
    """One-orbit two-sat co-planar run on the ABSOLUTE time axis."""
    scenario = (
        Scenario(epoch=ET0).add_body("earth", central=True).set_two_body(body="earth")
    )
    simulation = Simulation(scenario, ctx=Context())
    simulation.add_spacecraft(
        Spacecraft("sat-a", mass_kg=500.0), _circular_state(0.0, epoch=ET0)
    )
    simulation.add_spacecraft(
        Spacecraft("sat-b", mass_kg=500.0),
        _circular_state(math.pi / 2.0, epoch=ET0),
    )
    run = simulation.run(time_span=(ET0, ET0 + PERIOD_S), num_points=num_points)
    return scenario, run


class TestAbsoluteTimeSpanConvention:
    def test_absolute_time_span_emits_epoch_relative_times(self):
        """Absolute-axis input: emitted times are epoch-RELATIVE with the
        anchor on ``epoch_et`` (frozen rule: absolute et = epoch_et + times)."""
        _, run = _run_absolute_span(num_points=4)

        for sat_id in ("sat-a", "sat-b"):
            trajectory = run[sat_id].trajectory
            assert trajectory.epoch_et == ET0
            times = np.asarray(trajectory.times)
            assert times[0] == 0.0
            # The rebased grid spans the requested duration (float rebase of
            # the absolute linspace can carry sub-microsecond jitter).
            assert abs(times[-1] - PERIOD_S) < 1.0e-6
            # The K6 trace shares the trajectory's (relative) axis bit-exactly.
            trace_times = np.asarray(run[sat_id].object_state_times_s)
            assert np.array_equal(trace_times, times)

    def test_relative_time_span_is_unchanged(self):
        """Relative-axis input with the same absolute epoch: pass-through."""
        scenario = (
            Scenario(epoch=ET0)
            .add_body("earth", central=True)
            .set_two_body(body="earth")
        )
        simulation = Simulation(scenario, ctx=Context())
        simulation.add_spacecraft(
            Spacecraft("sat-a", mass_kg=500.0), _circular_state(0.0, epoch=ET0)
        )
        run = simulation.run(time_span=(0.0, PERIOD_S), num_points=4)

        trajectory = run["sat-a"].trajectory
        assert trajectory.epoch_et == ET0
        times = np.asarray(trajectory.times)
        assert times[0] == 0.0
        assert times[-1] == PERIOD_S

    def test_inter_satellite_access_windows_stay_inside_the_simulated_span(self):
        """The user-hit bug: with an absolute time_span, access windows were
        double-anchored (2 * epoch + t). Two co-planar LEO sats with NO
        occluders are deterministically visible for the whole span, so the
        single window must sit inside [ET0, ET0 + PERIOD_S]."""
        scenario, run = _run_absolute_span()

        windows = CoverageAnalyzer().inter_satellite_access(
            run["sat-a"].trajectory,
            run["sat-b"].trajectory,
            scenario=scenario,
            ctx=Context(),
            occluder_bodies=[],
            sample_step_s=30.0,
        )

        assert len(windows) == 1, (
            f"no occluders means one full-span geometric window, got {len(windows)}"
        )
        window = windows[0]
        # Inside the simulated absolute span (1 s slack for the coarse
        # sample step), and NOT double-anchored near 2 * ET0.
        assert ET0 - 1.0 <= window.start_epoch_et <= window.end_epoch_et
        assert window.end_epoch_et <= ET0 + PERIOD_S + 1.0
        span = window.end_epoch_et - window.start_epoch_et
        assert span >= 0.99 * PERIOD_S, (
            f"expected a near-full-span window, got {span}s of {PERIOD_S}s"
        )

    def test_maneuver_report_epochs_are_absolute_et(self):
        scenario = (
            Scenario(epoch=ET0)
            .add_body("earth", central=True)
            .set_two_body(body="earth")
        )
        planner = Planner().add_impulsive_burn(
            0.001,
            0.0,
            0.0,
            frame="vnb",
            epoch=ET0 + 30.0,
        )
        simulation = Simulation(scenario, ctx=Context())
        simulation.add_spacecraft(
            Spacecraft("sat-a", mass_kg=500.0),
            _circular_state(0.0, epoch=ET0),
            planner=planner,
        )

        result = simulation.run(time_span=(ET0, ET0 + 60.0), num_points=3)["sat-a"]
        outcome = result.maneuver_report.outcomes[0]

        assert (
            outcome.scheduled_epoch_et,
            outcome.executed_epoch_et,
            outcome.completed_epoch_et,
        ) == (ET0 + 30.0, ET0 + 30.0, ET0 + 30.0)

    def test_absolute_planner_result_executes_on_relative_grid(self):
        scenario = (
            Scenario(epoch=ET0)
            .add_body("earth", central=True)
            .set_two_body(body="earth")
        )
        spacecraft = Spacecraft("sat-a", mass_kg=500.0)
        state = _circular_state(0.0, epoch=ET0)
        ctx = Context()
        planned = Planner().add_objective(set_apoapsis(RADIUS_KM + 500.0)).solve(
            scenario,
            spacecraft,
            state,
            ctx=ctx,
        )

        result = run_simulation(
            scenario,
            [(spacecraft, state)],
            time_span=(0.0, 60.0),
            num_points=3,
            ctx=ctx,
            maneuver_plans={"sat-a": planned.plan},
        )["sat-a"]
        outcome = result.maneuver_report.outcomes[0]

        assert planned.plan.commands[0].epoch == ET0
        assert outcome.status == "executed"
        assert (
            outcome.scheduled_epoch_et,
            outcome.executed_epoch_et,
            outcome.completed_epoch_et,
        ) == (ET0, ET0, ET0)
