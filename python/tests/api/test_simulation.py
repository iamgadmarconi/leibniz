"""Tests for Simulation.run() with plain propagation and planner-attached maneuver plans."""

import pytest
import numpy as np
from types import SimpleNamespace

import leibniz._native as _native
from leibniz.api.context import Context
from leibniz.api.scenario import Scenario
from leibniz.api.spacecraft import Spacecraft, SpacecraftState
from leibniz.api.propagator import Propagator
from leibniz.api.simulation import Simulation, SimulationResult
from leibniz.api.planner import Planner
from leibniz.core.errors import ValidationError

# ---------------------------------------------------------------------------
# Fixtures
# ---------------------------------------------------------------------------

MU_EARTH = 398600.4418
LEO_STATE = [6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0]
ONE_ORBIT = 2 * np.pi * np.sqrt(6678.0**3 / MU_EARTH)


def _leo_scenario() -> Scenario:
    return (
        Scenario(epoch=0.0)
        .add_body("earth", central=True)
        .set_two_body(body="earth")
    )


def _leo_spacecraft(name: str = "sat") -> Spacecraft:
    return Spacecraft(name, mass_kg=500.0)


def _leo_state() -> SpacecraftState:
    return SpacecraftState.translational(LEO_STATE, frame="J2000", epoch=0.0)


def _ctx() -> Context:
    return Context()


def _dummy_native_batch_results(
    count: int,
    *,
    num_points: int = 2,
    maneuver_report=None,
):
    trajectory = _native.Trajectory(
        np.array([0.0, 1.0], dtype=np.float64),
        np.array(
            [
                [6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0],
                [6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0],
            ],
            dtype=np.float64,
        ),
        central_body="earth",
        epoch_et=0.0,
    )
    if num_points != 2:
        trajectory = trajectory.resample(num_points)
    native_result = SimpleNamespace(
        accepted_steps=2,
        rejected_steps=0,
        event_hit=False,
        event_time=None,
        event_state=None,
        event_edge=None,
        event_value=None,
        trajectory=trajectory,
        accel_diagnostics=None,
        maneuver_report=maneuver_report,
    )
    return SimpleNamespace(
        results=[native_result for _ in range(count)],
        errors=[None] * count,
    )



# ---------------------------------------------------------------------------
# Simulation — construction and spacecraft management
# ---------------------------------------------------------------------------


class TestSimulationSetup:
    def test_create_simulation(self):
        sim = Simulation(_leo_scenario(), ctx=_ctx())
        assert sim.scenario is not None
        assert sim.propagator is not None

    def test_add_spacecraft(self):
        sim = Simulation(_leo_scenario(), ctx=_ctx())
        sc = _leo_spacecraft()
        sim.add_spacecraft(sc, _leo_state())
        assert "sat" in sim.spacecraft

    def test_add_duplicate_raises(self):
        sim = Simulation(_leo_scenario(), ctx=_ctx())
        sim.add_spacecraft(_leo_spacecraft(), _leo_state())
        with pytest.raises(ValidationError, match="already in simulation"):
            sim.add_spacecraft(_leo_spacecraft(), _leo_state())

    def test_add_spacecraft_many(self):
        sim = Simulation(_leo_scenario(), ctx=_ctx())
        sim.add_spacecraft_many(
            [
                (_leo_spacecraft("a"), _leo_state()),
                (_leo_spacecraft("b"), _leo_state()),
            ]
        )
        assert len(sim.spacecraft) == 2

    def test_get_spacecraft(self):
        sim = Simulation(_leo_scenario(), ctx=_ctx())
        sim.add_spacecraft(_leo_spacecraft(), _leo_state())
        sc = sim.get_spacecraft("sat")
        assert sc.name == "sat"

    def test_get_missing_spacecraft_raises(self):
        sim = Simulation(_leo_scenario(), ctx=_ctx())
        with pytest.raises(ValidationError, match="not in simulation"):
            sim.get_spacecraft("nonexistent")

    def test_repr(self):
        sim = Simulation(_leo_scenario(), ctx=_ctx())
        sim.add_spacecraft(_leo_spacecraft(), _leo_state())
        r = repr(sim)
        assert "sat" in r
        assert "two_body" in r

    def test_run_no_spacecraft_raises(self):
        sim = Simulation(_leo_scenario(), ctx=_ctx())
        with pytest.raises(ValidationError, match="No spacecraft"):
            sim.run(time_span=(0, 3600))


# ---------------------------------------------------------------------------
# Simulation.run() — plain propagation
# ---------------------------------------------------------------------------


class TestSimulationRun:
    def test_single_spacecraft(self):
        sim = Simulation(_leo_scenario(), ctx=_ctx())
        sim.add_spacecraft(_leo_spacecraft(), _leo_state())
        result = sim.run(time_span=(0, 3600), num_points=100)

        assert isinstance(result, SimulationResult)
        assert "sat" in result.spacecraft_names
        traj = result.trajectory("sat")
        assert traj.num_points == 100

    def test_single_spacecraft_default_name(self):
        sim = Simulation(_leo_scenario(), ctx=_ctx())
        sim.add_spacecraft(_leo_spacecraft(), _leo_state())
        result = sim.run(time_span=(0, 3600), num_points=50)
        traj = result.trajectory()  # no name needed for single spacecraft
        assert traj.num_points == 50

    def test_multi_spacecraft(self):
        sim = Simulation(_leo_scenario(), ctx=_ctx())
        sim.add_spacecraft(_leo_spacecraft("sat-1"), _leo_state())
        sim.add_spacecraft(_leo_spacecraft("sat-2"), _leo_state())
        result = sim.run(time_span=(0, 3600), num_points=80)

        assert len(result.spacecraft_names) == 2
        assert result.trajectory("sat-1").num_points == 80
        assert result.trajectory("sat-2").num_points == 80

    def test_multi_spacecraft_no_name_raises(self):
        sim = Simulation(_leo_scenario(), ctx=_ctx())
        sim.add_spacecraft(_leo_spacecraft("a"), _leo_state())
        sim.add_spacecraft(_leo_spacecraft("b"), _leo_state())
        result = sim.run(time_span=(0, 3600))
        with pytest.raises(ValueError, match="Multiple spacecraft"):
            result.trajectory()

    def test_missing_trajectory_raises(self):
        sim = Simulation(_leo_scenario(), ctx=_ctx())
        sim.add_spacecraft(_leo_spacecraft(), _leo_state())
        result = sim.run(time_span=(0, 3600))
        with pytest.raises(KeyError, match="nonexistent"):
            result.trajectory("nonexistent")


# ---------------------------------------------------------------------------
# Simulation.run() — with planner-attached burns
# ---------------------------------------------------------------------------


class TestSimulationWithBurns:
    def test_planner_maneuver_plan_flows_through_typed_batch_binding(self, monkeypatch):
        calls: dict[str, object] = {}
        captured_kwargs: dict[str, object] = {}
        report = SimpleNamespace(
            outcomes=[
                SimpleNamespace(
                    command_index=0,
                    kind="impulsive",
                    status="executed",
                    scheduled_epoch_et=3000.0,
                    executed_epoch_et=3000.0,
                    delta_v_mps=np.array([0.0, 0.1, 0.0], dtype=np.float64),
                    mass_delta_kg=None,
                    message=None,
                )
            ],
            total_delta_v_mps=100.0,
            unresolved_command_count=0,
        )

        def fake_propagate_batch_typed(requests, ctx, max_threads=None):
            calls["requests"] = requests
            calls["ctx"] = ctx
            calls["max_threads"] = max_threads
            return _dummy_native_batch_results(
                1,
                num_points=2,
                maneuver_report=report,
            )

        original_to_native_spec = Spacecraft.to_native_spec

        def tracking_to_native_spec(self):
            captured_kwargs[self.name] = True
            return original_to_native_spec(self)

        monkeypatch.setattr(_native, "propagate_batch_typed", fake_propagate_batch_typed)
        monkeypatch.setattr(Spacecraft, "to_native_spec", tracking_to_native_spec)


        sim = Simulation(_leo_scenario(), ctx=_ctx())
        planner = Planner()
        planner.add_impulsive_burn(0.0, 0.1, 0.0, frame="vnb", epoch=3000.0)
        sim.add_spacecraft(_leo_spacecraft(), _leo_state(), planner=planner)

        result = sim.run(time_span=(0, ONE_ORBIT), num_points=2)

        requests = calls["requests"]
        assert len(requests) == 1
        assert isinstance(requests[0], _native.PyPropagationRequest)
        assert isinstance(requests[0].maneuver_plan, _native.PyManeuverPlan)
        assert captured_kwargs["sat"] is True
        assert result.maneuver_report() is report
        assert not hasattr(result, "resolved_maneuver_epochs")

    def test_maneuver_report_is_available_per_spacecraft(self, monkeypatch):
        report = SimpleNamespace(
            outcomes=[],
            total_delta_v_mps=50.0,
            unresolved_command_count=0,
        )

        def fake_propagate_batch_typed(requests, ctx, max_threads=None):
            native_result = _dummy_native_batch_results(1).results[0]
            native_result.maneuver_report = report
            return SimpleNamespace(results=[native_result], errors=[None])

        monkeypatch.setattr(_native, "propagate_batch_typed", fake_propagate_batch_typed)

        sim = Simulation(_leo_scenario(), ctx=_ctx())
        planner = Planner()
        planner.add_impulsive_burn(0.0, 0.1, 0.0, frame="vnb", epoch=3000.0)
        sim.add_spacecraft(_leo_spacecraft(), _leo_state(), planner=planner)

        result = sim.run(time_span=(0, ONE_ORBIT), num_points=2)

        assert result.maneuver_report() is report

    def test_planner_with_epoch_burn(self):
        sim = Simulation(_leo_scenario(), ctx=_ctx())
        planner = Planner()
        planner.add_impulsive_burn(0.0, 0.1, 0.0, frame="vnb", epoch=3000.0)

        sc = _leo_spacecraft()
        sim.add_spacecraft(sc, _leo_state(), planner=planner)
        result = sim.run(time_span=(0, ONE_ORBIT), num_points=200)

        traj = result.trajectory()
        assert traj.num_points == 200

    def test_set_planner_after_add(self):
        sim = Simulation(_leo_scenario(), ctx=_ctx())
        sim.add_spacecraft(_leo_spacecraft(), _leo_state())

        planner = Planner()
        planner.add_impulsive_burn(0.0, 0.05, 0.0, frame="vnb", epoch=1000.0)
        sim.set_planner("sat", planner)

        assert sim.get_planner("sat") is not None

    def test_set_planner_missing_spacecraft_raises(self):
        sim = Simulation(_leo_scenario(), ctx=_ctx())
        with pytest.raises(ValidationError, match="not in simulation"):
            sim.set_planner("nonexistent", Planner())


# ---------------------------------------------------------------------------
# SimulationResult — bound element conversion
# ---------------------------------------------------------------------------


class TestSimulationResultKeplerian:
    def test_keplerian_conversion(self):
        sim = Simulation(_leo_scenario(), ctx=_ctx())
        sim.add_spacecraft(_leo_spacecraft(), _leo_state())
        result = sim.run(time_span=(0, 3600), num_points=50)

        elems = result.keplerian()
        assert len(elems) == 50
        # Semi-major axis should be ~6678 km for a circular LEO
        assert abs(elems[0].a - 6678.0) < 10.0

    def test_in_frame_uses_bound_context(self):
        sim = Simulation(_leo_scenario(), ctx=_ctx())
        sim.add_spacecraft(_leo_spacecraft(), _leo_state())
        result = sim.run(time_span=(0, 3600), num_points=25)

        transformed = result.in_frame("lvlh")

        assert transformed.num_points == 25

    def test_ground_track_uses_bound_context(self):
        sim = Simulation(_leo_scenario(), ctx=_ctx())
        sim.add_spacecraft(_leo_spacecraft(), _leo_state())
        result = sim.run(time_span=(0, 3600), num_points=25)

        ground_track = result.ground_track()

        assert hasattr(ground_track, "latitudes")


# ---------------------------------------------------------------------------
# SimulationResult — repr
# ---------------------------------------------------------------------------


class TestSimulationResultRepr:
    def test_repr(self):
        sim = Simulation(_leo_scenario(), ctx=_ctx())
        sim.add_spacecraft(_leo_spacecraft(), _leo_state())
        result = sim.run(time_span=(0, 3600))
        r = repr(result)
        assert "sat" in r
