"""Tests for Simulation.run() returning canonical propagation responses."""

from types import SimpleNamespace

import numpy as np
import pytest

import leibniz._native as _native
from leibniz.api.runtime.context import Context
from leibniz.api.dynamics.elements import CartesianElements, to_keplerian_series
from leibniz.api.environment.frames import Frames, GroundTrack
from leibniz.api.mission.planner import Planner
from leibniz.api.dynamics.propagator import Propagator
from leibniz.api.mission.scenario import Scenario
from leibniz.api.mission.simulation import Simulation
from leibniz.api.mission.spacecraft import Spacecraft, SpacecraftState
from leibniz.core.errors import NativeError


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
        state_layout="translational6",
    )
    if num_points != 2:
        trajectory = trajectory.resample(num_points)
    native_response = SimpleNamespace(
        trajectory=trajectory,
        event=None,
        accel_diagnostics=None,
        maneuver_report=maneuver_report,
        provider_cache_stats=SimpleNamespace(sun=None, central_body=None, rotation=None),
        egm_cache_stats=SimpleNamespace(hits=0, misses=0, evictions=0, entries=0),
    )
    return SimpleNamespace(
        results=[SimpleNamespace(response=native_response, error=None) for _ in range(count)],
        wall_time_ms=0.0,
        success_count=count,
        failure_count=0,
    )


class TestSimulationSetup:
    def test_create_simulation(self):
        simulation = Simulation(_leo_scenario(), ctx=_ctx())
        assert simulation.scenario is not None
        assert simulation.propagator is not None

    def test_add_spacecraft(self):
        simulation = Simulation(_leo_scenario(), ctx=_ctx())
        spacecraft = _leo_spacecraft()
        simulation.add_spacecraft(spacecraft, _leo_state())
        assert "sat" in simulation.spacecraft

    def test_add_duplicate_raises(self):
        simulation = Simulation(_leo_scenario(), ctx=_ctx())
        simulation.add_spacecraft(_leo_spacecraft(), _leo_state())
        with pytest.raises(ValueError, match="already in simulation"):
            simulation.add_spacecraft(_leo_spacecraft(), _leo_state())

    def test_add_spacecraft_many(self):
        simulation = Simulation(_leo_scenario(), ctx=_ctx())
        simulation.add_spacecraft_many(
            [
                (_leo_spacecraft("a"), _leo_state()),
                (_leo_spacecraft("b"), _leo_state()),
            ]
        )
        assert len(simulation.spacecraft) == 2

    def test_get_spacecraft(self):
        simulation = Simulation(_leo_scenario(), ctx=_ctx())
        simulation.add_spacecraft(_leo_spacecraft(), _leo_state())
        spacecraft = simulation.get_spacecraft("sat")
        assert spacecraft.name == "sat"

    def test_get_missing_spacecraft_raises(self):
        simulation = Simulation(_leo_scenario(), ctx=_ctx())
        with pytest.raises(ValueError, match="not in simulation"):
            simulation.get_spacecraft("nonexistent")

    def test_repr(self):
        simulation = Simulation(_leo_scenario(), ctx=_ctx())
        simulation.add_spacecraft(_leo_spacecraft(), _leo_state())
        rendered = repr(simulation)
        assert "sat" in rendered
        assert "two_body" in rendered

    def test_run_no_spacecraft_raises(self):
        simulation = Simulation(_leo_scenario(), ctx=_ctx())
        with pytest.raises(ValueError, match="No spacecraft"):
            simulation.run(time_span=(0, 3600))


class TestSimulationRun:
    def test_single_spacecraft_returns_responses_by_name(self):
        simulation = Simulation(_leo_scenario(), ctx=_ctx())
        simulation.add_spacecraft(_leo_spacecraft(), _leo_state())

        responses = simulation.run(time_span=(0, 3600), num_points=100)

        assert isinstance(responses, dict)
        assert list(responses.keys()) == ["sat"]
        assert responses["sat"].trajectory.n_points == 100

    def test_multi_spacecraft_returns_each_response(self):
        simulation = Simulation(_leo_scenario(), ctx=_ctx())
        simulation.add_spacecraft(_leo_spacecraft("sat-1"), _leo_state())
        simulation.add_spacecraft(_leo_spacecraft("sat-2"), _leo_state())

        responses = simulation.run(time_span=(0, 3600), num_points=80)

        assert len(responses) == 2
        assert responses["sat-1"].trajectory.n_points == 80
        assert responses["sat-2"].trajectory.n_points == 80

    def test_failures_raise_native_error(self, monkeypatch):
        def fake_propagate_batch_typed(requests, ctx, max_threads=None):
            success = _dummy_native_batch_results(1).results[0].response
            return SimpleNamespace(
                results=[
                    SimpleNamespace(response=success, error=None),
                    SimpleNamespace(response=None, error="Propagation failed for 'sat-2'"),
                ],
                wall_time_ms=0.0,
                success_count=1,
                failure_count=1,
            )

        monkeypatch.setattr(_native, "propagate_batch_typed", fake_propagate_batch_typed)

        simulation = Simulation(_leo_scenario(), ctx=_ctx())
        simulation.add_spacecraft(_leo_spacecraft("sat-1"), _leo_state())
        simulation.add_spacecraft(_leo_spacecraft("sat-2"), _leo_state())

        with pytest.raises(NativeError, match="sat-2"):
            simulation.run(time_span=(0, 3600), num_points=2)

    def test_run_forwards_max_threads(self, monkeypatch):
        calls: dict[str, object] = {}

        def fake_propagate_batch_typed(requests, ctx, max_threads=None):
            calls["max_threads"] = max_threads
            return _dummy_native_batch_results(1, num_points=2)

        monkeypatch.setattr(_native, "propagate_batch_typed", fake_propagate_batch_typed)

        simulation = Simulation(_leo_scenario(), ctx=_ctx())
        simulation.add_spacecraft(_leo_spacecraft(), _leo_state())

        simulation.run(time_span=(0, 3600), num_points=2, max_threads=4)

        assert calls["max_threads"] == 4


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
            executed_delta_v_mps=100.0,
            unresolved_command_count=0,
        )

        def fake_propagate_batch_typed(requests, ctx, max_threads=None):
            calls["requests"] = requests
            calls["ctx"] = ctx
            calls["max_threads"] = max_threads
            return _dummy_native_batch_results(1, num_points=2, maneuver_report=report)

        original_to_native_spec = Spacecraft.to_native_spec

        def tracking_to_native_spec(self):
            captured_kwargs[self.name] = True
            return original_to_native_spec(self)

        monkeypatch.setattr(_native, "propagate_batch_typed", fake_propagate_batch_typed)
        monkeypatch.setattr(Spacecraft, "to_native_spec", tracking_to_native_spec)

        simulation = Simulation(_leo_scenario(), ctx=_ctx())
        planner = Planner()
        planner.add_impulsive_burn(0.0, 0.1, 0.0, frame="vnb", epoch=3000.0)
        simulation.add_spacecraft(_leo_spacecraft(), _leo_state(), planner=planner)

        responses = simulation.run(time_span=(0, ONE_ORBIT), num_points=2)

        requests = calls["requests"]
        assert len(requests) == 1
        assert isinstance(requests[0], _native.PyPropagationRequest)
        assert isinstance(requests[0].maneuver_plan, _native.PyManeuverPlan)
        assert captured_kwargs["sat"] is True
        assert responses["sat"].maneuver_report is report
        assert not hasattr(responses["sat"], "event_hit")

    def test_planner_with_epoch_burn(self):
        simulation = Simulation(_leo_scenario(), ctx=_ctx())
        planner = Planner()
        planner.add_impulsive_burn(0.0, 0.1, 0.0, frame="vnb", epoch=3000.0)

        simulation.add_spacecraft(_leo_spacecraft(), _leo_state(), planner=planner)
        responses = simulation.run(time_span=(0, ONE_ORBIT), num_points=200)

        assert responses["sat"].trajectory.n_points == 200

    def test_set_planner_after_add(self):
        simulation = Simulation(_leo_scenario(), ctx=_ctx())
        simulation.add_spacecraft(_leo_spacecraft(), _leo_state())

        planner = Planner()
        planner.add_impulsive_burn(0.0, 0.05, 0.0, frame="vnb", epoch=1000.0)
        simulation.set_planner("sat", planner)

        assert simulation.get_planner("sat") is not None

    def test_set_planner_missing_spacecraft_raises(self):
        simulation = Simulation(_leo_scenario(), ctx=_ctx())
        with pytest.raises(ValueError, match="not in simulation"):
            simulation.set_planner("nonexistent", Planner())


class TestCanonicalResponseConsumers:
    def test_keplerian_conversion_can_consume_simulation_response_trajectory(self):
        simulation = Simulation(_leo_scenario(), ctx=_ctx())
        simulation.add_spacecraft(_leo_spacecraft(), _leo_state())

        responses = simulation.run(time_span=(0, 3600), num_points=50)
        trajectory = responses["sat"].trajectory

        cartesian = [CartesianElements.from_list(list(state)) for state in trajectory.states]
        elements = to_keplerian_series(cartesian, MU_EARTH)

        assert len(elements) == 50
        assert abs(elements[0].a - 6678.0) < 10.0

    def test_frame_transform_can_consume_simulation_response_trajectory(self):
        simulation = Simulation(_leo_scenario(), ctx=_ctx())
        simulation.add_spacecraft(_leo_spacecraft(), _leo_state())

        responses = simulation.run(time_span=(0, 3600), num_points=25)
        transformed = Frames("earth").transform(responses["sat"].trajectory, "lvlh", ctx=_ctx())

        assert transformed.n_points == 25

    def test_ground_track_can_consume_simulation_response_trajectory(self, monkeypatch):
        monkeypatch.setattr(
            _native,
            "compute_scenario_ground_track",
            lambda *args, **kwargs: SimpleNamespace(sc_lat=[1.0], sc_lon=[2.0]),
            raising=False,
        )
        monkeypatch.setattr(
            _native,
            "compute_terminator",
            lambda *args, **kwargs: None,
            raising=False,
        )
        simulation = Simulation(_leo_scenario(), ctx=_ctx())
        simulation.add_spacecraft(_leo_spacecraft(), _leo_state())

        responses = simulation.run(time_span=(0, 3600), num_points=25)
        ground_track = Frames("earth").ground_track(
            responses["sat"].trajectory,
            scenario=simulation.scenario,
            ctx=_ctx(),
        )

        assert isinstance(ground_track, GroundTrack)
