"""Tests for Planner plan/report separation and planner-to-propagator handoff."""

from types import SimpleNamespace

import numpy as np
import pytest

import leibniz._native as _native
from leibniz.api.planner import ManeuverPlan, Planner
from leibniz.api.propagator import Propagator, PropagationResult
from leibniz.api.scenario import Scenario
from leibniz.api.spacecraft import Spacecraft


def _leo_scenario() -> Scenario:
    return (
        Scenario(epoch=0.0)
        .add_body("earth", central=True)
        .set_two_body(body="earth")
    )


def _leo_spacecraft(name: str = "sat") -> Spacecraft:
    sc = Spacecraft(name, mass_kg=500.0)
    sc.set_state([6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0], epoch=0.0)
    return sc


def _dummy_native_plan_result():
    native_plan = _native.PyManeuverPlan(
        burns=[
            _native.ImpulsiveBurn(
                dv=[0.0, 0.1, 0.0],
                frame="vnb",
                epoch=3000.0,
            )
        ]
    )
    return SimpleNamespace(
        plan=native_plan,
        burns=[
            SimpleNamespace(
                epoch=3000.0,
                delta_v=[0.0, 0.1, 0.0],
                magnitude=0.1,
            )
        ],
        total_delta_v=0.1,
        converged=True,
        recipe_used="hohmann",
        steps=[],
        primer_refined=False,
    )


def _dummy_native_batch_result():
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
    native_result = SimpleNamespace(
        trajectory=trajectory,
        accel_diagnostics=None,
        resolved_maneuver_epochs=np.array([3000.0], dtype=np.float64),
    )
    return SimpleNamespace(results=[native_result], errors=[None])


class TestPlannerSolve:
    def test_solve_returns_executable_plan_and_report_separately(self, monkeypatch):
        monkeypatch.setattr(_native, "plan_objective", lambda *args, **kwargs: _dummy_native_plan_result())

        planner = Planner().add_objective({"type": "circularize"})
        result = planner.solve(_leo_scenario(), _leo_spacecraft())

        assert isinstance(result.plan, ManeuverPlan)
        assert result.plan is not result.report
        assert result.report.converged is True
        assert result.report.recipe_used == "hohmann"
        assert result.report.total_delta_v == pytest.approx(0.1)

    def test_manual_burns_build_executable_maneuver_plan(self):
        planner = Planner()
        planner.add_impulsive_burn(0.0, 0.1, 0.0, frame="vnb", epoch=3000.0)

        plan = planner.maneuver_plan

        assert isinstance(plan, ManeuverPlan)


class TestPlannerToPropagator:
    def test_planner_plan_flows_to_propagator_without_burn_conversion(self, monkeypatch):
        calls: dict[str, object] = {}

        def fake_propagate_batch_typed(requests, ctx, max_threads=None):
            calls["requests"] = requests
            return _dummy_native_batch_result()

        monkeypatch.setattr(_native, "propagate_batch_typed", fake_propagate_batch_typed)

        planner = Planner()
        planner.add_impulsive_burn(0.0, 0.1, 0.0, frame="vnb", epoch=3000.0)
        prop = Propagator()
        result = prop.propagate(
            _leo_scenario(),
            _leo_spacecraft(),
            time_span=(0.0, 1.0),
            num_points=2,
            maneuver_plan=planner.maneuver_plan,
        )

        requests = calls["requests"]
        assert isinstance(result, PropagationResult)
        assert len(requests) == 1
        assert isinstance(requests[0], _native.PyPropagationRequest)
        assert isinstance(requests[0].maneuver_plan, _native.PyManeuverPlan)
