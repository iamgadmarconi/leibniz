"""Tests for Propagator.propagate(), propagate_batch(), and typed custom dynamics."""

import pytest
import numpy as np
from types import SimpleNamespace

import leibniz._native as _native
from leibniz.api.planner import Planner
from leibniz.api.scenario import Scenario
from leibniz.api.spacecraft import Spacecraft
from leibniz.api.propagator import (
    IntegratorConfig,
    AccelerationDiagnosticsConfig,
    Propagator,
    PropagationResult,
)
from leibniz.core.errors import ValidationError

# ---------------------------------------------------------------------------
# Fixtures
# ---------------------------------------------------------------------------

MU_EARTH = 398600.4418  # km^3/s^2

LEO_STATE = [6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0]  # ~300 km circular LEO
ONE_ORBIT = 2 * np.pi * np.sqrt(6678.0**3 / MU_EARTH)  # period ~5580 s


def _leo_scenario() -> Scenario:
    return (
        Scenario(epoch=0.0)
        .add_body("earth", central=True)
        .set_two_body(body="earth")
    )


def _leo_srp_scenario() -> Scenario:
    return (
        Scenario(epoch=0.0)
        .add_body("earth", central=True)
        .set_two_body(body="earth")
        .add_srp("earth", eclipse="conical")
    )


def _leo_spacecraft(name: str = "sat") -> Spacecraft:
    sc = Spacecraft(name, mass_kg=500.0, area_m2=10.0)
    sc.set_state(LEO_STATE, epoch=0.0)
    return sc


# ---------------------------------------------------------------------------
# IntegratorConfig validation
# ---------------------------------------------------------------------------


class TestIntegratorConfig:
    def test_defaults(self):
        cfg = IntegratorConfig()
        assert cfg.method == "dop853"
        assert cfg.rtol == 1e-12
        assert cfg.atol == 1e-12
        assert cfg.order == 4

    def test_negative_rtol_raises(self):
        with pytest.raises(ValidationError, match="rtol"):
            IntegratorConfig(rtol=-1.0)

    def test_negative_atol_raises(self):
        with pytest.raises(ValidationError, match="atol"):
            IntegratorConfig(atol=-1.0)

    def test_bad_max_step_raises(self):
        with pytest.raises(ValidationError, match="max_step"):
            IntegratorConfig(max_step=0.0)

    def test_bad_max_steps_raises(self):
        with pytest.raises(ValidationError, match="max_steps"):
            IntegratorConfig(max_steps=0)

    def test_bad_order_raises(self):
        with pytest.raises(ValidationError, match="order"):
            IntegratorConfig(order=3)


# ---------------------------------------------------------------------------
# AccelerationDiagnosticsConfig validation
# ---------------------------------------------------------------------------


class TestAccelDiagConfig:
    def test_defaults(self):
        cfg = AccelerationDiagnosticsConfig()
        assert cfg.enabled is False
        assert cfg.max_points == 4000

    def test_zero_max_points_raises(self):
        with pytest.raises(ValidationError, match="max_points"):
            AccelerationDiagnosticsConfig(max_points=0)


# ---------------------------------------------------------------------------
# Scenario / Spacecraft typed request builders
# ---------------------------------------------------------------------------


class TestNativeConversion:
    def test_scenario_exposes_typed_spec(self):
        scenario = _leo_scenario()
        spec = scenario.to_native_spec()
        assert isinstance(spec, _native.PyScenarioSpec)
        assert isinstance(spec.dynamics, _native.PyDynamicsSpec)
        assert spec.dynamics.kind == "two_body"

    def test_scenario_to_native_spec_no_dynamics_raises(self):
        scenario = Scenario(epoch=0.0).add_body("earth")
        with pytest.raises(ValidationError, match="no dynamics"):
            scenario.to_native_spec()

    def test_nbody_scenario_to_native_spec_rejects_epoch_drift(self):
        scenario = (
            Scenario(epoch=0.0)
            .add_body("earth", central=True)
            .add_body("moon")
            .set_nbody()
        )
        scenario.dynamics.epoch = 42.0

        with pytest.raises(ValidationError, match="scenario epoch must match n-body dynamics epoch"):
            scenario.to_native_spec()

    def test_spacecraft_exposes_typed_spec_and_state(self):
        sc = _leo_spacecraft()
        spec = sc.to_native_spec()
        state = sc.to_native_state()
        assert isinstance(spec, _native.PySpacecraftSpec)
        assert isinstance(state, _native.PySpacecraftState)

    def test_spacecraft_to_native_spec_accepts_explicit_propulsion(self):
        sc = Spacecraft(
            "thruster-bus",
            mass_kg=500.0,
            area_m2=10.0,
            propulsion={
                "thrusters": [
                    {
                        "name": "RCS-1",
                        "position_b": [0.5, 0.0, 0.0],
                        "direction_b": [0.0, 0.0, 1.0],
                        "max_thrust_n": 22.0,
                        "isp_s": 220.0,
                    }
                ],
                "tanks": [{"name": "main-tank", "fuel_mass_kg": 12.0}],
                "thruster_tank_map": [0],
            },
        )

        spec = sc.to_native_spec()

        assert isinstance(spec, _native.PySpacecraftSpec)

    def test_spacecraft_to_native_state_no_state_raises(self):
        sc = Spacecraft("empty")
        with pytest.raises(ValidationError, match="no state"):
            sc.to_native_state()


def _dummy_native_batch_result(num_points: int = 2):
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
        trajectory=trajectory,
        accel_diagnostics=None,
        resolved_maneuver_epochs=np.array([], dtype=np.float64),
    )
    return SimpleNamespace(results=[native_result], errors=[None])


def _dummy_native_batch_results(count: int, num_points: int = 2):
    return SimpleNamespace(
        results=[_dummy_native_batch_result(num_points).results[0] for _ in range(count)],
        errors=[None] * count,
    )



# ---------------------------------------------------------------------------
# Propagator.propagate() — single spacecraft, two-body
# ---------------------------------------------------------------------------


class TestPropagate:
    def test_uses_typed_batch_binding(self, monkeypatch):
        calls: dict[str, object] = {}

        def fake_propagate_batch_typed(requests, ctx, max_threads=None):
            calls["requests"] = requests
            calls["ctx"] = ctx
            calls["max_threads"] = max_threads
            return _dummy_native_batch_result()

        monkeypatch.setattr(_native, "propagate_batch_typed", fake_propagate_batch_typed)


        prop = Propagator()
        result = prop.propagate(_leo_scenario(), _leo_spacecraft(), time_span=(0.0, 1.0), num_points=2)

        requests = calls["requests"]
        assert isinstance(result, PropagationResult)
        assert len(requests) == 1
        assert isinstance(requests[0], _native.PyPropagationRequest)

    def test_basic_two_body(self):
        prop = Propagator()
        result = prop.propagate(_leo_scenario(), _leo_spacecraft(), time_span=(0, ONE_ORBIT))

        assert isinstance(result, PropagationResult)
        assert result.trajectory.n_points > 0

    def test_returns_correct_point_count(self):
        prop = Propagator()
        result = prop.propagate(
            _leo_scenario(), _leo_spacecraft(),
            time_span=(0, ONE_ORBIT), num_points=200,
        )
        assert result.trajectory.n_points == 200

    def test_orbit_closes(self):
        prop = Propagator()
        result = prop.propagate(
            _leo_scenario(), _leo_spacecraft(),
            time_span=(0, ONE_ORBIT), num_points=500,
        )
        states = np.asarray(result.trajectory.states)
        initial = states[0]
        final = states[-1]
        np.testing.assert_allclose(initial[:3], final[:3], atol=1.0)
        np.testing.assert_allclose(initial[3:], final[3:], atol=1e-3)

    def test_two_body_srp_still_propagates_through_public_api(self):
        prop = Propagator()
        result = prop.propagate(
            _leo_srp_scenario(), _leo_spacecraft(),
            time_span=(0, 3600), num_points=60,
        )

        assert isinstance(result, PropagationResult)
        assert result.trajectory.n_points == 60
        states = np.asarray(result.trajectory.states)
        assert np.isfinite(states).all()

    def test_repr(self):
        prop = Propagator()
        assert "dop853" in repr(prop)

    def test_propagation_result_repr(self):
        prop = Propagator()
        result = prop.propagate(
            _leo_scenario(), _leo_spacecraft(),
            time_span=(0, 3600), num_points=50,
        )
        r = repr(result)
        assert "50 points" in r
        assert "no diagnostics" in r


# ---------------------------------------------------------------------------
# Propagator.propagate_batch() — multiple spacecraft
# ---------------------------------------------------------------------------


class TestPropagateBatch:
    def test_uses_typed_batch_binding(self, monkeypatch):
        calls: dict[str, object] = {}

        def fake_propagate_batch_typed(requests, ctx, max_threads=None):
            calls["requests"] = requests
            calls["ctx"] = ctx
            calls["max_threads"] = max_threads
            return _dummy_native_batch_results(count=2)

        monkeypatch.setattr(_native, "propagate_batch_typed", fake_propagate_batch_typed)


        prop = Propagator()
        results = prop.propagate_batch(
            _leo_scenario(), [_leo_spacecraft("sat-1"), _leo_spacecraft("sat-2")],
            time_span=(0.0, 1.0), num_points=2,
        )

        requests = calls["requests"]
        assert len(results) == 2
        assert len(requests) == 2
        assert all(isinstance(request, _native.PyPropagationRequest) for request in requests)

    def test_batch_two_spacecraft(self):
        prop = Propagator()
        sc1 = _leo_spacecraft("sat-1")
        sc2 = _leo_spacecraft("sat-2")
        results = prop.propagate_batch(
            _leo_scenario(), [sc1, sc2],
            time_span=(0, 3600), num_points=100,
        )
        assert len(results) == 2
        for r in results:
            assert isinstance(r, PropagationResult)
            assert r.trajectory.n_points == 100

    def test_empty_list_returns_empty(self):
        prop = Propagator()
        results = prop.propagate_batch(
            _leo_scenario(), [],
            time_span=(0, 3600),
        )
        assert results == []

    def test_maneuver_plan_length_mismatch_raises(self):
        prop = Propagator()
        sc = _leo_spacecraft()
        with pytest.raises(ValidationError, match="maneuver_plans_per_spacecraft length"):
            prop.propagate_batch(
                _leo_scenario(), [sc],
                time_span=(0, 3600),
                maneuver_plans_per_spacecraft=[None, None],
            )

    def test_maneuver_plan_flows_through_typed_batch_binding(self, monkeypatch):
        calls: dict[str, object] = {}

        def fake_propagate_batch_typed(requests, ctx, max_threads=None):
            calls["requests"] = requests
            calls["ctx"] = ctx
            calls["max_threads"] = max_threads
            return _dummy_native_batch_result()

        monkeypatch.setattr(_native, "propagate_batch_typed", fake_propagate_batch_typed)


        planner = Planner()
        planner.add_impulsive_burn(0.0, 0.1, 0.0, frame="vnb", epoch=3000.0)

        prop = Propagator()
        results = prop.propagate_batch(
            _leo_scenario(),
            [_leo_spacecraft("sat-1")],
            time_span=(0.0, 1.0),
            num_points=2,
            maneuver_plans_per_spacecraft=[planner.maneuver_plan],
        )

        requests = calls["requests"]
        assert len(results) == 1
        assert len(requests) == 1
        assert isinstance(requests[0], _native.PyPropagationRequest)
        assert isinstance(requests[0].maneuver_plan, _native.PyManeuverPlan)


# ---------------------------------------------------------------------------
# Propagator — custom dynamics via the typed request path
# ---------------------------------------------------------------------------


class TestCustomDynamics:
    def test_routes_through_typed_batch_binding(self, monkeypatch):
        calls: dict[str, object] = {}

        def fake_propagate_batch_typed(requests, ctx, max_threads=None):
            calls["requests"] = requests
            calls["ctx"] = ctx
            calls["max_threads"] = max_threads
            return _dummy_native_batch_result()

        def fail_integrate_jit(*args, **kwargs):
            raise AssertionError("integrate_jit should not be used for custom dynamics")

        monkeypatch.setattr(_native, "propagate_batch_typed", fake_propagate_batch_typed)
        monkeypatch.setattr(_native, "integrate_jit", fail_integrate_jit, raising=False)

        scenario = Scenario(epoch=0.0)
        scenario.set_custom(
            equations=["y[2]", "y[3]", "-y[0]", "-y[1]"],
            constants={},
        )
        sc = Spacecraft("osc")
        sc.set_state([1.0, 0.0, 0.0, 1.0], epoch=0.0)

        prop = Propagator()
        result = prop.propagate(scenario, sc, time_span=(0.0, 1.0), num_points=2)

        requests = calls["requests"]
        assert isinstance(result, PropagationResult)
        assert len(requests) == 1
        assert isinstance(requests[0], _native.PyPropagationRequest)

    def test_simple_harmonic_oscillator(self):
        scenario = Scenario(epoch=0.0).set_custom(
            equations=["y[2]", "y[3]", "-y[0]", "-y[1]"],
            constants={},
        )
        # 4 equations → 4-dimensional state (x, y, vx, vy)
        sc = Spacecraft("osc")
        sc.set_state([1.0, 0.0, 0.0, 1.0])

        prop = Propagator()
        result = prop.propagate(
            scenario, sc,
            time_span=(0, 2 * np.pi), num_points=200,
        )
        assert result.trajectory.n_points == 200
        states = np.asarray(result.trajectory.states)
        np.testing.assert_allclose(states[0, :2], states[-1, :2], atol=0.05)


# ---------------------------------------------------------------------------
# Propagator — model introspection
# ---------------------------------------------------------------------------


class TestModelIntrospection:
    def test_list_models_returns_list(self):
        models = Propagator.list_models()
        assert isinstance(models, list)
        assert len(models) > 0

    def test_validate_equations_valid(self):
        Propagator.validate_equations(["y[2]", "y[3]", "-y[0]", "-y[1]"])

    def test_validate_equations_invalid(self):
        with pytest.raises(Exception):
            Propagator.validate_equations(["bad_syntax!!!"])
