"""Tests for the explicit propagation facade."""

from types import SimpleNamespace

import numpy as np
import pytest

import leibniz._native as _native
from leibniz.api.context import Context
from leibniz.api.planner import Planner
from leibniz.api.propagator import (
    AccelerationDiagnosticsConfig,
    IntegratorConfig,
    PropagationResponse,
    Propagator,
)
from leibniz.api.scenario import Scenario
from leibniz.api.spacecraft import (
    FuelTank,
    PropulsionSpec,
    Spacecraft,
    SpacecraftState,
    ThrusterSpec,
)
from leibniz.core.errors import NativeError, ValidationError


MU_EARTH = 398600.4418
LEO_STATE = [6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0]
ONE_ORBIT = 2 * np.pi * np.sqrt(6678.0**3 / MU_EARTH)


def _ctx() -> Context:
    return Context()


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
    return Spacecraft(name, mass_kg=500.0, area_m2=10.0)


def _leo_state() -> SpacecraftState:
    return SpacecraftState.translational(LEO_STATE, frame="J2000", epoch=0.0)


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
    native_response = SimpleNamespace(
        trajectory=trajectory,
        event=None,
        accel_diagnostics=None,
        maneuver_report=None,
        resolved_maneuver_epochs=np.array([], dtype=np.float64),
        provider_cache_stats=SimpleNamespace(
            sun=None,
            central_body=None,
            rotation=None,
        ),
        egm_cache_stats=SimpleNamespace(
            hits=0,
            misses=0,
            evictions=0,
            entries=0,
        ),
    )
    return SimpleNamespace(
        results=[SimpleNamespace(response=native_response, error=None)],
        wall_time_ms=0.0,
        success_count=1,
        failure_count=0,
    )


def _dummy_native_batch_results(count: int, num_points: int = 2):
    batch = _dummy_native_batch_result(num_points)
    return SimpleNamespace(
        results=[batch.results[0] for _ in range(count)],
        wall_time_ms=0.0,
        success_count=count,
        failure_count=0,
    )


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


class TestAccelDiagConfig:
    def test_defaults(self):
        cfg = AccelerationDiagnosticsConfig()
        assert cfg.enabled is False
        assert cfg.max_points == 4000

    def test_zero_max_points_raises(self):
        with pytest.raises(ValidationError, match="max_points"):
            AccelerationDiagnosticsConfig(max_points=0)


class TestNativeConversion:
    def test_scenario_is_context_free(self):
        scenario = _leo_scenario()

        assert not hasattr(scenario, "_ctx")

    def test_two_body_body_selection_stays_symbolic_in_python(self):
        scenario = _leo_scenario()

        assert scenario.dynamics is not None
        assert scenario.dynamics.type == "two_body"
        assert not hasattr(scenario.dynamics, "mu")

    def test_scenario_perturbations_are_typed_wrappers(self):
        scenario = _leo_srp_scenario()

        perturbations = scenario.perturbations

        assert len(perturbations) == 1
        assert isinstance(perturbations[0], _native.ScenarioSolarRadiationPressure)

    def test_scenario_exposes_typed_spec(self):
        spec = _leo_scenario().to_native_spec()
        assert isinstance(spec, _native.PyScenarioSpec)
        assert isinstance(spec.dynamics, _native.PyDynamicsSpec)
        assert spec.dynamics.kind == "two_body"

    def test_scenario_to_native_spec_no_dynamics_raises(self):
        scenario = Scenario(epoch=0.0).add_body("earth")
        with pytest.raises(ValidationError, match="no dynamics"):
            scenario.to_native_spec()

    def test_spacecraft_exposes_typed_spec(self):
        spec = _leo_spacecraft().to_native_spec()
        assert isinstance(spec, _native.PySpacecraftSpec)

    def test_spacecraft_state_exposes_typed_native_state(self):
        native_state = _leo_state().to_native_state()
        assert isinstance(native_state, _native.PySpacecraftState)

    def test_spacecraft_to_native_spec_accepts_typed_propulsion(self):
        spacecraft = Spacecraft(
            "thruster-bus",
            mass_kg=500.0,
            area_m2=10.0,
            propulsion=PropulsionSpec(
                thrusters=[
                    ThrusterSpec(
                        name="RCS-1",
                        position_b=[0.5, 0.0, 0.0],
                        direction_b=[0.0, 0.0, 1.0],
                        max_thrust_n=22.0,
                        isp_s=220.0,
                    )
                ],
                tanks=[FuelTank(name="main-tank", fuel_mass_kg=12.0)],
                thruster_tank_map=[0],
            ),
        )

        spec = spacecraft.to_native_spec()

        assert isinstance(spec, _native.PySpacecraftSpec)


class TestPropagate:
    def test_requires_explicit_context_and_spacecraft_state(self):
        prop = Propagator()
        result = prop.propagate(
            _leo_scenario(),
            _leo_spacecraft(),
            _leo_state(),
            time_span=(0, ONE_ORBIT),
            ctx=_ctx(),
        )

        assert hasattr(result, "trajectory")

    def test_uses_typed_batch_binding(self, monkeypatch):
        calls: dict[str, object] = {}

        def fake_propagate_batch_typed(requests, ctx, max_threads=None):
            calls["requests"] = requests
            calls["ctx"] = ctx
            calls["max_threads"] = max_threads
            return _dummy_native_batch_result()

        monkeypatch.setattr(_native, "propagate_batch_typed", fake_propagate_batch_typed)

        result = Propagator().propagate(
            _leo_scenario(),
            _leo_spacecraft(),
            _leo_state(),
            time_span=(0.0, 1.0),
            num_points=2,
            ctx=_ctx(),
        )

        requests = calls["requests"]
        assert isinstance(result, PropagationResponse)
        assert len(requests) == 1
        assert not hasattr(_native, "PyPropagationRequest")
        scenario_spec, spacecraft_spec, state, options, maneuver_plan = requests[0]
        assert isinstance(scenario_spec, _native.PyScenarioSpec)
        assert isinstance(spacecraft_spec, _native.PySpacecraftSpec)
        assert isinstance(state, _native.PySpacecraftState)
        assert isinstance(options, _native.PyPropagationOptions)
        assert maneuver_plan is None

    def test_basic_two_body(self):
        result = Propagator().propagate(
            _leo_scenario(),
            _leo_spacecraft(),
            _leo_state(),
            time_span=(0, ONE_ORBIT),
            ctx=_ctx(),
        )

        assert isinstance(result, PropagationResponse)
        assert result.trajectory.n_points > 0

    def test_returns_correct_point_count(self):
        result = Propagator().propagate(
            _leo_scenario(),
            _leo_spacecraft(),
            _leo_state(),
            time_span=(0, ONE_ORBIT),
            num_points=200,
            ctx=_ctx(),
        )
        assert result.trajectory.n_points == 200

    def test_orbit_closes(self):
        result = Propagator().propagate(
            _leo_scenario(),
            _leo_spacecraft(),
            _leo_state(),
            time_span=(0, ONE_ORBIT),
            num_points=500,
            ctx=_ctx(),
        )
        states = np.asarray(result.trajectory.states)
        initial = states[0]
        final = states[-1]
        np.testing.assert_allclose(initial[:3], final[:3], atol=1.0)
        np.testing.assert_allclose(initial[3:], final[3:], atol=1e-3)

    def test_two_body_srp_still_propagates_through_public_api(self):
        result = Propagator().propagate(
            _leo_srp_scenario(),
            _leo_spacecraft(),
            _leo_state(),
            time_span=(0, 3600),
            num_points=60,
            ctx=_ctx(),
        )

        assert isinstance(result, PropagationResponse)
        assert result.trajectory.n_points == 60
        assert np.isfinite(np.asarray(result.trajectory.states)).all()

    def test_repr(self):
        assert "dop853" in repr(Propagator())

    def test_propagation_result_repr(self):
        result = Propagator().propagate(
            _leo_scenario(),
            _leo_spacecraft(),
            _leo_state(),
            time_span=(0, 3600),
            num_points=50,
            ctx=_ctx(),
        )
        assert "50 points" in repr(result)
        assert "no diagnostics" in repr(result)

    def test_propagation_response_exposes_response_level_metadata(self, monkeypatch):
        report = SimpleNamespace(
            outcomes=[],
            total_delta_v_mps=120.0,
            unresolved_command_count=0,
        )
        resolved_maneuver_epochs = np.array([120.0, 240.0], dtype=np.float64)
        provider_cache_stats = SimpleNamespace(
            sun=SimpleNamespace(hits=1, misses=2, evictions=0, entries=3),
            central_body=None,
            rotation=None,
        )
        egm_cache_stats = SimpleNamespace(hits=4, misses=5, evictions=0, entries=6)

        def fake_propagate_batch_typed(requests, ctx, max_threads=None):
            native_response = _dummy_native_batch_result().results[0].response
            native_response.maneuver_report = report
            native_response.resolved_maneuver_epochs = resolved_maneuver_epochs
            native_response.provider_cache_stats = provider_cache_stats
            native_response.egm_cache_stats = egm_cache_stats
            return SimpleNamespace(
                results=[SimpleNamespace(response=native_response, error=None)],
                wall_time_ms=0.0,
                success_count=1,
                failure_count=0,
            )

        monkeypatch.setattr(_native, "propagate_batch_typed", fake_propagate_batch_typed)

        result = Propagator().propagate(
            _leo_scenario(),
            _leo_spacecraft(),
            _leo_state(),
            time_span=(0.0, 1.0),
            num_points=2,
            ctx=_ctx(),
        )

        assert result.maneuver_report is report
        np.testing.assert_allclose(result.resolved_maneuver_epochs, resolved_maneuver_epochs)
        assert result.provider_cache_stats is provider_cache_stats
        assert result.egm_cache_stats is egm_cache_stats
        assert not hasattr(result, "event_hit")

    def test_single_item_failure_preserves_native_error_type(self, monkeypatch):
        monkeypatch.setattr(
            _native,
            "propagate_batch_typed",
            lambda *args, **kwargs: SimpleNamespace(
                results=[SimpleNamespace(response=None, error="native failure")],
                wall_time_ms=0.0,
                success_count=0,
                failure_count=1,
            ),
        )

        with pytest.raises(NativeError, match="native failure"):
            Propagator().propagate(
                _leo_scenario(),
                _leo_spacecraft(),
                _leo_state(),
                time_span=(0.0, 1.0),
                num_points=2,
                ctx=_ctx(),
            )

    def test_propagation_result_moves_step_counts_under_trajectory(self, monkeypatch):
        monkeypatch.setattr(
            _native,
            "propagate_batch_typed",
            lambda *args, **kwargs: _dummy_native_batch_result(),
        )

        result = Propagator().propagate(
            _leo_scenario(),
            _leo_spacecraft(),
            _leo_state(),
            time_span=(0.0, 1.0),
            num_points=2,
            ctx=_ctx(),
        )

        assert hasattr(result.trajectory, "accepted_steps")
        assert hasattr(result.trajectory, "rejected_steps")
        assert not hasattr(result, "accepted_steps")
        assert not hasattr(result, "rejected_steps")


class TestPropagateBatch:
    def test_uses_typed_batch_binding(self, monkeypatch):
        calls: dict[str, object] = {}

        def fake_propagate_batch_typed(requests, ctx, max_threads=None):
            calls["requests"] = requests
            calls["ctx"] = ctx
            calls["max_threads"] = max_threads
            return _dummy_native_batch_results(count=2)

        monkeypatch.setattr(_native, "propagate_batch_typed", fake_propagate_batch_typed)

        batch_result = Propagator().propagate_batch(
            _leo_scenario(),
            [_leo_spacecraft("sat-1"), _leo_spacecraft("sat-2")],
            [_leo_state(), _leo_state()],
            time_span=(0.0, 1.0),
            num_points=2,
            ctx=_ctx(),
        )

        requests = calls["requests"]
        assert len(batch_result.results) == 2
        assert len(requests) == 2
        assert not hasattr(_native, "PyPropagationRequest")
        for request in requests:
            scenario_spec, spacecraft_spec, state, options, maneuver_plan = request
            assert isinstance(scenario_spec, _native.PyScenarioSpec)
            assert isinstance(spacecraft_spec, _native.PySpacecraftSpec)
            assert isinstance(state, _native.PySpacecraftState)
            assert isinstance(options, _native.PyPropagationOptions)
            assert maneuver_plan is None

    def test_batch_two_spacecraft(self):
        batch_result = Propagator().propagate_batch(
            _leo_scenario(),
            [_leo_spacecraft("sat-1"), _leo_spacecraft("sat-2")],
            [_leo_state(), _leo_state()],
            time_span=(0, 3600),
            num_points=100,
            ctx=_ctx(),
        )
        assert len(batch_result.results) == 2
        for result in batch_result.results:
            assert result.response is not None
            assert result.error is None
            assert result.response.trajectory.n_points == 100

    def test_empty_list_returns_empty(self):
        batch_result = Propagator().propagate_batch(
            _leo_scenario(),
            [],
            [],
            time_span=(0, 3600),
            ctx=_ctx(),
        )
        assert batch_result.results == []
        assert batch_result.success_count == 0
        assert batch_result.failure_count == 0

    def test_state_length_mismatch_raises(self):
        with pytest.raises(ValidationError, match="states length"):
            Propagator().propagate_batch(
                _leo_scenario(),
                [_leo_spacecraft()],
                [],
                time_span=(0, 3600),
                ctx=_ctx(),
            )

    def test_maneuver_plan_length_mismatch_raises(self):
        with pytest.raises(ValidationError, match="maneuver_plans_per_spacecraft length"):
            Propagator().propagate_batch(
                _leo_scenario(),
                [_leo_spacecraft()],
                [_leo_state()],
                time_span=(0, 3600),
                ctx=_ctx(),
                maneuver_plans_per_spacecraft=[None, None],
            )

    def test_maneuver_plan_flows_through_typed_batch_binding(self, monkeypatch):
        calls: dict[str, object] = {}

        def fake_propagate_batch_typed(requests, ctx, max_threads=None):
            calls["requests"] = requests
            return _dummy_native_batch_result()

        monkeypatch.setattr(_native, "propagate_batch_typed", fake_propagate_batch_typed)

        planner = Planner()
        planner.add_impulsive_burn(0.0, 0.1, 0.0, frame="vnb", epoch=3000.0)

        batch_result = Propagator().propagate_batch(
            _leo_scenario(),
            [_leo_spacecraft("sat-1")],
            [_leo_state()],
            time_span=(0.0, 1.0),
            num_points=2,
            ctx=_ctx(),
            maneuver_plans_per_spacecraft=[planner.maneuver_plan],
        )

        requests = calls["requests"]
        assert len(batch_result.results) == 1
        assert len(requests) == 1
        assert not hasattr(_native, "PyPropagationRequest")
        assert isinstance(requests[0][4], _native.PyManeuverPlan)

    def test_batch_forwards_max_threads(self, monkeypatch):
        calls: dict[str, object] = {}

        def fake_propagate_batch_typed(requests, ctx, max_threads=None):
            calls["max_threads"] = max_threads
            return _dummy_native_batch_result()

        monkeypatch.setattr(_native, "propagate_batch_typed", fake_propagate_batch_typed)

        Propagator().propagate_batch(
            _leo_scenario(),
            [_leo_spacecraft("sat-1")],
            [_leo_state()],
            time_span=(0.0, 1.0),
            num_points=2,
            ctx=_ctx(),
            max_threads=3,
        )

        assert calls["max_threads"] == 3

    def test_preserves_partial_success_envelope(self, monkeypatch):
        def fake_propagate_batch_typed(requests, ctx, max_threads=None):
            success = _dummy_native_batch_result().results[0].response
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

        batch_result = Propagator().propagate_batch(
            _leo_scenario(),
            [_leo_spacecraft("sat-1"), _leo_spacecraft("sat-2")],
            [_leo_state(), _leo_state()],
            time_span=(0.0, 1.0),
            num_points=2,
            ctx=_ctx(),
        )

        assert batch_result.results[0].response is not None
        assert batch_result.results[0].error is None
        assert batch_result.results[1].response is None
        assert batch_result.results[1].error == "Propagation failed for 'sat-2'"
        assert not hasattr(batch_result, "errors")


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

        scenario = (
            Scenario(epoch=0.0)
            .add_body("earth", central=True)
            .set_custom(
                equations=["y[3]", "y[4]", "y[5]", "-y[0]", "-y[1]", "-y[2]"],
                constants={},
            )
        )
        state = SpacecraftState.from_state_vector(
            [1.0, 0.0, 0.0, 0.0, 1.0, 0.0],
            frame="J2000",
            time_value=0.0,
            state_layout="arbitrary",
            frame_semantics="physical_cartesian",
            time_tag="ephemeris_time",
        )

        result = Propagator().propagate(
            scenario,
            Spacecraft("osc"),
            state,
            time_span=(0.0, 1.0),
            num_points=2,
            ctx=_ctx(),
        )

        requests = calls["requests"]
        assert hasattr(result, "trajectory")
        assert len(requests) == 1
        assert not hasattr(_native, "PyPropagationRequest")
        scenario_spec, spacecraft_spec, state_spec, options, maneuver_plan = requests[0]
        assert isinstance(scenario_spec, _native.PyScenarioSpec)
        assert isinstance(spacecraft_spec, _native.PySpacecraftSpec)
        assert isinstance(state_spec, _native.PySpacecraftState)
        assert isinstance(options, _native.PyPropagationOptions)
        assert maneuver_plan is None


class TestDiagnosticsPolicy:
    def test_python_does_not_clamp_max_steps_when_diagnostics_enabled(self, monkeypatch):
        calls: dict[str, object] = {}
        recorded: dict[str, object] = {}

        def fake_propagate_batch_typed(requests, ctx, max_threads=None):
            calls["requests"] = requests
            return _dummy_native_batch_result()

        original_to_native = IntegratorConfig.to_native

        def tracking_to_native(self, *, max_steps=None):
            recorded["max_steps_arg"] = max_steps
            return original_to_native(self, max_steps=max_steps)

        monkeypatch.setattr(_native, "propagate_batch_typed", fake_propagate_batch_typed)
        monkeypatch.setattr(IntegratorConfig, "to_native", tracking_to_native)

        propagator = Propagator(
            config=IntegratorConfig(max_steps=12345),
            diagnostics=AccelerationDiagnosticsConfig(enabled=True, max_points=10),
        )
        propagator.propagate(
            _leo_scenario(),
            _leo_spacecraft(),
            _leo_state(),
            time_span=(0.0, 1.0),
            num_points=2,
            ctx=_ctx(),
        )

        assert calls["requests"]
        assert recorded["max_steps_arg"] is None

    def test_simple_harmonic_oscillator(self):
        scenario = (
            Scenario(epoch=0.0)
            .add_body("earth", central=True)
            .set_custom(
                equations=["y[3]", "y[4]", "y[5]", "-y[0]", "-y[1]", "-y[2]"],
                constants={},
            )
        )
        state = SpacecraftState.from_state_vector(
            [1.0, 0.0, 0.0, 0.0, 1.0, 0.0],
            frame="J2000",
            time_value=0.0,
            state_layout="arbitrary",
            frame_semantics="physical_cartesian",
            time_tag="ephemeris_time",
        )

        result = Propagator().propagate(
            scenario,
            Spacecraft("osc"),
            state,
            time_span=(0, 2 * np.pi),
            num_points=200,
            ctx=_ctx(),
        )
        assert result.trajectory.n_points == 200
        states = np.asarray(result.trajectory.states)
        np.testing.assert_allclose(states[0, :3], states[-1, :3], atol=0.05)


class TestModelIntrospection:
    def test_list_models_returns_list(self):
        models = Propagator.list_models()
        assert isinstance(models, list)
        assert len(models) > 0

    def test_validate_equations_valid(self):
        Propagator.validate_equations(["y[3]", "y[4]", "y[5]", "-y[0]", "-y[1]", "-y[2]"])

    def test_validate_equations_invalid(self):
        with pytest.raises(Exception):
            Propagator.validate_equations(["bad_syntax!!!"])
