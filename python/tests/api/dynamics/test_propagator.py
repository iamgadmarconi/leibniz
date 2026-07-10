"""Tests for unified simulation propagation options.

The previous public ``Propagator`` facade is intentionally retired. Pure
trajectory propagation now runs as a one-spacecraft ``Simulation`` lane.
"""

from types import SimpleNamespace

import numpy as np
import pytest

import leibniz._native as _native
import leibniz.api as public_api
import leibniz.api.mission.simulation as simulation_api
from leibniz.api.mission.planner import Planner
from leibniz.api.mission.scenario import Scenario
from leibniz.api.mission.simulation import (
    EventConfig,
    IntegratorConfig,
    PropagationDiagnosticsConfig,
    Simulation,
)
from leibniz.api.mission.spacecraft import (
    FuelTank,
    PropulsionSpec,
    Spacecraft,
    SpacecraftState,
    ThrusterSpec,
)
from leibniz.api.runtime.context import Context
from leibniz.core.errors import NativeError, ValidationError


MU_EARTH = 398600.4418
LEO_STATE = [6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0]
ONE_ORBIT = 2 * np.pi * np.sqrt(6678.0**3 / MU_EARTH)


def test_symplectic_binding_rejects_complex_coefficients_without_real_projection():
    jac_h = [[np.zeros(1, dtype=np.complex128)] for _ in range(6)]
    clmo_h = [np.array([0], dtype=np.uint32)]

    with pytest.raises(ValueError, match="complex coefficients are not accepted"):
        _native.integrate_symplectic(
            jac_h,
            clmo_h,
            np.zeros(6),
            np.array([0.0, 1.0]),
            2,
            1.0,
        )


def test_symplectic_binding_rejects_shape_before_coefficient_extraction():
    class ShapeOnlyCoefficients:
        dtype = SimpleNamespace(kind="f")

        def __len__(self):
            return 2

        def __iter__(self):
            raise AssertionError("oversized coefficient payload must not be extracted")

    jac_h = [[ShapeOnlyCoefficients()] for _ in range(6)]
    clmo_h = [np.array([0], dtype=np.uint32)]

    with pytest.raises(ValueError, match="expected exactly 1"):
        _native.integrate_symplectic(
            jac_h,
            clmo_h,
            np.zeros(6),
            np.array([0.0, 1.0]),
            2,
            1.0,
        )


def test_symplectic_binding_accepts_maximum_supported_order_preflight():
    jac_h = [[np.zeros(1, dtype=np.float64)] for _ in range(6)]
    clmo_h = [np.array([0], dtype=np.uint32)]

    result = _native.integrate_symplectic(
        jac_h,
        clmo_h,
        np.zeros(6),
        np.array([0.0, 1.0]),
        12,
        1.0,
    )

    assert result[0].shape == (2,)
    assert result[1].shape == (2, 6)


def test_symplectic_binding_accepts_one_point_initial_state_grid():
    jac_h = [[np.zeros(1, dtype=np.float64)] for _ in range(6)]
    clmo_h = [np.array([0], dtype=np.uint32)]
    initial_state = np.arange(6, dtype=np.float64)

    result = _native.integrate_symplectic(
        jac_h,
        clmo_h,
        initial_state,
        np.array([42.0]),
        2,
        1.0,
    )

    assert result[0].tolist() == [42.0]
    assert result[1].tolist() == [initial_state.tolist()]


def _ctx() -> Context:
    return Context()


def _leo_scenario() -> Scenario:
    return (
        Scenario(epoch=0.0).add_body("earth", central=True).set_two_body(body="earth")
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


def _hamiltonian_scenario() -> Scenario:
    jac_h, clmo = _harmonic_oscillator_payload()
    return Scenario(frame="CANONICAL").set_hamiltonian(jac_h, clmo)


def _hamiltonian_state(state_vector: list[float] | None = None) -> SpacecraftState:
    return SpacecraftState.hamiltonian(
        state_vector or [1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        frame="CANONICAL",
        time_value=0.0,
        time_tag="relative_seconds",
    )


def _dummy_native_simulation_run(ids: list[str], num_points: int = 2):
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
    return SimpleNamespace(
        spacecraft=[
            SimpleNamespace(
                id=spacecraft_id,
                trajectory=trajectory,
                maneuver_report=None,
                components={},
                to_dict=lambda spacecraft_id=spacecraft_id: {
                    "id": spacecraft_id,
                    "trajectory": trajectory.to_dict(),
                    "maneuver_report": None,
                    "components": {},
                },
            )
            for spacecraft_id in ids
        ],
        to_dict=lambda: {"spacecraft": []},
    )


def _run_single_trajectory(
    scenario: Scenario,
    spacecraft: Spacecraft,
    state: SpacecraftState,
    *,
    time_span: tuple[float, float],
    num_points: int = 1000,
    config: IntegratorConfig | None = None,
    diagnostics: PropagationDiagnosticsConfig | None = None,
    event: EventConfig | None = None,
):
    simulation = Simulation(
        scenario, ctx=_ctx(), config=config, diagnostics=diagnostics
    )
    simulation.add_spacecraft(spacecraft, state)
    return simulation.run(time_span, num_points=num_points, event=event)[
        spacecraft.name
    ].trajectory


class TestRetiredPropagatorSurface:
    def test_public_api_no_longer_exports_propagator(self):
        assert not hasattr(public_api, "Propagator")

    def test_native_no_longer_exports_direct_propagation_bindings(self):
        assert not hasattr(_native, "propagate_typed")
        assert not hasattr(_native, "propagate_batch_typed")

    def test_acceleration_only_diagnostics_alias_is_not_exported(self):
        assert not hasattr(public_api, "AccelerationDiagnosticsConfig")
        assert not hasattr(simulation_api, "AccelerationDiagnosticsConfig")


class TestIntegratorConfig:
    def test_defaults(self):
        cfg = IntegratorConfig()
        assert cfg.method == "dop853"
        assert cfg.rtol == 1e-12
        assert cfg.atol == 1e-12
        assert cfg.min_step == 1e-15
        assert cfg.max_steps == 10_000_000
        assert cfg.order == 4

    def test_negative_rtol_raises(self):
        with pytest.raises(ValueError, match="rtol"):
            IntegratorConfig(rtol=-1.0)

    def test_negative_atol_raises(self):
        with pytest.raises(ValueError, match="atol"):
            IntegratorConfig(atol=-1.0)

    def test_bad_max_step_raises(self):
        with pytest.raises(ValueError, match="max_step"):
            IntegratorConfig(max_step=0.0)

    def test_bad_max_steps_raises(self):
        with pytest.raises(ValueError, match="max_steps"):
            IntegratorConfig(max_steps=0)

    def test_bad_max_steps_uses_native_ceiling(self):
        with pytest.raises(ValueError, match=str(_native.MAX_INTEGRATOR_STEPS)):
            IntegratorConfig(max_steps=_native.MAX_INTEGRATOR_STEPS + 1)

    def test_bad_order_raises(self):
        with pytest.raises(ValueError, match="order"):
            IntegratorConfig(method="fixed", order=3)


class TestPropagationDiagnosticsConfig:
    def test_defaults(self):
        cfg = PropagationDiagnosticsConfig()
        assert cfg.return_accel_diagnostics is False
        assert cfg.return_torque_diagnostics is False
        assert cfg.max_points == 4000

    def test_zero_max_points_raises(self):
        with pytest.raises(ValueError, match="max_points"):
            PropagationDiagnosticsConfig(max_points=0)

    def test_bad_max_points_uses_native_ceiling(self):
        with pytest.raises(ValueError, match=str(_native.MAX_DIAGNOSTIC_POINTS)):
            PropagationDiagnosticsConfig(max_points=_native.MAX_DIAGNOSTIC_POINTS + 1)

    def test_legacy_acceleration_only_shape_is_rejected(self):
        legacy = SimpleNamespace(enabled=True, max_points=10)
        with pytest.raises(TypeError, match="PropagationDiagnosticsConfig"):
            Simulation(_leo_scenario(), ctx=_ctx(), diagnostics=legacy)

    def test_torque_request_reaches_native_options_without_enabling_acceleration(self):
        native = PropagationDiagnosticsConfig(
            return_torque_diagnostics=True,
            max_points=17,
        ).to_native()

        assert native.enabled is False
        assert native.return_torque_diagnostics is True
        assert native.max_points == 17

    def test_shared_max_points_limit_rejects_oversized_torque_request(self):
        with pytest.raises(ValueError, match=str(_native.MAX_DIAGNOSTIC_POINTS)):
            PropagationDiagnosticsConfig(
                return_torque_diagnostics=True,
                max_points=_native.MAX_DIAGNOSTIC_POINTS + 1,
            )


class TestEventConfig:
    def test_event_type_is_normalized(self):
        cfg = EventConfig(" Plane_Crossing ", event_component=2, direction=1)

        assert cfg.event_type == "plane_crossing"
        assert cfg.to_native_kwargs()["event_component"] == 2
        assert cfg.to_native_kwargs()["direction"] == 1

    @pytest.mark.parametrize(
        ("kwargs", "message"),
        [
            ({"event_type": "unknown"}, "event_type"),
            (
                {"event_type": "plane_crossing", "event_component": -1},
                "event_component",
            ),
            ({"event_type": "plane_crossing", "direction": 2}, "direction"),
            ({"event_type": "plane_crossing", "xtol": 0.0}, "xtol"),
            ({"event_type": "plane_crossing", "gtol": -1.0}, "gtol"),
        ],
    )
    def test_bad_event_config_raises(self, kwargs, message):
        with pytest.raises(ValueError, match=message):
            EventConfig(**kwargs)


class TestNativeConversion:
    def test_scenario_has_safe_analytic_context(self):
        scenario = _leo_scenario()

        assert isinstance(scenario.context, Context)
        assert scenario.context.capabilities == Context.analytic().capabilities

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


class TestSimulationPropagation:
    def test_uses_single_native_run_simulation_surface(self, monkeypatch):
        calls: dict[str, object] = {}

        def fake_run_simulation(
            scenario, spacecraft, options, ctx, max_threads=None, budget=None
        ):
            calls["scenario"] = scenario
            calls["spacecraft"] = spacecraft
            calls["options"] = options
            calls["ctx"] = ctx
            calls["max_threads"] = max_threads
            return _dummy_native_simulation_run([item.id for item in spacecraft])

        monkeypatch.setattr(_native, "run_simulation", fake_run_simulation)

        simulation = Simulation(_leo_scenario(), ctx=_ctx())
        simulation.add_spacecraft(_leo_spacecraft(), _leo_state())
        run = simulation.run(time_span=(0.0, 1.0), num_points=2, max_threads=3)

        assert run["sat"].trajectory.n_points == 2
        assert isinstance(calls["scenario"], _native.PyScenarioSpec)
        assert len(calls["spacecraft"]) == 1
        assert isinstance(calls["spacecraft"][0], _native.SimulationSpacecraft)
        assert calls["spacecraft"][0].id == "sat"
        assert isinstance(calls["options"], _native.PyPropagationOptions)
        assert calls["max_threads"] == 3

    def test_basic_two_body(self):
        trajectory = _run_single_trajectory(
            _leo_scenario(),
            _leo_spacecraft(),
            _leo_state(),
            time_span=(0, ONE_ORBIT),
        )

        assert trajectory.n_points > 0

    def test_returns_correct_point_count(self):
        trajectory = _run_single_trajectory(
            _leo_scenario(),
            _leo_spacecraft(),
            _leo_state(),
            time_span=(0, ONE_ORBIT),
            num_points=200,
        )
        assert trajectory.n_points == 200

    def test_orbit_closes(self):
        trajectory = _run_single_trajectory(
            _leo_scenario(),
            _leo_spacecraft(),
            _leo_state(),
            time_span=(0, ONE_ORBIT),
            num_points=500,
        )
        states = np.asarray(trajectory.states)
        initial = states[0]
        final = states[-1]
        np.testing.assert_allclose(initial[:3], final[:3], atol=1.0)
        np.testing.assert_allclose(initial[3:], final[3:], atol=1e-3)

    def test_two_body_srp_requires_ephemeris_capability(self):
        spacecraft = _leo_spacecraft()
        simulation = Simulation(_leo_srp_scenario(), ctx=Context.analytic())
        simulation.add_spacecraft(spacecraft, _leo_state())
        with pytest.raises(NativeError, match="ephemeris states"):
            simulation.run(time_span=(0, 3600), num_points=60)

    def test_hamiltonian_propagation_preserves_canonical_state_contract(self):
        trajectory = _run_single_trajectory(
            _hamiltonian_scenario(),
            _leo_spacecraft(),
            _hamiltonian_state(),
            time_span=(0.0, 0.1),
            num_points=3,
        )

        assert trajectory.state_layout == "hamiltonian6"
        assert trajectory.central_body is None
        assert trajectory.units == "unknown"
        assert trajectory.frame_info.origin == "CANONICAL"
        assert trajectory.frame_info.axes == "unknown"

        state = trajectory.state_at(0.05)
        assert state.state_layout == "hamiltonian6"
        assert state.q[0] == pytest.approx(np.cos(0.05), rel=0.0, abs=1e-3)
        assert state.p[0] == pytest.approx(-np.sin(0.05), rel=0.0, abs=1e-3)

        with pytest.raises(ValueError, match="Hamiltonian6"):
            _ = state.position
        with pytest.raises(
            ValueError, match="Hamiltonian6|translational position/velocity semantics"
        ):
            trajectory.position_at(0.05)

    def test_hamiltonian_lanes_use_canonical_batch_boundary(self):
        simulation = Simulation(_hamiltonian_scenario(), ctx=_ctx())
        simulation.add_spacecraft(_leo_spacecraft("h1"), _hamiltonian_state())
        simulation.add_spacecraft(
            _leo_spacecraft("h2"),
            _hamiltonian_state([0.5, 0.0, 0.0, 0.0, 0.0, 0.0]),
        )

        run = simulation.run(time_span=(0.0, 0.1), num_points=3, max_threads=1)

        assert run.spacecraft_ids == ["h1", "h2"]
        for result in run.values():
            trajectory = result.trajectory
            assert trajectory.state_layout == "hamiltonian6"
            assert trajectory.central_body is None
            assert trajectory.units == "unknown"
            assert trajectory.frame_info.origin == "CANONICAL"
            assert trajectory.frame_info.axes == "unknown"

    def test_maneuver_plan_flows_through_spacecraft_lane(self, monkeypatch):
        calls: dict[str, object] = {}

        def fake_run_simulation(
            scenario, spacecraft, options, ctx, max_threads=None, budget=None
        ):
            calls["spacecraft"] = spacecraft
            return _dummy_native_simulation_run([item.id for item in spacecraft])

        monkeypatch.setattr(_native, "run_simulation", fake_run_simulation)
        planner = Planner()
        planner.add_impulsive_burn(0.0, 0.1, 0.0, frame="vnb", epoch=3000.0)

        simulation = Simulation(_leo_scenario(), ctx=_ctx())
        simulation.add_spacecraft(
            _leo_spacecraft("sat-1"), _leo_state(), planner=planner
        )
        run = simulation.run(time_span=(0.0, 1.0), num_points=2)

        assert run["sat-1"].trajectory.n_points == 2
        assert len(calls["spacecraft"]) == 1
        assert calls["spacecraft"][0].components == []
        assert isinstance(
            calls["spacecraft"][0].dynamics_maneuver_plan,
            _native.PyManeuverPlan,
        )

    def test_simulation_failure_preserves_native_error_type(self, monkeypatch):
        monkeypatch.setattr(
            _native,
            "run_simulation",
            lambda *args, **kwargs: (_ for _ in ()).throw(
                NativeError("native failure")
            ),
        )

        simulation = Simulation(_leo_scenario(), ctx=_ctx())
        simulation.add_spacecraft(_leo_spacecraft(), _leo_state())

        with pytest.raises(NativeError, match="native failure"):
            simulation.run(time_span=(0.0, 1.0), num_points=2)

    def test_python_does_not_clamp_max_steps_when_diagnostics_enabled(
        self, monkeypatch
    ):
        calls: dict[str, object] = {}
        recorded: dict[str, object] = {}

        def fake_run_simulation(
            scenario, spacecraft, options, ctx, max_threads=None, budget=None
        ):
            calls["options"] = options
            return _dummy_native_simulation_run([item.id for item in spacecraft])

        original_to_native = IntegratorConfig.to_native

        def tracking_to_native(self, *, max_steps=None):
            recorded["max_steps_arg"] = max_steps
            return original_to_native(self, max_steps=max_steps)

        monkeypatch.setattr(_native, "run_simulation", fake_run_simulation)
        monkeypatch.setattr(IntegratorConfig, "to_native", tracking_to_native)

        simulation = Simulation(
            _leo_scenario(),
            ctx=_ctx(),
            config=IntegratorConfig(max_steps=12345),
            diagnostics=PropagationDiagnosticsConfig(
                return_accel_diagnostics=True,
                max_points=10,
            ),
        )
        simulation.add_spacecraft(_leo_spacecraft(), _leo_state())
        simulation.run(time_span=(0.0, 1.0), num_points=2)

        assert isinstance(calls["options"], _native.PyPropagationOptions)
        assert recorded["max_steps_arg"] is None
