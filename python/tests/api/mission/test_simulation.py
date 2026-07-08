"""Tests for Simulation.run() returning unified spacecraft simulation outputs."""

import json
from types import SimpleNamespace

import numpy as np
import pytest

import leibniz._native as _native
from leibniz.api.runtime.context import Context
from leibniz.api.adcs import (
    AdcsComponentSpec,
    AttitudeSubsystem,
    InertialHold,
    LvlhHold,
    MassProperties,
    Pd,
    PerfectNav,
    ReactionWheel,
    TimelineEntry,
)
from leibniz.api.dynamics.elements import CartesianElements, to_keplerian_series
from leibniz.api.environment.frames import Frames, GroundTrack
from leibniz.api.mission.planner import Planner
from leibniz.api.mission.rpo import (
    ElapsedInPhase,
    HoldPoint,
    Phase,
    RpoComponentSpec,
    TargetLvlhHold,
)
from leibniz.api.mission.scenario import Scenario
from leibniz.api.mission.simulation import (
    Simulation,
    SimulationRun,
    SpacecraftSimulationResult,
    run_simulation,
)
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


def _adcs_attitude() -> AttitudeSubsystem:
    return AttitudeSubsystem(
        mass_properties=MassProperties(
            inertia_b_kg_m2=[
                [10.0, 0.0, 0.0],
                [0.0, 10.0, 0.0],
                [0.0, 0.0, 8.0],
            ],
        ),
        reaction_wheels=[
            ReactionWheel("rw-x", [1.0, 0.0, 0.0], 0.2, 50.0, 0.05),
            ReactionWheel("rw-y", [0.0, 1.0, 0.0], 0.2, 50.0, 0.05),
            ReactionWheel("rw-z", [0.0, 0.0, 1.0], 0.2, 50.0, 0.05),
        ],
    )


def _leo_spacecraft(name: str = "sat") -> Spacecraft:
    return Spacecraft(name, mass_kg=500.0)


def _leo_adcs_spacecraft(name: str = "sat") -> Spacecraft:
    return Spacecraft(name, mass_kg=500.0, attitude=_adcs_attitude())


def _leo_state() -> SpacecraftState:
    return SpacecraftState.translational(LEO_STATE, frame="J2000", epoch=0.0)


def _leo_rigid_body_state() -> SpacecraftState:
    return SpacecraftState.rigid_body(
        q_bi=[1.0, 0.0, 0.0, 0.0],
        omega_b_rad_s=[0.01, -0.005, 0.02],
        frame="J2000",
        epoch=0.0,
        position_km=LEO_STATE[:3],
        velocity_km_s=LEO_STATE[3:],
        wheel_momenta_nms=[0.0, 0.0, 0.0],
    )


def _ctx() -> Context:
    return Context()


# The K3 ADCS component spec is FSW-only; truth (coupled two-body / reference
# orbit, torques) is a lane property passed via ``add_spacecraft(dynamics=...)``.
def _adcs_sim() -> AdcsComponentSpec:
    return (
        AdcsComponentSpec()
        .fsw(
            control_dt_s=1.0,
            estimator=PerfectNav(),
            guidance=[TimelineEntry(0.0, InertialHold([1.0, 0.0, 0.0, 0.0]))],
            controller=Pd([0.02, 0.02, 0.016], [0.4, 0.4, 0.32]),
        )
        .run_options(tick_count=2, seed=11)
    )


# Attitude-only and coupled ADCS lanes now share the same FSW-only spec; the
# lane dynamics (reference orbit vs coupled two-body) differentiate them.
_adcs_attitude_only_sim = _adcs_sim


# Coupled two-body lane truth (paired with a coupled rigid-body SpacecraftState).
_COUPLED_ADCS_DYNAMICS = {
    "type": "two_body",
    "mu_km3_s2": 398600.4418,
    "torques": [{"type": "gravity_gradient", "mu_km3_s2": 398600.4418}],
}

# Attitude-only lane truth (paired with an attitude-only rigid-body state).
_ATTITUDE_ONLY_ADCS_DYNAMICS = {
    "type": "reference_orbit",
    "orbit": {
        "type": "kepler",
        "mu_km3_s2": 398600.4418,
        "r0_km": [7000.0, 0.0, 0.0],
        "v0_km_s": [0.0, 7.546053, 0.0],
    },
    "torques": [{"type": "gravity_gradient", "mu_km3_s2": 398600.4418}],
}


# The K4 RPO component spec is FSW/guidance/safety-only; chaser hardware and
# absolute initial state live on the parent object, and chaser truth (coupled
# two-body base, torques) is a lane property passed via
# ``add_spacecraft(dynamics=...)``.
def _rpo_sim() -> RpoComponentSpec:
    return (
        RpoComponentSpec()
        .target(
            mu_km3_s2=MU_EARTH,
            attitude=TargetLvlhHold(),
        )
        .fsw(
            control_dt_s=2.0,
            estimator=PerfectNav(),
            controller=Pd([0.02, 0.02, 0.016], [0.4, 0.4, 0.32]),
        )
        .phases(
            [
                Phase(
                    name="hold",
                    translational=HoldPoint([0.0, -0.5, 0.0], correction_period_s=400.0),
                    attitude=LvlhHold(),
                    exit=[ElapsedInPhase(60.0)],
                )
            ]
        )
    )


class _DummyNativeSpacecraftResult:
    def __init__(self, spacecraft_id: str, trajectory, maneuver_report=None) -> None:
        self.id = spacecraft_id
        self.trajectory = trajectory
        self.maneuver_report = maneuver_report
        self.components = {}

    def to_dict(self):
        return {
            "id": self.id,
            "trajectory": self.trajectory,
            "maneuver_report": self.maneuver_report,
            "components": {},
        }


class _DummyNativeSimulationRun:
    def __init__(self, spacecraft):
        self.spacecraft = spacecraft

    def to_dict(self):
        return {"spacecraft": [item.to_dict() for item in self.spacecraft]}


def _dummy_native_simulation_run(ids: list[str], *, num_points: int = 2):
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
    return _DummyNativeSimulationRun(
        [_DummyNativeSpacecraftResult(spacecraft_id, trajectory) for spacecraft_id in ids]
    )


class TestSimulationSetup:
    def test_create_simulation(self):
        simulation = Simulation(_leo_scenario(), ctx=_ctx())
        assert simulation.scenario is not None
        assert simulation.config is not None

    def test_analytic_context_runs_two_body_simulation(self):
        simulation = Simulation(_leo_scenario(), ctx=Context.analytic())
        simulation.add_spacecraft(_leo_spacecraft(), _leo_state())

        run = simulation.run(time_span=(0.0, 60.0), num_points=3)

        assert run["sat"].trajectory.n_points == 3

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

    def test_add_component_materializes_spec_against_simulation_time_span(self, monkeypatch):
        class RpoSpec:
            def __init__(self) -> None:
                self.kwargs = None

            def to_spec_dict(self, **kwargs):
                self.kwargs = kwargs
                return {"target": {}, "chaser": {}, "phases": [], "run": kwargs}

        def fake_run_simulation(scenario, spacecraft, options, ctx, max_threads=None):
            return _dummy_native_simulation_run([item.id for item in spacecraft])

        monkeypatch.setattr(_native, "run_simulation", fake_run_simulation)
        spec = RpoSpec()
        simulation = Simulation(_leo_scenario(), ctx=_ctx())
        simulation.add_spacecraft(_leo_spacecraft(), _leo_state())
        simulation.add_component("sat", "rpo", spec, spec_kwargs={"seed": 12})
        simulation.run(time_span=(0, 4), num_points=2)

        assert spec.kwargs["time_span"] == (0, 4)
        assert spec.kwargs["seed"] == 12

    def test_component_builders_derive_run_grid_from_simulation_time_span(
        self,
        monkeypatch,
    ):
        captured_specs: dict[str, dict[str, str | None]] = {}

        class FakeSimulationSpacecraft:
            def __init__(
                self,
                spacecraft_id,
                spacecraft,
                state,
                components,
            ) -> None:
                self.id = spacecraft_id
                captured_specs[spacecraft_id] = {
                    component.component_type: component.spec_json
                    for component in components
                    if component.component_type != "trajectory"
                }

        class FakeSimulationComponent:
            def __init__(self, component_type, component_id=None, spec_json=None, maneuver_plan=None):
                self.component_type = component_type
                self.id = component_id
                self.spec_json = spec_json
                self.maneuver_plan = maneuver_plan

        def fake_run_simulation(scenario, spacecraft, options, ctx, max_threads=None):
            return _dummy_native_simulation_run([item.id for item in spacecraft])

        monkeypatch.setattr(_native, "SimulationComponent", FakeSimulationComponent)
        monkeypatch.setattr(_native, "SimulationSpacecraft", FakeSimulationSpacecraft)
        monkeypatch.setattr(_native, "run_simulation", fake_run_simulation)

        simulation = Simulation(_leo_scenario(), ctx=_ctx())
        simulation.add_spacecraft(
            _leo_spacecraft("adcs-sat"),
            _leo_state(),
            components=[{"type": "adcs", "spec": _adcs_sim()}],
        )
        simulation.add_spacecraft(
            _leo_spacecraft("rpo-sat"),
            _leo_state(),
            components=[{"type": "rpo", "spec": _rpo_sim()}],
        )

        simulation.run(time_span=(10.0, 70.0), num_points=2)

        adcs_spec = json.loads(captured_specs["adcs-sat"]["adcs"])
        adcs_run = adcs_spec["run"]
        rpo_spec = json.loads(captured_specs["rpo-sat"]["rpo"])
        rpo_run = rpo_spec["run"]
        assert "spacecraft" not in adcs_spec
        assert "initial_state" not in adcs_spec
        assert "t_start_s" not in adcs_run
        assert adcs_run["tick_count"] == 60
        assert adcs_run["seed"] == 11
        assert rpo_spec["target"]["object_id"] == "target"
        assert "spacecraft" not in rpo_spec["chaser"]
        assert "initial_state" not in rpo_spec["chaser"]
        assert "torques" not in rpo_spec["chaser"]
        assert "truth_magnetic_field" not in rpo_spec["chaser"]
        assert "t_start_s" not in rpo_run
        assert rpo_run["tick_count"] == 30

    def test_spacecraft_can_disable_automatic_trajectory_component(self, monkeypatch):
        captured_components: dict[str, list[str]] = {}

        class FakeSimulationSpacecraft:
            def __init__(
                self,
                spacecraft_id,
                spacecraft,
                state,
                components,
            ) -> None:
                self.id = spacecraft_id
                captured_components[spacecraft_id] = [
                    component.component_type for component in components
                ]

        class FakeSimulationComponent:
            def __init__(self, component_type, component_id=None, spec_json=None, maneuver_plan=None):
                self.component_type = component_type
                self.id = component_id
                self.spec_json = spec_json
                self.maneuver_plan = maneuver_plan

        def fake_run_simulation(scenario, spacecraft, options, ctx, max_threads=None):
            return _dummy_native_simulation_run([item.id for item in spacecraft])

        monkeypatch.setattr(_native, "SimulationComponent", FakeSimulationComponent)
        monkeypatch.setattr(_native, "SimulationSpacecraft", FakeSimulationSpacecraft)
        monkeypatch.setattr(_native, "run_simulation", fake_run_simulation)

        simulation = Simulation(_leo_scenario(), ctx=_ctx())
        simulation.add_spacecraft(
            _leo_spacecraft("analysis-host"),
            _leo_state(),
            components=[{"type": "adcs", "spec": _adcs_sim()}],
            propagate=False,
        )

        simulation.run(time_span=(0.0, 60.0), num_points=2)

        assert captured_components["analysis-host"] == ["adcs"]

    def test_run_no_spacecraft_raises(self):
        simulation = Simulation(_leo_scenario(), ctx=_ctx())
        with pytest.raises(ValueError, match="No spacecraft"):
            simulation.run(time_span=(0, 3600))


class TestSimulationRun:
    def test_single_spacecraft_returns_mixed_outputs_by_name(self):
        simulation = Simulation(_leo_scenario(), ctx=_ctx())
        simulation.add_spacecraft(_leo_spacecraft(), _leo_state())

        run = simulation.run(time_span=(0, 3600), num_points=100)

        assert isinstance(run, SimulationRun)
        assert list(run.keys()) == ["sat"]
        assert run["sat"].trajectory.n_points == 100
        assert run["sat"].components == {}
        assert not hasattr(run["sat"], "adcs")
        assert not hasattr(run["sat"], "rpo")
        assert not hasattr(run["sat"], "comms")

    def test_multi_spacecraft_returns_each_mixed_output(self):
        simulation = Simulation(_leo_scenario(), ctx=_ctx())
        simulation.add_spacecraft(_leo_spacecraft("sat-1"), _leo_state())
        simulation.add_spacecraft(_leo_spacecraft("sat-2"), _leo_state())

        run = simulation.run(time_span=(0, 3600), num_points=80)

        assert len(run) == 2
        assert run["sat-1"].trajectory.n_points == 80
        assert run["sat-2"].trajectory.n_points == 80

    def test_failures_raise_native_error(self, monkeypatch):
        def fake_run_simulation(scenario, spacecraft, options, ctx, max_threads=None):
            raise RuntimeError("simulation failed for 'sat-2'")

        monkeypatch.setattr(_native, "run_simulation", fake_run_simulation)

        simulation = Simulation(_leo_scenario(), ctx=_ctx())
        simulation.add_spacecraft(_leo_spacecraft("sat-1"), _leo_state())
        simulation.add_spacecraft(_leo_spacecraft("sat-2"), _leo_state())

        with pytest.raises(NativeError, match="sat-2"):
            simulation.run(time_span=(0, 3600), num_points=2)

    def test_run_forwards_max_threads_to_unified_native_surface(self, monkeypatch):
        calls: dict[str, object] = {}

        def fake_run_simulation(scenario, spacecraft, options, ctx, max_threads=None):
            calls["spacecraft_ids"] = [item.id for item in spacecraft]
            calls["max_threads"] = max_threads
            return _dummy_native_simulation_run(calls["spacecraft_ids"], num_points=2)

        monkeypatch.setattr(_native, "run_simulation", fake_run_simulation)

        simulation = Simulation(_leo_scenario(), ctx=_ctx())
        simulation.add_spacecraft(_leo_spacecraft(), _leo_state())

        run = simulation.run(time_span=(0, 3600), num_points=2, max_threads=4)

        assert calls["max_threads"] == 4
        assert run["sat"].trajectory.n_points == 2

    def test_run_simulation_function_uses_unified_native_surface(self, monkeypatch):
        calls: dict[str, object] = {}

        def fake_run_simulation(scenario, spacecraft, options, ctx, max_threads=None):
            calls["spacecraft_ids"] = [item.id for item in spacecraft]
            calls["max_threads"] = max_threads
            return _dummy_native_simulation_run(calls["spacecraft_ids"], num_points=3)

        monkeypatch.setattr(_native, "run_simulation", fake_run_simulation)

        run = run_simulation(
            _leo_scenario(),
            [("sat-direct", _leo_spacecraft("unused-name"), _leo_state())],
            time_span=(0, 3600),
            num_points=3,
            ctx=_ctx(),
            max_threads=3,
        )

        assert calls["spacecraft_ids"] == ["sat-direct"]
        assert calls["max_threads"] == 3
        assert run["sat-direct"].trajectory.n_points == 3

    def test_mixed_orbit_and_adcs_outputs_share_one_run(self):
        simulation = Simulation(_leo_scenario(), ctx=_ctx())
        simulation.add_spacecraft(
            _leo_adcs_spacecraft(),
            _leo_rigid_body_state(),
            components=[{"type": "adcs", "id": "body-loop", "spec": _adcs_sim()}],
            dynamics=dict(_COUPLED_ADCS_DYNAMICS),
        )

        run = simulation.run(time_span=(0, 60), num_points=2)

        sat = run["sat"]
        assert sat.trajectory.n_points == 2
        component = sat.component("body-loop")
        assert component is not None
        assert component.id == "body-loop"
        assert component.kind == "adcs"
        assert component.channel == "attitude"
        assert component.payload.seed == 11
        assert component.payload.times_s.shape == (61,)
        assert "adcs" not in sat.components
        assert sat.components["body-loop"].payload.seed == 11
        assert sat.components_by_kind("adcs")[0].id == "body-loop"
        serialized = run.to_dict()["spacecraft"][0]
        assert "adcs" not in serialized
        assert serialized["components"]["body-loop"]["kind"] == "adcs"
        assert serialized["components"]["body-loop"]["payload"]["seed"] == 11

    def test_attitude_only_adcs_runs_on_reference_orbit_dynamics(self):
        # Attitude-only ADCS lanes now take an analytic reference-orbit lane
        # dynamics as their truth (no explicit trajectory component).
        simulation = Simulation(_leo_scenario(), ctx=Context.analytic())
        simulation.add_spacecraft(
            _leo_adcs_spacecraft(),
            SpacecraftState.rigid_body(
                q_bi=[1.0, 0.0, 0.0, 0.0],
                omega_b_rad_s=[0.01, -0.005, 0.02],
                frame="J2000",
                epoch=0.0,
                wheel_momenta_nms=[0.0, 0.0, 0.0],
            ),
            components=[
                {
                    "type": "adcs",
                    "id": "attitude-only",
                    "spec": _adcs_attitude_only_sim(),
                }
            ],
            dynamics=dict(_ATTITUDE_ONLY_ADCS_DYNAMICS),
        )

        run = simulation.run(time_span=(0.0, 2.0), num_points=3)

        sat = run["sat"]
        component = sat.component("attitude-only")
        assert component is not None
        assert component.kind == "adcs"
        assert component.payload.times_s.shape == (3,)

    def test_component_only_adcs_lane_is_rejected(self):
        # K3: the ADCS component never owns object-state truth, so an ADCS lane
        # with no lane dynamics (dynamics=None) has no truth writer and the
        # native compiler rejects it.
        simulation = Simulation(_leo_scenario(), ctx=Context.analytic())
        simulation.add_spacecraft(
            _leo_adcs_spacecraft(),
            SpacecraftState.rigid_body(
                q_bi=[1.0, 0.0, 0.0, 0.0],
                omega_b_rad_s=[0.01, -0.005, 0.02],
                frame="J2000",
                epoch=0.0,
                wheel_momenta_nms=[0.0, 0.0, 0.0],
            ),
            components=[
                {"type": "adcs", "id": "attitude-only", "spec": _adcs_attitude_only_sim()}
            ],
            dynamics=None,
        )

        with pytest.raises(ValueError, match="object-state authority"):
            simulation.run(time_span=(0.0, 2.0), num_points=3)

    def test_run_exposes_generic_state_record_index(self):
        simulation = Simulation(_leo_scenario(), ctx=_ctx())
        simulation.add_spacecraft(_leo_spacecraft(), _leo_state())

        run = simulation.run(time_span=(0, 60), num_points=2)

        records = run["sat"].state_records
        assert records
        object_state_records = [
            record
            for record in records
            if record.channel == "object_state" and record.quantity == "object_state"
        ]
        trajectory_records = [
            record for record in records if record.channel == "trajectory"
        ]
        assert object_state_records[0].producer_component_id == "kernel"
        assert object_state_records[0].producer_phase == "environment"
        assert object_state_records[0].history_index == 0
        assert trajectory_records
        assert run["sat"].to_dict()["state_records"][0]["channel"]

    def test_object_state_samples_layout_exact_against_state_records(self):
        # K6 kernel trace surface: the object-state trace is the authoritative
        # absolute-state consumer surface. Pins are exact (tolerance 0): the
        # trace shares the trajectory's integration source and the grid is
        # the frozen anchored expression t_start + k * dt.
        t_start, t_end, num_points = 0.0, 60.0, 4
        simulation = Simulation(_leo_scenario(), ctx=_ctx())
        simulation.add_spacecraft(_leo_spacecraft(), _leo_state())

        run = simulation.run(time_span=(t_start, t_end), num_points=num_points)
        sat = run["sat"]

        samples = sat.object_state_samples
        layout = sat.object_state_layout
        array = np.asarray(sat.object_state_array)
        times = np.asarray(sat.object_state_times_s)

        # Exact layout descriptor for a translational6 lane.
        assert layout == {
            "name": "translational6",
            "dim": 6,
            "position_offset": 0,
            "velocity_offset": 3,
            "mass_index": None,
            "quat_offset": None,
            "omega_offset": None,
            "wheel_offset": None,
            "gimbal_offset": None,
            "wheel_count": 0,
            "gimbal_count": 0,
        }
        assert array.shape == (len(samples), layout["dim"])

        # One typed sample per committed object_state history record, exposed
        # in history order (record k IS history index k).
        object_state_records = [
            record
            for record in sat.state_records
            if record.channel == "object_state" and record.quantity == "object_state"
        ]
        assert len(samples) == len(object_state_records)

        # Anchored grid times, exact float equality (frozen: t_start + k * dt,
        # never accumulated) — every k, no spot checks.
        dt = (t_end - t_start) / (num_points - 1)
        assert times.shape == (len(samples),)
        for k in range(len(samples)):
            assert times[k] == t_start + k * dt

        # Per-sample bit-identity pins (tolerance 0) between the typed
        # samples, the times vector, and the (N, dim) array: sample k carries
        # sample_index k, its time is bit-identical to times[k], and its flat
        # state vector is bit-identical to array row k AND to the typed
        # state's own flat vector.
        for k, sample in enumerate(samples):
            assert sample.sample_index == k
            assert np.float64(sample.time_s).tobytes() == times[k:k + 1].tobytes()
            state_vector = np.asarray(sample.state_vector, dtype=np.float64)
            assert state_vector.shape == (layout["dim"],)
            assert state_vector.tobytes() == array[k].tobytes()
            typed_vector = np.asarray(sample.state.state_vector, dtype=np.float64)
            assert typed_vector.tobytes() == state_vector.tobytes()

        # Record-vs-sample alignment on the shared values: object_state
        # record k is history index k; record 0 is the kernel-committed t0
        # seed (provenance "kernel", no commit time), the terminal record is
        # the finalize commit (no commit time), and every tick-committed
        # record's provenance time is bit-identical to the sample time on
        # this output-sample lane.
        assert object_state_records[0].producer_component_id == "kernel"
        assert object_state_records[0].time_s is None
        assert object_state_records[-1].producer_component_id == "trajectory"
        assert object_state_records[-1].time_s is None
        for k, record in enumerate(object_state_records):
            assert record.history_index == k
            if record.time_s is not None:
                assert (
                    np.float64(record.time_s).tobytes()
                    == np.float64(samples[k].time_s).tobytes()
                )

        # Sample positions equal the trajectory state rows exactly
        # (tolerance 0 — same integration source).
        trajectory_states = np.asarray(sat.trajectory.states)
        position_offset = layout["position_offset"]
        assert trajectory_states.shape[0] == len(samples)
        assert np.array_equal(
            array[:, position_offset:position_offset + 3],
            trajectory_states[:, :3],
        )

    def test_object_state_samples_rigid_body_quaternions_and_record_alignment(self):
        # K6 trace surface, rigid-body (coupled ADCS) lane: the quaternion
        # block of EVERY sample is unit-norm within 1e-9, the anchored grid
        # holds for every k, the (N, dim) array rows are bit-identical to the
        # typed sample vectors, and the object_state records align with the
        # samples (record k IS history index k; live-input lanes commit tick
        # k's integrated state at the tick-start time t_start + (k - 1) * dt).
        t_start, t_end, num_points = 0.0, 60.0, 61
        simulation = Simulation(_leo_scenario(), ctx=_ctx())
        simulation.add_spacecraft(
            _leo_adcs_spacecraft(),
            _leo_rigid_body_state(),
            components=[{"type": "adcs", "id": "body-loop", "spec": _adcs_sim()}],
            dynamics=dict(_COUPLED_ADCS_DYNAMICS),
        )

        run = simulation.run(time_span=(t_start, t_end), num_points=num_points)
        sat = run["sat"]

        samples = sat.object_state_samples
        layout = sat.object_state_layout
        array = np.asarray(sat.object_state_array)
        times = np.asarray(sat.object_state_times_s)

        assert layout["name"] == "rigid_body"
        assert layout["quat_offset"] is not None
        assert array.shape == (num_points, layout["dim"])
        assert len(samples) == num_points

        # Anchored grid (frozen: t_start + k * dt) for every k, plus
        # per-sample bit-identity between the array rows and the typed
        # sample state vectors.
        dt = (t_end - t_start) / (num_points - 1)
        for k, sample in enumerate(samples):
            assert sample.sample_index == k
            assert times[k] == t_start + k * dt
            assert np.float64(sample.time_s).tobytes() == times[k:k + 1].tobytes()
            state_vector = np.asarray(sample.state_vector, dtype=np.float64)
            assert state_vector.tobytes() == array[k].tobytes()

        # Every quaternion block is unit-norm within 1e-9 (scalar-first
        # Hamilton [qw, qx, qy, qz], renormalized truth handoff).
        quat_offset = layout["quat_offset"]
        quaternions = array[:, quat_offset:quat_offset + 4]
        norms = np.linalg.norm(quaternions, axis=1)
        assert np.abs(norms - 1.0).max() <= 1e-9

        # Record alignment: record k is history index k; record 0 is the
        # kernel t0 seed (no commit time), and every tick-committed record on
        # this live-input lane carries the tick-start commit time
        # t_start + (k - 1) * dt (exact — the sample itself is the state at
        # the interval end t_start + k * dt).
        object_state_records = [
            record
            for record in sat.state_records
            if record.channel == "object_state" and record.quantity == "object_state"
        ]
        assert len(object_state_records) == len(samples)
        assert object_state_records[0].producer_component_id == "kernel"
        assert object_state_records[0].time_s is None
        for k, record in enumerate(object_state_records):
            assert record.history_index == k
            if k > 0:
                assert record.producer_component_id == "trajectory"
                assert record.time_s == t_start + (k - 1) * dt

    def test_object_state_times_are_simulation_relative_not_epoch_absolute(self):
        # K6 time-base pin: the object-state trace times are
        # simulation-relative anchored grid seconds on the SAME axis as
        # trajectory.times — the scenario epoch is NEVER folded in. The
        # absolute-epoch bookkeeping lives in the trajectory metadata epoch
        # (epoch_et); resolving the trace against SPICE/calendar epochs goes
        # through that named conversion point only.
        epoch = 700000000.0
        scenario = (
            Scenario(epoch=epoch)
            .add_body("earth", central=True)
            .set_two_body(body="earth")
        )
        simulation = Simulation(scenario, ctx=_ctx())
        simulation.add_spacecraft(
            _leo_spacecraft(),
            SpacecraftState.translational(LEO_STATE, frame="J2000", epoch=epoch),
        )

        run = simulation.run(time_span=(0.0, 60.0), num_points=4)
        sat = run["sat"]

        times = np.asarray(sat.object_state_times_s)
        assert np.array_equal(times, np.asarray([0.0, 20.0, 40.0, 60.0]))
        assert np.array_equal(times, np.asarray(sat.trajectory.times))
        for k, sample in enumerate(sat.object_state_samples):
            assert sample.time_s == times[k]
        # The epoch is bookkept once, in the trajectory metadata.
        assert sat.trajectory.epoch_et == epoch

    def test_to_dict_pins_object_state_samples_schema(self):
        simulation = Simulation(_leo_scenario(), ctx=_ctx())
        simulation.add_spacecraft(_leo_spacecraft(), _leo_state())

        run = simulation.run(time_span=(0, 60), num_points=2)
        data = run["sat"].to_dict()

        # All previously pinned keys survive.
        for key in (
            "id",
            "trajectory",
            "event",
            "maneuver_report",
            "accel_diagnostics",
            "provider_cache_stats",
            "egm_cache_stats",
            "components",
            "state_records",
        ):
            assert key in data
        # K6 trace keys, exact per-entry key set.
        assert "object_state_samples" in data
        assert data["object_state_samples"]
        assert set(data["object_state_samples"][0]) == {
            "sample_index",
            "time_s",
            "state_vector",
        }
        assert "object_state_layout" in data

        # A fake native result without the K6 attrs still serializes via the
        # wrapper setdefault idiom (empty list / None).
        fake = SpacecraftSimulationResult(
            _DummyNativeSpacecraftResult("fake", None)
        )
        fake_data = fake.to_dict()
        assert fake_data["object_state_samples"] == []
        assert fake_data["object_state_layout"] is None


class TestSimulationWithBurns:
    def test_planner_with_epoch_burn_returns_maneuver_report(self):
        simulation = Simulation(_leo_scenario(), ctx=_ctx())
        planner = Planner()
        planner.add_impulsive_burn(0.0, 0.1, 0.0, frame="vnb", epoch=3000.0)

        simulation.add_spacecraft(_leo_spacecraft(), _leo_state(), planner=planner)
        run = simulation.run(time_span=(0, ONE_ORBIT), num_points=200)

        report = run["sat"].maneuver_report
        assert report is not None
        assert report.executed_delta_v_mps > 0.0
        assert report.unresolved_command_count == 0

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

        run = simulation.run(time_span=(0, 3600), num_points=50)
        trajectory = run["sat"].trajectory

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
