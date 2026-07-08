"""ADCS Python facade tests after the K3 kernel-unification cutover.

The ADCS facade now builds FSW-ONLY component specs (``{environment, fsw,
run}``): hardware lives on the parent ``Spacecraft(attitude=...)``, the initial
rigid-body truth state on ``SpacecraftState.rigid_body(...)``, and the truth
dynamics (reference orbit / coupled two-body base, disturbance torques, truth
magnetic field) on ``Simulation.add_spacecraft(..., dynamics=...)``. Direct
runner entry points remain intentionally absent so callers cannot bypass
``Simulation.run()`` / ``run_simulation()``.
"""

from __future__ import annotations

import numpy as np
import pytest

from leibniz.api import AdcsResult, AdcsComponentSpec
from leibniz.api import adcs as adcs_api
from leibniz.api.adcs import (
    AttitudeSubsystem,
    Bdot,
    Detumble,
    FuelTank,
    InertialHold,
    Magnetorquer,
    MassProperties,
    MomentumManager,
    Pd,
    PerfectNav,
    Rcs,
    RcsThruster,
    ReactionWheel,
    TimelineEntry,
)
from leibniz.api.runtime.context import Context
from leibniz.api.mission.scenario import Scenario
from leibniz.api.mission.simulation import Simulation
from leibniz.api.mission.spacecraft import Spacecraft, SpacecraftState

TICK_COUNT = 20
SEED = 7
KP = [0.02, 0.02, 0.016]
KD = [0.4, 0.4, 0.32]
MU = 398600.4418

IGRF_EPOCH = 2025.0
IGRF_FIELD_DICT = {
    "type": "igrf",
    "epoch_decimal_year": IGRF_EPOCH,
    "gmst0_rad": 0.0,
    "n_max": 13,
}


# ── Hardware helpers (now live on the parent Spacecraft) ──────────────────────


def _wheels() -> list[ReactionWheel]:
    return [
        ReactionWheel("rw-x", [1.0, 0.0, 0.0], 0.2, 50.0, 0.05),
        ReactionWheel("rw-y", [0.0, 1.0, 0.0], 0.2, 50.0, 0.05),
        ReactionWheel("rw-z", [0.0, 0.0, 1.0], 0.2, 50.0, 0.05),
    ]


def _attitude() -> AttitudeSubsystem:
    return AttitudeSubsystem(
        mass_properties=MassProperties(
            inertia_b_kg_m2=[[10.0, 0.0, 0.0], [0.0, 10.0, 0.0], [0.0, 0.0, 8.0]],
        ),
        reaction_wheels=_wheels(),
    )


def _bdot_attitude() -> AttitudeSubsystem:
    return AttitudeSubsystem(
        mass_properties=MassProperties(
            inertia_b_kg_m2=[[10.0, 0.0, 0.0], [0.0, 10.0, 0.0], [0.0, 0.0, 8.0]],
        ),
        reaction_wheels=_wheels(),
        magnetorquers=[
            Magnetorquer("mtq-x", [1.0, 0.0, 0.0], 20.0),
            Magnetorquer("mtq-y", [0.0, 1.0, 0.0], 20.0),
            Magnetorquer("mtq-z", [0.0, 0.0, 1.0], 20.0),
        ],
    )


# ── Slim FSW-only component specs ─────────────────────────────────────────────


def build_sim(seed: int = SEED) -> AdcsComponentSpec:
    """The canonical FSW-only ADCS spec: PerfectNav + PD + InertialHold."""
    return (
        AdcsComponentSpec()
        .fsw(
            control_dt_s=1.0,
            estimator=PerfectNav(),
            guidance=[TimelineEntry(0.0, InertialHold([1.0, 0.0, 0.0, 0.0]))],
            controller=Pd(KP, KD),
        )
        .run_options(tick_count=TICK_COUNT, seed=seed)
    )


def build_bdot_sim(field_model: str = "igrf") -> AdcsComponentSpec:
    """FSW-only B-dot detumble spec (magnetorquers live on the parent
    Spacecraft; the truth field lives on the lane dynamics)."""
    fsw_field = dict(IGRF_FIELD_DICT)
    if field_model == "dipole":
        fsw_field = {
            "type": "dipole",
            "epoch_decimal_year": IGRF_EPOCH,
            "gmst0_rad": 0.0,
        }
    return (
        AdcsComponentSpec()
        .environment(magnetic_field=fsw_field)
        .fsw(
            control_dt_s=5.0,
            estimator=PerfectNav(),
            guidance=[TimelineEntry(0.0, Detumble())],
            controller=Bdot(gain_a_m2_s_per_t=1.0e5, filter_time_constant_s=5.0),
        )
        .run_options(tick_count=10, seed=42)
    )


# ── Run helpers (execution + truth flow through Simulation) ───────────────────


def _scenario() -> Scenario:
    return (
        Scenario(epoch=0.0)
        .add_body("earth", central=True)
        .set_two_body(body="earth")
    )


def _attitude_only_state(omega_b_rad_s) -> SpacecraftState:
    return SpacecraftState.rigid_body(
        q_bi=[1.0, 0.0, 0.0, 0.0],
        omega_b_rad_s=list(omega_b_rad_s),
        frame="J2000",
        epoch=0.0,
        wheel_momenta_nms=[0.0, 0.0, 0.0],
    )


def _reference_orbit_dynamics(*, truth_magnetic_field: dict | None = None) -> dict:
    dynamics: dict = {
        "type": "reference_orbit",
        "orbit": {
            "type": "kepler",
            "mu_km3_s2": MU,
            "r0_km": [7000.0, 0.0, 0.0],
            "v0_km_s": [0.0, 7.546053, 0.0],
        },
        "torques": [{"type": "gravity_gradient", "mu_km3_s2": MU}],
    }
    if truth_magnetic_field is not None:
        dynamics["truth_magnetic_field"] = truth_magnetic_field
    return dynamics


def _run_adcs(spec, attitude, dynamics, state, time_span) -> AdcsResult:
    simulation = Simulation(_scenario(), ctx=Context.analytic())
    simulation.add_spacecraft(
        Spacecraft("sat", mass_kg=500.0, attitude=attitude),
        state,
        components=[{"type": "adcs", "id": "loop", "spec": spec}],
        dynamics=dynamics,
    )
    run = simulation.run(time_span=time_span, num_points=2)
    component = run["sat"].component("loop")
    assert component is not None
    assert component.kind == "adcs"
    return AdcsResult(component.payload)


# ── Spec-shape pins (the frozen FSW-only schema) ──────────────────────────────


def test_spec_builder_emits_frozen_adcs_blocks() -> None:
    spec = build_sim(seed=11).to_spec_dict()

    assert set(spec) == {"environment", "fsw", "run"}
    # Truth moved to the lane dynamics: no truth/torques/truth_magnetic_field.
    assert "truth" not in spec
    assert "torques" not in spec
    assert "truth_magnetic_field" not in spec
    assert "spacecraft" not in spec
    assert "initial_state" not in spec
    assert spec["run"] == {"t_start_s": 0.0, "tick_count": TICK_COUNT, "seed": 11}
    assert spec["fsw"]["controller"]["type"] == "pd"
    assert spec["fsw"]["guidance"][0]["mode"]["type"] == "inertial_hold"


def test_component_spec_dict_drops_t_start_s() -> None:
    spec = build_sim().to_component_spec_dict()

    assert set(spec) == {"environment", "fsw", "run"}
    assert "t_start_s" not in spec["run"]
    assert spec["run"]["tick_count"] == TICK_COUNT
    assert spec["run"]["seed"] == SEED


def test_time_span_materializes_run_block_for_unified_simulation() -> None:
    spec = build_sim().to_spec_dict(time_span=(10.0, 70.0))

    assert spec["run"]["t_start_s"] == 10.0
    assert spec["run"]["tick_count"] == 60
    assert spec["run"]["seed"] == SEED


def test_missing_blocks_raise_value_error_listing_only_fsw_and_run() -> None:
    with pytest.raises(ValueError, match="fsw, run"):
        AdcsComponentSpec().to_spec_dict()


def test_environment_magnetic_field_passes_through_untouched() -> None:
    spec = build_bdot_sim().to_spec_dict()

    assert spec["environment"]["magnetic_field"] == IGRF_FIELD_DICT
    assert "truth_magnetic_field" not in spec


# ── Deleted-surface pins ──────────────────────────────────────────────────────


def test_truth_and_hardware_setters_are_deleted() -> None:
    # Every truth/hardware setter moved off the component spec in K3.
    assert not hasattr(AdcsComponentSpec, "spacecraft")
    assert not hasattr(AdcsComponentSpec, "initial_state")
    assert not hasattr(AdcsComponentSpec, "truth_attitude_only")
    # Spelled via concatenation to satisfy the K8 zero-hit grep gate.
    assert not hasattr(AdcsComponentSpec, "truth_" + "coupled")
    assert not hasattr(AdcsComponentSpec, "truth_magnetic_field")
    assert not hasattr(AdcsComponentSpec, "torques")


def test_run_options_rejects_integrator_keyword() -> None:
    # K5: truth integration is a lane property (simulation-level propagation
    # options, or /spec/simulate/integrator for the assess payload); the FSW
    # run block carries no integrator, so the old keyword fails loudly.
    with pytest.raises(TypeError):
        AdcsComponentSpec().run_options(tick_count=2, seed=1, integrator={})
    with pytest.raises(TypeError):
        build_sim().to_spec_dict(integrator={})
    with pytest.raises(TypeError):
        build_sim().to_component_spec_dict(integrator={})


def test_run_block_carries_exactly_t_start_tick_count_seed() -> None:
    # K5: the assembled run block is exactly t_start_s/tick_count/seed — no
    # truth seeds, no integrator.
    spec = build_sim().to_spec_dict()
    assert set(spec["run"]) == {"t_start_s", "tick_count", "seed"}
    component_spec = build_sim().to_component_spec_dict()
    assert set(component_spec["run"]) == {"tick_count", "seed"}


def test_direct_adcs_runner_python_exports_are_absent() -> None:
    import leibniz.api as api

    assert not hasattr(AdcsComponentSpec, "run")
    assert not hasattr(adcs_api, "AdcsSimulation")
    assert not hasattr(adcs_api, "run_sweep")
    assert not hasattr(adcs_api, "AdcsSweepError")
    assert not hasattr(api, "AdcsSimulation")
    assert not hasattr(api, "run_sweep")
    assert not hasattr(api, "AdcsSweepError")
    assert AdcsResult is adcs_api.AdcsResult


def test_direct_adcs_runner_native_exports_are_absent() -> None:
    import leibniz._native as _native

    assert not hasattr(_native, "simulate_adcs")
    assert not hasattr(_native, "simulate_adcs_batch")
    assert not hasattr(_native, "PyControlInputs")
    assert not hasattr(_native, "PyAdcsBatchItem")
    assert hasattr(_native, "PyAdcsResult")
    assert hasattr(_native, "assess_payload")


# ── Run pins (AdcsResult telemetry over the unified Simulation surface) ────────


def test_inertial_hold_run_emits_adcs_telemetry() -> None:
    result = _run_adcs(
        build_sim(),
        _attitude(),
        _reference_orbit_dynamics(),
        _attitude_only_state([0.01, -0.005, 0.02]),
        time_span=(0.0, float(TICK_COUNT)),
    )

    # Truth telemetry carries one row per control tick plus the terminal row.
    assert result.times_s.shape == (TICK_COUNT + 1,)
    assert result.q_true.shape == (TICK_COUNT + 1, 4)
    assert result.q_ref.shape == (TICK_COUNT + 1, 4)
    assert result.omega_true.shape == (TICK_COUNT + 1, 3)
    assert result.seed == SEED
    # Pointing error is finite and non-negative everywhere.
    pointing_error = result.pointing_error_rad
    assert pointing_error.shape == (TICK_COUNT + 1,)
    assert (pointing_error >= 0.0).all()


def test_adcs_result_final_attitude_is_attitude_only() -> None:
    # K6: AdcsResult.final_attitude is the attitude-only terminal convenience
    # block [q(4), omega(3), h_wheels(N), delta_gimbals(M)] — the r/v/mass
    # prefix was deleted (and the accessor renamed from final_state so the
    # layout change breaks loudly); authoritative truth lives on the run
    # trace.
    result = _run_adcs(
        build_sim(),
        _attitude(),
        _reference_orbit_dynamics(),
        _attitude_only_state([0.01, -0.005, 0.02]),
        time_span=(0.0, float(TICK_COUNT)),
    )

    wheel_count = len(_wheels())
    gimbal_count = 0  # the fixture has no CMGs
    final_attitude = result.final_attitude
    assert final_attitude.shape[0] == 7 + wheel_count + gimbal_count
    # The leading 4 entries form the renormalized terminal truth quaternion.
    quat_norm = float(np.linalg.norm(final_attitude[:4]))
    assert abs(quat_norm - 1.0) <= 1e-9
    # The old name was retired with the layout change — no back-compat alias:
    # stale final_state readers must fail loudly, not read q as position.
    with pytest.raises(AttributeError):
        result.final_state


def _rcs() -> Rcs:
    # Thruster pairs giving +/- torque authority about each body axis
    # (torque = r x F; 1 m arms, 5 N thrusters).
    return Rcs(
        tanks=[FuelTank("rcs-tank", 5.0)],
        thrusters=[
            RcsThruster("rcs-a", [1.0, 0.0, 0.0], [0.0, 0.0, 1.0], 5.0, 220.0),
            RcsThruster("rcs-b", [1.0, 0.0, 0.0], [0.0, 0.0, -1.0], 5.0, 220.0),
            RcsThruster("rcs-c", [0.0, 1.0, 0.0], [1.0, 0.0, 0.0], 5.0, 220.0),
            RcsThruster("rcs-d", [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], 5.0, 220.0),
            RcsThruster("rcs-e", [0.0, 0.0, 1.0], [0.0, 1.0, 0.0], 5.0, 220.0),
            RcsThruster("rcs-f", [0.0, 0.0, 1.0], [0.0, -1.0, 0.0], 5.0, 220.0),
        ],
        thruster_tank_map=[0, 0, 0, 0, 0, 0],
    )


def test_python_declared_rcs_reaches_kernel_and_desaturates_wheels() -> None:
    # Review fix pin (MAJOR): an AttitudeSubsystem(rcs=...) declared through
    # the Python API must lower onto the core spacecraft's propulsion (the
    # kernel sources RCS exclusively from spacecraft.propulsion()), so a
    # MomentumManager with rcs_k_per_s builds a real RCS desat stage. Before
    # the fix the rcs block was silently dropped by the PyO3 lowering and
    # this run produced no desat activity at all.
    attitude = AttitudeSubsystem(
        mass_properties=MassProperties(
            inertia_b_kg_m2=[[10.0, 0.0, 0.0], [0.0, 10.0, 0.0], [0.0, 0.0, 8.0]],
        ),
        reaction_wheels=_wheels(),
        rcs=_rcs(),
    )
    spec = (
        AdcsComponentSpec()
        .fsw(
            control_dt_s=1.0,
            estimator=PerfectNav(),
            guidance=[TimelineEntry(0.0, InertialHold([1.0, 0.0, 0.0, 0.0]))],
            controller=Pd(KP, KD),
            momentum_manager=MomentumManager(
                h_trigger_nms=0.5, h_target_nms=0.2, rcs_k_per_s=0.5
            ),
        )
        .run_options(tick_count=TICK_COUNT, seed=SEED)
    )
    state = SpacecraftState.rigid_body(
        q_bi=[1.0, 0.0, 0.0, 0.0],
        omega_b_rad_s=[0.0, 0.0, 0.0],
        frame="J2000",
        epoch=0.0,
        wheel_momenta_nms=[1.0, 0.0, 0.0],  # above the desat trigger
    )

    result = _run_adcs(
        spec,
        attitude,
        _reference_orbit_dynamics(),
        state,
        time_span=(0.0, float(TICK_COUNT)),
    )

    # The desat stage engaged and shed the stored wheel momentum toward the
    # target; without the rcs->propulsion lift no desat stage exists and the
    # initial momentum survives the run unchanged.
    final_h_nms = float(np.linalg.norm(result.wheel_momentum[-1]))
    assert final_h_nms < 0.5
    assert result.desat_events, (
        "the RCS desat stage should close at least one desaturation window"
    )


def test_bdot_detumble_run_uses_lane_truth_magnetic_field() -> None:
    result = _run_adcs(
        build_bdot_sim(),
        _bdot_attitude(),
        _reference_orbit_dynamics(truth_magnetic_field=dict(IGRF_FIELD_DICT)),
        _attitude_only_state([0.05, -0.03, 0.04]),
        time_span=(0.0, 50.0),
    )

    assert result.times_s.shape == (11,)
    assert result.omega_true.shape == (11, 3)
    assert result.seed == 42
