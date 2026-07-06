"""RPO Python facade tests after unifying execution under Simulation."""

from __future__ import annotations

import math
from types import SimpleNamespace

import pytest

from leibniz.api import RpoResult, RpoSimulation
from leibniz.api.adcs import (
    AttitudeSubsystem,
    LvlhHold,
    MassProperties,
    Pd,
    PerfectNav,
    ReactionWheel,
)
from leibniz.api.mission.rpo import (
    ElapsedInPhase,
    HoldPoint,
    Phase,
    TargetLvlhHold,
)

MU_KM3_S2 = 398600.4418
R_TARGET_KM = 7000.0
CONTROL_DT_S = 2.0
TICK_COUNT = 40
SEED = 7
HOLD_LVLH_KM = [0.0, -0.5, 0.0]
KP = [0.02, 0.02, 0.016]
KD = [0.4, 0.4, 0.32]


def build_attitude() -> AttitudeSubsystem:
    return AttitudeSubsystem(
        mass_properties=MassProperties(
            inertia_b_kg_m2=[[10.0, 0.0, 0.0], [0.0, 10.0, 0.0], [0.0, 0.0, 8.0]],
        ),
        reaction_wheels=[
            ReactionWheel("rw-x", [1.0, 0.0, 0.0], 0.2, 50.0, 0.05),
            ReactionWheel("rw-y", [0.0, 1.0, 0.0], 0.2, 50.0, 0.05),
            ReactionWheel("rw-z", [0.0, 0.0, 1.0], 0.2, 50.0, 0.05),
        ],
    )


def build_sim() -> RpoSimulation:
    return (
        RpoSimulation()
        .spacecraft(
            mass_kg=500.0,
            area_m2=10.0,
            cd=2.2,
            cr=1.2,
            attitude=build_attitude(),
        )
        .initial_state(
            r0_lvlh_km=HOLD_LVLH_KM,
            v0_lvlh_km_s=[0.0, 0.0, 0.0],
            q0_bi=[1.0, 0.0, 0.0, 0.0],
            omega0_b_rad_s=[0.0, 0.0, 0.0],
        )
        .target(
            mu_km3_s2=MU_KM3_S2,
            r0_km=[R_TARGET_KM, 0.0, 0.0],
            v0_km_s=[0.0, math.sqrt(MU_KM3_S2 / R_TARGET_KM), 0.0],
            attitude=TargetLvlhHold(),
        )
        .torques([{"type": "gravity_gradient", "mu_km3_s2": MU_KM3_S2}])
        .fsw(
            control_dt_s=CONTROL_DT_S,
            estimator=PerfectNav(),
            controller=Pd(KP, KD),
        )
        .phases(
            [
                Phase(
                    name="vbar-hold",
                    translational=HoldPoint(HOLD_LVLH_KM, correction_period_s=400.0),
                    attitude=LvlhHold(),
                    exit=[ElapsedInPhase(60.0)],
                )
            ]
        )
    )


def test_spec_builder_emits_frozen_rpo_blocks() -> None:
    spec = build_sim().to_spec_dict(tick_count=TICK_COUNT, seed=SEED)

    assert set(spec) == {"target", "chaser", "phases", "run"}
    assert spec["run"] == {"t_start_s": 0.0, "tick_count": TICK_COUNT, "seed": SEED}
    assert spec["chaser"]["fsw"]["controller"]["type"] == "pd"
    assert spec["phases"][0]["name"] == "vbar-hold"
    assert spec["phases"][0]["attitude"]["type"] == "lvlh_hold"


def test_time_span_materializes_run_block_for_unified_simulation() -> None:
    spec = build_sim().to_spec_dict(time_span=(10.0, 70.0), seed=12)

    assert spec["run"]["t_start_s"] == 10.0
    assert spec["run"]["tick_count"] == 30
    assert spec["run"]["seed"] == 12


def test_to_spec_dict_requires_tick_count_or_time_span() -> None:
    with pytest.raises(ValueError, match="tick_count or time_span"):
        build_sim().to_spec_dict()


def test_missing_blocks_raise_value_error() -> None:
    with pytest.raises(ValueError, match="missing required blocks"):
        RpoSimulation().to_spec_dict(tick_count=1)


def test_direct_rpo_runner_python_export_is_absent() -> None:
    assert not hasattr(RpoSimulation, "run")
    assert RpoResult is not None


def test_direct_rpo_runner_native_export_is_absent() -> None:
    import leibniz._native as _native

    assert not hasattr(_native, "simulate_rpo")
    assert hasattr(_native, "PyRpoResult")


def test_rpo_result_facade_exposes_m10_native_payload() -> None:
    native = SimpleNamespace(
        times_s=[0.0, 2.0],
        position_lvlh_km=[[0.0, -0.5, 0.0], [0.0, -0.1, 0.0]],
        velocity_lvlh_km_s=[[0.0, 0.0, 0.0], [0.0, 0.01, 0.0]],
        range_km=[0.5, 0.1],
        range_rate_km_s=[0.0, -0.01],
        phase_index=[0, 0],
        q_true_bi=[[1.0, 0.0, 0.0, 0.0]],
        q_ref_bi=[[1.0, 0.0, 0.0, 0.0]],
        outcome="captured",
        outcome_reason=None,
        abort_reason=None,
        t_capture_s=2.0,
        t_violation_s=None,
        total_dv_km_s=0.001,
        seed=42,
        t_final_s=2.0,
        target_r_i_km=[[7000.0, 0.0, 0.0]],
        target_v_i_km_s=[[0.0, 7.5, 0.0]],
        chaser_r_i_km=[[7000.0, -0.5, 0.0]],
        chaser_v_i_km_s=[[0.0, 7.5, 0.0]],
        port_axial_offset_m=[0.5, 0.1],
        port_lateral_offset_m=[0.02, 0.01],
        port_closing_rate_m_s=[0.0, 0.2],
        port_misalignment_rad=[0.01, 0.005],
        port_roll_error_rad=[0.02, 0.01],
        passive_abort_margin=[1.0, 0.4],
        safety_condition_ids=["koz[0]"],
        safety_margins_flat=[0.2, -0.1],
        final_chaser_state_flat=[1.0, 2.0, 3.0],
        burns=[
            {
                "kind": "rcs_finite",
                "duration_s": 12.5,
                "dv_mag_km_s": 0.001,
            }
        ],
        phase_transitions=[],
        safety_events=[
            {
                "condition_id": "koz[0]",
                "policy": "terminate",
                "kind": "boundary_crossing",
            }
        ],
        capture={"captured": True, "t_capture_s": 2.0},
        attitude_telemetry={"omega_true_b_rad_s": [[0.0, 0.0, 0.0]]},
        nav={"q_est_bi": [[1.0, 0.0, 0.0, 0.0]]},
        to_dict=lambda: {
            "outcome": "captured",
            "t_capture_s": 2.0,
            "safety_events": [{"condition_id": "koz[0]"}],
        },
    )

    result = RpoResult(native)

    assert result.outcome == "captured"
    assert result.t_capture_s == 2.0
    assert result.burns[0]["duration_s"] == 12.5
    assert result.safety_events[0]["policy"] == "terminate"
    assert result.capture["captured"] is True
    assert result.port_axial_offset_m.tolist() == [0.5, 0.1]
    assert result.safety_condition_ids == ["koz[0]"]
    assert result.attitude_telemetry["omega_true_b_rad_s"] == [[0.0, 0.0, 0.0]]
    assert result.nav["q_est_bi"] == [[1.0, 0.0, 0.0, 0.0]]
    assert result.to_dict()["safety_events"][0]["condition_id"] == "koz[0]"
