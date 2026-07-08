"""RPO Python facade tests for the K4 FSW-only component spec."""

from __future__ import annotations

import pytest

from leibniz.api import RpoResult, RpoComponentSpec
from leibniz.api.adcs import (
    LvlhHold,
    Pd,
    PerfectNav,
)
from leibniz.api.mission.rpo import (
    ElapsedInPhase,
    HoldPoint,
    Phase,
    TargetLvlhHold,
)

MU_KM3_S2 = 398600.4418
CONTROL_DT_S = 2.0
TICK_COUNT = 40
SEED = 7
HOLD_LVLH_KM = [0.0, -0.5, 0.0]
KP = [0.02, 0.02, 0.016]
KD = [0.4, 0.4, 0.32]


def build_sim() -> RpoComponentSpec:
    return (
        RpoComponentSpec()
        .target(mu_km3_s2=MU_KM3_S2, attitude=TargetLvlhHold())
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


def test_spec_builder_emits_frozen_rpo_component_blocks() -> None:
    spec = build_sim().to_component_spec_dict(tick_count=TICK_COUNT, seed=SEED)

    assert set(spec) == {"target", "chaser", "phases", "run"}
    assert spec["target"] == {
        "object_id": "target",
        "mu_km3_s2": MU_KM3_S2,
        "attitude": {"type": "lvlh_hold"},
    }
    # K4: the chaser block is FSW-only — truth (spacecraft hardware, initial
    # state, torques, truth magnetic field, mass carriage) is a lane property.
    assert set(spec["chaser"]) == {"environment", "fsw"}
    assert "spacecraft" not in spec["chaser"]
    assert "initial_state" not in spec["chaser"]
    assert "torques" not in spec["chaser"]
    assert "truth_magnetic_field" not in spec["chaser"]
    assert spec["chaser"]["fsw"]["controller"]["type"] == "pd"
    assert spec["phases"][0]["name"] == "vbar-hold"
    assert spec["phases"][0]["attitude"]["type"] == "lvlh_hold"
    assert spec["run"] == {"tick_count": TICK_COUNT, "seed": SEED}


def test_time_span_materializes_run_block_for_unified_simulation() -> None:
    spec = build_sim().to_component_spec_dict(time_span=(10.0, 70.0), seed=12)

    assert "t_start_s" not in spec["run"]
    assert spec["run"]["tick_count"] == 30
    assert spec["run"]["seed"] == 12


def test_component_spec_uses_object_target() -> None:
    spec = build_sim().to_component_spec_dict(
        time_span=(10.0, 70.0),
        seed=12,
        target_object_id="target-sat",
    )

    assert spec["target"]["object_id"] == "target-sat"
    assert "r0_km" not in spec["target"]
    assert "v0_km_s" not in spec["target"]
    assert "port" not in spec["target"]


def test_target_docking_port_is_a_name_resolved_on_the_target_object() -> None:
    spec = (
        build_sim()
        .target(
            mu_km3_s2=MU_KM3_S2,
            attitude=TargetLvlhHold(),
            docking_port_name="port-a",
        )
        .to_component_spec_dict(tick_count=TICK_COUNT, seed=SEED)
    )

    assert spec["target"]["docking_port_name"] == "port-a"


def test_to_component_spec_dict_requires_tick_count_or_time_span() -> None:
    with pytest.raises(ValueError, match="tick_count or time_span"):
        build_sim().to_component_spec_dict()


def test_missing_blocks_raise_value_error() -> None:
    with pytest.raises(ValueError, match="missing required blocks"):
        RpoComponentSpec().to_component_spec_dict(tick_count=1)


def test_removed_chaser_truth_builder_surface_is_absent() -> None:
    # K4: chaser truth (hardware, initial state, torques, truth magnetic
    # field, mass carriage) moved to the parent Spacecraft / SpacecraftState /
    # lane dynamics; the builder surface no longer exists.
    for removed in (
        "spacecraft",
        "initial_state",
        "torques",
        "truth_magnetic_field",
        "to_spec_dict",
    ):
        assert not hasattr(RpoComponentSpec, removed), removed


def test_component_spec_rejects_integrator_keyword() -> None:
    # K5: truth integration is a lane property (simulation-level propagation
    # options, or /spec/simulate/integrator for the assess payload); the FSW
    # run block carries no integrator, so the old keyword fails loudly.
    with pytest.raises(TypeError):
        build_sim().to_component_spec_dict(
            tick_count=TICK_COUNT, seed=SEED, integrator={}
        )


def test_run_block_carries_exactly_tick_count_seed() -> None:
    # K5: the assembled run block is exactly tick_count/seed — no truth
    # seeds, no integrator.
    spec = build_sim().to_component_spec_dict(tick_count=TICK_COUNT, seed=SEED)
    assert set(spec["run"]) == {"tick_count", "seed"}


def test_direct_rpo_runner_python_export_is_absent() -> None:
    import leibniz.api as api
    import leibniz.api.mission.rpo as rpo_api

    assert not hasattr(RpoComponentSpec, "run")
    assert not hasattr(api, "RpoSimulation")
    assert not hasattr(rpo_api, "RpoSimulation")
    assert RpoResult is not None


def test_direct_rpo_runner_native_export_is_absent() -> None:
    import leibniz._native as _native

    assert not hasattr(_native, "simulate_rpo")
    assert hasattr(_native, "PyRpoResult")
