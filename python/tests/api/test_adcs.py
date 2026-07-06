"""ADCS Python facade tests after unifying execution under Simulation.

The ADCS facade now builds frozen component specs only. Direct runner
entry points remain intentionally absent so callers cannot bypass
``Simulation.run()`` / ``run_simulation()``.
"""

from __future__ import annotations

import pytest

from leibniz.api import AdcsResult, AdcsComponentSpec
from leibniz.api import adcs as adcs_api
from leibniz.api.adcs import (
    AttitudeSubsystem,
    Bdot,
    Detumble,
    InertialHold,
    Magnetorquer,
    MassProperties,
    Pd,
    PerfectNav,
    ReactionWheel,
    TimelineEntry,
)

TICK_COUNT = 20
SEED = 7
KP = [0.02, 0.02, 0.016]
KD = [0.4, 0.4, 0.32]
MU = 398600.4418


def build_sim(seed: int = SEED) -> AdcsComponentSpec:
    attitude = AttitudeSubsystem(
        mass_properties=MassProperties(
            inertia_b_kg_m2=[[10.0, 0.0, 0.0], [0.0, 10.0, 0.0], [0.0, 0.0, 8.0]],
        ),
        reaction_wheels=[
            ReactionWheel("rw-x", [1.0, 0.0, 0.0], 0.2, 50.0, 0.05),
            ReactionWheel("rw-y", [0.0, 1.0, 0.0], 0.2, 50.0, 0.05),
            ReactionWheel("rw-z", [0.0, 0.0, 1.0], 0.2, 50.0, 0.05),
        ],
    )
    return (
        AdcsComponentSpec()
        .spacecraft(mass_kg=500.0, area_m2=10.0, cd=2.2, cr=1.2, attitude=attitude)
        .initial_state(q0_bi=[1.0, 0.0, 0.0, 0.0], omega0_b_rad_s=[0.01, -0.005, 0.02])
        .truth_attitude_only(
            mu_km3_s2=MU,
            r0_km=[7000.0, 0.0, 0.0],
            v0_km_s=[0.0, 7.546053, 0.0],
        )
        .torques([{"type": "gravity_gradient", "mu_km3_s2": MU}])
        .fsw(
            control_dt_s=1.0,
            estimator=PerfectNav(),
            guidance=[TimelineEntry(0.0, InertialHold([1.0, 0.0, 0.0, 0.0]))],
            controller=Pd(KP, KD),
        )
        .run_options(tick_count=TICK_COUNT, seed=seed)
    )


def test_spec_builder_emits_frozen_adcs_blocks() -> None:
    spec = build_sim(seed=11).to_spec_dict()

    assert set(spec) == {
        "spacecraft",
        "initial_state",
        "truth",
        "torques",
        "environment",
        "fsw",
        "run",
    }
    assert spec["run"] == {"t_start_s": 0.0, "tick_count": TICK_COUNT, "seed": 11}
    assert spec["fsw"]["controller"]["type"] == "pd"
    assert spec["fsw"]["guidance"][0]["mode"]["type"] == "inertial_hold"


def test_time_span_materializes_run_block_for_unified_simulation() -> None:
    spec = build_sim().to_spec_dict(time_span=(10.0, 70.0))

    assert spec["run"]["t_start_s"] == 10.0
    assert spec["run"]["tick_count"] == 60
    assert spec["run"]["seed"] == SEED


def test_missing_blocks_raise_value_error() -> None:
    with pytest.raises(ValueError, match="missing required blocks"):
        AdcsComponentSpec().to_spec_dict()


def test_truth_magnetic_field_igrf_emits_the_igrf_dict() -> None:
    sim = build_bdot_sim()
    spec = sim.to_spec_dict()

    assert spec["truth_magnetic_field"] == IGRF_FIELD_DICT
    assert spec["environment"]["magnetic_field"] == IGRF_FIELD_DICT


def test_truth_magnetic_field_unknown_model_raises_value_error() -> None:
    with pytest.raises(ValueError, match="dipole.*igrf|igrf.*dipole"):
        AdcsComponentSpec().truth_magnetic_field(IGRF_EPOCH, 0.0, model="nonsense")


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


IGRF_EPOCH = 2025.0
IGRF_FIELD_DICT = {
    "type": "igrf",
    "epoch_decimal_year": IGRF_EPOCH,
    "gmst0_rad": 0.0,
    "n_max": 13,
}


def build_bdot_sim(field_model: str = "igrf") -> AdcsComponentSpec:
    attitude = AttitudeSubsystem(
        mass_properties=MassProperties(
            inertia_b_kg_m2=[[10.0, 0.0, 0.0], [0.0, 10.0, 0.0], [0.0, 0.0, 8.0]],
        ),
        reaction_wheels=[
            ReactionWheel("rw-x", [1.0, 0.0, 0.0], 0.2, 50.0, 0.05),
            ReactionWheel("rw-y", [0.0, 1.0, 0.0], 0.2, 50.0, 0.05),
            ReactionWheel("rw-z", [0.0, 0.0, 1.0], 0.2, 50.0, 0.05),
        ],
        magnetorquers=[
            Magnetorquer("mtq-x", [1.0, 0.0, 0.0], 20.0),
            Magnetorquer("mtq-y", [0.0, 1.0, 0.0], 20.0),
            Magnetorquer("mtq-z", [0.0, 0.0, 1.0], 20.0),
        ],
    )
    fsw_field = dict(IGRF_FIELD_DICT)
    if field_model == "dipole":
        fsw_field = {
            "type": "dipole",
            "epoch_decimal_year": IGRF_EPOCH,
            "gmst0_rad": 0.0,
        }
    return (
        AdcsComponentSpec()
        .spacecraft(mass_kg=500.0, area_m2=10.0, cd=2.2, cr=1.2, attitude=attitude)
        .initial_state(
            q0_bi=[1.0, 0.0, 0.0, 0.0], omega0_b_rad_s=[0.05, -0.03, 0.04]
        )
        .truth_attitude_only(
            mu_km3_s2=MU,
            r0_km=[7000.0, 0.0, 0.0],
            v0_km_s=[0.0, 7.546053, 0.0],
        )
        .truth_magnetic_field(IGRF_EPOCH, 0.0, model=field_model)
        .environment(magnetic_field=fsw_field)
        .fsw(
            control_dt_s=5.0,
            estimator=PerfectNav(),
            guidance=[TimelineEntry(0.0, Detumble())],
            controller=Bdot(gain_a_m2_s_per_t=1.0e5, filter_time_constant_s=5.0),
        )
        .run_options(tick_count=10, seed=42)
    )
