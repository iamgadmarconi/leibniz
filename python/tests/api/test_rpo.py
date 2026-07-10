"""RPO Python facade tests for the K4 FSW-only component spec."""

from __future__ import annotations

import math

import numpy as np
import pytest

from leibniz.api import RpoResult, RpoComponentSpec
from leibniz.api.adcs import (
    AttitudeSubsystem,
    Gyro,
    LvlhHold,
    MassProperties,
    Pd,
    PerfectNav,
    ReactionWheel,
    StarTracker,
)
from leibniz.api.mission.rpo import (
    ElapsedInPhase,
    GlideslopeImpulsive,
    HoldPoint,
    Phase,
    TargetLvlhHold,
)
from leibniz.api.mission.scenario import Scenario
from leibniz.api.mission.simulation import Simulation
from leibniz.api.mission.spacecraft import Spacecraft, SpacecraftState
from leibniz.api.runtime.context import Context

MU_KM3_S2 = 398600.4418
CONTROL_DT_S = 2.0
TICK_COUNT = 40
SEED = 7
HOLD_LVLH_KM = [0.0, -0.5, 0.0]
KP = [0.02, 0.02, 0.016]
KD = [0.4, 0.4, 0.32]
TARGET_RADIUS_KM = 7000.0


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


def test_time_span_and_tick_count_must_describe_the_same_rpo_clock() -> None:
    with pytest.raises(
        ValueError,
        match="RPO tick_count does not match time_span and control_dt_s",
    ):
        build_sim().to_component_spec_dict(
            time_span=(10.0, 70.0),
            tick_count=29,
        )


@pytest.mark.parametrize("value", [True, 3.9])
def test_rpo_integer_fields_reject_bool_and_lossy_coercion(value: object) -> None:
    with pytest.raises(ValueError, match="integer"):
        build_sim().to_component_spec_dict(tick_count=TICK_COUNT, seed=value)  # type: ignore[arg-type]

    with pytest.raises(ValueError, match="integer"):
        GlideslopeImpulsive(
            target_lvlh_km=[0.0, 0.0, 0.0],
            rho_dot_0_km_s=-0.002,
            rho_dot_t_km_s=-0.0001,
            impulse_count=value,  # type: ignore[arg-type]
        ).to_dict()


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


def test_omitted_target_attitude_emits_no_implicit_hold_override() -> None:
    spec = (
        RpoComponentSpec()
        .target(mu_km3_s2=MU_KM3_S2)
        .fsw(
            control_dt_s=CONTROL_DT_S,
            estimator=PerfectNav(),
            controller=Pd(KP, KD),
        )
        .phases(
            [
                Phase(
                    name="live-target",
                    translational=HoldPoint(HOLD_LVLH_KM, correction_period_s=400.0),
                    attitude=LvlhHold(),
                    exit=[ElapsedInPhase(60.0)],
                )
            ]
        )
        .to_component_spec_dict(tick_count=TICK_COUNT)
    )

    assert spec["target"] == {
        "object_id": "target",
        "mu_km3_s2": MU_KM3_S2,
    }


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


# ── Raw chaser sensor telemetry (the RPO mirror of AdcsResult.sensors) ────────


def _sensor_attitude(star_max_rate_rad_s: float = 0.5) -> AttitudeSubsystem:
    """Wheels plus a gyro and a star tracker (the raw sensor-telemetry
    chaser fixture: the gyro samples faster than the control tick, the
    star tracker every SECOND tick — divisor 2 under 0.5 Hz ticks)."""
    return AttitudeSubsystem(
        mass_properties=MassProperties(
            inertia_b_kg_m2=[[10.0, 0.0, 0.0], [0.0, 10.0, 0.0], [0.0, 0.0, 8.0]],
        ),
        reaction_wheels=[
            ReactionWheel("rw-x", [1.0, 0.0, 0.0], 0.2, 50.0, 0.05),
            ReactionWheel("rw-y", [0.0, 1.0, 0.0], 0.2, 50.0, 0.05),
            ReactionWheel("rw-z", [0.0, 0.0, 1.0], 0.2, 50.0, 0.05),
        ],
        gyros=[
            Gyro(
                "imu",
                sample_rate_hz=10.0,
                arw_rad_per_sqrt_s=1.0e-4,
                rrw_rad_per_s_per_sqrt_s=1.0e-6,
                initial_bias_sigma_rad_s=2.0e-4,
            ),
        ],
        star_trackers=[
            StarTracker(
                "st",
                sample_rate_hz=0.25,
                q_bs=[1.0, 0.0, 0.0, 0.0],
                sigma_cross_rad=8.0e-5,
                sigma_roll_rad=2.5e-4,
                sun_exclusion_rad=0.0,
                earth_exclusion_rad=0.0,
                max_rate_rad_s=star_max_rate_rad_s,
            ),
        ],
    )


def _run_rpo_with_sensors(
    attitude: AttitudeSubsystem | None = None,
    omega_b_rad_s: list | None = None,
) -> RpoResult:
    """One target + RPO-chaser pair through ``Simulation.run()``, the
    chaser carrying a gyro + star-tracker suite."""
    target_speed_km_s = math.sqrt(MU_KM3_S2 / TARGET_RADIUS_KM)
    mean_motion_rad_s = target_speed_km_s / TARGET_RADIUS_KM

    scenario = (
        Scenario(epoch=0.0).add_body("earth", central=True).set_two_body(body="earth")
    )
    simulation = Simulation(scenario, ctx=Context.analytic())
    simulation.add_spacecraft(
        Spacecraft("target", mass_kg=500.0),
        SpacecraftState.translational(
            [TARGET_RADIUS_KM, 0.0, 0.0, 0.0, target_speed_km_s, 0.0],
            frame="J2000",
            epoch=0.0,
        ),
    )
    simulation.add_spacecraft(
        Spacecraft(
            "chaser",
            mass_kg=500.0,
            attitude=attitude if attitude is not None else _sensor_attitude(),
        ),
        SpacecraftState.rigid_body(
            position_km=[TARGET_RADIUS_KM, -0.5, 0.0],
            velocity_km_s=[0.5 * mean_motion_rad_s, target_speed_km_s, 0.0],
            q_bi=[1.0, 0.0, 0.0, 0.0],
            omega_b_rad_s=(
                omega_b_rad_s if omega_b_rad_s is not None else [0.0, 0.0, 0.0]
            ),
            frame="J2000",
            epoch=0.0,
            wheel_momenta_nms=[0.0, 0.0, 0.0],
        ),
        components=[
            {
                "type": "rpo",
                "id": "rpo",
                "spec": build_sim(),
                "spec_kwargs": {"seed": SEED, "target_object_id": "target"},
            }
        ],
        dynamics={
            "type": "two_body",
            "mu_km3_s2": MU_KM3_S2,
            "torques": [{"type": "gravity_gradient", "mu_km3_s2": MU_KM3_S2}],
        },
    )
    run = simulation.run(
        time_span=(0.0, TICK_COUNT * CONTROL_DT_S),
        num_points=2,
    )
    component = run["chaser"].component("rpo")
    assert component is not None and component.kind == "rpo"
    return RpoResult(component.payload)


def test_rpo_run_exports_chaser_raw_sensor_telemetry() -> None:
    result = _run_rpo_with_sensors()

    # The vbar-hold phase exits after 60 s (ElapsedInPhase), so the run
    # ends early: the executed tick count is the RPO sample count minus
    # the terminal sample — the sensor grids sit on the EXECUTED ticks.
    ticks = int(result.times_s.size) - 1
    assert 0 < ticks < TICK_COUNT, "the phase exit ends the run early"

    sensors = result.sensors
    assert [entry["id"] for entry in sensors] == ["imu", "st"], (
        "sensor order is the frozen suite build order"
    )
    assert [entry["kind"] for entry in sensors] == ["gyro", "star_tracker"]

    imu, st = sensors
    # The gyro is due at every control tick (its tick-boundary sub-sample);
    # no terminal row — exactly the ADCS component's due-tick grid.
    assert imu["times_s"].shape == (ticks,)
    assert np.array_equal(
        imu["times_s"], np.arange(ticks, dtype=np.float64) * CONTROL_DT_S
    )
    assert imu["valid"].shape == (ticks,)
    assert imu["valid"].dtype == np.bool_
    assert bool(imu["valid"].all()), "no dropout is forced in this run"
    assert imu["omega_meas_b_rad_s"].shape == (ticks, 3)
    assert np.isfinite(imu["omega_meas_b_rad_s"]).all()

    # The divisor-2 star tracker carries rows ONLY for its due ticks
    # (every second tick, tick 0 included).
    st_rows = (ticks + 1) // 2
    assert st["times_s"].shape == (st_rows,)
    assert np.array_equal(
        st["times_s"],
        np.arange(0, ticks, 2, dtype=np.float64) * CONTROL_DT_S,
    )
    assert bool(st["valid"].all()), "no exclusion/rate gate trips in this run"
    assert st["q_meas_bi"].shape == (st_rows, 4)
    norms = np.linalg.norm(st["q_meas_bi"], axis=1)
    assert np.allclose(norms, 1.0, atol=1e-9), "measured attitudes are unit"

    # The native passthrough dict carries the same sensors list.
    assert len(result.to_dict()["sensors"]) == 2


def test_rpo_forced_star_tracker_dropout_marks_rows_invalid() -> None:
    # The RPO mirror of the ADCS component's forced-dropout pin, exercised
    # through the REAL RpoFswRuntime recorder wiring (not a hand-built
    # SensorTelemetry fixture): a star tracker whose rate gate sits far
    # below the body rate (the LVLH-hold reference rate alone is ~1e-3
    # rad/s) drops out at EVERY due sample — valid is all False and the
    # measurement rows hold the identity-quaternion seed, never invented
    # readings. A regression that reorders/filters tick_output
    # .sensor_samples around the recorder call would flip these rows to
    # fresh measurements (or drop them) and fail here.
    result = _run_rpo_with_sensors(
        attitude=_sensor_attitude(star_max_rate_rad_s=1.0e-6),
        omega_b_rad_s=[0.05, -0.03, 0.04],
    )

    st = next(entry for entry in result.sensors if entry["id"] == "st")
    assert st["times_s"].size > 0
    assert not bool(st["valid"].any()), "every due sample dropped out"
    assert np.array_equal(
        st["q_meas_bi"],
        np.tile([1.0, 0.0, 0.0, 0.0], (st["times_s"].size, 1)),
    ), "invalid rows hold the identity seed, never invented readings"

    # The gyro keeps producing: its channel is unaffected by the star
    # tracker's dropouts (per-sensor isolation).
    imu = next(entry for entry in result.sensors if entry["id"] == "imu")
    assert bool(imu["valid"].all())


def test_rpo_run_without_sensors_exports_empty_sensors_list() -> None:
    # The determinism-suite chaser carries no attitude sensors: the
    # empty-equals-absent convention surfaces as an empty list.
    target_speed_km_s = math.sqrt(MU_KM3_S2 / TARGET_RADIUS_KM)
    scenario = (
        Scenario(epoch=0.0).add_body("earth", central=True).set_two_body(body="earth")
    )
    simulation = Simulation(scenario, ctx=Context.analytic())
    simulation.add_spacecraft(
        Spacecraft("target", mass_kg=500.0),
        SpacecraftState.translational(
            [TARGET_RADIUS_KM, 0.0, 0.0, 0.0, target_speed_km_s, 0.0],
            frame="J2000",
            epoch=0.0,
        ),
    )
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
    simulation.add_spacecraft(
        Spacecraft("chaser", mass_kg=500.0, attitude=attitude),
        SpacecraftState.rigid_body(
            position_km=[TARGET_RADIUS_KM, -0.5, 0.0],
            velocity_km_s=[0.0, target_speed_km_s, 0.0],
            q_bi=[1.0, 0.0, 0.0, 0.0],
            omega_b_rad_s=[0.0, 0.0, 0.0],
            frame="J2000",
            epoch=0.0,
            wheel_momenta_nms=[0.0, 0.0, 0.0],
        ),
        components=[
            {
                "type": "rpo",
                "id": "rpo",
                "spec": build_sim(),
                "spec_kwargs": {"seed": SEED, "target_object_id": "target"},
            }
        ],
        dynamics={
            "type": "two_body",
            "mu_km3_s2": MU_KM3_S2,
            "torques": [{"type": "gravity_gradient", "mu_km3_s2": MU_KM3_S2}],
        },
    )
    run = simulation.run(time_span=(0.0, TICK_COUNT * CONTROL_DT_S), num_points=2)
    result = RpoResult(run["chaser"].component("rpo").payload)
    assert result.sensors == []
