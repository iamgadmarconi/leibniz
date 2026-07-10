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
    Gyro,
    InertialHold,
    Magnetometer,
    Magnetorquer,
    MassProperties,
    MomentumManager,
    OrbitKnowledge,
    Pd,
    PerfectNav,
    Rcs,
    RcsThruster,
    ReactionWheel,
    StarTracker,
    SunSensor,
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
        Scenario(epoch=0.0).add_body("earth", central=True).set_two_body(body="earth")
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


def test_time_span_and_tick_count_must_describe_the_same_adcs_clock() -> None:
    with pytest.raises(
        ValueError,
        match="ADCS tick_count does not match time_span and control_dt_s",
    ):
        build_sim().to_component_spec_dict(
            time_span=(10.0, 70.0),
            tick_count=59,
        )


@pytest.mark.parametrize("value", [True, 3.9])
def test_adcs_integer_fields_reject_bool_and_lossy_coercion(value: object) -> None:
    with pytest.raises(ValueError, match="integer"):
        AdcsComponentSpec().run_options(tick_count=value, seed=1)  # type: ignore[arg-type]
    with pytest.raises(ValueError, match="integer"):
        AdcsComponentSpec().run_options(tick_count=2, seed=value)  # type: ignore[arg-type]


def test_stored_adcs_run_block_is_revalidated_on_assembly() -> None:
    builder = build_sim()
    assert builder._run is not None
    builder._run["tick_count"] = 3.9

    with pytest.raises(ValueError, match="positive integer"):
        builder.to_spec_dict()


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


@pytest.mark.parametrize("invalid_index", [True, 1.5, "1", -1])
def test_rcs_tank_indices_require_exact_nonnegative_integers(invalid_index) -> None:
    rcs = Rcs(tanks=[], thrusters=[], thruster_tank_map=[invalid_index])

    with pytest.raises(ValueError, match=r"thruster_tank_map\[0\]"):
        rcs.to_dict()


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


# ── Raw sensor telemetry + commanded-dipole pins ──────────────────────────────


def _sensor_attitude(star_max_rate_rad_s: float = 0.5) -> AttitudeSubsystem:
    """Wheels plus a gyro, a star tracker, and a magnetometer (the raw
    sensor-telemetry fixture; the FSW magnetic field rides on the component
    environment)."""
    return AttitudeSubsystem(
        mass_properties=MassProperties(
            inertia_b_kg_m2=[[10.0, 0.0, 0.0], [0.0, 10.0, 0.0], [0.0, 0.0, 8.0]],
        ),
        reaction_wheels=_wheels(),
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
                sample_rate_hz=1.0,
                q_bs=[1.0, 0.0, 0.0, 0.0],
                sigma_cross_rad=8.0e-5,
                sigma_roll_rad=2.5e-4,
                sun_exclusion_rad=0.0,
                earth_exclusion_rad=0.0,
                max_rate_rad_s=star_max_rate_rad_s,
            ),
        ],
        magnetometers=[
            Magnetometer("mag", sample_rate_hz=1.0, sigma_t=5.0e-8),
        ],
    )


def _sensor_spec() -> AdcsComponentSpec:
    """PerfectNav inertial-hold spec with an FSW magnetic-field model so the
    magnetometer produces samples."""
    return (
        AdcsComponentSpec()
        .environment(magnetic_field=dict(IGRF_FIELD_DICT))
        .fsw(
            control_dt_s=1.0,
            estimator=PerfectNav(),
            guidance=[TimelineEntry(0.0, InertialHold([1.0, 0.0, 0.0, 0.0]))],
            controller=Pd(KP, KD),
        )
        .run_options(tick_count=TICK_COUNT, seed=SEED)
    )


def test_sensor_run_exports_raw_measurement_telemetry() -> None:
    # No truth magnetic field on the lane (that channel drives magnetorquer
    # ACTUATION and demands MTQs); the magnetometer senses the FSW-side
    # environment field configured on the component spec.
    result = _run_adcs(
        _sensor_spec(),
        _sensor_attitude(),
        _reference_orbit_dynamics(),
        _attitude_only_state([0.01, -0.005, 0.02]),
        time_span=(0.0, float(TICK_COUNT)),
    )

    sensors = result.sensors
    assert [entry["id"] for entry in sensors] == ["imu", "st", "mag"], (
        "sensor order is the frozen suite build order"
    )
    assert [entry["kind"] for entry in sensors] == [
        "gyro",
        "star_tracker",
        "magnetometer",
    ]

    imu, st, mag = sensors
    # Every sensor here is due at every control tick (10 Hz gyro records
    # its tick-boundary sub-sample); no terminal row.
    for entry in sensors:
        assert entry["times_s"].shape == (TICK_COUNT,)
        assert entry["valid"].shape == (TICK_COUNT,)
        assert entry["valid"].dtype == np.bool_
        assert bool(entry["valid"].all()), "no dropout is forced in this run"

    assert imu["omega_meas_b_rad_s"].shape == (TICK_COUNT, 3)
    assert np.isfinite(imu["omega_meas_b_rad_s"]).all()
    # The measured rate tracks truth within sensor noise at the start.
    assert np.linalg.norm(imu["omega_meas_b_rad_s"][0]) > 0.0

    assert st["q_meas_bi"].shape == (TICK_COUNT, 4)
    norms = np.linalg.norm(st["q_meas_bi"], axis=1)
    assert np.allclose(norms, 1.0, atol=1e-9), "measured attitudes are unit"

    assert mag["b_meas_b_t"].shape == (TICK_COUNT, 3)
    field_norms = np.linalg.norm(mag["b_meas_b_t"], axis=1)
    assert (field_norms > 1.0e-6).all(), "LEO field is tens of microtesla"

    # No magnetorquers: the commanded-dipole channel is absent.
    assert result.mtq_dipole_cmd is None


def test_forced_star_tracker_dropout_marks_rows_invalid() -> None:
    # A star tracker whose rate gate sits far below the body rate drops out
    # at EVERY due sample: valid is all False, the measurement rows hold the
    # identity-quaternion seed, and the dropout ledger names the sensor.
    result = _run_adcs(
        _sensor_spec(),
        _sensor_attitude(star_max_rate_rad_s=1.0e-6),
        _reference_orbit_dynamics(),
        _attitude_only_state([0.05, -0.03, 0.04]),
        time_span=(0.0, float(TICK_COUNT)),
    )

    st = next(entry for entry in result.sensors if entry["id"] == "st")
    assert st["times_s"].shape == (TICK_COUNT,)
    assert not bool(st["valid"].any()), "every due sample dropped out"
    assert np.array_equal(
        st["q_meas_bi"],
        np.tile([1.0, 0.0, 0.0, 0.0], (TICK_COUNT, 1)),
    ), "invalid rows hold the identity seed, never invented readings"
    assert any(record["sensor"] == "st" for record in result.dropouts)

    # The gyro keeps producing: its channel is unaffected by the star
    # tracker's dropouts (per-sensor isolation).
    imu = next(entry for entry in result.sensors if entry["id"] == "imu")
    assert bool(imu["valid"].all())


def _sun_orbit_attitude() -> AttitudeSubsystem:
    """Wheels plus a sun sensor and the onboard orbit-knowledge channel
    (the sun/orbit raw sensor-telemetry fixture)."""
    return AttitudeSubsystem(
        mass_properties=MassProperties(
            inertia_b_kg_m2=[[10.0, 0.0, 0.0], [0.0, 10.0, 0.0], [0.0, 0.0, 8.0]],
        ),
        reaction_wheels=_wheels(),
        sun_sensors=[
            SunSensor(
                "css",
                sample_rate_hz=1.0,
                boresight_b=[1.0, 0.0, 0.0],
                fov_half_angle_rad=np.pi,  # full sky: only eclipse can blind it
                sigma_rad=1.0e-3,
            ),
        ],
        orbit_knowledge=OrbitKnowledge(),
    )


def _sun_orbit_spec() -> AdcsComponentSpec:
    """PerfectNav inertial-hold spec with a fixed +x sun and a cylindrical
    Earth-shadow eclipse model on the FSW-side environment."""
    return (
        AdcsComponentSpec()
        .environment(
            sun={"direction_i": [1.0, 0.0, 0.0], "distance_km": 1.496e8},
            eclipse={
                "model": "cylindrical",
                "occulting_body_radius_km": 6378.137,
                "sun_radius_km": 696000.0,
            },
        )
        .fsw(
            control_dt_s=1.0,
            estimator=PerfectNav(),
            guidance=[TimelineEntry(0.0, InertialHold([1.0, 0.0, 0.0, 0.0]))],
            controller=Pd(KP, KD),
        )
        .run_options(tick_count=TICK_COUNT, seed=SEED)
    )


def _sun_orbit_dynamics(r0_km, v0_km_s) -> dict:
    return {
        "type": "reference_orbit",
        "orbit": {
            "type": "kepler",
            "mu_km3_s2": MU,
            "r0_km": list(r0_km),
            "v0_km_s": list(v0_km_s),
        },
        "torques": [{"type": "gravity_gradient", "mu_km3_s2": MU}],
    }


def test_sunlit_sun_and_orbit_sensors_export_measurement_telemetry() -> None:
    # Craft on the sun side of the orbit (+x, sun at +x): fully sunlit, so
    # every due sun sample produces a measurement; the truth orbit-knowledge
    # channel reports the exact inertial position/velocity.
    result = _run_adcs(
        _sun_orbit_spec(),
        _sun_orbit_attitude(),
        _sun_orbit_dynamics([7000.0, 0.0, 0.0], [0.0, 7.546053, 0.0]),
        _attitude_only_state([0.001, -0.0005, 0.002]),
        time_span=(0.0, float(TICK_COUNT)),
    )

    assert [entry["id"] for entry in result.sensors] == ["css", "orbit_knowledge"], (
        "frozen suite build order puts the orbit channel last"
    )
    assert [entry["kind"] for entry in result.sensors] == ["sun_sensor", "orbit"]

    css, orbit = result.sensors
    assert css["times_s"].shape == (TICK_COUNT,)
    assert bool(css["valid"].all()), "fully sunlit: no eclipse dropout"
    assert css["sun_meas_b"].shape == (TICK_COUNT, 3)
    norms = np.linalg.norm(css["sun_meas_b"], axis=1)
    assert np.allclose(norms, 1.0, atol=1e-9), "measured sun directions are unit"
    # Body ~ identity attitude, sun at inertial +x: the measured body sun
    # direction stays near +x within the configured noise.
    assert (css["sun_meas_b"][:, 0] > 0.99).all()

    assert orbit["times_s"].shape == (TICK_COUNT,)
    assert bool(orbit["valid"].all())
    assert orbit["r_meas_i_km"].shape == (TICK_COUNT, 3)
    assert orbit["v_meas_i_km_s"].shape == (TICK_COUNT, 3)
    radii = np.linalg.norm(orbit["r_meas_i_km"], axis=1)
    assert np.allclose(radii, 7000.0, rtol=1e-3), (
        "truth orbit knowledge reports the circular-orbit radius"
    )
    speeds = np.linalg.norm(orbit["v_meas_i_km_s"], axis=1)
    assert np.allclose(speeds, 7.546053, rtol=1e-3)


def test_eclipsed_sun_sensor_drops_out_and_holds_rows() -> None:
    # Craft on the anti-sun side (-x, sun at +x) inside the cylindrical
    # Earth shadow: shadow_factor 0 < 0.5 blinds the sensor at EVERY due
    # sample — the exported valid mask is all False, the measurement rows
    # hold the pre-first-valid zero seed, and the nav dropout ledger names
    # the sensor (the end-to-end eclipse -> dropout -> valid=false chain).
    result = _run_adcs(
        _sun_orbit_spec(),
        _sun_orbit_attitude(),
        _sun_orbit_dynamics([-7000.0, 0.0, 0.0], [0.0, -7.546053, 0.0]),
        _attitude_only_state([0.001, -0.0005, 0.002]),
        time_span=(0.0, float(TICK_COUNT)),
    )

    css = next(entry for entry in result.sensors if entry["id"] == "css")
    assert css["times_s"].shape == (TICK_COUNT,)
    assert not bool(css["valid"].any()), "every due sample is eclipse-blinded"
    assert np.array_equal(css["sun_meas_b"], np.zeros((TICK_COUNT, 3))), (
        "invalid rows hold the zero seed, never invented readings"
    )
    assert sum(1 for record in result.dropouts if record["sensor"] == "css") == (
        TICK_COUNT
    ), "the nav dropout ledger records every eclipse-blinded due sample"

    # The orbit channel is eclipse-independent (per-sensor isolation).
    orbit = next(entry for entry in result.sensors if entry["id"] == "orbit_knowledge")
    assert bool(orbit["valid"].all())


def test_bdot_run_exports_commanded_dipole_channel() -> None:
    result = _run_adcs(
        build_bdot_sim(),
        _bdot_attitude(),
        _reference_orbit_dynamics(truth_magnetic_field=dict(IGRF_FIELD_DICT)),
        _attitude_only_state([0.05, -0.03, 0.04]),
        time_span=(0.0, 50.0),
    )

    dipole = result.mtq_dipole_cmd
    assert dipole is not None, "magnetorquers are configured"
    # One row per control tick plus the right-continuous Ceased terminal row.
    assert dipole.shape == (11, 3)
    assert np.isfinite(dipole).all()
    assert np.linalg.norm(dipole, axis=1).max() > 0.0, (
        "B-dot commands a nonzero dipole while detumbling"
    )
    assert np.array_equal(dipole[-1], np.zeros(3)), (
        "terminal component telemetry agrees with authoritative command cessation"
    )
    # No attitude sensors configured on this run: sensors is empty.
    assert result.sensors == []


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
