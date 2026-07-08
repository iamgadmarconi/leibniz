"""Python-facade determinism pins for the unified simulation kernel (K8).

These tests pin, at the PUBLIC Python surface (``Simulation.run()`` and the
component payload wrappers), that:

- a seeded ADCS run replays bit-exactly — every telemetry float channel AND
  the authoritative object-state trace agree on their raw float64 bytes;
- a seeded RPO run replays bit-exactly the same way (derived nav telemetry,
  ledgers, outcome, and the chaser lane's object-state trace);
- the master seed actually reaches the FSW noise substreams: with an MEKF
  over a noisy gyro/star-tracker suite, the SAME seed replays bit-exactly
  while a DIFFERENT seed changes the true attitude channel (the noisy
  estimates feed the PD commands, which steer the true attitude).

Comparisons use raw-byte equality of float64 arrays (``ndarray.tobytes()``),
i.e. tolerance 0 at the bit level — the Python mirror of the native
``f64::to_bits`` replay pins in ``unified_engine_refactor.rs``.
"""

from __future__ import annotations

import math

import numpy as np

from leibniz.api import AdcsComponentSpec, AdcsResult, RpoComponentSpec, RpoResult
from leibniz.api.adcs import (
    AttitudeSubsystem,
    Gyro,
    InertialHold,
    LvlhHold,
    MassProperties,
    Mekf,
    Pd,
    PerfectNav,
    ReactionWheel,
    StarTracker,
    TimelineEntry,
)
from leibniz.api.mission.rpo import (
    ElapsedInPhase,
    HoldPoint,
    Phase,
    TargetLvlhHold,
)
from leibniz.api.mission.scenario import Scenario
from leibniz.api.mission.simulation import Simulation
from leibniz.api.mission.spacecraft import Spacecraft, SpacecraftState
from leibniz.api.runtime.context import Context

MU = 398600.4418
KP = [0.02, 0.02, 0.016]
KD = [0.4, 0.4, 0.32]

ADCS_TICK_COUNT = 20
ADCS_SEED = 7

RPO_TARGET_RADIUS_KM = 7000.0
RPO_CONTROL_DT_S = 2.0
RPO_TICK_COUNT = 40
RPO_SEED = 7


def _bits(array) -> bytes:
    """Raw float64 bytes of a channel array (bit-level comparison key)."""
    return np.ascontiguousarray(np.asarray(array, dtype=np.float64)).tobytes()


def _scenario() -> Scenario:
    return (
        Scenario(epoch=0.0)
        .add_body("earth", central=True)
        .set_two_body(body="earth")
    )


def _wheels() -> list[ReactionWheel]:
    return [
        ReactionWheel("rw-x", [1.0, 0.0, 0.0], 0.2, 50.0, 0.05),
        ReactionWheel("rw-y", [0.0, 1.0, 0.0], 0.2, 50.0, 0.05),
        ReactionWheel("rw-z", [0.0, 0.0, 1.0], 0.2, 50.0, 0.05),
    ]


def _reference_orbit_dynamics() -> dict:
    return {
        "type": "reference_orbit",
        "orbit": {
            "type": "kepler",
            "mu_km3_s2": MU,
            "r0_km": [7000.0, 0.0, 0.0],
            "v0_km_s": [0.0, 7.546053, 0.0],
        },
        "torques": [{"type": "gravity_gradient", "mu_km3_s2": MU}],
    }


# ── ADCS fixtures ─────────────────────────────────────────────────────────────


def _adcs_attitude() -> AttitudeSubsystem:
    return AttitudeSubsystem(
        mass_properties=MassProperties(
            inertia_b_kg_m2=[[10.0, 0.0, 0.0], [0.0, 10.0, 0.0], [0.0, 0.0, 8.0]],
        ),
        reaction_wheels=_wheels(),
    )


def _noisy_nav_attitude() -> AttitudeSubsystem:
    """Wheels plus a noisy gyro and star tracker: every tick draws sensor
    noise from the master-seed substreams."""
    return AttitudeSubsystem(
        mass_properties=MassProperties(
            inertia_b_kg_m2=[[10.0, 0.0, 0.0], [0.0, 10.0, 0.0], [0.0, 0.0, 8.0]],
        ),
        reaction_wheels=_wheels(),
        gyros=[
            Gyro(
                "gyro",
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
                max_rate_rad_s=0.5,
            ),
        ],
    )


def _adcs_spec(seed: int) -> AdcsComponentSpec:
    return (
        AdcsComponentSpec()
        .fsw(
            control_dt_s=1.0,
            estimator=PerfectNav(),
            guidance=[TimelineEntry(0.0, InertialHold([1.0, 0.0, 0.0, 0.0]))],
            controller=Pd(KP, KD),
        )
        .run_options(tick_count=ADCS_TICK_COUNT, seed=seed)
    )


def _mekf_adcs_spec(seed: int) -> AdcsComponentSpec:
    return (
        AdcsComponentSpec()
        .fsw(
            control_dt_s=1.0,
            estimator=Mekf(
                sigma_v_rad_per_sqrt_s=1.0e-4,
                sigma_u_rad_per_s_per_sqrt_s=1.0e-6,
                sigma_att0_rad=math.radians(3.0),
                sigma_bias0_rad_s=3.0e-4,
                q0_bi=[1.0, 0.0, 0.0, 0.0],
            ),
            guidance=[TimelineEntry(0.0, InertialHold([1.0, 0.0, 0.0, 0.0]))],
            controller=Pd(KP, KD),
        )
        .run_options(tick_count=ADCS_TICK_COUNT, seed=seed)
    )


def _run_adcs(spec: AdcsComponentSpec, attitude: AttitudeSubsystem):
    """One attitude-only ADCS lane through ``Simulation.run()``.

    Returns ``(AdcsResult, SpacecraftSimulationResult)`` so tests can pin
    both the telemetry payload and the authoritative object-state trace.
    """
    simulation = Simulation(_scenario(), ctx=Context.analytic())
    simulation.add_spacecraft(
        Spacecraft("sat", mass_kg=500.0, attitude=attitude),
        SpacecraftState.rigid_body(
            q_bi=[1.0, 0.0, 0.0, 0.0],
            omega_b_rad_s=[0.01, -0.005, 0.02],
            frame="J2000",
            epoch=0.0,
            wheel_momenta_nms=[0.0, 0.0, 0.0],
        ),
        components=[{"type": "adcs", "id": "loop", "spec": spec}],
        dynamics=_reference_orbit_dynamics(),
    )
    run = simulation.run(time_span=(0.0, float(ADCS_TICK_COUNT)), num_points=2)
    component = run["sat"].component("loop")
    assert component is not None and component.kind == "adcs"
    return AdcsResult(component.payload), run["sat"]


# ── RPO fixtures ──────────────────────────────────────────────────────────────


def _rpo_spec() -> RpoComponentSpec:
    return (
        RpoComponentSpec()
        .target(mu_km3_s2=MU, attitude=TargetLvlhHold())
        .fsw(
            control_dt_s=RPO_CONTROL_DT_S,
            estimator=PerfectNav(),
            controller=Pd(KP, KD),
        )
        .phases(
            [
                Phase(
                    name="vbar-hold",
                    translational=HoldPoint(
                        [0.0, -0.5, 0.0], correction_period_s=400.0
                    ),
                    attitude=LvlhHold(),
                    exit=[ElapsedInPhase(60.0)],
                )
            ]
        )
    )


def _run_rpo(seed: int):
    """One target + RPO-chaser pair through ``Simulation.run()``.

    Returns ``(RpoResult, SpacecraftSimulationResult)`` — the derived nav
    telemetry payload and the chaser lane result (for the object-state trace).
    """
    target_speed_km_s = math.sqrt(MU / RPO_TARGET_RADIUS_KM)
    mean_motion_rad_s = target_speed_km_s / RPO_TARGET_RADIUS_KM

    simulation = Simulation(_scenario(), ctx=Context.analytic())
    simulation.add_spacecraft(
        Spacecraft("target", mass_kg=500.0),
        SpacecraftState.translational(
            [RPO_TARGET_RADIUS_KM, 0.0, 0.0, 0.0, target_speed_km_s, 0.0],
            frame="J2000",
            epoch=0.0,
        ),
    )
    simulation.add_spacecraft(
        Spacecraft("chaser", mass_kg=500.0, attitude=_adcs_attitude()),
        SpacecraftState.rigid_body(
            position_km=[RPO_TARGET_RADIUS_KM, -0.5, 0.0],
            velocity_km_s=[0.5 * mean_motion_rad_s, target_speed_km_s, 0.0],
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
                "spec": _rpo_spec(),
                "spec_kwargs": {"seed": seed, "target_object_id": "target"},
            }
        ],
        dynamics={
            "type": "two_body",
            "mu_km3_s2": MU,
            "torques": [{"type": "gravity_gradient", "mu_km3_s2": MU}],
        },
    )
    run = simulation.run(
        time_span=(0.0, RPO_TICK_COUNT * RPO_CONTROL_DT_S),
        num_points=2,
    )
    component = run["chaser"].component("rpo")
    assert component is not None and component.kind == "rpo"
    return RpoResult(component.payload), run["chaser"]


# ── ADCS determinism pins ─────────────────────────────────────────────────────


def test_adcs_seeded_rerun_is_bit_exact() -> None:
    first, first_lane = _run_adcs(_adcs_spec(ADCS_SEED), _adcs_attitude())
    second, second_lane = _run_adcs(_adcs_spec(ADCS_SEED), _adcs_attitude())

    assert first.seed == second.seed == ADCS_SEED
    # Telemetry float channels: raw float64 bytes equal (tolerance 0).
    for channel in (
        "times_s",
        "q_true",
        "q_ref",
        "omega_true",
        "torque_cmd",
        "wheel_momentum",
    ):
        first_channel = getattr(first, channel)
        second_channel = getattr(second, channel)
        assert first_channel is not None and second_channel is not None
        assert _bits(first_channel) == _bits(second_channel), (
            f"seeded ADCS rerun must be bit-exact on {channel}"
        )
    # The authoritative object-state trace replays bit-exactly too.
    assert _bits(first_lane.object_state_times_s) == _bits(
        second_lane.object_state_times_s
    )
    assert _bits(first_lane.object_state_array) == _bits(
        second_lane.object_state_array
    )


def test_adcs_different_seed_changes_a_nav_dependent_channel() -> None:
    # Seeded-substream plumbing guard: with an MEKF over a noisy
    # gyro/star-tracker suite, the master seed drives the sensor-noise
    # substreams; the noisy estimates feed the PD commands, which steer the
    # TRUE attitude. Same seed → bit-exact replay; different seed → the
    # true-attitude channel changes.
    baseline, _ = _run_adcs(_mekf_adcs_spec(11), _noisy_nav_attitude())
    replay, _ = _run_adcs(_mekf_adcs_spec(11), _noisy_nav_attitude())
    reseeded, _ = _run_adcs(_mekf_adcs_spec(12), _noisy_nav_attitude())

    assert _bits(baseline.q_true) == _bits(replay.q_true), (
        "same-seed MEKF replay must be bit-exact on q_true"
    )
    assert _bits(baseline.q_est) == _bits(replay.q_est), (
        "same-seed MEKF replay must be bit-exact on q_est"
    )
    # The grid itself is seed-independent...
    assert _bits(baseline.times_s) == _bits(reseeded.times_s)
    # ...but the nav-dependent true-attitude channel must change.
    assert _bits(baseline.q_true) != _bits(reseeded.q_true), (
        "a different master seed must change the nav-dependent q_true channel"
    )


# ── RPO determinism pins ──────────────────────────────────────────────────────


def test_rpo_seeded_rerun_is_bit_exact() -> None:
    first, first_lane = _run_rpo(RPO_SEED)
    second, second_lane = _run_rpo(RPO_SEED)

    assert first.seed == second.seed == RPO_SEED
    # Every derived nav-telemetry float channel: raw float64 bytes equal.
    for channel in (
        "times_s",
        "position_lvlh_km",
        "velocity_lvlh_km_s",
        "range_km",
        "range_rate_km_s",
        "q_true_bi",
        "q_ref_bi",
        "phase_index",
    ):
        assert _bits(getattr(first, channel)) == _bits(getattr(second, channel)), (
            f"seeded RPO rerun must be bit-exact on {channel}"
        )
    # Run summary, burn ledger, and transitions replay exactly.
    assert first.outcome == second.outcome
    assert (
        np.float64(first.total_dv_km_s).tobytes()
        == np.float64(second.total_dv_km_s).tobytes()
    )
    assert (
        np.float64(first.t_final_s).tobytes()
        == np.float64(second.t_final_s).tobytes()
    )
    assert first.burns == second.burns
    assert first.phase_transitions == second.phase_transitions
    # The chaser lane's authoritative object-state trace replays bit-exactly.
    assert _bits(first_lane.object_state_times_s) == _bits(
        second_lane.object_state_times_s
    )
    assert _bits(first_lane.object_state_array) == _bits(
        second_lane.object_state_array
    )
