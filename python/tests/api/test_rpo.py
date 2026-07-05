"""M9 RPO Python-facade tests (owned by the rpo-python-facade package).

Covers the milestone gate: telemetry shapes and channel consistency,
bit-exact seeded determinism (plus the nav-substream plumbing guard via an
MEKF/sensor-suite run), the compact v-bar glideslope-into-hold-box
scenario, validation-error surfacing with JSON pointers, and the native
binding export guard.

FROZEN conventions: scalar-first Hamilton quaternion [qw, qx, qy, qz],
body-to-inertial; translational km, km/s; rotational SI units; target
LVLH relative order [x, y, z, vx, vy, vz].
"""

from __future__ import annotations

import json
import math

import numpy as np
import pytest

from leibniz.api import RpoResult, RpoSimulation
from leibniz.api.adcs import (
    AttitudeSubsystem,
    Gyro,
    LvlhHold,
    MassProperties,
    Mekf,
    Pd,
    PerfectNav,
    ReactionWheel,
    StarTracker,
)
from leibniz.api.mission.rpo import (
    ElapsedInPhase,
    GlideslopeImpulsive,
    HoldBox,
    HoldPoint,
    Phase,
    RangeBelow,
    TargetLvlhHold,
    TargetPointing,
)

MU_KM3_S2 = 398600.4418
R_TARGET_KM = 7000.0
CONTROL_DT_S = 2.0
TICK_COUNT = 40
SEED = 7
HOLD_LVLH_KM = [0.0, -0.5, 0.0]
KP = [0.02, 0.02, 0.016]
KD = [0.4, 0.4, 0.32]
FROZEN_OUTCOMES = {"sequence_complete", "span_complete", "aborted"}


def build_attitude(with_sensors: bool = False) -> AttitudeSubsystem:
    """3-wheel orthogonal cluster; optionally a gyro + star-tracker suite
    (for the MEKF nav-substream guard)."""
    return AttitudeSubsystem(
        mass_properties=MassProperties(
            inertia_b_kg_m2=[[10.0, 0.0, 0.0], [0.0, 10.0, 0.0], [0.0, 0.0, 8.0]],
        ),
        reaction_wheels=[
            ReactionWheel("rw-x", [1.0, 0.0, 0.0], 0.2, 50.0, 0.05),
            ReactionWheel("rw-y", [0.0, 1.0, 0.0], 0.2, 50.0, 0.05),
            ReactionWheel("rw-z", [0.0, 0.0, 1.0], 0.2, 50.0, 0.05),
        ],
        gyros=(
            [Gyro("gyro", 50.0, 1.0e-4, 1.0e-6, 1.0e-4)] if with_sensors else []
        ),
        star_trackers=(
            # 0.5 Hz == the control rate (one update per 2 s tick); the
            # fsw pipeline requires non-gyro sensors at the control rate
            # or at the single gyro-derived interior multiplicity.
            [StarTracker("st", 0.5, [1.0, 0.0, 0.0, 0.0], 1.0e-4, 3.0e-4, 0.0, 0.0, 10.0)]
            if with_sensors
            else []
        ),
    )


def build_sim(
    estimator=None,
    with_sensors: bool = False,
    exit_duration_s: float = 60.0,
) -> RpoSimulation:
    """The canonical small sim: single HoldPoint phase at [0, -0.5, 0]
    (a v-bar station already at the hold point), exit ElapsedInPhase,
    control_dt 2.0, PerfectNav + Pd, 3 wheels, gravity-gradient torque."""
    return (
        RpoSimulation()
        .spacecraft(mass_kg=500.0, area_m2=10.0, cd=2.2, cr=1.2,
                    attitude=build_attitude(with_sensors))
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
            estimator=estimator if estimator is not None else PerfectNav(),
            controller=Pd(KP, KD),
        )
        .phases([
            Phase(
                name="vbar-hold",
                # 400 s keeps the CW two-impulse solver clear of its
                # short-TOF singularity guard.
                translational=HoldPoint(HOLD_LVLH_KM, correction_period_s=400.0),
                attitude=LvlhHold(),
                exit=[ElapsedInPhase(exit_duration_s)],
            )
        ])
    )


def test_run_options_make_builder_attach_ready() -> None:
    spec = build_sim().run_options(tick_count=TICK_COUNT, seed=SEED).to_spec_dict()

    assert spec["run"]["tick_count"] == TICK_COUNT
    assert spec["run"]["seed"] == SEED


def test_to_spec_dict_without_run_options_names_missing_run_block() -> None:
    with pytest.raises(ValueError, match="run"):
        build_sim().to_spec_dict()


@pytest.fixture(scope="module")
def canonical_result() -> RpoResult:
    return build_sim().run(tick_count=TICK_COUNT, seed=SEED)


# ── 1. Shapes and channel consistency ────────────────────────────────────────


def test_shapes_and_channels(canonical_result: RpoResult) -> None:
    # The ElapsedInPhase(60) rule completes the sequence at t = 60 s, so
    # the run terminates early (frozen core behavior): one row per
    # executed tick plus the terminal row.
    n = int(60.0 / CONTROL_DT_S) + 1
    result = canonical_result
    assert result.outcome == "sequence_complete"
    assert result.times_s.shape == (n,)
    assert result.position_lvlh_km.shape == (n, 3)
    assert result.velocity_lvlh_km_s.shape == (n, 3)
    assert result.range_km.shape == (n,)
    assert result.range_rate_km_s.shape == (n,)
    assert result.q_true_bi.shape == (n, 4)
    assert result.q_ref_bi.shape == (n, 4)
    assert len(result.phase_index) == n
    assert result.seed == SEED
    assert result.t_final_s == pytest.approx(60.0)

    # A span-complete run (the exit rule never fires inside the span)
    # records exactly tick_count + 1 samples.
    span = build_sim(exit_duration_s=1.0e6).run(tick_count=TICK_COUNT, seed=SEED)
    assert span.outcome == "span_complete"
    assert span.times_s.shape == (TICK_COUNT + 1,)
    assert span.position_lvlh_km.shape == (TICK_COUNT + 1, 3)
    assert span.q_true_bi.shape == (TICK_COUNT + 1, 4)

    # Outcome strings come from the frozen set; the delta-v ledger is
    # self-consistent.
    assert result.outcome in FROZEN_OUTCOMES
    assert result.abort_reason is None
    total = result.total_dv_km_s
    assert isinstance(total, float) and total >= 0.0
    assert total == pytest.approx(
        sum(burn["dv_mag_km_s"] for burn in result.burns), abs=1e-12
    )


def test_to_dict_passthrough(canonical_result: RpoResult) -> None:
    payload = canonical_result.to_dict()
    assert payload["outcome"] == canonical_result.outcome
    assert payload["seed"] == SEED
    assert len(payload["times_s"]) == len(canonical_result.times_s)
    assert payload["burns"] == canonical_result.burns
    assert payload["phase_transitions"] == canonical_result.phase_transitions


# ── 2. Determinism ───────────────────────────────────────────────────────────


def test_seeded_determinism_is_bit_exact(canonical_result: RpoResult) -> None:
    other = build_sim().run(tick_count=TICK_COUNT, seed=SEED)
    first = canonical_result
    # Bit-exact via float64 array equality on every float channel.
    assert np.array_equal(first.times_s, other.times_s)
    assert np.array_equal(first.position_lvlh_km, other.position_lvlh_km)
    assert np.array_equal(first.velocity_lvlh_km_s, other.velocity_lvlh_km_s)
    assert np.array_equal(first.range_km, other.range_km)
    assert np.array_equal(first.range_rate_km_s, other.range_rate_km_s)
    assert np.array_equal(first.q_true_bi, other.q_true_bi)
    assert np.array_equal(first.q_ref_bi, other.q_ref_bi)
    assert np.array_equal(first.phase_index, other.phase_index)
    assert first.burns == other.burns
    assert first.phase_transitions == other.phase_transitions
    assert first.outcome == other.outcome
    assert first.total_dv_km_s == other.total_dv_km_s


def test_different_seed_changes_a_nav_dependent_channel() -> None:
    """Guards the seeded-substream plumbing: with an MEKF estimator over
    a noisy gyro/star-tracker suite, a different master seed must change
    at least one nav-dependent channel (the noisy estimates feed the PD
    torque commands, which steer the true attitude)."""

    def mekf_sim() -> RpoSimulation:
        return build_sim(
            estimator=Mekf(
                sigma_v_rad_per_sqrt_s=1.0e-4,
                sigma_u_rad_per_s_per_sqrt_s=1.0e-6,
                sigma_att0_rad=0.01,
                sigma_bias0_rad_s=1.0e-4,
                q0_bi=[1.0, 0.0, 0.0, 0.0],
            ),
            with_sensors=True,
        )

    first = mekf_sim().run(tick_count=TICK_COUNT, seed=SEED)
    replay = mekf_sim().run(tick_count=TICK_COUNT, seed=SEED)
    other = mekf_sim().run(tick_count=TICK_COUNT, seed=SEED + 1)

    # Same seed replays bit-exactly even through the noisy suite...
    assert np.array_equal(first.q_true_bi, replay.q_true_bi)
    assert np.array_equal(first.q_ref_bi, replay.q_ref_bi)
    # ...and a different seed draws different sensor-noise substreams.
    assert not np.array_equal(first.q_true_bi, other.q_true_bi)


# ── 3. V-bar glideslope into the hold box ────────────────────────────────────


def test_vbar_glideslope_reaches_hold_box() -> None:
    """Compact version of the 11_rpo_vbar_approach example: glideslope
    from 1 km on the v-bar toward a 400 m hold point, then station-keep
    until the hold-box dwell criterion fires.

    The glideslope rates keep every CW two-impulse leg tof clear of the
    solver's short-TOF singularity guard (n*tof about 0.41 rad per leg
    at 4 impulses over roughly 1540 s)."""
    hold_point = [0.0, -0.4, 0.0]
    half_extents = [0.03, 0.03, 0.03]
    impulse_count = 4
    sim = (
        build_sim()
        .initial_state(
            r0_lvlh_km=[0.0, -1.0, 0.0],
            v0_lvlh_km_s=[0.0, 0.0, 0.0],
            q0_bi=[1.0, 0.0, 0.0, 0.0],
            omega0_b_rad_s=[0.0, 0.0, 0.0],
        )
        .phases([
            Phase(
                name="approach",
                translational=GlideslopeImpulsive(
                    target_lvlh_km=hold_point,
                    rho_dot_0_km_s=-1.0e-3,
                    rho_dot_t_km_s=-1.0e-4,
                    impulse_count=impulse_count,
                ),
                attitude=TargetPointing([1.0, 0.0, 0.0], [0.0, 0.0, 1.0]),
                exit=[RangeBelow(0.45)],
            ),
            Phase(
                name="hold",
                translational=HoldPoint(hold_point, correction_period_s=400.0),
                attitude=LvlhHold(),
                exit=[
                    HoldBox(
                        center_lvlh_km=hold_point,
                        half_extents_km=half_extents,
                        max_speed_km_s=5.0e-5,
                        hold_s=60.0,
                    )
                ],
            ),
        ])
    )
    result = sim.run(tick_count=900, seed=SEED)

    assert result.outcome == "sequence_complete"
    final_offset = result.position_lvlh_km[-1] - np.asarray(hold_point)
    assert np.all(np.abs(final_offset) <= np.asarray(half_extents)), (
        f"final LVLH position {result.position_lvlh_km[-1]} is outside the "
        f"hold box around {hold_point}"
    )
    assert len(result.burns) >= impulse_count
    # Two phases: the transitions record the approach exit and the
    # terminal completion record.
    assert [t["from_phase"] for t in result.phase_transitions][0] == "approach"


# ── 4. Validation errors surface ─────────────────────────────────────────────


def test_validation_errors_surface() -> None:
    # A non-unit initial quaternion fails the core request-validation
    # gate; the binding surfaces it as ValueError at the /spec pointer.
    bad_quat = build_sim().initial_state(
        r0_lvlh_km=HOLD_LVLH_KM,
        v0_lvlh_km_s=[0.0, 0.0, 0.0],
        q0_bi=[2.0, 0.0, 0.0, 0.0],
        omega0_b_rad_s=[0.0, 0.0, 0.0],
    )
    with pytest.raises(ValueError, match="/spec"):
        bad_quat.run(tick_count=TICK_COUNT, seed=SEED)

    # An unknown phase translational tag fails deserialization inside the
    # single frozen transport schema.
    import leibniz._native as _native

    spec = build_sim().to_spec_dict(tick_count=TICK_COUNT, seed=SEED)
    spec["phases"][0]["translational"] = {"type": "warp"}
    with pytest.raises(ValueError, match="warp|unknown variant"):
        _native.simulate_rpo(json.dumps(spec))


def test_missing_blocks_raise_value_error() -> None:
    with pytest.raises(ValueError, match="missing required blocks"):
        RpoSimulation().to_spec_dict(tick_count=1)


# ── 5. Native binding exports ────────────────────────────────────────────────


def test_native_binding_exports() -> None:
    """Guard against registration drift: the extension module must expose
    the RPO entry point and result class."""
    import leibniz._native as _native

    assert hasattr(_native, "simulate_rpo")
    assert hasattr(_native, "PyRpoResult")
    assert callable(_native.simulate_rpo)
