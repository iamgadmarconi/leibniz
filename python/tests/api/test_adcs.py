"""M7 ADCS Python-facade tests (owned by the adcs-python-facade package).

Covers the milestone gate: telemetry shapes, bit-exact seeded determinism,
scripted-PD parity, the Python callback controller seam, run_sweep
determinism (item-vs-single and thread-count invariance), and validation
error surfacing.
"""

from __future__ import annotations

import copy

import numpy as np
import pytest

from leibniz.api import AdcsResult, AdcsSimulation, AdcsSweepError, run_sweep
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
    Scripted,
    TimelineEntry,
)

TICK_COUNT = 20
SEED = 7
KP = [0.02, 0.02, 0.016]
KD = [0.4, 0.4, 0.32]


def build_sim(controller=None, seed: int = SEED) -> AdcsSimulation:
    """One small canonical sim: 3 wheels, PerfectNav, Pd, InertialHold,
    tick_count 20, control_dt 1.0."""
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
        AdcsSimulation()
        .spacecraft(mass_kg=500.0, area_m2=10.0, cd=2.2, cr=1.2, attitude=attitude)
        .initial_state(q0_bi=[1.0, 0.0, 0.0, 0.0], omega0_b_rad_s=[0.01, -0.005, 0.02])
        .truth_attitude_only(
            mu_km3_s2=398600.4418,
            r0_km=[7000.0, 0.0, 0.0],
            v0_km_s=[0.0, 7.546053, 0.0],
        )
        .torques([{"type": "gravity_gradient", "mu_km3_s2": 398600.4418}])
        .fsw(
            control_dt_s=1.0,
            estimator=PerfectNav(),
            guidance=[TimelineEntry(0.0, InertialHold([1.0, 0.0, 0.0, 0.0]))],
            controller=controller if controller is not None else Pd(KP, KD),
        )
        .run_options(tick_count=TICK_COUNT, seed=seed)
    )


@pytest.fixture(scope="module")
def pd_result() -> AdcsResult:
    return build_sim().run()


# ── 1. Shapes ────────────────────────────────────────────────────────────────


def test_telemetry_shapes(pd_result: AdcsResult) -> None:
    n = TICK_COUNT + 1  # one row per tick plus the terminal row
    assert pd_result.times_s.shape == (n,)
    assert pd_result.q_true.shape == (n, 4)
    assert pd_result.omega_true.shape == (n, 3)
    assert pd_result.nav_times_s.shape == (TICK_COUNT,)
    # Attitude-only 3-wheel layout: quat 4 + omega 3 + wheels 3.
    assert pd_result.final_state.shape == (10,)
    assert pd_result.seed == SEED


# ── 2. Determinism ───────────────────────────────────────────────────────────


def test_seeded_runs_are_bit_exact(pd_result: AdcsResult) -> None:
    other = build_sim().run()
    assert np.array_equal(pd_result.times_s, other.times_s)
    assert np.array_equal(pd_result.q_true, other.q_true)
    assert np.array_equal(pd_result.omega_true, other.omega_true)
    assert np.array_equal(pd_result.torque_cmd, other.torque_cmd)
    assert np.array_equal(pd_result.wheel_momentum, other.wheel_momentum)


# ── 3. Scripted parity ───────────────────────────────────────────────────────


def scripted_pd() -> Scripted:
    """The scripted-PD equivalent of the native Pd(KP, KD) over the frozen
    22-slot input vector (attitude error e = y[4..7], omega error =
    y[7..10])."""
    return Scripted(
        tau_x="-(kp_x * y[4]) - kd_x * y[7]",
        tau_y="-(kp_y * y[5]) - kd_y * y[8]",
        tau_z="-(kp_z * y[6]) - kd_z * y[9]",
        params={
            "kp_x": KP[0], "kp_y": KP[1], "kp_z": KP[2],
            "kd_x": KD[0], "kd_y": KD[1], "kd_z": KD[2],
        },
        output="body_torque",
    )


def test_scripted_pd_matches_native_pd_bit_for_bit(pd_result: AdcsResult) -> None:
    scripted = build_sim(controller=scripted_pd()).run()
    assert np.array_equal(pd_result.q_true, scripted.q_true)
    assert np.array_equal(pd_result.torque_cmd, scripted.torque_cmd)


# ── 4. Python callback controller ────────────────────────────────────────────


class PythonPdController:
    """PD law over the callback inputs: error rotation vector derived in
    numpy from q_est and q_ref (scalar-first Hamilton, matching the frozen
    native pd.rs law)."""

    def control(self, inputs):
        q_ref = np.asarray(inputs.q_ref)
        q_est = np.asarray(inputs.q_est)
        # dq = conj(q_ref) ⊗ q_est (scalar-first Hamilton product).
        pw, px, py, pz = q_ref[0], -q_ref[1], -q_ref[2], -q_ref[3]
        qw, qx, qy, qz = q_est
        dq = np.array(
            [
                pw * qw - px * qx - py * qy - pz * qz,
                pw * qx + px * qw + py * qz - pz * qy,
                pw * qy - px * qz + py * qw + pz * qx,
                pw * qz + px * qy - py * qx + pz * qw,
            ]
        )
        if dq[0] < 0.0:  # canonicalize (q/-q double cover)
            dq = -dq
        vec_norm = float(np.linalg.norm(dq[1:]))
        if vec_norm < 1e-15:
            e = np.zeros(3)
        else:
            angle = 2.0 * np.arctan2(vec_norm, dq[0])
            e = angle * dq[1:] / vec_norm
        omega_err = np.asarray(inputs.omega_est) - np.asarray(inputs.omega_ref)
        tau = -np.asarray(KP) * e - np.asarray(KD) * omega_err
        return [float(tau[0]), float(tau[1]), float(tau[2])]


class NanController:
    def control(self, inputs):
        return [float("nan"), 0.0, 0.0]


def test_python_callback_controller_matches_native_pd(pd_result: AdcsResult) -> None:
    result = build_sim().run(controller=PythonPdController())
    # Python-side quaternion math is not bit-frozen: tolerance-based.
    assert abs(result.pointing_error_rad[-1] - pd_result.pointing_error_rad[-1]) < 1e-6
    np.testing.assert_allclose(
        result.torque_cmd, pd_result.torque_cmd, rtol=0.0, atol=1e-9
    )


def test_python_controller_returning_nan_raises_value_error() -> None:
    with pytest.raises(ValueError):
        build_sim().run(controller=NanController())


# ── 5. run_sweep determinism (MILESTONE KEY) ─────────────────────────────────


def test_run_sweep_is_deterministic_and_matches_single_runs() -> None:
    seeds = [1, 2, 3]
    first = run_sweep(build_sim(), seeds=seeds)
    second = run_sweep(build_sim(), seeds=seeds)
    assert len(first) == len(second) == len(seeds)

    for a, b in zip(first, second):
        assert np.array_equal(a.times_s, b.times_s)
        assert np.array_equal(a.q_true, b.q_true)
        assert np.array_equal(a.omega_true, b.omega_true)
        assert np.array_equal(a.torque_cmd, b.torque_cmd)
        assert np.array_equal(a.wheel_momentum, b.wheel_momentum)

    # Item k equals a single run() with seed k, bit-exact.
    for item, seed in zip(first, seeds):
        single = build_sim(seed=seed).run()
        assert item.seed == seed == single.seed
        assert np.array_equal(item.q_true, single.q_true)
        assert np.array_equal(item.omega_true, single.omega_true)
        assert np.array_equal(item.torque_cmd, single.torque_cmd)
        assert np.array_equal(item.wheel_momentum, single.wheel_momentum)

    # max_threads=1 equals max_threads=None bitwise.
    sequential = run_sweep(build_sim(), seeds=seeds, max_threads=1)
    for a, s in zip(first, sequential):
        assert np.array_equal(a.q_true, s.q_true)
        assert np.array_equal(a.omega_true, s.omega_true)
        assert np.array_equal(a.torque_cmd, s.torque_cmd)
        assert np.array_equal(a.wheel_momentum, s.wheel_momentum)


def test_run_sweep_preserves_order_with_explicit_sims() -> None:
    sims = [build_sim(seed=11), build_sim(seed=22)]
    results = run_sweep(sims)
    assert [result.seed for result in results] == [11, 22]


def test_run_sweep_rejects_mismatched_seed_length() -> None:
    with pytest.raises(ValueError):
        run_sweep([build_sim(), build_sim()], seeds=[1, 2, 3])


def test_run_sweep_partial_failure_keeps_completed_results() -> None:
    """Failure isolation end to end (the core batch contract): one bad
    item must not discard the other completed results — they ride on the
    AdcsSweepError."""
    good = build_sim(seed=11).to_spec_dict()
    bad = build_sim(seed=22).to_spec_dict()
    bad["run"]["tick_count"] = 0  # fails request validation inside the sweep

    with pytest.raises(AdcsSweepError, match="tick_count") as excinfo:
        run_sweep([good, bad])

    error = excinfo.value
    assert len(error.results) == 2
    assert isinstance(error.results[0], AdcsResult)
    assert error.results[0].seed == 11
    # The completed item matches a single run bit-for-bit.
    single = build_sim(seed=11).run()
    assert np.array_equal(error.results[0].q_true, single.q_true)
    assert error.results[1] is None
    assert [index for index, _ in error.errors] == [1]
    assert "tick_count" in error.errors[0][1].message


def test_run_sweep_missing_run_block_with_seeds_raises_clear_value_error() -> None:
    spec = build_sim().to_spec_dict()
    del spec["run"]
    with pytest.raises(ValueError, match="'run' block"):
        run_sweep(spec, seeds=[1, 2])


# ── 6. Validation errors surface ─────────────────────────────────────────────


def test_invalid_tick_count_raises_value_error_naming_the_field() -> None:
    spec = build_sim().to_spec_dict()
    spec["run"]["tick_count"] = 0
    bad = copy.deepcopy(spec)
    with pytest.raises(ValueError, match=r"tick_count|/spec"):
        run_sweep([bad])


def test_missing_blocks_raise_value_error() -> None:
    with pytest.raises(ValueError, match="missing required blocks"):
        AdcsSimulation().to_spec_dict()


# ── 7. IGRF magnetic field (M12) ─────────────────────────────────────────────

IGRF_EPOCH = 2025.0
IGRF_FIELD_DICT = {
    "type": "igrf",
    "epoch_decimal_year": IGRF_EPOCH,
    "gmst0_rad": 0.0,
    "n_max": 13,
}


def build_bdot_sim(field_model: str = "igrf") -> AdcsSimulation:
    """Minimal closed-loop detumble sim: attitude-only, 3 wheels (the
    request-level primary-actuator minimum) plus 3 MTQs, B-dot controller,
    Detumble mode, PerfectNav, 10 ticks x 5 s, seed 42; truth and FSW
    magnetic field share the same model and epoch."""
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
        AdcsSimulation()
        .spacecraft(mass_kg=500.0, area_m2=10.0, cd=2.2, cr=1.2, attitude=attitude)
        .initial_state(
            q0_bi=[1.0, 0.0, 0.0, 0.0], omega0_b_rad_s=[0.05, -0.03, 0.04]
        )
        .truth_attitude_only(
            mu_km3_s2=398600.4418,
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


def test_truth_magnetic_field_igrf_emits_the_igrf_dict() -> None:
    spec = build_bdot_sim().to_spec_dict()
    assert spec["truth_magnetic_field"] == IGRF_FIELD_DICT
    # The raw-dict escape hatch passes the FSW field through untouched.
    assert spec["environment"]["magnetic_field"] == IGRF_FIELD_DICT


def test_truth_magnetic_field_igrf_n_max_is_forwarded() -> None:
    sim = build_bdot_sim()
    sim.truth_magnetic_field(IGRF_EPOCH, 0.25, model="igrf", n_max=8)
    field = sim.to_spec_dict()["truth_magnetic_field"]
    assert field == {
        "type": "igrf",
        "epoch_decimal_year": IGRF_EPOCH,
        "gmst0_rad": 0.25,
        "n_max": 8,
    }


def test_truth_magnetic_field_default_model_dipole_dict_is_unchanged() -> None:
    # Backward compatibility: the default model emits the exact
    # pre-existing dipole dict shape (bit-compatible with current callers).
    spec = build_bdot_sim(field_model="dipole").to_spec_dict()
    assert spec["truth_magnetic_field"] == {
        "type": "dipole",
        "epoch_decimal_year": IGRF_EPOCH,
        "gmst0_rad": 0.0,
    }


def test_truth_magnetic_field_unknown_model_raises_value_error() -> None:
    with pytest.raises(ValueError, match="dipole.*igrf|igrf.*dipole"):
        AdcsSimulation().truth_magnetic_field(IGRF_EPOCH, 0.0, model="nonsense")


def test_igrf_epoch_outside_sanctioned_window_is_rejected_by_core() -> None:
    # The [1900, 2030] window check lives in the CORE validate arm, not in
    # the DTO or the Python facade.
    sim = build_bdot_sim()
    sim.truth_magnetic_field(1899.0, 0.0, model="igrf")
    with pytest.raises(ValueError, match="epoch_decimal_year"):
        sim.run()


def test_igrf_n_max_outside_1_to_13_is_rejected_by_core() -> None:
    sim = build_bdot_sim()
    sim.truth_magnetic_field(IGRF_EPOCH, 0.0, model="igrf", n_max=0)
    with pytest.raises(ValueError, match="n_max"):
        sim.run()


def test_igrf_bdot_detumble_runs_end_to_end() -> None:
    """End-to-end IGRF proof: the closed B-dot loop completes with the
    full telemetry span, and the achieved MTQ torque (m_cmd x B_igrf, the
    only torque channel a pure-dipole controller drives) is nonzero — a
    nonzero sample requires BOTH a nonzero commanded dipole and a nonzero
    evaluated IGRF field, so the model is exercised end to end through
    the bindings."""
    result = build_bdot_sim().run()
    assert result.times_s.shape == (11,)  # 10 ticks + terminal sample
    assert result.q_true.shape == (11, 4)
    assert result.seed == 42

    # The B-dot controller emits a pure dipole command: the commanded
    # BODY-torque channel stays zero while the achieved channel carries
    # the realized magnetorquer torque m_cmd x B.
    achieved = result.torque_achieved
    assert achieved is not None
    assert np.all(np.isfinite(achieved))
    assert np.any(achieved != 0.0), (
        "the B-dot loop must realize a nonzero magnetorquer torque, proving "
        "a nonzero commanded dipole against the evaluated IGRF field"
    )
