"""M11 payload-assessment Python-facade tests (owned by the
assess-python-surface package).

K3: the embedded ``simulate`` block mirrors the unified-simulation contract --
``{spacecraft, initial_state, dynamics, t_start_s?, adcs}`` -- where the ADCS
component is FSW-only and truth is a lane property carried on ``dynamics``.

Covers: report shapes and frozen keys, seeded determinism (exact dict
equality), the achieved-access tier arrays, the compare_reports sweep
helper, and validation error surfacing (JSON-pointer paths and
deny_unknown_fields).
"""

from __future__ import annotations

import numpy as np
import pytest

from leibniz.api.adcs import (
    AttitudeSubsystem,
    InertialHold,
    MassProperties,
    Pd,
    PerfectNav,
    ReactionWheel,
    TimelineEntry,
)
from leibniz.api.adcs.simulation import AdcsComponentSpec
from leibniz.api.analysis.adcs import (
    CircularFov,
    Payload,
    PayloadAssessment,
    PayloadAssessmentReport,
    PointingRequirement,
    compare_reports,
)

TICK_COUNT = 20
SEED = 7
KP = [0.02, 0.02, 0.016]
KD = [0.4, 0.4, 0.32]
MU = 398600.4418


def _attitude() -> AttitudeSubsystem:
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


# Attitude-only lane truth: an analytic Kepler reference orbit under a
# gravity-gradient torque (the assess observer orbit stays analytic).
_DYNAMICS = {
    "type": "reference_orbit",
    "orbit": {
        "type": "kepler",
        "mu_km3_s2": MU,
        "r0_km": [7000.0, 0.0, 0.0],
        "v0_km_s": [0.0, 7.546053, 0.0],
    },
    "torques": [{"type": "gravity_gradient", "mu_km3_s2": MU}],
}


def build_sim(kp=None) -> AdcsComponentSpec:
    """The small canonical FSW-only ADCS spec: PerfectNav, PD, InertialHold,
    20 ticks, seed 7."""
    return (
        AdcsComponentSpec()
        .fsw(
            control_dt_s=1.0,
            estimator=PerfectNav(),
            guidance=[TimelineEntry(0.0, InertialHold([1.0, 0.0, 0.0, 0.0]))],
            controller=Pd(kp if kp is not None else KP, KD),
        )
        .run_options(tick_count=TICK_COUNT, seed=SEED)
    )


def build_payload() -> Payload:
    """Boresight [1,0,0] circular-FOV 0.35 payload with accuracy 0.05."""
    return Payload(
        "camera",
        boresight_b=[1.0, 0.0, 0.0],
        fov=CircularFov(0.35),
        pointing=PointingRequirement(accuracy_rad=0.05),
    )


def base_assessment(kp=None) -> PayloadAssessment:
    """Assessment with every simulate block set (no payload/metrics yet):
    hardware, initial rigid-body truth state, lane dynamics, FSW component."""
    return (
        PayloadAssessment()
        .spacecraft(mass_kg=500.0, area_m2=10.0, cd=2.2, cr=1.2, attitude=_attitude())
        .initial_state(q0_bi=[1.0, 0.0, 0.0, 0.0], omega0_b_rad_s=[0.01, -0.005, 0.02])
        .dynamics(dict(_DYNAMICS))
        .adcs_component(build_sim(kp=kp))
    )


def build_assessment(kp=None) -> PayloadAssessment:
    return base_assessment(kp=kp).payload(build_payload()).pointing().budgets()


@pytest.fixture(scope="module")
def report() -> PayloadAssessmentReport:
    return build_assessment().assess()


# ── 1. Report shapes and frozen keys ─────────────────────────────────────────


def test_report_shapes_and_frozen_keys(report: PayloadAssessmentReport) -> None:
    assert report.payload_name == "camera"

    pointing = report.pointing
    assert isinstance(pointing, dict)
    assert set(pointing.keys()) == {
        "mean_rad",
        "rms_rad",
        "max_rad",
        "p95_rad",
        "compliant_fraction",
        "accuracy_pass",
        "stability_pass",
        "worst_rate_rms",
        "worst_drift",
    }
    assert pointing["max_rad"] >= pointing["rms_rad"] >= 0.0

    budgets = report.budgets
    assert isinstance(budgets, dict)
    assert len(budgets["per_wheel"]) == 3

    requirements = report.requirements
    assert isinstance(requirements, dict)
    verdicts = requirements["verdicts"]
    assert len(verdicts) > 0
    assert verdicts[0]["name"] == "pointing_accuracy"
    assert isinstance(report.all_pass, bool)

    # Metrics not selected stay None (agility, access).
    assert report.agility is None
    assert report.access is None
    assert report.efficiency is None
    assert report.lost_duration_s is None
    assert report.geometric_windows is None


# ── 2. Determinism ───────────────────────────────────────────────────────────


def test_seeded_reports_are_exactly_equal(report: PayloadAssessmentReport) -> None:
    other = build_assessment().assess()
    assert report.to_dict() == other.to_dict()


# ── 3. Access tier ───────────────────────────────────────────────────────────


def test_access_tier_arrays_and_efficiency_bounds() -> None:
    result = (
        build_assessment()
        .access(
            target={"type": "fixed", "state": [6378.0, 0.0, 0.0, 0.0, 0.0, 0.0]},
            sample_step_s=2.0,
        )
        .assess()
    )
    geometric = result.geometric_windows
    assert isinstance(geometric, np.ndarray)
    assert geometric.ndim == 2 and geometric.shape[1] == 3
    achieved = result.achieved_windows
    assert isinstance(achieved, np.ndarray) and achieved.shape[1] == 3
    # Achieved access can never exceed the geometric (ideal-pointing) total.
    assert achieved[:, 2].sum() <= geometric[:, 2].sum() + 1e-9
    efficiency = result.efficiency
    assert efficiency is None or (0.0 <= efficiency <= 1.0 + 1e-12)
    assert result.lost_duration_s is not None and result.lost_duration_s >= -1e-12


# ── 4. compare_reports ───────────────────────────────────────────────────────


def test_compare_reports_rows_sorted_with_frozen_keys(
    report: PayloadAssessmentReport,
) -> None:
    soft = build_assessment(kp=[0.5 * k for k in KP]).assess()
    rows = compare_reports({"b-soft": soft, "a-nominal": report})
    assert [row["label"] for row in rows] == ["a-nominal", "b-soft"]
    frozen_keys = {
        "label",
        "pointing_rms_rad",
        "pointing_max_rad",
        "accuracy_pass",
        "all_pass",
        "efficiency",
        "lost_duration_s",
        "geometric_count",
        "achieved_count",
    }
    for row in rows:
        assert set(row.keys()) == frozen_keys
        assert row["pointing_rms_rad"] is not None
        # No access metric selected: the access columns stay None.
        assert row["efficiency"] is None
        assert row["geometric_count"] is None

    # Iterable-of-pairs input is equivalent to the mapping form.
    pair_rows = compare_reports([("b-soft", soft), ("a-nominal", report)])
    assert pair_rows == rows


@pytest.mark.parametrize("field", ["geometric", "achieved"])
def test_compare_reports_defaults_only_missing_or_none_access_sequences(
    field: str,
) -> None:
    missing = compare_reports({"missing": {"access": {}}})[0]
    explicit_none = compare_reports({"none": {"access": {field: None}}})[0]
    explicit_empty = compare_reports({"empty": {"access": {field: []}}})[0]

    assert missing[f"{field}_count"] == 0
    assert explicit_none[f"{field}_count"] == 0
    assert explicit_empty[f"{field}_count"] == 0


@pytest.mark.parametrize("field", ["geometric", "achieved"])
@pytest.mark.parametrize("malformed", [0, False, ""])
def test_compare_reports_rejects_present_falsy_non_sequences(
    field: str,
    malformed: object,
) -> None:
    with pytest.raises(TypeError, match=rf"access\.{field} must be a sequence"):
        compare_reports({"bad": {"access": {field: malformed}}})


# ── 5. Error surfacing ───────────────────────────────────────────────────────


def test_pointing_requirement_without_boresight_raises_value_error() -> None:
    payload = Payload("camera", pointing=PointingRequirement(accuracy_rad=0.05))
    assessment = base_assessment().payload(payload).pointing()
    with pytest.raises(ValueError, match=r"/spec/(metrics|payload)"):
        assessment.assess()


def test_unknown_spec_key_rejected_by_deny_unknown_fields() -> None:
    spec = build_assessment().to_spec_dict()
    polluted_payload = dict(spec["payload"])
    polluted_payload["not_a_field"] = 1
    bad = base_assessment().payload(polluted_payload).pointing().budgets()
    with pytest.raises(ValueError, match="unknown field"):
        bad.assess()


def test_missing_blocks_raise_value_error_naming_them() -> None:
    with pytest.raises(ValueError, match="adcs_component, payload"):
        PayloadAssessment().spacecraft(
            mass_kg=500.0, area_m2=10.0, cd=2.2, cr=1.2, attitude=_attitude()
        ).initial_state(
            q0_bi=[1.0, 0.0, 0.0, 0.0], omega0_b_rad_s=[0.01, -0.005, 0.02]
        ).dynamics(dict(_DYNAMICS)).to_spec_dict()
    with pytest.raises(ValueError, match="payload"):
        base_assessment().to_spec_dict()


def test_simulate_block_mirrors_the_unified_simulation_contract() -> None:
    spec = build_assessment().to_spec_dict()
    assert set(spec) == {"simulate", "payload", "metrics"}
    simulate = spec["simulate"]
    assert set(simulate) >= {"spacecraft", "initial_state", "dynamics", "adcs"}
    # Truth is a lane property on dynamics; the ADCS component is FSW-only.
    assert set(simulate["adcs"]) == {"environment", "fsw", "run"}
    assert simulate["adcs"]["run"]["tick_count"] == TICK_COUNT
    assert "t_start_s" not in simulate["adcs"]["run"]
    assert simulate["dynamics"]["model"]["type"] == "reference_orbit"


def test_legacy_assessment_simulation_surface_is_absent() -> None:
    assert not hasattr(PayloadAssessment, "simulation")
    assert not hasattr(PayloadAssessment, "run")
