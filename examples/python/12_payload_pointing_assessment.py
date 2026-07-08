"""Payload Pointing Assessment — pointing, budgets, and achieved access.

Demonstrates:
  - Building the example-11-style LVLH-hold ADCS component configuration
  - Declaring a payload (boresight, circular FOV, pointing requirement)
  - Assessing payload performance: pointing statistics, requirement
    verdicts with margins, wheel budgets, and three-tier achieved access
    (geometric / achieved / within-budget) against a Kepler target
  - Comparing controller tunings with compare_reports

No SPICE initialization is needed: the truth orbit and the access target
are analytic Kepler references (assess-payload is SPICE-free by
construction). The component configuration is seeded and deterministic; the
assertions at the bottom make this example double as a smoke test (nonzero
exit on failure).

FROZEN conventions: scalar-first Hamilton quaternion [qw, qx, qy, qz],
body-to-inertial; SI rotational units (rad, rad/s, N*m, N*m*s); the access
epoch axis is simulation time in seconds.
"""

import math

import numpy as np

from leibniz.api import AdcsComponentSpec
from leibniz.api.adcs import (
    AttitudeSubsystem,
    LvlhHold,
    MassProperties,
    Pd,
    PerfectNav,
    ReactionWheel,
    TimelineEntry,
)
from leibniz.api.analysis.adcs import (
    CircularFov,
    KeplerTarget,
    Payload,
    PayloadAssessment,
    PointingRequirement,
    compare_reports,
)

# ---------------------------------------------------------------------------
# 1. ADCS component: LEO LVLH hold with a 3-wheel cluster (example 11)
# ---------------------------------------------------------------------------
MU = 398600.4418          # km^3/s^2
KP = [0.02, 0.02, 0.016]  # N*m per rad
KD = [0.4, 0.4, 0.32]     # N*m*s per rad

attitude = AttitudeSubsystem(
    mass_properties=MassProperties(
        inertia_b_kg_m2=[[10.0, 0.0, 0.0], [0.0, 10.0, 0.0], [0.0, 0.0, 8.0]],
    ),
    reaction_wheels=[
        ReactionWheel("rw-x", [1.0, 0.0, 0.0], max_torque_nm=0.2,
                      max_momentum_nms=50.0, rotor_inertia_kg_m2=0.05),
        ReactionWheel("rw-y", [0.0, 1.0, 0.0], max_torque_nm=0.2,
                      max_momentum_nms=50.0, rotor_inertia_kg_m2=0.05),
        ReactionWheel("rw-z", [0.0, 0.0, 1.0], max_torque_nm=0.2,
                      max_momentum_nms=50.0, rotor_inertia_kg_m2=0.05),
    ],
)


# Truth is a LANE property under the K3 contract: the attitude-only reference
# orbit and the gravity-gradient torque ride the lane dynamics mapping, and the
# spacecraft hardware / initial attitude are declared on the PayloadAssessment
# builder directly. The ADCS component itself carries FSW + run options only.
DYNAMICS = {
    "type": "reference_orbit",
    "orbit": {
        "type": "kepler",
        "mu_km3_s2": MU,
        "r0_km": [7000.0, 0.0, 0.0],
        "v0_km_s": [0.0, 7.546053, 0.0],
    },
    "torques": [{"type": "gravity_gradient", "mu_km3_s2": MU}],
}


def build_sim(kp) -> AdcsComponentSpec:
    return (
        AdcsComponentSpec()
        .fsw(
            control_dt_s=1.0,
            estimator=PerfectNav(),
            guidance=[TimelineEntry(0.0, LvlhHold())],
            controller=Pd(kp_nm_per_rad=kp, kd_nms_per_rad=KD),
        )
        .run_options(tick_count=400, seed=42)
    )


# ---------------------------------------------------------------------------
# 2. Payload: camera along body +x with a circular FOV and a pointing
#    requirement. Under the frozen LVLH-hold convention body +x tracks the
#    outward radial (R_hat of the RSW triad), so the boresight watches the
#    sky directly above the spacecraft.
# ---------------------------------------------------------------------------
payload = Payload(
    "radial-camera",
    boresight_b=[1.0, 0.0, 0.0],
    fov=CircularFov(half_angle_rad=0.35),
    pointing=PointingRequirement(
        accuracy_rad=0.02,
        stability={"window_s": 60.0, "max_rate_rms_rad_s": 0.005},
    ),
)

# Access target: a co-planar circular Kepler orbit 100 km ABOVE the
# observer. It starts exactly on the boresight (directly overhead) and
# drifts out of the FOV as the orbital periods diverge — producing a finite
# geometric access window against which the flown attitude and the
# budget-shrunk FOV are scored. (A lower-orbit target is never visible to a
# radial boresight: every point inside the observer's orbit sphere sits
# below the local horizon plane.)
R_TARGET_KM = 7100.0
target = KeplerTarget(
    mu_km3_s2=MU,
    r0_km=[R_TARGET_KM, 0.0, 0.0],
    v0_km_s=[0.0, math.sqrt(MU / R_TARGET_KM), 0.0],
)


def assess(kp):
    return (
        PayloadAssessment()
        .spacecraft(mass_kg=500.0, area_m2=10.0, cd=2.2, cr=1.2, attitude=attitude)
        .initial_state(q0_bi=[1.0, 0.0, 0.0, 0.0],
                       omega0_b_rad_s=[0.002, -0.001, 0.003])
        .dynamics(DYNAMICS)
        .adcs_component(build_sim(kp))
        .payload(payload)
        .pointing()
        .budgets(power={"efficiency": 0.85, "idle_w": 1.0})
        .access(target, sample_step_s=5.0)
        .assess()
    )


report = assess(KP)

# ---------------------------------------------------------------------------
# 3. Pointing statistics and requirement verdicts
# ---------------------------------------------------------------------------
pointing = report.pointing
print("--- pointing (rad) ---")
print(f"  mean : {pointing['mean_rad']:.6e}")
print(f"  rms  : {pointing['rms_rad']:.6e}")
print(f"  p95  : {pointing['p95_rad']:.6e}")
print(f"  max  : {pointing['max_rad']:.6e}")

print("\n--- requirement verdicts ---")
for verdict in report.requirements["verdicts"]:
    margin = "n/a" if verdict["margin"] is None else f"{verdict['margin']:+.6e}"
    status = "PASS" if verdict["pass"] else "FAIL"
    print(f"  {verdict['name']:<24} required {verdict['required']:.3e}  "
          f"margin {margin}  [{status}]")
print(f"  all_pass: {report.all_pass}")

# ---------------------------------------------------------------------------
# 4. Three-tier achieved access: geometric / achieved / within-budget
# ---------------------------------------------------------------------------
geometric = report.geometric_windows
achieved = report.achieved_windows
within_budget = report.within_budget_windows

geometric_total_s = float(geometric[:, 2].sum())
achieved_total_s = float(achieved[:, 2].sum())

print("\n--- achieved access (simulation seconds) ---")
print(f"  geometric     : {geometric.shape[0]} window(s), {geometric_total_s:.1f} s")
print(f"  achieved      : {achieved.shape[0]} window(s), {achieved_total_s:.1f} s")
if within_budget is None:
    print("  within_budget : n/a (no pointing requirement declared)")
else:
    print(f"  within_budget : {within_budget.shape[0]} window(s), "
          f"{float(within_budget[:, 2].sum()):.1f} s")
efficiency = report.efficiency
print(f"  efficiency    : "
      f"{'n/a (no geometric access)' if efficiency is None else f'{efficiency:.4f}'}")
print(f"  lost to pointing: {report.lost_duration_s:.1f} s")

# ---------------------------------------------------------------------------
# 5. Controller-gain comparison via compare_reports
# ---------------------------------------------------------------------------
soft_report = assess([0.5 * kp for kp in KP])
rows = compare_reports({"kp x 1.0": report, "kp x 0.5": soft_report})

print("\n--- controller-gain comparison ---")
for row in rows:
    eff = "n/a" if row["efficiency"] is None else f"{row['efficiency']:.4f}"
    print(f"  {row['label']:<9} rms {row['pointing_rms_rad']:.4e} rad  "
          f"max {row['pointing_max_rad']:.4e} rad  "
          f"accuracy_pass {row['accuracy_pass']}  all_pass {row['all_pass']}  "
          f"efficiency {eff}  windows g/a "
          f"{row['geometric_count']}/{row['achieved_count']}")

# ---------------------------------------------------------------------------
# 6. Smoke-test assertions (nonzero exit on failure)
# ---------------------------------------------------------------------------
assert report.all_pass is not None, "a pointing requirement was declared"
assert achieved_total_s <= geometric_total_s + 1e-9, \
    "achieved access can never exceed the geometric (ideal-pointing) total"
assert efficiency is None or 0.0 <= efficiency <= 1.0 + 1e-12, \
    "efficiency is a duration ratio"
assert pointing["max_rad"] >= pointing["rms_rad"], "max bounds the RMS"
print("\nAll payload-assessment invariants hold")
