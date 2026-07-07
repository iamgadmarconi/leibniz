"""ADCS detumble gain sweep - native PD controller tuning.

Demonstrates:
  - A tumbling rigid body with a non-spherical inertia tensor
  - Comparing soft, nominal, aggressive, and coupled PD gain cases
  - Native reaction-wheel allocation/actuation with finite torque and
    momentum limits
  - Running each case through the unified Simulation.run surface

No SPICE initialization is needed: the truth attitude is propagated against
an analytic Kepler reference orbit.

FROZEN conventions: scalar-first Hamilton quaternion [qw, qx, qy, qz],
body-to-inertial; SI rotational units (rad, rad/s, N*m, N*m*s).
"""

import math
from dataclasses import dataclass

import matplotlib.pyplot as plt
import numpy as np

from leibniz.api import Spacecraft, SpacecraftState
from leibniz.api.adcs import (
    AdcsComponentSpec,
    AttitudeSubsystem,
    InertialHold,
    MassProperties,
    Pd,
    PerfectNav,
    ReactionWheel,
    TimelineEntry,
)

from _adcs_example_common import adcs_result, run_adcs_component

# ---------------------------------------------------------------------------
# 1. Shared simulation setup
# ---------------------------------------------------------------------------

MU = 398600.4418          # km^3/s^2
ORBIT_RADIUS_KM = 7000.0
CONTROL_DT_S = 1.0
TICK_COUNT = 900
SEED = 1501
SETTLING_THRESHOLD_DEG_S = 0.10

INERTIA_B_KG_M2 = [
    [12.0, 0.4, -0.1],
    [0.4, 10.5, 0.2],
    [-0.1, 0.2, 8.0],
]
Q0_BI = [1.0, 0.0, 0.0, 0.0]
OMEGA0_B_RAD_S = np.radians([3.0, -2.0, 2.5]).tolist()
WHEEL_MOMENTA0_NMS = [0.0, 0.0, 0.0]


@dataclass
class GainCase:
    label: str
    color: str
    kp_nm_per_rad: list[float]
    kd_nms_per_rad: list[float]


@dataclass
class CaseResult:
    label: str
    color: str
    result: object
    rate_norm_deg_s: np.ndarray
    final_rate_deg_s: float
    settling_time_s: float | None
    peak_achieved_torque_nm: float | None
    peak_wheel_momentum_rss_nms: float | None
    effort_label: str
    effort_values: np.ndarray | None


GAIN_CASES = [
    GainCase(
        "soft diagonal",
        "tab:blue",
        [0.008, 0.008, 0.006],
        [0.060, 0.052, 0.044],
    ),
    GainCase(
        "nominal diagonal",
        "tab:green",
        [0.020, 0.020, 0.016],
        [0.140, 0.125, 0.105],
    ),
    GainCase(
        "aggressive diagonal",
        "tab:red",
        [0.050, 0.045, 0.036],
        [0.320, 0.285, 0.240],
    ),
    GainCase(
        "axis-balanced",
        "tab:purple",
        [0.024, 0.021, 0.014],
        [0.180, 0.150, 0.090],
    ),
]


SPEED_KM_S = math.sqrt(MU / ORBIT_RADIUS_KM)

# Truth is a LANE property: the attitude-only reference orbit and the
# gravity-gradient torque ride the lane dynamics mapping; every candidate
# controller flies against this identical lane truth.
DYNAMICS = {
    "type": "reference_orbit",
    "orbit": {
        "type": "kepler",
        "mu_km3_s2": MU,
        "r0_km": [ORBIT_RADIUS_KM, 0.0, 0.0],
        "v0_km_s": [0.0, SPEED_KM_S, 0.0],
    },
    "torques": [{"type": "gravity_gradient", "mu_km3_s2": MU}],
}


def make_attitude_subsystem():
    return AttitudeSubsystem(
        mass_properties=MassProperties(inertia_b_kg_m2=INERTIA_B_KG_M2),
        reaction_wheels=[
            ReactionWheel("rw-x", [1.0, 0.0, 0.0], max_torque_nm=0.008,
                          max_momentum_nms=1.4, rotor_inertia_kg_m2=0.035),
            ReactionWheel("rw-y", [0.0, 1.0, 0.0], max_torque_nm=0.008,
                          max_momentum_nms=1.4, rotor_inertia_kg_m2=0.035),
            ReactionWheel("rw-z", [0.0, 0.0, 1.0], max_torque_nm=0.006,
                          max_momentum_nms=1.1, rotor_inertia_kg_m2=0.030),
        ],
    )


def build_spacecraft() -> Spacecraft:
    return Spacecraft(
        "sat",
        mass_kg=180.0,
        area_m2=2.5,
        cd=2.2,
        cr=1.2,
        attitude=make_attitude_subsystem(),
    )


def build_state() -> SpacecraftState:
    return SpacecraftState.rigid_body(
        q_bi=Q0_BI,
        omega_b_rad_s=OMEGA0_B_RAD_S,
        frame="J2000",
        epoch=0.0,
        wheel_momenta_nms=WHEEL_MOMENTA0_NMS,
    )


def build_simulation(controller) -> AdcsComponentSpec:
    return (
        AdcsComponentSpec()
        .fsw(
            control_dt_s=CONTROL_DT_S,
            estimator=PerfectNav(),
            guidance=[TimelineEntry(0.0, InertialHold(Q0_BI))],
            controller=controller,
        )
        .run_options(tick_count=TICK_COUNT, seed=SEED)
    )


# ---------------------------------------------------------------------------
# 2. Telemetry helpers and metrics
# ---------------------------------------------------------------------------


def norm_or_none(values):
    if values is None or values.size == 0:
        return None
    return np.linalg.norm(values, axis=1)


def aligned_time_min(times_s, values):
    count = min(len(times_s), len(values))
    return times_s[:count] / 60.0, values[:count]


def settling_time(times_s, rate_norm_deg_s, threshold_deg_s):
    settled = np.flatnonzero(rate_norm_deg_s <= threshold_deg_s)
    if settled.size == 0:
        return None
    return float(times_s[int(settled[0])])


def peak_or_none(values):
    if values is None or values.size == 0:
        return None
    return float(np.max(values))


def effort_series(result):
    achieved = norm_or_none(result.torque_achieved)
    if achieved is not None:
        return "achieved torque norm (mN*m)", 1000.0 * achieved

    wheel_torque = norm_or_none(result.wheel_torque)
    if wheel_torque is not None:
        return "wheel torque RSS (mN*m)", 1000.0 * wheel_torque

    wheel_momentum = norm_or_none(result.wheel_momentum)
    if wheel_momentum is not None:
        return "wheel momentum RSS (N*m*s)", wheel_momentum

    return "actuator effort unavailable", None


def summarize_case(case, result):
    rate_norm_deg_s = np.degrees(np.linalg.norm(result.omega_true, axis=1))
    torque_norm = norm_or_none(result.torque_achieved)
    wheel_momentum_rss = norm_or_none(result.wheel_momentum)
    effort_label, effort_values = effort_series(result)

    return CaseResult(
        label=case.label,
        color=case.color,
        result=result,
        rate_norm_deg_s=rate_norm_deg_s,
        final_rate_deg_s=float(rate_norm_deg_s[-1]),
        settling_time_s=settling_time(
            result.times_s,
            rate_norm_deg_s,
            SETTLING_THRESHOLD_DEG_S,
        ),
        peak_achieved_torque_nm=peak_or_none(torque_norm),
        peak_wheel_momentum_rss_nms=peak_or_none(wheel_momentum_rss),
        effort_label=effort_label,
        effort_values=effort_values,
    )


def format_optional(value, fmt):
    return "n/a" if value is None else format(value, fmt)


# ---------------------------------------------------------------------------
# 3. Sweep: same initial state and hardware, different K matrices
# ---------------------------------------------------------------------------

case_results = []
for gain_case in GAIN_CASES:
    controller = Pd(
        kp_nm_per_rad=gain_case.kp_nm_per_rad,
        kd_nms_per_rad=gain_case.kd_nms_per_rad,
    )
    # Fresh spacecraft/state per candidate so no lane state leaks between runs.
    sim_result = adcs_result(
        run_adcs_component(
            build_simulation(controller),
            spacecraft=build_spacecraft(),
            state=build_state(),
            dynamics=DYNAMICS,
        )
    )
    case_results.append(summarize_case(gain_case, sim_result))

print("=== ADCS detumble gain sweep: native PD controller ===\n")
print(f"Settling threshold: {SETTLING_THRESHOLD_DEG_S:.3f} deg/s\n")
print(
    "{:<20} {:>16} {:>15} {:>19} {:>24}".format(
        "case",
        "final deg/s",
        "settle s",
        "peak torque N*m",
        "peak wheel h RSS N*m*s",
    )
)
print("-" * 101)
for case_result in case_results:
    settle_label = (
        "not reached"
        if case_result.settling_time_s is None
        else f"{case_result.settling_time_s:.0f}"
    )
    print(
        "{:<20} {:>16.5f} {:>15} {:>19} {:>24}".format(
            case_result.label,
            case_result.final_rate_deg_s,
            settle_label,
            format_optional(case_result.peak_achieved_torque_nm, ".6e"),
            format_optional(case_result.peak_wheel_momentum_rss_nms, ".6f"),
        )
    )


# ---------------------------------------------------------------------------
# 4. Plots: rate damping, representative components, effort, summary bars
# ---------------------------------------------------------------------------

representative = next(
    item for item in case_results if item.label == "nominal diagonal"
)

fig, axes = plt.subplots(2, 2, figsize=(13, 9))
fig.suptitle("Reaction-Wheel Detumble Gain Sweep", fontsize=14)

for case_result in case_results:
    times_min, rates = aligned_time_min(
        case_result.result.times_s,
        case_result.rate_norm_deg_s,
    )
    axes[0, 0].plot(times_min, rates, color=case_result.color,
                    label=case_result.label)
axes[0, 0].axhline(SETTLING_THRESHOLD_DEG_S, color="k", ls="--", lw=1.0,
                   label=f"{SETTLING_THRESHOLD_DEG_S:.2f} deg/s threshold")
axes[0, 0].set_title("Body-Rate Norm")
axes[0, 0].set_ylabel("|omega| (deg/s)")
axes[0, 0].grid(True, alpha=0.3)
axes[0, 0].legend()

rep_times_min = representative.result.times_s / 60.0
rep_rates_deg_s = np.degrees(representative.result.omega_true)
axes[0, 1].plot(rep_times_min, rep_rates_deg_s[:, 0], label="omega_x")
axes[0, 1].plot(rep_times_min, rep_rates_deg_s[:, 1], label="omega_y")
axes[0, 1].plot(rep_times_min, rep_rates_deg_s[:, 2], label="omega_z")
axes[0, 1].set_title("Nominal Diagonal Body-Rate Components")
axes[0, 1].set_ylabel("Body rate (deg/s)")
axes[0, 1].grid(True, alpha=0.3)
axes[0, 1].legend()

effort_label = "actuator effort"
for case_result in case_results:
    if case_result.effort_values is None:
        continue
    effort_label = case_result.effort_label
    times_min, effort_values = aligned_time_min(
        case_result.result.times_s,
        case_result.effort_values,
    )
    axes[1, 0].plot(times_min, effort_values, color=case_result.color,
                    label=case_result.label)
axes[1, 0].set_title("Native Actuator Effort")
axes[1, 0].set_xlabel("Time (min)")
axes[1, 0].set_ylabel(effort_label)
axes[1, 0].grid(True, alpha=0.3)
axes[1, 0].legend()

bar_labels = [item.label.replace(" ", "\n") for item in case_results]
bar_values = [item.final_rate_deg_s for item in case_results]
bar_colors = [item.color for item in case_results]
axes[1, 1].bar(bar_labels, bar_values, color=bar_colors, alpha=0.85)
axes[1, 1].axhline(SETTLING_THRESHOLD_DEG_S, color="k", ls="--", lw=1.0)
axes[1, 1].set_title("Final Rate Summary")
axes[1, 1].set_ylabel("Final |omega| (deg/s)")
axes[1, 1].grid(True, axis="y", alpha=0.3)

for axis in axes[1, :]:
    axis.set_xlabel("Time (min)" if axis is axes[1, 0] else "Gain case")

fig.tight_layout()
plt.show()
