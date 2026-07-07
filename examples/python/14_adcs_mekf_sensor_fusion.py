"""ADCS MEKF Sensor Fusion — noisy navigation in closed-loop pointing.

Demonstrates:
  - A closed-loop reaction-wheel ADCS component with analytic Kepler truth
  - Noisy gyro + star-tracker measurements feeding the MEKF estimator
  - PD control driven by estimated attitude/rate rather than perfect truth
  - Navigation-quality telemetry: attitude-error states, covariance, NEES,
    and gyro-bias estimates

No SPICE initialization is needed: the truth orbit is an analytic Kepler
reference and every sensor model used here is analytic.

FROZEN conventions: scalar-first Hamilton quaternion [qw, qx, qy, qz],
body-to-inertial; SI rotational units (rad, rad/s, N*m, N*m*s).
"""

import math

import matplotlib.pyplot as plt
import numpy as np

from leibniz.api import Spacecraft, SpacecraftState
from leibniz.api.adcs import (
    AdcsComponentSpec,
    AttitudeSubsystem,
    Gyro,
    LvlhHold,
    MassProperties,
    Mekf,
    Pd,
    ReactionWheel,
    StarTracker,
    TimelineEntry,
)

from _adcs_example_common import adcs_result, run_adcs_component

# ---------------------------------------------------------------------------
# 1. Helpers: scalar-first Hamilton quaternion utilities for local metrics
# ---------------------------------------------------------------------------


def quat_normalize(q):
    q = np.asarray(q, dtype=float)
    return q / np.linalg.norm(q)


def quat_from_axis_angle(axis, angle_rad):
    axis = np.asarray(axis, dtype=float)
    axis = axis / np.linalg.norm(axis)
    half = 0.5 * angle_rad
    return quat_normalize(
        [math.cos(half), *(math.sin(half) * axis)]
    )


def quat_conj(q):
    q = np.asarray(q, dtype=float)
    return np.array([q[0], -q[1], -q[2], -q[3]])


def quat_mul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return np.array(
        [
            aw * bw - ax * bx - ay * by - az * bz,
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
        ]
    )


def quat_error_rotvec(q_est, q_true):
    """Rotation vector for estimate-vs-truth attitude error."""
    dq = quat_normalize(quat_mul(quat_conj(q_true), q_est))
    if dq[0] < 0.0:
        dq = -dq
    vec_norm = float(np.linalg.norm(dq[1:]))
    if vec_norm < 1.0e-15:
        return np.zeros(3)
    angle = 2.0 * math.atan2(vec_norm, float(dq[0]))
    return angle * dq[1:] / vec_norm


def first_available(value, fallback):
    return fallback if value is None else value


# ---------------------------------------------------------------------------
# 2. Attitude hardware: wheels plus noisy gyro and star tracker
# ---------------------------------------------------------------------------

MU = 398600.4418          # km^3/s^2
CONTROL_DT_S = 1.0
TICK_COUNT = 900
SEED = 1407
KP = [0.028, 0.026, 0.020]  # N*m per rad
KD = [0.55, 0.52, 0.42]     # N*m*s per rad

Q0_TRUE_BI = quat_from_axis_angle([0.2, -1.0, 0.4], math.radians(7.0)).tolist()
Q0_EST_BI = quat_from_axis_angle([0.0, -1.0, 0.0], math.radians(2.0)).tolist()

attitude = AttitudeSubsystem(
    mass_properties=MassProperties(
        inertia_b_kg_m2=[[11.0, 0.2, 0.0], [0.2, 10.0, 0.1], [0.0, 0.1, 8.5]],
    ),
    reaction_wheels=[
        ReactionWheel("rw-x", [1.0, 0.0, 0.0], max_torque_nm=0.18,
                      max_momentum_nms=35.0, rotor_inertia_kg_m2=0.04),
        ReactionWheel("rw-y", [0.0, 1.0, 0.0], max_torque_nm=0.18,
                      max_momentum_nms=35.0, rotor_inertia_kg_m2=0.04),
        ReactionWheel("rw-z", [0.0, 0.0, 1.0], max_torque_nm=0.16,
                      max_momentum_nms=30.0, rotor_inertia_kg_m2=0.04),
    ],
    gyros=[
        Gyro(
            "gyro",
            sample_rate_hz=20.0,
            arw_rad_per_sqrt_s=1.0e-4,
            rrw_rad_per_s_per_sqrt_s=1.0e-6,
            initial_bias_sigma_rad_s=2.0e-4,
        ),
    ],
    star_trackers=[
        # One absolute-attitude update per control tick; exclusion angles are
        # disabled so the example focuses on estimator behavior, not dropouts.
        StarTracker(
            "st",
            sample_rate_hz=1.0 / CONTROL_DT_S,
            q_bs=[1.0, 0.0, 0.0, 0.0],
            sigma_cross_rad=8.0e-5,
            sigma_roll_rad=2.5e-4,
            sun_exclusion_rad=0.0,
            earth_exclusion_rad=0.0,
            max_rate_rad_s=0.5,
        ),
    ],
)

# ---------------------------------------------------------------------------
# 3. Closed-loop simulation: LVLH hold with MEKF-estimated navigation
# ---------------------------------------------------------------------------

# Truth is a LANE property: the spacecraft hardware and the seeded initial
# rigid-body state (including the non-zero starting wheel momenta) live on the
# parent object, and the attitude-only truth orbit + gravity-gradient torque
# ride the lane dynamics mapping.
spacecraft = Spacecraft(
    "sat", mass_kg=520.0, area_m2=11.0, cd=2.2, cr=1.2, attitude=attitude
)
state = SpacecraftState.rigid_body(
    q_bi=Q0_TRUE_BI,
    omega_b_rad_s=[0.006, -0.004, 0.010],
    frame="J2000",
    epoch=0.0,
    wheel_momenta_nms=[0.4, -0.2, 0.1],
)
dynamics = {
    "type": "reference_orbit",
    "orbit": {
        "type": "kepler",
        "mu_km3_s2": MU,
        "r0_km": [7000.0, 0.0, 0.0],
        "v0_km_s": [0.0, 7.546053, 0.0],
    },
    "torques": [{"type": "gravity_gradient", "mu_km3_s2": MU}],
}

sim = (
    AdcsComponentSpec()
    .fsw(
        control_dt_s=CONTROL_DT_S,
        estimator=Mekf(
            sigma_v_rad_per_sqrt_s=1.0e-4,
            sigma_u_rad_per_s_per_sqrt_s=1.0e-6,
            sigma_att0_rad=math.radians(3.0),
            sigma_bias0_rad_s=3.0e-4,
            q0_bi=Q0_EST_BI,
            gate_chi2=25.0,
        ),
        guidance=[TimelineEntry(0.0, LvlhHold())],
        controller=Pd(kp_nm_per_rad=KP, kd_nms_per_rad=KD),
    )
    .run_options(tick_count=TICK_COUNT, seed=SEED)
)

result = adcs_result(
    run_adcs_component(sim, spacecraft=spacecraft, state=state, dynamics=dynamics)
)

# ---------------------------------------------------------------------------
# 4. Navigation and pointing summary metrics
# ---------------------------------------------------------------------------

nav_times_s = result.nav_times_s
attitude_err = first_available(result.attitude_err, np.empty((0, 3)))
if attitude_err.size == 0 and len(result.q_est) > 0:
    truth_indices = np.searchsorted(result.times_s, nav_times_s)
    truth_indices = np.clip(truth_indices, 0, len(result.q_true) - 1)
    attitude_err = np.array(
        [
            quat_error_rotvec(q_est, result.q_true[index])
            for q_est, index in zip(result.q_est, truth_indices)
        ]
    )

attitude_err_norm = (
    np.linalg.norm(attitude_err, axis=1)
    if attitude_err.size
    else np.array([])
)
rms_est_error_deg = (
    math.degrees(float(np.sqrt(np.mean(attitude_err_norm ** 2))))
    if attitude_err_norm.size
    else float("nan")
)

final_pointing_error_deg = math.degrees(float(result.pointing_error_rad[-1]))
print(f"Final pointing error          : {final_pointing_error_deg:.6f} deg")
print(f"RMS attitude-estimation error : {rms_est_error_deg:.6f} deg")

if result.bias_est is None:
    print("Final gyro-bias estimate      : n/a")
else:
    final_bias = result.bias_est[-1]
    print("Final gyro-bias estimate      : "
          f"[{final_bias[0]:+.3e}, {final_bias[1]:+.3e}, {final_bias[2]:+.3e}] rad/s")

if result.nees is None:
    print("NEES summary                  : n/a")
else:
    finite_nees = result.nees[np.isfinite(result.nees)]
    print("NEES summary                  : "
          f"mean {np.mean(finite_nees):.3f}, p95 {np.percentile(finite_nees, 95):.3f}")

if result.wheel_momentum is not None:
    peak_h = float(np.max(np.linalg.norm(result.wheel_momentum, axis=1)))
    print(f"Peak wheel-momentum RSS       : {peak_h:.6f} N*m*s")

print(f"Mode transitions              : {result.mode_transitions}")
print(f"Sensor dropouts               : {result.dropouts}")

# ---------------------------------------------------------------------------
# 5. Plot: closed-loop pointing, estimation error, covariance/NEES
# ---------------------------------------------------------------------------

fig, axes = plt.subplots(3, 1, figsize=(12, 9), sharex=False)
fig.suptitle("ADCS MEKF Sensor Fusion with Noisy Gyro + Star Tracker", fontsize=14)

axes[0].plot(result.times_s / 60.0, np.degrees(result.pointing_error_rad), lw=1.5)
axes[0].set_ylabel("Pointing error (deg)")
axes[0].grid(True, alpha=0.3)

if attitude_err.size:
    axes[1].plot(nav_times_s / 60.0, np.degrees(attitude_err[:, 0]), label="x")
    axes[1].plot(nav_times_s / 60.0, np.degrees(attitude_err[:, 1]), label="y")
    axes[1].plot(nav_times_s / 60.0, np.degrees(attitude_err[:, 2]), label="z")
    axes[1].plot(nav_times_s / 60.0, np.degrees(attitude_err_norm),
                 "k--", lw=1.2, label="norm")
    axes[1].legend(loc="upper right", ncol=4)
else:
    axes[1].text(0.5, 0.5, "attitude_err telemetry unavailable",
                 ha="center", va="center", transform=axes[1].transAxes)
axes[1].set_ylabel("Estimation error (deg)")
axes[1].grid(True, alpha=0.3)

if result.cov_diag is not None:
    sigma_att_deg = np.degrees(np.sqrt(np.maximum(result.cov_diag[:, :3], 0.0)))
    axes[2].plot(nav_times_s / 60.0, sigma_att_deg[:, 0], label="1-sigma x")
    axes[2].plot(nav_times_s / 60.0, sigma_att_deg[:, 1], label="1-sigma y")
    axes[2].plot(nav_times_s / 60.0, sigma_att_deg[:, 2], label="1-sigma z")
    axes[2].set_ylabel("Covariance 1-sigma (deg)")
    if result.nees is not None:
        ax_nees = axes[2].twinx()
        ax_nees.plot(nav_times_s / 60.0, result.nees, "k:", lw=1.0, label="NEES")
        ax_nees.set_ylabel("NEES")
else:
    axes[2].text(0.5, 0.5, "covariance telemetry unavailable",
                 ha="center", va="center", transform=axes[2].transAxes)
    axes[2].set_ylabel("Covariance / NEES")
axes[2].set_xlabel("Time (min)")
axes[2].grid(True, alpha=0.3)
axes[2].legend(loc="upper right")

fig.tight_layout()
plt.show()
