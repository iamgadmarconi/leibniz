"""Coupled Orbit + Attitude ADCS - combined astrodynamics and attitude truth.

Demonstrates:
  - Running the coupled truth mode (.truth_coupled): a two-body
    translational base wrapped by the rigid-body decorator, so position,
    velocity, attitude, rates, and wheel momenta propagate together in
    one native simulation
  - Gravity-gradient torque driven by the live coupled orbit position
  - LVLH-hold guidance with a PD controller tracking the local orbital
    frame over a full orbit
  - Reconstructing the truth orbit analytically for plotting (the coupled
    base is pure two-body, so a Kepler propagation from r0/v0 reproduces
    it exactly) and cross-checking against final_state's leading r/v block
  - Validating the coupled path against the attitude-only truth mode
    (both see the same two-body orbit, so pointing histories must agree)

No SPICE initialization is needed: the truth dynamics are analytic
two-body + rigid-body and every model is analytic.

FROZEN conventions: scalar-first Hamilton quaternion [qw, qx, qy, qz],
body-to-inertial; translational km, km/s; SI rotational units (rad,
rad/s, N*m, N*m*s).
"""

import math

import matplotlib.pyplot as plt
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

from _adcs_example_common import run_adcs_component

# ---------------------------------------------------------------------------
# 1. Attitude hardware: inertia tensor and a 3-wheel orthogonal cluster
# ---------------------------------------------------------------------------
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

# ---------------------------------------------------------------------------
# 2. Scenario: circular LEO, LVLH hold under gravity-gradient torque
# ---------------------------------------------------------------------------
MU = 398600.4418                 # km^3/s^2
EARTH_RADIUS_KM = 6378.137
ORBIT_RADIUS_KM = 7000.0
INCLINATION_RAD = math.radians(51.6)

speed_km_s = math.sqrt(MU / ORBIT_RADIUS_KM)
R0_KM = [ORBIT_RADIUS_KM, 0.0, 0.0]
V0_KM_S = [
    0.0,
    speed_km_s * math.cos(INCLINATION_RAD),
    speed_km_s * math.sin(INCLINATION_RAD),
]

period_s = 2.0 * math.pi * math.sqrt(ORBIT_RADIUS_KM**3 / MU)
CONTROL_DT_S = 2.0
TICK_COUNT = int(math.ceil(period_s / CONTROL_DT_S))  # one full orbit

KP = [0.02, 0.02, 0.016]  # N*m per rad
KD = [0.4, 0.4, 0.32]     # N*m*s per rad


def build_sim(coupled: bool) -> AdcsComponentSpec:
    sim = (
        AdcsComponentSpec()
        .spacecraft(mass_kg=500.0, area_m2=10.0, cd=2.2, cr=1.2, attitude=attitude)
        .initial_state(q0_bi=[1.0, 0.0, 0.0, 0.0],
                       omega0_b_rad_s=[0.01, -0.005, 0.02])
        .torques([{"type": "gravity_gradient", "mu_km3_s2": MU}])
        .fsw(
            control_dt_s=CONTROL_DT_S,
            estimator=PerfectNav(),
            guidance=[TimelineEntry(0.0, LvlhHold())],
            controller=Pd(kp_nm_per_rad=KP, kd_nms_per_rad=KD),
        )
        .run_options(tick_count=TICK_COUNT, seed=42)
    )
    if coupled:
        return sim.truth_coupled(mu_km3_s2=MU, r0_km=R0_KM, v0_km_s=V0_KM_S)
    return sim.truth_attitude_only(mu_km3_s2=MU, r0_km=R0_KM, v0_km_s=V0_KM_S)


result = run_adcs_component(build_sim(coupled=True), num_points=TICK_COUNT + 1)

# ---------------------------------------------------------------------------
# 3. Orbit history: analytic Kepler reconstruction + final_state cross-check
#
# The telemetry channels carry the attitude story only (no per-sample
# position/velocity), but the coupled translational base is pure two-body,
# so the orbit is reconstructed exactly from r0/v0. The orbit here is
# circular, so the position rotates uniformly in the orbit plane at the
# mean motion. final_state's leading [r(3), v(3)] block (km, km/s)
# cross-checks the reconstruction.
# ---------------------------------------------------------------------------
r0 = np.asarray(R0_KM)
v0 = np.asarray(V0_KM_S)
e_r = r0 / np.linalg.norm(r0)
e_t = v0 / np.linalg.norm(v0)
mean_motion_rad_s = 2.0 * math.pi / period_s


def kepler_circular(t_s: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Exact two-body state history for the circular orbit (km, km/s)."""
    angle = mean_motion_rad_s * np.atleast_1d(t_s)[:, None]
    r = ORBIT_RADIUS_KM * (np.cos(angle) * e_r + np.sin(angle) * e_t)
    v = speed_km_s * (-np.sin(angle) * e_r + np.cos(angle) * e_t)
    return r, v


positions_km, _ = kepler_circular(result.times_s)

r_final_truth = result.final_state[:3]
v_final_truth = result.final_state[3:6]
r_final_kepler, v_final_kepler = kepler_circular(np.array([result.t_final_s]))
r_mismatch_km = float(np.linalg.norm(r_final_truth - r_final_kepler[0]))
v_mismatch_km_s = float(np.linalg.norm(v_final_truth - v_final_kepler[0]))

# ---------------------------------------------------------------------------
# 4. Validation: the attitude-only truth on the identical scenario must
#    agree (its reference orbit is the same analytic two-body Kepler orbit)
# ---------------------------------------------------------------------------
result_attitude_only = run_adcs_component(
    build_sim(coupled=False),
    num_points=TICK_COUNT + 1,
)

final_error_deg = math.degrees(result.pointing_error_rad[-1])
final_error_attitude_only_deg = math.degrees(
    result_attitude_only.pointing_error_rad[-1]
)
error_diff_deg = abs(final_error_deg - final_error_attitude_only_deg)
peak_momentum_nms = float(np.max(np.abs(result.wheel_momentum)))

print("--- Coupled orbit+attitude LVLH hold ---")
print(f"Orbit period            : {period_s:.1f} s ({period_s / 60.0:.1f} min)")
print(f"Simulated span          : {result.t_final_s:.1f} s "
      f"({TICK_COUNT} ticks @ {CONTROL_DT_S:.1f} s)")
print(f"Final pointing error    : {final_error_deg:.6f} deg")
print(f"Peak wheel momentum     : {peak_momentum_nms:.6f} N*m*s")
print("--- final_state vs analytic Kepler cross-check ---")
print(f"Position mismatch       : {r_mismatch_km:.6e} km")
print(f"Velocity mismatch       : {v_mismatch_km_s:.6e} km/s")
print("--- coupled vs attitude-only truth ---")
print(f"Attitude-only final err : {final_error_attitude_only_deg:.6f} deg")
print(f"Final-error difference  : {error_diff_deg:.6e} deg")

# ---------------------------------------------------------------------------
# 5. Plot: 3D orbit trajectory (reconstructed two-body) with Earth wireframe
# ---------------------------------------------------------------------------
fig = plt.figure(figsize=(10, 8))
ax = fig.add_subplot(111, projection="3d")

u = np.linspace(0, 2 * np.pi, 36)
v = np.linspace(0, np.pi, 18)
ax.plot_wireframe(
    EARTH_RADIUS_KM * np.outer(np.cos(u), np.sin(v)),
    EARTH_RADIUS_KM * np.outer(np.sin(u), np.sin(v)),
    EARTH_RADIUS_KM * np.outer(np.ones_like(u), np.cos(v)),
    color="steelblue", alpha=0.3, linewidth=0.5,
)
ax.plot(positions_km[:, 0], positions_km[:, 1], positions_km[:, 2],
        "crimson", lw=1.2, label="Coupled truth orbit")
ax.scatter(*positions_km[0], color="green", s=40, zorder=5, label="Start")
ax.set_xlabel("X (km)")
ax.set_ylabel("Y (km)")
ax.set_zlabel("Z (km)")
ax.set_title("Coupled Orbit+Attitude Run - 3D Trajectory")
ax.legend()

# ---------------------------------------------------------------------------
# 6. Plots: pointing error, body rates, and wheel momentum over the orbit
# ---------------------------------------------------------------------------
times_min = result.times_s / 60.0
rates_deg_s = np.degrees(result.omega_true)
wheel_momentum = result.wheel_momentum

fig2, axes = plt.subplots(3, 1, figsize=(12, 9), sharex=True)
fig2.suptitle("Coupled Orbit+Attitude LVLH Hold (one orbit)", fontsize=14)

axes[0].plot(times_min, np.degrees(result.pointing_error_rad), color="tab:red")
axes[0].set_ylabel("Pointing error (deg)")
axes[0].set_yscale("log")
axes[0].grid(True, alpha=0.3)

axes[1].plot(times_min, rates_deg_s[:, 0], label="omega_x")
axes[1].plot(times_min, rates_deg_s[:, 1], label="omega_y")
axes[1].plot(times_min, rates_deg_s[:, 2], label="omega_z")
axes[1].set_ylabel("Body rate (deg/s)")
axes[1].grid(True, alpha=0.3)
axes[1].legend()

for wheel_index, name in enumerate(["rw-x", "rw-y", "rw-z"]):
    axes[2].plot(times_min, wheel_momentum[:, wheel_index], label=name)
axes[2].set_ylabel("Wheel momentum (N*m*s)")
axes[2].set_xlabel("Time (min)")
axes[2].grid(True, alpha=0.3)
axes[2].legend()

fig2.tight_layout()
plt.show()
