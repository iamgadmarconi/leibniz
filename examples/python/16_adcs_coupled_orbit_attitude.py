"""Coupled Orbit + Attitude ADCS - combined astrodynamics and attitude truth.

Demonstrates:
  - Running a coupled lane: a two-body translational truth carrying the
    rigid-body attitude decorator, so position, velocity, attitude, rates,
    and wheel momenta all propagate together in one kernel run
  - Gravity-gradient torque driven by the live coupled orbit position
  - LVLH-hold guidance with a PD controller tracking the local orbital
    frame over a full orbit
  - Plotting the kernel-propagated trajectory: the 3D orbit and every
    position-based panel read straight from ``run["sat"].trajectory`` (the
    run trace is the only source of authoritative state), and the terminal
    r/v sample is cross-checked against the analytic circular-orbit radius
    and speed
  - Validating the coupled lane against the attitude-only reference-orbit
    lane (both step through the same propagation runtime, so their pointing
    histories must agree within integrator tolerance)

No SPICE initialization is needed: the truth dynamics are analytic
two-body + rigid-body and every model is analytic.

FROZEN conventions: scalar-first Hamilton quaternion [qw, qx, qy, qz],
body-to-inertial; translational km, km/s; SI rotational units (rad,
rad/s, N*m, N*m*s).
"""

import math

import matplotlib.pyplot as plt
import numpy as np

from leibniz.api import AdcsComponentSpec, Spacecraft, SpacecraftState
from leibniz.api.adcs import (
    AttitudeSubsystem,
    LvlhHold,
    MassProperties,
    Pd,
    PerfectNav,
    ReactionWheel,
    TimelineEntry,
)

from _adcs_example_common import adcs_result, run_adcs_component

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

GRAVITY_GRADIENT = {"type": "gravity_gradient", "mu_km3_s2": MU}

# Hardware and initial attitude live on the parent object; truth is a LANE
# property. The coupled lane carries live position/velocity and integrates a
# two-body base with the rigid-body attitude decorator; the attitude-only lane
# rides an analytic Kepler reference orbit. Both feed the same gravity-gradient
# torque and PD/LVLH-hold flight software.
spacecraft = Spacecraft(
    "sat", mass_kg=500.0, area_m2=10.0, cd=2.2, cr=1.2, attitude=attitude
)
coupled_state = SpacecraftState.rigid_body(
    q_bi=[1.0, 0.0, 0.0, 0.0],
    omega_b_rad_s=[0.01, -0.005, 0.02],
    frame="J2000",
    epoch=0.0,
    position_km=R0_KM,
    velocity_km_s=V0_KM_S,
    wheel_momenta_nms=[0.0, 0.0, 0.0],
)
attitude_only_state = SpacecraftState.rigid_body(
    q_bi=[1.0, 0.0, 0.0, 0.0],
    omega_b_rad_s=[0.01, -0.005, 0.02],
    frame="J2000",
    epoch=0.0,
    wheel_momenta_nms=[0.0, 0.0, 0.0],
)
coupled_dynamics = {
    "type": "two_body",
    "mu_km3_s2": MU,
    "torques": [GRAVITY_GRADIENT],
}
attitude_only_dynamics = {
    "type": "reference_orbit",
    "orbit": {
        "type": "kepler",
        "mu_km3_s2": MU,
        "r0_km": R0_KM,
        "v0_km_s": V0_KM_S,
    },
    "torques": [GRAVITY_GRADIENT],
}


def build_sim() -> AdcsComponentSpec:
    return (
        AdcsComponentSpec()
        .fsw(
            control_dt_s=CONTROL_DT_S,
            estimator=PerfectNav(),
            guidance=[TimelineEntry(0.0, LvlhHold())],
            controller=Pd(kp_nm_per_rad=KP, kd_nms_per_rad=KD),
        )
        .run_options(tick_count=TICK_COUNT, seed=42)
    )


coupled_run = run_adcs_component(
    build_sim(),
    spacecraft=spacecraft,
    state=coupled_state,
    dynamics=coupled_dynamics,
    num_points=TICK_COUNT + 1,
)
result = adcs_result(coupled_run)

# ---------------------------------------------------------------------------
# 3. Orbit history: sourced from the kernel-propagated trajectory
#
# Under the unified-kernel contract the run trace is the only source of
# authoritative state: the coupled lane's dynamics component is the single
# writer of the object trajectory, so positions come straight from
# ``run["sat"].trajectory`` (states laid out r(3), v(3), ...). The orbit here
# is circular, so the terminal trajectory sample is cross-checked against the
# analytic circular-orbit radius (ORBIT_RADIUS_KM) and speed (speed_km_s)
# rather than any rebuilt Kepler arc.
# ---------------------------------------------------------------------------
trajectory = coupled_run["sat"].trajectory
if trajectory is None:
    raise RuntimeError("coupled lane produced no trajectory")
traj_states = np.array(trajectory.states)
positions_km = traj_states[:, :3]

r_terminal_km = traj_states[-1, :3]
v_terminal_km_s = traj_states[-1, 3:6]
terminal_radius_km = float(np.linalg.norm(r_terminal_km))
terminal_speed_km_s = float(np.linalg.norm(v_terminal_km_s))
radius_mismatch_km = abs(terminal_radius_km - ORBIT_RADIUS_KM)
speed_mismatch_km_s = abs(terminal_speed_km_s - speed_km_s)

# ---------------------------------------------------------------------------
# 4. Validation: the attitude-only reference-orbit lane on the identical
#    scenario must agree. Both lanes now step through the propagation runtime
#    over the same circular orbit (one numerically integrated two-body base,
#    one analytic Kepler reference), so the LVLH-hold pointing histories agree
#    to within integrator-vs-analytic orbit drift over a single orbit — far
#    below the POINTING_AGREEMENT_TOL_DEG bound asserted below.
# ---------------------------------------------------------------------------
POINTING_AGREEMENT_TOL_DEG = 1.0e-2

result_attitude_only = adcs_result(
    run_adcs_component(
        build_sim(),
        spacecraft=spacecraft,
        state=attitude_only_state,
        dynamics=attitude_only_dynamics,
        num_points=TICK_COUNT + 1,
    )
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
print("--- terminal trajectory vs analytic circular orbit ---")
print(f"Radius mismatch         : {radius_mismatch_km:.6e} km")
print(f"Speed mismatch          : {speed_mismatch_km_s:.6e} km/s")
print("--- coupled vs attitude-only truth ---")
print(f"Attitude-only final err : {final_error_attitude_only_deg:.6f} deg")
print(f"Final-error difference  : {error_diff_deg:.6e} deg")

assert error_diff_deg < POINTING_AGREEMENT_TOL_DEG, (
    "coupled and attitude-only pointing histories must agree within "
    f"{POINTING_AGREEMENT_TOL_DEG} deg (got {error_diff_deg:.6e} deg)"
)

# ---------------------------------------------------------------------------
# 5. Plot: 3D orbit trajectory (kernel-propagated) with Earth wireframe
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
