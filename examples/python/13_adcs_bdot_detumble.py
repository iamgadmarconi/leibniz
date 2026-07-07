"""ADCS B-dot Detumble - magnetic rate damping with magnetorquers.

Demonstrates:
  - Building an attitude-only spacecraft with inertia and 3 orthogonal
    magnetorquers
  - Running Detumble guidance with the B-dot magnetic controller
  - Configuring matching truth and FSW dipole magnetic-field models
  - Plotting body rates, rate norm, and achieved magnetic torque

No SPICE initialization is needed: the truth attitude is propagated against
an analytic Kepler reference orbit and an analytic tilted-dipole field.

FROZEN conventions: scalar-first Hamilton quaternion [qw, qx, qy, qz],
body-to-inertial; SI rotational units (rad, rad/s, N*m, A*m^2, tesla).
"""

import math

import matplotlib.pyplot as plt
import numpy as np

from leibniz.api import AdcsComponentSpec, Spacecraft, SpacecraftState
from leibniz.api.adcs import (
    AttitudeSubsystem,
    Bdot,
    Detumble,
    Magnetometer,
    Magnetorquer,
    MassProperties,
    PerfectNav,
    ReactionWheel,
    TimelineEntry,
)

from _adcs_example_common import adcs_result, run_adcs_component

# ---------------------------------------------------------------------------
# 1. Attitude hardware: inertia, request-required wheels, MTQs, and a magnetometer
# ---------------------------------------------------------------------------
MU = 398600.4418          # km^3/s^2
ORBIT_RADIUS_KM = 7000.0
INCLINATION_RAD = math.radians(55.0)
FIELD_EPOCH = 2025.0      # valid for the dipole model's sanctioned window
GMST0_RAD = 0.0

attitude = AttitudeSubsystem(
    mass_properties=MassProperties(
        inertia_b_kg_m2=[[10.0, 0.0, 0.0], [0.0, 10.0, 0.0], [0.0, 0.0, 8.0]],
    ),
    # The current request boundary still requires a primary 3-wheel suite.
    # B-dot commands the MTQs below; these wheels remain effectively idle.
    reaction_wheels=[
        ReactionWheel("rw-x", [1.0, 0.0, 0.0], max_torque_nm=0.2,
                      max_momentum_nms=50.0, rotor_inertia_kg_m2=0.05),
        ReactionWheel("rw-y", [0.0, 1.0, 0.0], max_torque_nm=0.2,
                      max_momentum_nms=50.0, rotor_inertia_kg_m2=0.05),
        ReactionWheel("rw-z", [0.0, 0.0, 1.0], max_torque_nm=0.2,
                      max_momentum_nms=50.0, rotor_inertia_kg_m2=0.05),
    ],
    magnetorquers=[
        Magnetorquer("mtq-x", [1.0, 0.0, 0.0], max_dipole_a_m2=30.0),
        Magnetorquer("mtq-y", [0.0, 1.0, 0.0], max_dipole_a_m2=30.0),
        Magnetorquer("mtq-z", [0.0, 0.0, 1.0], max_dipole_a_m2=30.0),
    ],
    magnetometers=[
        Magnetometer("mag-1", sample_rate_hz=0.2, sigma_t=100.0e-9),
    ],
)

# ---------------------------------------------------------------------------
# 2. Closed-loop simulation: high-rate tumble damped by B-dot dipoles
# ---------------------------------------------------------------------------
speed_km_s = math.sqrt(MU / ORBIT_RADIUS_KM)
initial_rate_norm_rad_s = math.radians(5.0)
body_axis = 1.0 / math.sqrt(3.0)
omega0_b_rad_s = [initial_rate_norm_rad_s * body_axis] * 3

dipole_field = {
    "type": "dipole",
    "epoch_decimal_year": FIELD_EPOCH,
    "gmst0_rad": GMST0_RAD,
}

# The TRUTH the magnetorquers physically actuate against is a LANE property:
# the attitude-only reference orbit and the truth magnetic field ride the lane
# dynamics mapping. The FSW-side field belief stays on the AdcsComponentSpec
# environment block.
spacecraft = Spacecraft(
    "sat", mass_kg=120.0, area_m2=1.5, cd=2.2, cr=1.2, attitude=attitude
)
state = SpacecraftState.rigid_body(
    q_bi=[1.0, 0.0, 0.0, 0.0],
    omega_b_rad_s=omega0_b_rad_s,
    frame="J2000",
    epoch=0.0,
    wheel_momenta_nms=[0.0, 0.0, 0.0],
)
dynamics = {
    "type": "reference_orbit",
    "orbit": {
        "type": "kepler",
        "mu_km3_s2": MU,
        "r0_km": [ORBIT_RADIUS_KM, 0.0, 0.0],
        "v0_km_s": [
            0.0,
            speed_km_s * math.cos(INCLINATION_RAD),
            speed_km_s * math.sin(INCLINATION_RAD),
        ],
    },
    "truth_magnetic_field": {
        "type": "dipole",
        "epoch_decimal_year": FIELD_EPOCH,
        "gmst0_rad": GMST0_RAD,
    },
}

sim = (
    AdcsComponentSpec()
    .environment(magnetic_field=dipole_field)
    .fsw(
        control_dt_s=5.0,
        estimator=PerfectNav(),
        guidance=[TimelineEntry(0.0, Detumble())],
        controller=Bdot(gain_a_m2_s_per_t=8.0e6, filter_time_constant_s=20.0),
    )
    .run_options(tick_count=3300, seed=42)
)
result = adcs_result(
    run_adcs_component(sim, spacecraft=spacecraft, state=state, dynamics=dynamics)
)

# ---------------------------------------------------------------------------
# 3. Summary metrics
# ---------------------------------------------------------------------------
omega_true = result.omega_true
rate_norm_rad_s = np.linalg.norm(omega_true, axis=1)
rate_norm_deg_s = np.degrees(rate_norm_rad_s)
initial_rate = float(rate_norm_rad_s[0])
final_rate = float(rate_norm_rad_s[-1])
reduction_pct = 100.0 * (1.0 - final_rate / initial_rate)

torque_achieved = result.torque_achieved
torque_norm = None
if torque_achieved is not None and torque_achieved.size:
    torque_norm = np.linalg.norm(torque_achieved, axis=1)

print("--- B-dot detumble ---")
print(f"Initial rate norm : {initial_rate:.6e} rad/s "
      f"({math.degrees(initial_rate):.4f} deg/s)")
print(f"Final rate norm   : {final_rate:.6e} rad/s "
      f"({math.degrees(final_rate):.4f} deg/s)")
print(f"Rate reduction    : {reduction_pct:.2f}%")
if torque_norm is None:
    print("Peak MTQ torque   : n/a (torque telemetry absent)")
else:
    print(f"Peak MTQ torque   : {float(np.max(torque_norm)):.6e} N*m")
print(f"Mode transitions  : {result.mode_transitions}")

# ---------------------------------------------------------------------------
# 4. Plots: rate components, rate norm, and optional achieved MTQ torque
# ---------------------------------------------------------------------------
times_min = result.times_s / 60.0
rates_deg_s = np.degrees(omega_true)

subplot_count = 3 if torque_norm is not None else 2
fig, axes = plt.subplots(subplot_count, 1, figsize=(12, 8), sharex=True)

axes[0].plot(times_min, rates_deg_s[:, 0], label="omega_x")
axes[0].plot(times_min, rates_deg_s[:, 1], label="omega_y")
axes[0].plot(times_min, rates_deg_s[:, 2], label="omega_z")
axes[0].set_ylabel("Body rate (deg/s)")
axes[0].set_title("Magnetic B-dot Detumble")
axes[0].grid(True, alpha=0.3)
axes[0].legend()

axes[1].plot(times_min, rate_norm_deg_s, color="tab:purple")
axes[1].set_ylabel("|omega| (deg/s)")
axes[1].grid(True, alpha=0.3)

if torque_norm is not None:
    axes[2].plot(times_min, 1.0e6 * torque_norm, color="tab:green")
    axes[2].set_ylabel("|tau_MTQ| (uN*m)")
    axes[2].grid(True, alpha=0.3)

axes[-1].set_xlabel("Time (min)")
plt.tight_layout()
plt.show()
