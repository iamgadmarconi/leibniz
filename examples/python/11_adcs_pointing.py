"""Closed-Loop ADCS Pointing — attitude simulation and parameter sweeps.

Demonstrates:
  - Building an attitude subsystem (inertia + 3 reaction wheels)
  - Running the closed-loop AOCS component (LVLH hold, PD control)
  - Inspecting pointing error, wheel momentum, and mode transitions
  - The scripted-controller tier reproducing the native PD bit-for-bit
  - Comparing gain cases through repeated unified Simulation.run calls

No SPICE initialization is needed: the truth orbit is an analytic Kepler
reference and every model is analytic.

FROZEN conventions: scalar-first Hamilton quaternion [qw, qx, qy, qz],
body-to-inertial; SI rotational units (rad, rad/s, N*m, N*m*s).
"""

import math

import numpy as np

from leibniz.api import AdcsComponentSpec, Spacecraft, SpacecraftState
from leibniz.api.adcs import (
    AttitudeSubsystem,
    LvlhHold,
    MassProperties,
    Pd,
    PerfectNav,
    ReactionWheel,
    Scripted,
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
# 2. Closed-loop simulation: LEO LVLH hold under gravity-gradient torque
# ---------------------------------------------------------------------------
KP = [0.02, 0.02, 0.016]  # N*m per rad
KD = [0.4, 0.4, 0.32]     # N*m*s per rad
MU = 398600.4418          # km^3/s^2

# Truth is a LANE property under the K3 contract: the spacecraft hardware and
# initial rigid-body state live on the parent object, and the attitude-only
# truth orbit + disturbance torques ride the lane dynamics mapping.
spacecraft = Spacecraft(
    "sat", mass_kg=500.0, area_m2=10.0, cd=2.2, cr=1.2, attitude=attitude
)
state = SpacecraftState.rigid_body(
    q_bi=[1.0, 0.0, 0.0, 0.0],
    omega_b_rad_s=[0.01, -0.005, 0.02],
    frame="J2000",
    epoch=0.0,
    wheel_momenta_nms=[0.0, 0.0, 0.0],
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


def build_sim(controller) -> AdcsComponentSpec:
    return (
        AdcsComponentSpec()
        .fsw(
            control_dt_s=1.0,
            estimator=PerfectNav(),
            guidance=[TimelineEntry(0.0, LvlhHold())],
            controller=controller,
        )
        .run_options(tick_count=600, seed=42)
    )


def run_case(controller):
    return adcs_result(
        run_adcs_component(
            build_sim(controller),
            spacecraft=spacecraft,
            state=state,
            dynamics=dynamics,
        )
    )


result = run_case(Pd(kp_nm_per_rad=KP, kd_nms_per_rad=KD))

final_error_deg = math.degrees(result.pointing_error_rad[-1])
peak_momentum_nms = float(np.max(np.abs(result.wheel_momentum)))
print(f"Final pointing error : {final_error_deg:.6f} deg")
print(f"Peak wheel momentum  : {peak_momentum_nms:.6f} N*m*s")
print(f"Mode transitions     : {result.mode_transitions}")

# ---------------------------------------------------------------------------
# 3. Scripted controller tier: the PD law as jit-VM expressions
#    (frozen 22-slot input vector: y[4..7] = attitude-error rotation
#    vector, y[7..10] = body-rate error) — bit-identical to the native PD.
# ---------------------------------------------------------------------------
scripted = Scripted(
    tau_x="-(kp_x * y[4]) - kd_x * y[7]",
    tau_y="-(kp_y * y[5]) - kd_y * y[8]",
    tau_z="-(kp_z * y[6]) - kd_z * y[9]",
    params={
        "kp_x": KP[0], "kp_y": KP[1], "kp_z": KP[2],
        "kd_x": KD[0], "kd_y": KD[1], "kd_z": KD[2],
    },
    output="body_torque",
)
scripted_result = run_case(scripted)

assert np.allclose(scripted_result.q_true, result.q_true)
assert np.allclose(scripted_result.torque_cmd, result.torque_cmd)
print("\nScripted PD reproduces the native PD (allclose parity holds)")

# ---------------------------------------------------------------------------
# 4. Parameter sweep: proportional-gain scalings via the unified run surface
# ---------------------------------------------------------------------------
scales = [0.5, 1.0, 2.0]
sweep = [
    run_case(Pd(kp_nm_per_rad=[scale * kp for kp in KP], kd_nms_per_rad=KD))
    for scale in scales
]

print("\n--- kp scaling sweep ---")
for scale, item in zip(scales, sweep):
    error_deg = math.degrees(item.pointing_error_rad[-1])
    print(f"  kp x {scale:<4}: final pointing error = {error_deg:.6f} deg")
