"""V-bar Approach RPO — closed-loop rendezvous simulation.

Demonstrates:
  - Building a 3-wheel chaser (the ``leibniz.api.adcs`` hardware classes)
  - A target on a circular 7000 km orbit holding its LVLH frame
  - A two-phase RPO sequence: a Hablani multi-impulse glideslope from
    2 km behind on the v-bar toward a 250 m hold point (target-pointing
    attitude), then station-keeping until the hold-box dwell criterion
    fires (LVLH-hold attitude)
  - Inspecting the range profile, the executed-burn ledger, total
    delta-v, and the run outcome

No SPICE initialization is needed: the target orbit is analytic Kepler
and every model is analytic. The script exits nonzero when the approach
fails, so it doubles as a smoke test.

FROZEN conventions: scalar-first Hamilton quaternion [qw, qx, qy, qz],
body-to-inertial; translational km, km/s; rotational SI units; target
LVLH frame rows R/S/W, relative order [x, y, z, vx, vy, vz].
"""

import math

import numpy as np

from leibniz.api import (
    Context,
    RpoComponentSpec,
    Scenario,
    Simulation,
    Spacecraft,
    SpacecraftState,
)
from leibniz.api.adcs import (
    AttitudeSubsystem,
    LvlhHold,
    MassProperties,
    Pd,
    PerfectNav,
    ReactionWheel,
)
from leibniz.api.mission.rpo import (
    GlideslopeImpulsive,
    HoldBox,
    HoldPoint,
    Phase,
    RangeBelow,
    TargetLvlhHold,
    TargetPointing,
)

MU = 398600.4418          # km^3/s^2
R_TARGET = 7000.0         # km (circular)
CONTROL_DT_S = 2.0
TICK_COUNT = 1800
SEED = 7
HOLD_POINT_LVLH_KM = [0.0, -0.25, 0.0]   # 250 m behind on the v-bar
HOLD_HALF_EXTENTS_KM = [0.03, 0.03, 0.03]

# ---------------------------------------------------------------------------
# 1. Chaser attitude hardware: inertia tensor and a 3-wheel orthogonal
#    cluster (reused adcs hardware classes)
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
# 2. The RPO sequence: glideslope approach, then hold-box station-keeping
# ---------------------------------------------------------------------------
phases = [
    Phase(
        name="approach",
        # Hablani glideslope: 8 impulses from 2 km toward the 250 m hold
        # point; closing rate decays from 2 m/s to 0.1 m/s.
        translational=GlideslopeImpulsive(
            target_lvlh_km=HOLD_POINT_LVLH_KM,
            rho_dot_0_km_s=-2.0e-3,
            rho_dot_t_km_s=-1.0e-4,
            impulse_count=8,
        ),
        attitude=TargetPointing(boresight_b=[1.0, 0.0, 0.0],
                                secondary_b=[0.0, 0.0, 1.0]),
        exit=[RangeBelow(0.3)],
    ),
    Phase(
        name="hold",
        # 400 s correction period keeps the CW two-impulse solver clear
        # of its short-TOF singularity guard.
        translational=HoldPoint(HOLD_POINT_LVLH_KM, correction_period_s=400.0),
        attitude=LvlhHold(),
        exit=[
            HoldBox(
                center_lvlh_km=HOLD_POINT_LVLH_KM,
                half_extents_km=HOLD_HALF_EXTENTS_KM,
                max_speed_km_s=5.0e-5,
                hold_s=60.0,
            )
        ],
    ),
]

# The K4 RPO component spec is FSW/guidance/safety-only: chaser hardware and
# the absolute initial state live on the chaser Spacecraft/SpacecraftState
# below, and the chaser truth (two-body base + torques) is a lane property
# passed via add_spacecraft(dynamics=...).
sim = (
    RpoComponentSpec()
    .target(
        mu_km3_s2=MU,
        attitude=TargetLvlhHold(),
    )
    .fsw(
        control_dt_s=CONTROL_DT_S,
        estimator=PerfectNav(),
        controller=Pd(kp_nm_per_rad=[0.02, 0.02, 0.016],
                      kd_nms_per_rad=[0.4, 0.4, 0.32]),
    )
    .phases(phases)
)

target_r0_km = [R_TARGET, 0.0, 0.0]
target_v0_km_s = [0.0, math.sqrt(MU / R_TARGET), 0.0]
n_rad_s = math.sqrt(MU / R_TARGET**3)
chaser_r0_km = [target_r0_km[0], target_r0_km[1] - 2.0, target_r0_km[2]]
chaser_v0_km_s = [
    target_v0_km_s[0] + 2.0 * n_rad_s,
    target_v0_km_s[1],
    target_v0_km_s[2],
]

simulation = Simulation(
    Scenario(epoch=0.0).add_body("earth", central=True).set_two_body(body="earth"),
    ctx=Context.analytic(),
)
simulation.add_spacecraft(
    Spacecraft("target", mass_kg=500.0),
    SpacecraftState.translational(
        target_r0_km + target_v0_km_s,
        frame="J2000",
        epoch=0.0,
    ),
)
simulation.add_spacecraft(
    Spacecraft(
        "chaser",
        mass_kg=500.0,
        area_m2=10.0,
        cd=2.2,
        cr=1.2,
        attitude=attitude,
    ),
    SpacecraftState.rigid_body(
        position_km=chaser_r0_km,
        velocity_km_s=chaser_v0_km_s,
        q_bi=[1.0, 0.0, 0.0, 0.0],
        omega_b_rad_s=[0.0, 0.0, 0.0],
        frame="J2000",
        epoch=0.0,
        wheel_momenta_nms=[0.0, 0.0, 0.0],
    ),
    components=[
        {
            "type": "rpo",
            "id": "rpo",
            "spec": sim,
            "spec_kwargs": {"seed": SEED, "target_object_id": "target"},
        }
    ],
    # Chaser truth is a lane property: a coupled two-body base at the frozen
    # single mu plus the gravity-gradient disturbance torque.
    dynamics={
        "type": "two_body",
        "mu_km3_s2": MU,
        "torques": [{"type": "gravity_gradient", "mu_km3_s2": MU}],
    },
)
run = simulation.run(
    time_span=(0.0, TICK_COUNT * CONTROL_DT_S),
    num_points=TICK_COUNT + 1,
)
component = run["chaser"].component("rpo")
if component is None:
    raise RuntimeError("RPO component 'rpo' was not returned")
result = component.payload

# ---------------------------------------------------------------------------
# 3. Range profile, burn ledger, delta-v, outcome
# ---------------------------------------------------------------------------
print("--- range profile (every 100 ticks) ---")
for i in range(0, len(result.times_s), 100):
    print(f"  t = {result.times_s[i]:7.1f} s   range = {result.range_km[i] * 1e3:8.1f} m"
          f"   phase = {phases[int(result.phase_index[i])].name}")

print("\n--- executed burns ---")
for burn in result.burns:
    dv_m_s = burn["dv_mag_km_s"] * 1e3
    print(f"  t = {burn['t_s']:7.1f} s   {burn['phase_name']:<8}"
          f"   {burn['kind']:<14}   |dv| = {dv_m_s:7.3f} m/s")

print(f"\nTotal delta-v   : {result.total_dv_km_s * 1e3:.3f} m/s")
print(f"Outcome         : {result.outcome}")
print(f"Final range     : {result.range_km[-1] * 1e3:.1f} m at t = {result.t_final_s:.1f} s")

# ---------------------------------------------------------------------------
# 4. Smoke-test assertions (nonzero exit on failure)
# ---------------------------------------------------------------------------
assert result.outcome == "sequence_complete", (
    f"expected outcome 'sequence_complete', got '{result.outcome}' "
    f"(abort reason: {result.abort_reason})"
)
final_offset = result.position_lvlh_km[-1] - np.asarray(HOLD_POINT_LVLH_KM)
assert np.all(np.abs(final_offset) <= np.asarray(HOLD_HALF_EXTENTS_KM)), (
    f"final LVLH position {result.position_lvlh_km[-1]} is outside the hold box"
)
print("\nV-bar approach completed inside the hold box.")
