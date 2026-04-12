"""Mission Simulation -- multi-spacecraft propagation with frame transforms.

Demonstrates:
  - Simulating multiple spacecraft in a shared scenario
  - High-fidelity perturbations (J2 gravity, drag, SRP)
  - Ground track computation
  - Reference frame transforms (LVLH basis)
"""

from _init_spice import init_spice

init_spice()

import math

from leibniz.api import (
    Context,
    Propagator,
    Scenario,
    Spacecraft,
    SpacecraftState,
    Simulation,
    Frames,
)
from leibniz.api.dynamics.propagator import IntegratorConfig

ctx = Context()
bodies = ctx.bodies()
earth = bodies.get("earth")
R_earth = earth.radius_km

# ---------------------------------------------------------------------------
# 1. High-fidelity Earth scenario
# ---------------------------------------------------------------------------
scenario = (
    Scenario(epoch=0.0)
    .add_body("earth", central=True)
    .add_body("sun")
    .add_body("moon")
    .set_two_body(body="earth")
    .add_gravity("earth", degree=4, model="zonal")
)

# ---------------------------------------------------------------------------
# 2. Two LEO spacecraft
# ---------------------------------------------------------------------------
# ISS-like orbit
alt_a = 400.0
r_a = R_earth + alt_a
v_a = math.sqrt(earth.mu / r_a)
inc_a = math.radians(51.6)

sat_a = Spacecraft("sat-alpha", mass_kg=500, area_m2=10, cd=2.2, cr=1.2)
state_a = SpacecraftState.translational(
    [r_a, 0, 0, 0, v_a * math.cos(inc_a), v_a * math.sin(inc_a)],
    epoch=0.0,
)

# Sun-synchronous orbit
alt_b = 600.0
r_b = R_earth + alt_b
v_b = math.sqrt(earth.mu / r_b)
inc_b = math.radians(97.8)

sat_b = Spacecraft("sat-beta", mass_kg=800, area_m2=15, cd=2.2, cr=1.2)
state_b = SpacecraftState.translational(
    [r_b, 0, 0, 0, v_b * math.cos(inc_b), v_b * math.sin(inc_b)],
    epoch=0.0,
)

# ---------------------------------------------------------------------------
# 3. Run simulation
# ---------------------------------------------------------------------------
print("=== Multi-Spacecraft Simulation ===")

sim = Simulation(
    scenario,
    ctx=ctx,
    propagator=Propagator(config=IntegratorConfig(rtol=1e-10, atol=1e-10)),
)
sim.add_spacecraft(sat_a, state_a)
sim.add_spacecraft(sat_b, state_b)

period_a = 2 * math.pi * math.sqrt(r_a**3 / earth.mu)
responses = sim.run(time_span=(0, period_a * 2), num_points=500)

for name, resp in responses.items():
    traj = resp.trajectory
    print(f"  {name}: {traj.n_points} points over {traj.times[-1]:.0f} s")

traj_a = responses["sat-alpha"].trajectory

# ---------------------------------------------------------------------------
# 4. Ground track
# ---------------------------------------------------------------------------
print("\n=== Ground Track (sat-alpha) ===")

frames = Frames("earth")
gt = frames.ground_track(traj_a, scenario=scenario, ctx=ctx, epoch_et=0.0)

print(f"  Points: {len(gt.latitudes)}")
print(f"  Lat range: [{min(gt.latitudes):.1f}, {max(gt.latitudes):.1f}] deg")
print(f"  Lon range: [{min(gt.longitudes):.1f}, {max(gt.longitudes):.1f}] deg")
if gt.terminator:
    print(f"  Terminator points: {len(gt.terminator)}")

# ---------------------------------------------------------------------------
# 5. Frame transforms: LVLH basis
# ---------------------------------------------------------------------------
print("\n=== LVLH Frame Basis (sat-alpha) ===")

lvlh = frames.lvlh_basis(traj_a, epoch_et=0.0)
basis = lvlh.basis  # shape (n_points, 3, 3)
print(f"  Basis shape: {basis.shape}")
print(f"  R-hat (radial) at t=0:      [{', '.join(f'{x:.4f}' for x in basis[0][0])}]")
print(f"  S-hat (along-track) at t=0: [{', '.join(f'{x:.4f}' for x in basis[0][1])}]")
print(f"  W-hat (cross-track) at t=0: [{', '.join(f'{x:.4f}' for x in basis[0][2])}]")
