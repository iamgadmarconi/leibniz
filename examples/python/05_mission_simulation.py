"""Mission Simulation -- multi-spacecraft propagation with frame transforms.

Demonstrates:
  - Simulating multiple spacecraft in a shared scenario
  - High-fidelity perturbations (J2 gravity, drag, SRP)
  - Ground track computation
  - Reference frame transforms (LVLH basis)
"""

import matplotlib.pyplot as plt
import numpy as np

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

traj_b = responses["sat-beta"].trajectory

# ---------------------------------------------------------------------------
# 6. Plot: 3D dual-orbit view
# ---------------------------------------------------------------------------
pos_a = np.array([s[:3] for s in traj_a.states])
pos_b = np.array([s[:3] for s in traj_b.states])

fig = plt.figure(figsize=(10, 8))
ax = fig.add_subplot(111, projection="3d")

Re = R_earth
u = np.linspace(0, 2 * np.pi, 36)
v = np.linspace(0, np.pi, 18)
ax.plot_wireframe(
    Re * np.outer(np.cos(u), np.sin(v)),
    Re * np.outer(np.sin(u), np.sin(v)),
    Re * np.outer(np.ones_like(u), np.cos(v)),
    color="steelblue", alpha=0.2, lw=0.4,
)
ax.plot(pos_a[:, 0], pos_a[:, 1], pos_a[:, 2], "tab:red", lw=0.8, label=f"sat-alpha ({alt_a:.0f} km, i=51.6)")
ax.plot(pos_b[:, 0], pos_b[:, 1], pos_b[:, 2], "tab:green", lw=0.8, label=f"sat-beta ({alt_b:.0f} km, i=97.8)")
ax.set_xlabel("X (km)")
ax.set_ylabel("Y (km)")
ax.set_zlabel("Z (km)")
ax.set_title("Multi-Spacecraft Simulation")
ax.legend()

# ---------------------------------------------------------------------------
# 7. Plot: Ground track with terminator
# ---------------------------------------------------------------------------
fig2, ax2 = plt.subplots(figsize=(12, 6))

times_min = np.array(traj_a.times) / 60.0
sc = ax2.scatter(gt.longitudes, gt.latitudes, c=times_min, s=3, cmap="viridis", zorder=2)
plt.colorbar(sc, ax=ax2, label="Time (min)", shrink=0.7)

if gt.terminator:
    term = np.array(gt.terminator)
    ax2.plot(term[:, 1], term[:, 0], "r--", lw=1.5, alpha=0.6, label="Terminator")
    ax2.legend()

ax2.set_xlabel("Longitude (deg)")
ax2.set_ylabel("Latitude (deg)")
ax2.set_title("Ground Track (sat-alpha, ISS-like orbit)")
ax2.set_xlim(-180, 180)
ax2.set_ylim(-90, 90)
ax2.grid(True, alpha=0.3)
fig2.tight_layout()

# ---------------------------------------------------------------------------
# 8. Plot: Altitude comparison over time
# ---------------------------------------------------------------------------
fig3, ax3 = plt.subplots(figsize=(12, 4))

alt_a_arr = np.linalg.norm(pos_a, axis=1) - Re
alt_b_arr = np.linalg.norm(pos_b, axis=1) - Re
t_min_a = np.array(traj_a.times) / 60.0
t_min_b = np.array(traj_b.times) / 60.0

ax3.plot(t_min_a, alt_a_arr, "tab:red", lw=1, label="sat-alpha (ISS-like)")
ax3.plot(t_min_b, alt_b_arr, "tab:green", lw=1, label="sat-beta (SSO)")
ax3.set_xlabel("Time (min)")
ax3.set_ylabel("Altitude (km)")
ax3.set_title("Altitude Profiles (J2 oscillation visible)")
ax3.legend()
ax3.grid(True, alpha=0.3)
fig3.tight_layout()

plt.show()
