"""Reference Frame Transforms -- visualizing the same orbit in different frames.

Demonstrates:
  - LVLH basis vector evolution over an eccentric orbit
  - Ground track in body-fixed rotating frame
  - Side-by-side inertial vs body-fixed trajectory views
"""

import matplotlib.pyplot as plt
import numpy as np

from _init_spice import init_spice

init_spice()

import math

from leibniz.api import (
    Context,
    Frames,
    IntegratorConfig,
    Scenario,
    Spacecraft,
    SpacecraftState,
    run_simulation,
)

ctx = Context.spice()
earth = ctx.bodies().get("earth")
R = earth.radius_km

# ---------------------------------------------------------------------------
# 1. Propagate a slightly eccentric LEO orbit
# ---------------------------------------------------------------------------
print("=== Frame Transform Visualization ===")

r_peri = R + 300
r_apo = R + 600
a = (r_peri + r_apo) / 2
v_peri = math.sqrt(earth.mu * (2 / r_peri - 1 / a))
inc = math.radians(51.6)

scenario = (
    Scenario(epoch=0.0)
    .add_body("earth", central=True)
    .add_body("sun")
    .set_two_body(body="earth")
)
spacecraft = Spacecraft("sat", mass_kg=500)
state = SpacecraftState.translational(
    [r_peri, 0, 0, 0, v_peri * math.cos(inc), v_peri * math.sin(inc)],
    epoch=0.0,
)

period = 2 * math.pi * math.sqrt(a**3 / earth.mu)
traj = run_simulation(
    scenario,
    [(spacecraft, state)],
    time_span=(0, period * 2),
    num_points=600,
    ctx=ctx,
    config=IntegratorConfig(rtol=1e-12),
)["sat"].trajectory
print(f"  Trajectory: {traj.n_points} points, period={period:.0f}s")

# ---------------------------------------------------------------------------
# 2. Compute frame data
# ---------------------------------------------------------------------------
frames = Frames("earth")

# LVLH basis vectors
lvlh = frames.lvlh_basis(traj, epoch_et=0.0)
basis = lvlh.basis  # (n_points, 3, 3)
print(f"  LVLH basis shape: {basis.shape}")

# Ground track
gt = frames.ground_track(traj, scenario=scenario, ctx=ctx, epoch_et=0.0)
print(f"  Ground track: {len(gt.latitudes)} points")
print(f"    Lat: [{min(gt.latitudes):.1f}, {max(gt.latitudes):.1f}] deg")

# Body-fixed rotating transform
bf_traj = frames.transform(traj, "body_fixed_rotating", ctx=ctx)
print(f"  Body-fixed trajectory: {bf_traj.n_points} points")

# ---------------------------------------------------------------------------
# 3. Plot: LVLH basis vector evolution
# ---------------------------------------------------------------------------
times_min = np.array(traj.times) / 60.0

fig, axes = plt.subplots(3, 1, figsize=(12, 8), sharex=True)
fig.suptitle("LVLH Basis Vector Components over Time", fontsize=14)

labels_vec = ["R-hat (radial)", "S-hat (along-track)", "W-hat (cross-track)"]
colors = ["tab:red", "tab:green", "tab:blue"]

for row, (ax, vec_label, color) in enumerate(zip(axes, labels_vec, colors)):
    for comp, comp_label in enumerate(["x", "y", "z"]):
        ax.plot(times_min, basis[:, row, comp], label=f"{comp_label}", lw=1)
    ax.set_ylabel(vec_label)
    ax.legend(loc="upper right", fontsize=8)
    ax.grid(True, alpha=0.3)

axes[-1].set_xlabel("Time (min)")
fig.tight_layout()

# ---------------------------------------------------------------------------
# 4. Plot: Ground track
# ---------------------------------------------------------------------------
fig2, ax2 = plt.subplots(figsize=(12, 6))

sc = ax2.scatter(gt.longitudes, gt.latitudes, c=np.array(traj.times) / 60, s=2, cmap="viridis")
plt.colorbar(sc, ax=ax2, label="Time (min)")

if gt.terminator:
    term = np.array(gt.terminator)
    ax2.plot(term[:, 1], term[:, 0], "r--", lw=1, alpha=0.5, label="Terminator")
    ax2.legend()

ax2.set_xlabel("Longitude (deg)")
ax2.set_ylabel("Latitude (deg)")
ax2.set_title("Ground Track (body-fixed)")
ax2.set_xlim(-180, 180)
ax2.set_ylim(-90, 90)
ax2.grid(True, alpha=0.3)
fig2.tight_layout()

# ---------------------------------------------------------------------------
# 5. Plot: Inertial vs body-fixed 3D comparison
# ---------------------------------------------------------------------------
pos_inertial = np.array([s[:3] for s in traj.states])
pos_bf = np.array([s[:3] for s in bf_traj.states])

fig3, (ax_i, ax_b) = plt.subplots(1, 2, figsize=(14, 6), subplot_kw={"projection": "3d"})
fig3.suptitle("Inertial vs Body-Fixed Rotating Frame", fontsize=14)

# Earth wireframe helper
u = np.linspace(0, 2 * np.pi, 24)
v = np.linspace(0, np.pi, 12)
ex = R * np.outer(np.cos(u), np.sin(v))
ey = R * np.outer(np.sin(u), np.sin(v))
ez = R * np.outer(np.ones_like(u), np.cos(v))

for ax, pos, title in [(ax_i, pos_inertial, "Inertial (J2000)"), (ax_b, pos_bf, "Body-Fixed Rotating")]:
    ax.plot_wireframe(ex, ey, ez, color="steelblue", alpha=0.2, lw=0.4)
    ax.plot(pos[:, 0], pos[:, 1], pos[:, 2], "crimson", lw=0.8)
    ax.scatter(*pos[0], color="green", s=30, zorder=5)
    ax.set_xlabel("X (km)")
    ax.set_ylabel("Y (km)")
    ax.set_zlabel("Z (km)")
    ax.set_title(title)

fig3.tight_layout()
plt.show()
