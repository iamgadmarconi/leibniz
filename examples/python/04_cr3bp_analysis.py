"""Circular Restricted Three-Body Problem -- halo orbits and manifolds.

Demonstrates:
  - Computing libration points in the Earth-Moon system
  - Generating a halo orbit family via numerical continuation
  - Computing stable/unstable invariant manifolds
  - State geometry analysis
"""

import matplotlib.pyplot as plt
import numpy as np

from _init_spice import init_spice

init_spice()

from leibniz.api import Context, CR3BP
from leibniz.api.dynamics.cr3bp import CR3BPManifoldConfig

ctx = Context.spice()

# ---------------------------------------------------------------------------
# 1. Set up the Earth-Moon CR3BP system
# ---------------------------------------------------------------------------
cr3bp = CR3BP("earth_moon")

print("=== Earth-Moon CR3BP System ===")
print(f"  Mass parameter mu = {cr3bp.mu:.10f}")
info = cr3bp.system_info
print(f"  Primary:   {info.primary}   (mass fraction {1 - cr3bp.mu:.6f})")
print(f"  Secondary: {info.secondary}  (mass fraction {cr3bp.mu:.6f})")
print(f"  Length unit: {info.distance_scale_km:.2f} km")
print(f"  Time unit:   {info.time_scale_s:.2f} s")

# ---------------------------------------------------------------------------
# 2. Libration points
# ---------------------------------------------------------------------------
print("\n=== Libration Points (non-dimensional rotating frame) ===")
lpoints = cr3bp.libration_points()

for lp in lpoints:
    pos = lp.position_rot_nd
    print(f"  L{lp.index}: x={pos[0]:.8f}  y={pos[1]:.8f}  z={pos[2]:.8f}  Jacobi={lp.jacobi:.8f}")

# ---------------------------------------------------------------------------
# 3. Halo orbit family at L1
# ---------------------------------------------------------------------------
print("\n=== Halo Orbit Family at L1 ===")

family = cr3bp.orbit_family(
    family="halo",
    libration_point=1,
    amplitude_z=0.005,
    step_size=0.001,
    max_members=10,
    propagation_steps=500,
    ctx=ctx,
)

print(f"  Accepted members: {family.accepted_count}")
print(f"  Success rate:     {family.success_rate:.1%}")
for i, traj in enumerate(family.trajectories[:5]):
    print(
        f"    #{i}: period={traj.duration:.6f}  "
        f"points={traj.n_points}  "
        f"x0={traj.initial_state_vector[0]:.6f}"
    )

# ---------------------------------------------------------------------------
# 4. Invariant manifolds of a halo orbit at L2
# ---------------------------------------------------------------------------
print("\n=== Invariant Manifolds at L2 (stable, positive direction) ===")

manifold_config = CR3BPManifoldConfig(
    stable=True,
    direction="positive",
    displacement=1e-6,
    integration_fraction=0.5,
    propagation_steps=500,
    method="adaptive",
    order=8,
)

manifold = cr3bp.manifold(
    family="halo",
    libration_point=2,
    amplitude_z=0.01,
    config=manifold_config,
)

print(f"  Trajectories: {len(manifold.trajectories)}")
print(f"  Success rate: {manifold.success_rate:.1%}")
if manifold.trajectories:
    t0 = manifold.trajectories[0]
    print(f"  First tube: {t0.n_points} points, duration={t0.duration:.4f}")
    print(f"    Start: [{', '.join(f'{x:.6f}' for x in t0.initial_state_vector[:3])}]")
    print(f"    End:   [{', '.join(f'{x:.6f}' for x in t0.final_state_vector[:3])}]")

# ---------------------------------------------------------------------------
# 5. State geometry (Jacobi constant, distances)
# ---------------------------------------------------------------------------
print("\n=== State Geometry ===")

test_state = [0.8369, 0.0, 0.0, 0.0, 0.1, 0.0]
geom = cr3bp.state_geometry(test_state, ctx=ctx)

print(f"  State: {test_state}")
print(f"  Position: ({geom.x:.6f}, {geom.y:.6f}, {geom.z:.6f})")
print(f"  Distance to primary (r1):   {geom.r1:.6f}")
print(f"  Distance to secondary (r2): {geom.r2:.6f}")
print(f"  Inside primary:   {geom.inside_primary}")
print(f"  Inside secondary: {geom.inside_secondary}")

# ---------------------------------------------------------------------------
# 6. Plot: Halo orbit family (x-z plane)
# ---------------------------------------------------------------------------
mu = cr3bp.mu
l1_pos = lpoints[0].position_rot_nd
l2_pos = lpoints[1].position_rot_nd

fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(14, 6))
fig.suptitle("Earth-Moon CR3BP: Halo Orbits & Manifolds", fontsize=14)

for traj_i in family.trajectories:
    states = np.array(traj_i.states)
    ax1.plot(states[:, 0], states[:, 2], "tab:blue", lw=0.8, alpha=0.7)
ax1.plot(l1_pos[0], l1_pos[2], "rD", ms=8, label="L1")
ax1.plot(1 - mu, 0, "o", color="gray", ms=10, label="Moon")
ax1.set_xlabel("x (non-dim)")
ax1.set_ylabel("z (non-dim)")
ax1.set_title("Halo Orbit Family at L1 (x-z)")
ax1.legend()
ax1.set_aspect("equal")
ax1.grid(True, alpha=0.3)

# ---------------------------------------------------------------------------
# 7. Plot: Manifold tubes (x-y plane)
# ---------------------------------------------------------------------------
for traj_i in manifold.trajectories:
    states = np.array(traj_i.states)
    ax2.plot(states[:, 0], states[:, 1], "tab:blue", lw=0.3, alpha=0.4)
ax2.plot(l2_pos[0], l2_pos[1], "rD", ms=8, label="L2")
ax2.plot(1 - mu, 0, "o", color="gray", ms=10, label="Moon")
ax2.set_xlabel("x (non-dim)")
ax2.set_ylabel("y (non-dim)")
ax2.set_title("Stable Manifold Tubes at L2 (x-y)")
ax2.legend()
ax2.grid(True, alpha=0.3)

plt.tight_layout()

# ---------------------------------------------------------------------------
# 8. Plot: Combined 3D view
# ---------------------------------------------------------------------------
fig3d = plt.figure(figsize=(10, 8))
ax3 = fig3d.add_subplot(111, projection="3d")

for traj_i in family.trajectories[:5]:
    s = np.array(traj_i.states)
    ax3.plot(s[:, 0], s[:, 1], s[:, 2], "tab:blue", lw=0.8)
for traj_i in manifold.trajectories[::5]:
    s = np.array(traj_i.states)
    ax3.plot(s[:, 0], s[:, 1], s[:, 2], "tab:red", lw=0.3, alpha=0.4)

ax3.plot(*l1_pos, "rD", ms=8, label="L1")
ax3.plot(*l2_pos, "gD", ms=8, label="L2")
ax3.plot(1 - mu, 0, 0, "o", color="gray", ms=10, label="Moon")
ax3.set_xlabel("x")
ax3.set_ylabel("y")
ax3.set_zlabel("z")
ax3.set_title("Halo Orbits (blue) + Manifold Tubes (red)")
ax3.legend()

plt.show()
