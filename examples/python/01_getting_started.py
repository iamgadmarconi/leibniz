"""Getting Started — propagation and orbital elements.

Demonstrates:
  - Setting up a two-body scenario around Earth
  - Propagating a LEO spacecraft for one orbit
  - Converting between Cartesian and Keplerian elements
  - Inspecting the trajectory output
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
)

from leibniz.api.dynamics.elements import (
    CartesianElements,
    to_keplerian,
    to_keplerian_series,
)
from leibniz.api.dynamics.propagator import IntegratorConfig

# ---------------------------------------------------------------------------
# 1. Runtime context (provides body constants and ephemeris)
# ---------------------------------------------------------------------------
ctx = Context()
bodies = ctx.bodies()
earth = bodies.get("earth")
print(f"Earth  mu = {earth.mu:.4f} km^3/s^2")
print(f"       R  = {earth.radius_km:.2f} km")

# ---------------------------------------------------------------------------
# 2. Define the scenario (central body + dynamics)
# ---------------------------------------------------------------------------
scenario = (
    Scenario(epoch=0.0)
    .add_body("earth", central=True)
    .set_two_body(body="earth")
)

# ---------------------------------------------------------------------------
# 3. Define a spacecraft and its initial state
# ---------------------------------------------------------------------------
spacecraft = Spacecraft("demo-sat", mass_kg=500.0, area_m2=10.0)

# Circular LEO at ~300 km altitude, 28.5 deg inclination
r0 = earth.radius_km + 300.0  # km
v0 = (earth.mu / r0) ** 0.5   # circular velocity
inc = 28.5 * math.pi / 180
state = SpacecraftState.translational(
    [r0, 0, 0, 0, v0 * math.cos(inc), v0 * math.sin(inc)],
    frame="J2000",
    epoch=0.0,
)

# ---------------------------------------------------------------------------
# 4. Propagate for one orbital period
# ---------------------------------------------------------------------------
period = 2 * math.pi * math.sqrt(r0**3 / earth.mu)
print(f"\nOrbital period: {period:.1f} s  ({period / 60:.1f} min)")

propagator = Propagator(
    config=IntegratorConfig(method="dop853", rtol=1e-12, atol=1e-12)
)

result = propagator.propagate(
    scenario,
    spacecraft,
    state,
    time_span=(0, period),
    num_points=500,
    ctx=ctx,
)

traj = result.trajectory
print(f"Trajectory: {traj.n_points} points, body={traj.central_body}")
print(f"First state:  {[f'{x:.4f}' for x in traj.states[0][:6]]}")
print(f"Last state:   {[f'{x:.4f}' for x in traj.states[-1][:6]]}")

# ---------------------------------------------------------------------------
# 5. Convert to Keplerian elements along the orbit
# ---------------------------------------------------------------------------
cart_states = [CartesianElements.from_list(s[:6]) for s in traj.states]
kep_states = to_keplerian_series(cart_states, mu=earth.mu)

print("\n--- Keplerian elements (first & last point) ---")
for label, k in [("t=0", kep_states[0]), ("t=T", kep_states[-1])]:
    print(
        f"  {label}:  a={k.a:.2f} km  e={k.e:.6f}  "
        f"i={k.inclination:.2f} deg  RAAN={k.right_ascension_of_ascending_node:.2f} deg  "
        f"AoP={k.argument_of_periapsis:.2f} deg  TA={k.true_anomaly:.2f} deg"
    )

# Single-point conversion example
cart = CartesianElements(x=r0, y=0, z=0, vx=0, vy=v0 * math.cos(inc), vz=v0 * math.sin(inc))
kep = to_keplerian(cart, mu=earth.mu)
print(f"\nDirect conversion: a={kep.a:.2f} km, e={kep.e:.8f}, i={kep.inclination:.2f} deg")

# ---------------------------------------------------------------------------
# 6. Plot: 3D orbit trajectory with Earth wireframe
# ---------------------------------------------------------------------------
positions = np.array([s[:3] for s in traj.states])

fig = plt.figure(figsize=(10, 8))
ax = fig.add_subplot(111, projection="3d")

Re = earth.radius_km
u = np.linspace(0, 2 * np.pi, 36)
v = np.linspace(0, np.pi, 18)
ax.plot_wireframe(
    Re * np.outer(np.cos(u), np.sin(v)),
    Re * np.outer(np.sin(u), np.sin(v)),
    Re * np.outer(np.ones_like(u), np.cos(v)),
    color="steelblue", alpha=0.3, linewidth=0.5,
)
ax.plot(positions[:, 0], positions[:, 1], positions[:, 2], "crimson", lw=1.2, label="Orbit")
ax.scatter(*positions[0], color="green", s=40, zorder=5, label="Start")
ax.set_xlabel("X (km)")
ax.set_ylabel("Y (km)")
ax.set_zlabel("Z (km)")
ax.set_title("LEO Orbit - 3D Trajectory")
ax.legend()

# ---------------------------------------------------------------------------
# 7. Plot: Orbital elements over time
# ---------------------------------------------------------------------------
times_min = np.array(traj.times) / 60.0
fig2, axes = plt.subplots(2, 2, figsize=(12, 8), sharex=True)
fig2.suptitle("Orbital Elements over One Period", fontsize=14)

for ax, vals, label in zip(
    axes.flat,
    [
        [k.a for k in kep_states],
        [k.e for k in kep_states],
        [k.inclination for k in kep_states],
        [k.right_ascension_of_ascending_node for k in kep_states],
    ],
    ["Semi-major axis (km)", "Eccentricity", "Inclination (deg)", "RAAN (deg)"],
):
    ax.plot(times_min, vals)
    ax.set_ylabel(label)
    ax.set_title(label.split("(")[0].strip())
    ax.ticklabel_format(useOffset=False, axis="y")
axes[1, 0].set_xlabel("Time (min)")
axes[1, 1].set_xlabel("Time (min)")
fig2.tight_layout()
plt.show()
