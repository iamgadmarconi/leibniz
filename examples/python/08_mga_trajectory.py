"""Multi-Gravity Assist -- trajectory optimization with visualization.

Demonstrates:
  - Enumerating valid MGA flyby sequences
  - Optimizing an interplanetary MGA trajectory
  - Propagating the optimized solution
  - 2D heliocentric trajectory plot with body orbits
  - Delta-V breakdown bar chart
"""

import matplotlib.pyplot as plt
import numpy as np

from _init_spice import init_spice

init_spice()

from leibniz.api import Context, Transfer
from leibniz.api.dynamics.transfers import MgaOptimizeConfig

ctx = Context.spice()

# ---------------------------------------------------------------------------
# 1. Set up transfer and enumerate sequences
# ---------------------------------------------------------------------------
print("=== MGA: Earth -> Mars via inner planets ===")

transfer = Transfer("earth", "mars", central_body="sun").depart_at(0.0)

sequences = transfer.enumerate_sequences(
    ctx=ctx,
    flyby_candidates=["venus", "earth"],
    max_flybys=2,
)

print(f"  Valid sequences: {len(sequences.sequences)}")
for seq in sequences.sequences[:8]:
    print(f"    {' -> '.join(seq)}")

if not sequences.sequences:
    print("  No valid sequences found. Exiting.")
    exit()

# Pick a sequence with at least one flyby
seq = None
for s in sequences.sequences:
    if len(s) > 2:
        seq = s
        break
if seq is None:
    seq = sequences.sequences[0]

print(f"\n  Optimizing: {' -> '.join(seq)}")

# ---------------------------------------------------------------------------
# 2. Optimize
# ---------------------------------------------------------------------------
n_legs = len(seq) - 1
config = MgaOptimizeConfig(
    launch_vinf_bounds=[0.0, 10.0],
    tof_bounds_per_leg_days=[[30, 400]] * n_legs,
    population_size=64,
    generations=300,
    seed=42,
)

try:
    opt_result = transfer.optimize_mga(
        seq,
        ctx=ctx,
        config=config,
        launch_window=(0.0, 3.156e7),
    )
except Exception as e:
    print(f"  Optimization failed: {e}")
    print("  Showing empty plots.")
    plt.figure()
    plt.text(0.5, 0.5, "MGA optimization did not converge", ha="center", va="center", fontsize=14)
    plt.show()
    exit()

# Extract the best solution
solutions = opt_result.solutions if hasattr(opt_result, "solutions") else [opt_result]
solution = solutions[0] if isinstance(solutions, list) and solutions else opt_result

print(f"\n=== Optimization Result ===")
print(f"  Feasible:      {solution.feasible}")
print(f"  Total dV:      {solution.total_dv:.4f} km/s")
print(f"  Departure dV:  {solution.departure_dv:.4f} km/s")
print(f"  Arrival dV:    {solution.arrival_dv:.4f} km/s")
print(f"  Total TOF:     {solution.total_tof_days:.1f} days")

if hasattr(solution, "legs"):
    for i, leg in enumerate(solution.legs):
        print(f"  Leg {i}: {leg.departure_body} -> {leg.arrival_body}  tof={leg.tof_days:.1f} d  dsm_dv={leg.dsm_dv:.4f} km/s")

if hasattr(solution, "flybys"):
    for i, fb in enumerate(solution.flybys):
        print(f"  Flyby {i}: {fb.body}  rp={fb.periapsis_radius_km:.0f} km  turn={fb.turning_angle_deg:.1f} deg")

# ---------------------------------------------------------------------------
# 3. Propagate solution
# ---------------------------------------------------------------------------
print("\n=== Propagating solution ===")

try:
    propagation = transfer.propagate_mga(solution, ctx=ctx, samples_per_leg=300)
    has_propagation = True
    print(f"  Trajectory: {propagation.trajectory.n_points} points")
    print(f"  Body ephemeris: {list(propagation.body_ephemeris.keys())}")
except Exception as e:
    print(f"  Propagation failed: {e}")
    has_propagation = False

# ---------------------------------------------------------------------------
# 4. Plot: 2D heliocentric trajectory
# ---------------------------------------------------------------------------
AU_KM = 1.496e8

fig, ax = plt.subplots(figsize=(10, 10))
ax.set_aspect("equal")

if has_propagation:
    # Plot body ephemeris orbits
    colors_body = {"earth": "tab:blue", "venus": "tab:orange", "mars": "tab:red", "jupiter": "tab:brown"}
    for body_name, body_traj in propagation.body_ephemeris.items():
        pos = np.array([s[:3] for s in body_traj.states]) / AU_KM
        color = colors_body.get(body_name, "gray")
        ax.plot(pos[:, 0], pos[:, 1], "--", color=color, lw=0.8, alpha=0.5, label=f"{body_name} orbit")

    # Plot trajectory legs in different colors
    traj_states = np.array(propagation.trajectory.states)
    pos_all = traj_states[:, :3] / AU_KM
    ax.plot(pos_all[:, 0], pos_all[:, 1], "k-", lw=1.5, label="MGA trajectory")

    # Mark departure and arrival
    ax.plot(pos_all[0, 0], pos_all[0, 1], "go", ms=10, zorder=5, label="Departure")
    ax.plot(pos_all[-1, 0], pos_all[-1, 1], "rs", ms=10, zorder=5, label="Arrival")

# Sun at origin
ax.plot(0, 0, "*", color="gold", ms=20, zorder=10, label="Sun")

ax.set_xlabel("X (AU)")
ax.set_ylabel("Y (AU)")
ax.set_title(f"MGA Trajectory: {' -> '.join(seq)}")
ax.legend(loc="upper left", fontsize=8)
ax.grid(True, alpha=0.3)

# ---------------------------------------------------------------------------
# 5. Plot: Delta-V breakdown
# ---------------------------------------------------------------------------
fig2, ax2 = plt.subplots(figsize=(8, 5))

dv_labels = ["Departure"]
dv_values = [solution.departure_dv]

if hasattr(solution, "legs"):
    for i, leg in enumerate(solution.legs):
        if hasattr(leg, "dsm_dv") and leg.dsm_dv > 0.001:
            dv_labels.append(f"DSM (leg {i})")
            dv_values.append(leg.dsm_dv)

dv_labels.append("Arrival")
dv_values.append(solution.arrival_dv)

bars = ax2.bar(dv_labels, dv_values, color=["green"] + ["steelblue"] * (len(dv_labels) - 2) + ["red"])
for bar, val in zip(bars, dv_values):
    ax2.text(bar.get_x() + bar.get_width() / 2, bar.get_height() + 0.02, f"{val:.3f}", ha="center", fontsize=9)

ax2.set_ylabel("Delta-V (km/s)")
ax2.set_title(f"MGA Delta-V Breakdown (total: {solution.total_dv:.3f} km/s)")
ax2.grid(True, alpha=0.3, axis="y")

plt.tight_layout()
plt.show()
