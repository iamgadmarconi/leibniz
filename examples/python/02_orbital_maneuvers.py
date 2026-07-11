"""Orbital Maneuvers — Hohmann transfer and circularization.

Demonstrates:
  - Planning impulsive burns at orbital events (periapsis, apoapsis)
  - Using objectives to target specific orbital elements
  - Executing a maneuver plan through the unified simulation API
  - Inspecting the planning result and maneuver report
"""

import matplotlib.pyplot as plt
import numpy as np

from _init_spice import init_spice

init_spice()

import math

from leibniz.api import (
    Context,
    IntegratorConfig,
    Scenario,
    Spacecraft,
    SpacecraftState,
    Planner,
    EventTrigger,
    circularize,
    set_apoapsis,
    set_periapsis,
    constraints,
    run_simulation,
)
from leibniz.api.dynamics.elements import CartesianElements, to_keplerian

ctx = Context.spice()
bodies = ctx.bodies()
earth = bodies.get("earth")
R_earth = earth.radius_km

# ---------------------------------------------------------------------------
# 1. Scenario: two-body Earth
# ---------------------------------------------------------------------------
scenario = (
    Scenario(epoch=0.0)
    .add_body("earth", central=True)
    .set_two_body(body="earth")
)

# ---------------------------------------------------------------------------
# 2. Initial orbit: 300 km circular LEO
# ---------------------------------------------------------------------------
r0 = R_earth + 300.0
v0 = (earth.mu / r0) ** 0.5
spacecraft = Spacecraft("sat", mass_kg=1000.0)
state = SpacecraftState.translational([r0, 0, 0, 0, v0, 0], epoch=0.0)

print("=== Initial orbit ===")
kep = to_keplerian(CartesianElements.from_list([r0, 0, 0, 0, v0, 0]), earth.mu)
print(f"  a = {kep.a:.2f} km  ({kep.a - R_earth:.0f} km alt)")
print(f"  e = {kep.e:.6f}")

# ---------------------------------------------------------------------------
# 3. Objective: raise apoapsis to 800 km altitude (Hohmann-like)
# ---------------------------------------------------------------------------
print("\n=== Planning: raise apoapsis to 800 km altitude ===")

planner = Planner()
planner.add_objective(set_apoapsis(R_earth + 800.0))
planner.set_constraints(constraints(max_burns=3, max_total_dv_km_s=1.0))

result = planner.solve(scenario, spacecraft, state, ctx=ctx, strategy="auto")

print(f"  Converged: {result.converged}")
print(f"  Recipe:    {result.recipe_used}")
print(f"  Commands:  {result.plan.command_count}")
for i, step in enumerate(result.steps):
    print(f"  Step {i}: {step.label}  dv={step.delta_v:.6f} km/s")

# ---------------------------------------------------------------------------
# 4. Execute the plan: propagate with maneuvers
# ---------------------------------------------------------------------------
print("\n=== Propagating with maneuver plan ===")
import math

period_transfer = 2 * math.pi * math.sqrt(((r0 + R_earth + 800) / 2) ** 3 / earth.mu)

prop_result = run_simulation(
    scenario,
    [(spacecraft, state)],
    time_span=(0, period_transfer * 2),
    num_points=1000,
    ctx=ctx,
    config=IntegratorConfig(method="dop853", rtol=1e-12, atol=1e-12),
    maneuver_plans={"sat": result.plan},
)["sat"]

traj = prop_result.trajectory
final = CartesianElements.from_list(traj.states[-1][:6])
kep_final = to_keplerian(final, earth.mu)

print(f"  Final orbit:")
print(f"    a = {kep_final.a:.2f} km")
print(f"    e = {kep_final.e:.6f}")
print(f"    periapsis alt = {kep_final.a * (1 - kep_final.e) - R_earth:.1f} km")
print(f"    apoapsis alt  = {kep_final.a * (1 + kep_final.e) - R_earth:.1f} km")

if prop_result.maneuver_report:
    report = prop_result.maneuver_report
    print(f"\n  Maneuver report: {len(report.outcomes)} burn(s) executed")
    for outcome in report.outcomes:
        import numpy as np
        dv_mag = float(np.linalg.norm(outcome.delta_v_mps))
        print(f"    {outcome.kind} at t={outcome.executed_epoch_et:.1f}s  dv={dv_mag:.1f} m/s  status={outcome.status}")

# ---------------------------------------------------------------------------
# 5. Circularize at the new apoapsis
# ---------------------------------------------------------------------------
print("\n=== Planning: circularize at apoapsis ===")

planner2 = Planner()
planner2.add_objective(circularize())

# Use the final state and update scenario epoch to match
scenario2_epoch = (traj.epoch_et or 0.0) + traj.times[-1]
final_state = SpacecraftState.translational(
    traj.states[-1][:6], epoch=scenario2_epoch
)
scenario2 = (
    Scenario(epoch=scenario2_epoch)
    .add_body("earth", central=True)
    .set_two_body(body="earth")
)

result2 = planner2.solve(scenario2, spacecraft, final_state, ctx=ctx)

print(f"  Converged: {result2.converged}")
for i, step in enumerate(result2.steps):
    print(f"  Step {i}: {step.label}  dv={step.delta_v:.6f} km/s")

circularized_result = run_simulation(
    scenario2,
    [(spacecraft, final_state)],
    time_span=(scenario2_epoch, scenario2_epoch + period_transfer),
    num_points=500,
    ctx=ctx,
    config=IntegratorConfig(method="dop853", rtol=1e-12, atol=1e-12),
    maneuver_plans={"sat": result2.plan},
)["sat"]
circularized = to_keplerian(
    CartesianElements.from_list(circularized_result.trajectory.states[-1][:6]),
    earth.mu,
)
print("  Circularized orbit:")
print(f"    altitude = {circularized.a - R_earth:.1f} km")
print(f"    e = {circularized.e:.8f}")

# ---------------------------------------------------------------------------
# 6. Also propagate the initial orbit (no maneuver) for comparison
# ---------------------------------------------------------------------------
period0 = 2 * math.pi * math.sqrt(r0**3 / earth.mu)
ref_result = run_simulation(
    scenario,
    [(spacecraft, state)],
    time_span=(0, period_transfer * 2),
    num_points=1000,
    ctx=ctx,
    config=IntegratorConfig(method="dop853", rtol=1e-12, atol=1e-12),
)["sat"]

# ---------------------------------------------------------------------------
# 7. Plot: Before vs after maneuver (2D x-y)
# ---------------------------------------------------------------------------
pos_ref = np.array([s[:3] for s in ref_result.trajectory.states])
pos_man = np.array([s[:3] for s in traj.states])

fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(14, 6))
fig.suptitle("Orbital Maneuver: Raise Apoapsis", fontsize=14)

# Left: 2D orbit view (x-y plane)
theta = np.linspace(0, 2 * np.pi, 100)
ax1.plot(R_earth * np.cos(theta), R_earth * np.sin(theta), "steelblue", lw=2, label="Earth")
ax1.plot(pos_ref[:, 0], pos_ref[:, 1], "k--", lw=0.8, alpha=0.5, label="Original orbit")
ax1.plot(pos_man[:, 0], pos_man[:, 1], "r-", lw=1, label="After burn")

# Mark burn location
if prop_result.maneuver_report and prop_result.maneuver_report.outcomes:
    burn_t = (
        prop_result.maneuver_report.outcomes[0].executed_epoch_et
        - (traj.epoch_et or 0.0)
    )
    burn_idx = int(np.argmin(np.abs(np.array(traj.times) - burn_t)))
    ax1.plot(pos_man[burn_idx, 0], pos_man[burn_idx, 1], "y*", ms=15, zorder=5, label="Burn")

ax1.set_xlabel("X (km)")
ax1.set_ylabel("Y (km)")
ax1.set_title("Orbit View (X-Y)")
ax1.legend(fontsize=8)
ax1.set_aspect("equal")
ax1.grid(True, alpha=0.3)

# Right: Altitude over time
r_ref = np.linalg.norm(pos_ref, axis=1) - R_earth
r_man = np.linalg.norm(pos_man, axis=1) - R_earth
t_min = np.array(traj.times) / 60
t_ref_min = np.array(ref_result.trajectory.times) / 60

ax2.plot(t_ref_min, r_ref, "k--", lw=1, label="Original")
ax2.plot(t_min, r_man, "r-", lw=1, label="After burn")
ax2.axhline(300, color="gray", ls=":", lw=0.5, label="300 km")
ax2.axhline(800, color="gray", ls=":", lw=0.5, label="800 km target")
ax2.set_xlabel("Time (min)")
ax2.set_ylabel("Altitude (km)")
ax2.set_title("Altitude Profile")
ax2.legend(fontsize=8)
ax2.grid(True, alpha=0.3)

plt.tight_layout()
plt.show()
