"""Orbital Maneuvers — Hohmann transfer and circularization.

Demonstrates:
  - Planning impulsive burns at orbital events (periapsis, apoapsis)
  - Using objectives to target specific orbital elements
  - Executing a maneuver plan through the propagator
  - Inspecting the planning result and maneuver report
"""

from _init_spice import init_spice

init_spice()

from leibniz.api import (
    Context,
    Propagator,
    Scenario,
    Spacecraft,
    SpacecraftState,
    Planner,
    EventTrigger,
    circularize,
    set_apoapsis,
    set_periapsis,
    constraints,
)
from leibniz.api.dynamics.elements import CartesianElements, to_keplerian
from leibniz.api.dynamics.propagator import IntegratorConfig

ctx = Context()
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

propagator = Propagator(
    config=IntegratorConfig(method="dop853", rtol=1e-12, atol=1e-12)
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
planner.add_impulsive_burn(0.1, 0.0, 0.0, frame="vnb", at_periapsis=True)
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

prop_result = propagator.propagate(
    scenario,
    spacecraft,
    state,
    time_span=(0, period_transfer * 2),
    num_points=1000,
    ctx=ctx,
    maneuver_plan=result.plan,
)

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
planner2.add_impulsive_burn(0.1, 0.0, 0.0, frame="vnb", at_apoapsis=True)
planner2.add_objective(circularize())

# Use the final state and update scenario epoch to match
final_state = SpacecraftState.translational(
    traj.states[-1][:6], epoch=traj.times[-1]
)
scenario2 = (
    Scenario(epoch=traj.times[-1])
    .add_body("earth", central=True)
    .set_two_body(body="earth")
)

result2 = planner2.solve(scenario2, spacecraft, final_state, ctx=ctx)

print(f"  Converged: {result2.converged}")
for i, step in enumerate(result2.steps):
    print(f"  Step {i}: {step.label}  dv={step.delta_v:.6f} km/s")
