"""Constrained Comms Links — multi-constraint ground-station access.

Demonstrates low-level access primitives from ``leibniz._native``:

  - ``StateProvider`` endpoints (trajectory observer, ground-station target)
  - ``AccessConstraint`` composition (elevation, range, line-of-sight, solar exclusion)
  - ``compute_access_windows`` with ``AccessConfig`` tuning
  - Before/after window metrics when stacking link constraints

The run is assertion-backed (nonzero exit on failure) and prints useful
contact statistics with comparison plots.
"""

import math

import matplotlib.pyplot as plt
import numpy as np

from _init_spice import init_spice

init_spice()

import leibniz._native as _native
from leibniz.api import (
    Context,
    IntegratorConfig,
    Scenario,
    Spacecraft,
    SpacecraftState,
    run_simulation,
)
from leibniz.api.mission.ground_stations import get_ground_station

# ---------------------------------------------------------------------------
# 1. Propagate a sun-synchronous LEO spacecraft (observer)
# ---------------------------------------------------------------------------
print("=== Constrained Comms Link Access ===")

ctx = Context.spice()
earth = ctx.bodies().get("earth")
R = earth.radius_km

alt_km = 600.0
r = R + alt_km
v = math.sqrt(earth.mu / r)
inc = math.radians(97.8)

scenario = (
    Scenario(epoch=0.0)
    .add_body("earth", central=True)
    .add_body("sun")
    .set_two_body(body="earth")
)

spacecraft = Spacecraft("comms-sat", mass_kg=500.0, area_m2=10.0)
state = SpacecraftState.translational(
    [r, 0.0, 0.0, 0.0, v * math.cos(inc), v * math.sin(inc)],
    epoch=0.0,
)

period_s = 2.0 * math.pi * math.sqrt(r**3 / earth.mu)
duration_s = period_s * 2.0
traj = run_simulation(
    scenario,
    [(spacecraft, state)],
    time_span=(0.0, duration_s),
    num_points=1200,
    ctx=ctx,
    config=IntegratorConfig(rtol=1e-10),
)["comms-sat"].trajectory
print(f"  Orbit: {alt_km:.0f} km SSO, period={period_s / 60.0:.1f} min")
print(f"  Propagated: {traj.n_points} points over {duration_s / 3600.0:.2f} h")

# ---------------------------------------------------------------------------
# 2. Native providers and link constraints
# ---------------------------------------------------------------------------
station = get_ground_station("gs_dss14")
native_station = station.to_native()

observer = _native.StateProvider.from_trajectory(traj)
target = _native.StateProvider.ground_station(
    station.code or station.name,
    station.lat_deg,
    station.lon_deg,
    min_elevation_deg=station.min_elevation_deg,
    alt_km=station.alt_km,
    body=station.body_name,
    body_radius_km=station.body_radius_km,
)

time_span = observer.time_bounds()
sample_step_s = 20.0
config = _native.AccessConfig(brent_tol_s=1e-3, brent_max_iter=50, tca_tol_s=1.0, tca_max_iter=50)

elevation = _native.AccessConstraint.elevation(native_station)
max_range_km = 2_000.0
range_limit = _native.AccessConstraint.range(max_range_km)
earth_los = _native.AccessConstraint.line_of_sight("earth", R)
sun = _native.StateProvider.celestial_body("sun", ctx.native)
solar_exclusion_deg = 15.0
solar_exclusion = _native.AccessConstraint.angular_separation(sun, solar_exclusion_deg)

baseline_constraints = [elevation]
stacked_constraints = [
    elevation.and_also(range_limit).and_also(earth_los).and_also(solar_exclusion),
]


def summarize(label: str, windows) -> tuple[int, float]:
    count = len(windows)
    total_s = sum(w.duration_s for w in windows)
    print(f"\n--- {label} ---")
    print(f"  windows: {count}, total contact: {total_s / 60.0:.2f} min")
    if windows:
        best = min(windows, key=lambda w: w.tca_range_km)
        print(
            f"  closest pass: range={best.tca_range_km:.1f} km at "
            f"ET={best.tca_epoch_et:.1f} s (max elev "
            f"{best.max_elevation_deg if best.max_elevation_deg is not None else 'n/a'} deg)"
        )
    return count, total_s


def intervals_are_contained(inner, outer, *, tol_s: float = 1e-2) -> bool:
    """Return whether every inner interval lies within an outer interval."""
    return all(
        any(
            candidate.start_epoch_et >= container.start_epoch_et - tol_s
            and candidate.end_epoch_et <= container.end_epoch_et + tol_s
            for container in outer
        )
        for candidate in inner
    )


# ---------------------------------------------------------------------------
# 3. Baseline (elevation only) vs fully constrained link budget
# ---------------------------------------------------------------------------
baseline_windows = _native.compute_access_windows(
    observer,
    target,
    baseline_constraints,
    time_span,
    ctx.native,
    sample_step_s=sample_step_s,
    config=config,
)
stacked_windows = _native.compute_access_windows(
    observer,
    target,
    stacked_constraints,
    time_span,
    ctx.native,
    sample_step_s=sample_step_s,
    config=config,
)

base_count, base_total_s = summarize("elevation mask only", baseline_windows)
stack_count, stack_total_s = summarize(
    f"elevation + range<{max_range_km:.0f} km + Earth LOS + Sun>{solar_exclusion_deg:.0f} deg",
    stacked_windows,
)

retained_frac = stack_total_s / base_total_s if base_total_s > 0.0 else 0.0
print(
    f"\n  constraint stack retained {100.0 * retained_frac:.1f}% of baseline "
    f"contact time in {stack_count} segment(s) from {base_count} baseline pass(es)"
)

# ---------------------------------------------------------------------------
# 4. Smoke-test assertions
# ---------------------------------------------------------------------------
assert base_count >= 1, "LEO SSO should produce at least one elevation pass"
assert stack_count >= 1, "the constrained link should retain nonzero contact"
assert intervals_are_contained(stacked_windows, baseline_windows), \
    "every constrained interval must remain inside a baseline elevation pass"
assert stack_total_s < base_total_s - 1.0, \
    "the binding constraint stack must strictly reduce baseline contact"
assert all(w.duration_s > 0.0 for w in baseline_windows + stacked_windows), \
    "every reported window must have positive duration"
assert all(w.tca_range_km <= max_range_km + 1e-3 for w in stacked_windows), \
    "range constraint must bound TCA range in constrained windows"

print("\nAll constrained comms link invariants hold")

# ---------------------------------------------------------------------------
# 5. Plot: baseline vs constrained access windows and metrics
# ---------------------------------------------------------------------------
fig, axes = plt.subplots(1, 3, figsize=(15, 4.5))

row_labels = ["Elevation only", "Fully constrained"]
row_colors = ["tab:blue", "tab:orange"]
window_sets = [baseline_windows, stacked_windows]

ax_gantt = axes[0]
for row, (windows, color, label) in enumerate(
    zip(window_sets, row_colors, row_labels),
):
    for w in windows:
        start_min = w.start_epoch_et / 60.0
        duration_min = w.duration_s / 60.0
        ax_gantt.barh(row, duration_min, left=start_min, height=0.6, color=color, alpha=0.85)

ax_gantt.set_yticks(range(len(row_labels)))
ax_gantt.set_yticklabels(row_labels)
ax_gantt.set_xlabel("Time (min)")
ax_gantt.set_title("Contact Windows")
ax_gantt.grid(True, alpha=0.3, axis="x")
ax_gantt.invert_yaxis()

ax_metrics = axes[1]
metric_x = np.arange(2)
width = 0.35
ax_metrics.bar(
    metric_x - width / 2,
    [base_count, stack_count],
    width,
    color=row_colors,
    alpha=0.85,
    label="Window segments",
)
ax_metrics.bar(
    metric_x + width / 2,
    [base_total_s / 60.0, stack_total_s / 60.0],
    width,
    color=row_colors,
    alpha=0.45,
    label="Contact time (min)",
)
ax_metrics.set_xticks(metric_x)
ax_metrics.set_xticklabels(["Baseline", "Constrained"])
ax_metrics.set_title("Window Segments and Contact Duration")
ax_metrics.legend(fontsize=8)
ax_metrics.grid(True, alpha=0.3, axis="y")

ax_range = axes[2]
if baseline_windows:
    base_ranges = [w.tca_range_km for w in baseline_windows]
    stack_ranges = [w.tca_range_km for w in stacked_windows] or [np.nan]
    pass_ids = np.arange(1, len(base_ranges) + 1)
    ax_range.plot(pass_ids, base_ranges, "o-", color=row_colors[0], label="Baseline passes")
    if stacked_windows:
        stack_ids = np.arange(1, len(stack_ranges) + 1)
        ax_range.plot(
            stack_ids,
            stack_ranges,
            "s-",
            color=row_colors[1],
            label="Constrained passes",
        )
    ax_range.axhline(max_range_km, color="gray", ls="--", lw=1, label=f"Range limit ({max_range_km:.0f} km)")
    ax_range.set_xlabel("Pass index")
    ax_range.set_ylabel("TCA range (km)")
    ax_range.set_title("Closest-Approach Range per Pass")
    ax_range.legend(fontsize=8)
    ax_range.grid(True, alpha=0.3)
else:
    ax_range.text(0.5, 0.5, "No passes to plot", ha="center", va="center", transform=ax_range.transAxes)
    ax_range.set_axis_off()

fig.suptitle(f"Constrained Link Access — {station.name or station.code}", fontsize=12)
fig.tight_layout()

plt.show()
