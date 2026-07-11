"""Inter-Satellite Relay Visibility -- geometric vs Earth-occluded access.

Demonstrates:
  - Propagating a relay pair in co-planar circular orbits
  - Inter-satellite access with pure geometry (no occluders)
  - Inter-satellite access with Earth occlusion
  - Occluded visibility is contained within geometric visibility
  - Gantt timelines and access-duration comparison plots
"""

import math

import matplotlib.pyplot as plt
import numpy as np

from _init_spice import init_spice

init_spice()

from leibniz.api import (
    Context,
    IntegratorConfig,
    Scenario,
    Spacecraft,
    SpacecraftState,
    run_simulation,
)
from leibniz.api.analysis.coverage import CoverageAnalyzer


def circular_state(radius_km: float, phase_rad: float, mu: float, *, epoch: float = 0.0):
    """Equatorial circular orbit at the given radius and true anomaly."""
    n = math.sqrt(mu / radius_km**3)
    speed = radius_km * n
    c, s = math.cos(phase_rad), math.sin(phase_rad)
    return SpacecraftState.translational(
        [
            radius_km * c,
            radius_km * s,
            0.0,
            -speed * s,
            speed * c,
            0.0,
        ],
        epoch=epoch,
    )


def access_summary(windows, duration_s: float) -> tuple[int, float, float]:
    """Return window count, total access seconds, and percent of span."""
    total_s = sum(w.end_epoch_et - w.start_epoch_et for w in windows)
    pct = 100.0 * total_s / duration_s if duration_s > 0.0 else 0.0
    return len(windows), total_s, pct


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


def compare_access(
    analyzer: CoverageAnalyzer,
    traj_a,
    traj_b,
    *,
    scenario: Scenario,
    ctx: Context,
    duration_s: float,
    label: str,
    sample_step_s: float = 30.0,
) -> tuple[list, list, tuple[int, float, float], tuple[int, float, float]]:
    geo_windows = analyzer.inter_satellite_access(
        traj_a,
        traj_b,
        scenario=scenario,
        ctx=ctx,
        occluder_bodies=[],
        sample_step_s=sample_step_s,
    )
    occ_windows = analyzer.inter_satellite_access(
        traj_a,
        traj_b,
        scenario=scenario,
        ctx=ctx,
        occluder_bodies=["earth"],
        sample_step_s=sample_step_s,
    )

    geo_summary = access_summary(geo_windows, duration_s)
    occ_summary = access_summary(occ_windows, duration_s)
    geo_n, geo_s, geo_pct = geo_summary
    occ_n, occ_s, occ_pct = occ_summary

    print(f"\n  {label}")
    print(f"    Geometric (no occluders): {geo_n} window(s), "
          f"{geo_s / 60:.1f} min ({geo_pct:.1f}% of span)")
    print(f"    Earth-occluded:           {occ_n} window(s), "
          f"{occ_s / 60:.1f} min ({occ_pct:.1f}% of span)")

    assert intervals_are_contained(occ_windows, geo_windows), (
        "every Earth-occluded interval must remain inside geometric visibility"
    )
    assert occ_s <= geo_s + 1.0, (
        f"Earth-occluded access ({occ_s:.1f} s) exceeds geometric ({geo_s:.1f} s)"
    )

    return geo_windows, occ_windows, geo_summary, occ_summary


def plot_visibility_case(
    ax_gantt,
    *,
    row_offset: int,
    case_label: str,
    duration_s: float,
    geo_windows,
    occ_windows,
) -> None:
    """Draw geometric vs occluded windows on adjacent Gantt rows."""
    duration_min = duration_s / 60.0
    colors = ["tab:blue", "tab:orange"]
    for row, (windows, color, mode) in enumerate(
        zip([geo_windows, occ_windows], colors, ["Geometric", "Earth-occluded"]),
    ):
        y = row_offset + row
        for w in windows:
            start_min = w.start_epoch_et / 60.0
            span_min = (w.end_epoch_et - w.start_epoch_et) / 60.0
            ax_gantt.barh(y, span_min, left=start_min, height=0.7, color=color, alpha=0.85)
        ax_gantt.text(
            -0.02 * duration_min,
            y,
            f"{case_label}\n{mode}" if row == 0 else mode,
            ha="right",
            va="center",
            fontsize=8,
        )


ctx = Context.spice()
earth = ctx.bodies().get("earth")

scenario = (
    Scenario(epoch=0.0)
    .add_body("earth", central=True)
    .set_two_body(body="earth")
)

analyzer = CoverageAnalyzer(body_radius_km=earth.radius_km)


def propagate_relay(spacecraft_id: str, state: SpacecraftState, duration_s: float, n_points: int):
    return run_simulation(
        scenario,
        [(Spacecraft(spacecraft_id, mass_kg=500.0, area_m2=10.0), state)],
        time_span=(0.0, duration_s),
        num_points=n_points,
        ctx=ctx,
        config=IntegratorConfig(rtol=1e-10, atol=1e-10),
    )[spacecraft_id].trajectory

print("=== Inter-Satellite Relay Visibility ===")
print(f"  Earth radius: {earth.radius_km:.1f} km")

# ---------------------------------------------------------------------------
# 1. High-altitude relay pair (90 deg phase) — line of sight clears Earth
# ---------------------------------------------------------------------------
radius_high = 12000.0
period_high = 2.0 * math.pi * math.sqrt(radius_high**3 / earth.mu)
duration = period_high
n_points = 200

state_a = circular_state(radius_high, 0.0, earth.mu)
state_b = circular_state(radius_high, math.pi / 2.0, earth.mu)

traj_a = propagate_relay("relay-a-high", state_a, duration, n_points)
traj_b = propagate_relay("relay-b-high", state_b, duration, n_points)

print("\n  Case 1: MEO relay pair (12,000 km, 90 deg separation)")
print(f"    Orbit period: {period_high / 60:.1f} min, samples: {n_points}")

case1 = compare_access(
    analyzer,
    traj_a,
    traj_b,
    scenario=scenario,
    ctx=ctx,
    duration_s=duration,
    label="Relay link (LOS clears Earth limb)",
)
case1_duration = duration

# ---------------------------------------------------------------------------
# 2. Low opposing pair (180 deg phase) — geometric LOS blocked by Earth
# ---------------------------------------------------------------------------
radius_low = 7000.0
period_low = 2.0 * math.pi * math.sqrt(radius_low**3 / earth.mu)
duration = period_low

state_a = circular_state(radius_low, 0.0, earth.mu)
state_b = circular_state(radius_low, math.pi, earth.mu)

traj_a = propagate_relay("relay-a-low", state_a, duration, n_points)
traj_b = propagate_relay("relay-b-low", state_b, duration, n_points)

print("\n  Case 2: Low relay pair (7,000 km, 180 deg separation)")
print(f"    Orbit period: {period_low / 60:.1f} min, samples: {n_points}")

case2 = compare_access(
    analyzer,
    traj_a,
    traj_b,
    scenario=scenario,
    ctx=ctx,
    duration_s=duration,
    label="Opposing sats (Earth between them)",
)
case2_duration = duration

assert len(case1[0]) == len(case1[1]) == 1, \
    "the high relay pair must have one continuous geometric and occluded window"
assert abs(case1[2][1] - case1_duration) <= 1.0, \
    "the high relay pair's geometric window must span the simulation"
assert abs(case1[3][1] - case1_duration) <= 1.0, \
    "Earth must not reduce the high relay pair's full-span visibility"
assert len(case2[0]) == 1 and abs(case2[2][1] - case2_duration) <= 1.0, \
    "the opposing low relay pair must have one full-span geometric window"
assert not case2[1], "Earth must fully occlude the opposing low relay pair"

print("\n  All visibility checks passed.")

# ---------------------------------------------------------------------------
# 3. Plot: geometric vs Earth-occluded visibility windows
# ---------------------------------------------------------------------------
cases = [
    ("Case 1: MEO 90 deg", case1_duration, case1),
    ("Case 2: Low 180 deg", case2_duration, case2),
]

fig, (ax_gantt, ax_bars) = plt.subplots(
    2,
    1,
    figsize=(12, 7),
    gridspec_kw={"height_ratios": [2.5, 1]},
)

bar_labels = []
geo_minutes = []
occ_minutes = []
for case_idx, (case_label, duration_s, case_data) in enumerate(cases):
    geo_windows, occ_windows, geo_summary, occ_summary = case_data
    plot_visibility_case(
        ax_gantt,
        row_offset=case_idx * 2,
        case_label=case_label,
        duration_s=duration_s,
        geo_windows=geo_windows,
        occ_windows=occ_windows,
    )
    bar_labels.append(case_label.split(":")[0])
    geo_minutes.append(geo_summary[1] / 60.0)
    occ_minutes.append(occ_summary[1] / 60.0)

ax_gantt.set_yticks([0, 1, 2, 3])
ax_gantt.set_yticklabels([])
ax_gantt.set_xlabel("Time (min)")
ax_gantt.set_title("Inter-Satellite Relay Visibility Windows")
ax_gantt.grid(True, alpha=0.3, axis="x")
ax_gantt.invert_yaxis()

x = np.arange(len(cases))
width = 0.35
ax_bars.bar(x - width / 2, geo_minutes, width, color="tab:blue", alpha=0.85, label="Geometric")
ax_bars.bar(x + width / 2, occ_minutes, width, color="tab:orange", alpha=0.85, label="Earth-occluded")
ax_bars.set_xticks(x)
ax_bars.set_xticklabels(bar_labels)
ax_bars.set_ylabel("Total access (min)")
ax_bars.set_title("Access Duration Comparison")
ax_bars.legend(fontsize=8)
ax_bars.grid(True, alpha=0.3, axis="y")
fig.tight_layout()

plt.show()
