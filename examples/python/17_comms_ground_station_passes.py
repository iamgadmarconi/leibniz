"""Ground Station Passes — contact windows for DSN sites.

Demonstrates:
  - Propagating a sun-synchronous LEO spacecraft
  - Looking up DSN ground stations from the catalog
  - Computing elevation-masked access windows via CoverageAnalyzer
  - Summarizing pass counts, durations, and max elevation per station
  - Ground track with DSN station markers and access-window Gantt chart

Requires SPICE kernels (see examples/python/_init_spice.py). The assertions at
the bottom make this example a smoke test (nonzero exit on failure).
"""

from _init_spice import init_spice

init_spice()

import math

import matplotlib.pyplot as plt
import numpy as np

from leibniz.api import Context, Frames, Propagator, Scenario, Spacecraft, SpacecraftState
from leibniz.api.analysis.coverage import CoverageAnalyzer
from leibniz.api.dynamics.propagator import IntegratorConfig
from leibniz.api.mission.ground_stations import get_ground_station

# ---------------------------------------------------------------------------
# 1. Runtime context and LEO sun-synchronous orbit
# ---------------------------------------------------------------------------
print("=== Ground Station Passes ===")

ctx = Context()
earth = ctx.bodies().get("earth")
R = earth.radius_km

alt_km = 600.0
r_km = R + alt_km
v_km_s = math.sqrt(earth.mu / r_km)
inc_rad = math.radians(97.8)

scenario = (
    Scenario(epoch=0.0)
    .add_body("earth", central=True)
    .add_body("sun")
    .set_two_body(body="earth")
    .add_gravity("earth", degree=4)
)

spacecraft = Spacecraft("comms-sat", mass_kg=500.0, area_m2=10.0)
state = SpacecraftState.translational(
    [r_km, 0.0, 0.0, 0.0, v_km_s * math.cos(inc_rad), v_km_s * math.sin(inc_rad)],
    epoch=0.0,
)

period_s = 2 * math.pi * math.sqrt(r_km**3 / earth.mu)
span_s = period_s * 3

result = Propagator(config=IntegratorConfig(rtol=1e-10)).propagate(
    scenario,
    spacecraft,
    state,
    time_span=(0.0, span_s),
    num_points=1500,
    ctx=ctx,
)
traj = result.trajectory
print(f"  Orbit: {alt_km:.0f} km SSO, period={period_s / 60.0:.1f} min")
print(f"  Propagated: {traj.n_points} points over {span_s / 3600.0:.1f} hours")

# ---------------------------------------------------------------------------
# 2. DSN ground stations and access-window search
# ---------------------------------------------------------------------------
stations = [
    get_ground_station("gs_dss14"),
    get_ground_station("gs_dss43"),
    get_ground_station("gs_dss63"),
]
labels = ["Goldstone (DSS-14)", "Canberra (DSS-43)", "Madrid (DSS-63)"]

analyzer = CoverageAnalyzer(body_radius_km=R)
windows_by_station = analyzer.access_windows(
    traj,
    stations,
    scenario=scenario,
    ctx=ctx,
    sample_step_s=30.0,
)

# ---------------------------------------------------------------------------
# 3. Pass summary
# ---------------------------------------------------------------------------
print("\n--- access passes ---")
total_passes = 0
total_contact_s = 0.0

for label, station, windows in zip(labels, stations, windows_by_station):
    contact_s = sum(w.duration_s for w in windows)
    total_passes += len(windows)
    total_contact_s += contact_s

    print(
        f"  {label}: {len(windows)} pass(es), "
        f"{contact_s / 60.0:.1f} min total contact "
        f"(mask >= {station.min_elevation_deg:.0f} deg)"
    )

    for i, w in enumerate(windows, start=1):
        max_el = w.max_elevation_deg
        max_el_str = f"{max_el:.1f} deg" if max_el is not None else "n/a"
        print(
            f"    pass {i}: {w.duration_s / 60.0:.1f} min, "
            f"max elevation {max_el_str}, "
            f"TCA range {w.tca_range_km:.0f} km"
        )

print(
    f"\n  Fleet total: {total_passes} pass(es), "
    f"{total_contact_s / 60.0:.1f} min contact over {len(stations)} stations"
)

# ---------------------------------------------------------------------------
# 4. Smoke-test assertions
# ---------------------------------------------------------------------------
assert traj.n_points >= 2, "trajectory must contain at least two samples"
assert len(windows_by_station) == len(stations), "one window list per station"

for station, windows in zip(stations, windows_by_station):
    for w in windows:
        assert w.end_epoch_et > w.start_epoch_et, "pass window must have positive span"
        assert w.duration_s > 0.0, "pass duration must be positive"
        assert w.tca_range_km > 0.0, "TCA range must be positive"
        max_el = w.max_elevation_deg
        if max_el is not None:
            assert max_el >= station.min_elevation_deg - 1e-6, (
                "max elevation must meet the station mask when reported"
            )

assert total_passes >= 1, "expected at least one DSN pass in the propagation span"
assert total_contact_s > 0.0, "expected nonzero fleet contact time"

print("\nAll ground-station pass invariants hold")

# ---------------------------------------------------------------------------
# 5. Plot: ground track with DSN stations and access-window Gantt chart
# ---------------------------------------------------------------------------
station_colors = ["tab:blue", "tab:green", "tab:orange"]

frames = Frames("earth")
gt = frames.ground_track(traj, scenario=scenario, ctx=ctx, epoch_et=0.0)

fig, ax = plt.subplots(figsize=(14, 7))
times_min = np.array(traj.times) / 60.0
sc = ax.scatter(gt.longitudes, gt.latitudes, c=times_min, s=3, cmap="viridis", zorder=2)
plt.colorbar(sc, ax=ax, label="Time (min)", shrink=0.7)

if gt.terminator:
    term = np.array(gt.terminator)
    ax.plot(term[:, 1], term[:, 0], "r--", lw=1.5, alpha=0.6, label="Terminator")

for station, label, color in zip(stations, labels, station_colors):
    ax.plot(station.lon_deg, station.lat_deg, "^", color=color, ms=12, zorder=5)
    ax.annotate(
        label,
        (station.lon_deg, station.lat_deg),
        fontsize=7,
        xytext=(5, 5),
        textcoords="offset points",
    )

ax.set_xlabel("Longitude (deg)")
ax.set_ylabel("Latitude (deg)")
ax.set_title("Ground Track with DSN Station Locations")
ax.set_xlim(-180, 180)
ax.set_ylim(-90, 90)
ax.grid(True, alpha=0.3)
ax.legend(fontsize=8, loc="upper left")
fig.subplots_adjust(right=0.88)

fig2, ax2 = plt.subplots(figsize=(12, 4))
for i, (label, windows, color) in enumerate(zip(labels, windows_by_station, station_colors)):
    for w in windows:
        start_min = w.start_epoch_et / 60.0
        duration_min = w.duration_s / 60.0
        ax2.barh(i, duration_min, left=start_min, height=0.6, color=color, alpha=0.8)

ax2.set_yticks(range(len(labels)))
ax2.set_yticklabels(labels)
ax2.set_xlabel("Time (min)")
ax2.set_title("Ground Station Access Windows")
ax2.grid(True, alpha=0.3, axis="x")
ax2.invert_yaxis()
fig2.tight_layout()

plt.show()
