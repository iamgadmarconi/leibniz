"""Coverage Analysis -- ground station access and sensor footprints.

Demonstrates:
  - Ground track with DSN station locations
  - Ground station access window timeline (Gantt chart)
  - Terminator (day/night boundary) overlay
"""

import matplotlib.pyplot as plt
import numpy as np

from _init_spice import init_spice

init_spice()

import math

from leibniz.api import Context, Propagator, Scenario, Spacecraft, SpacecraftState, Frames
from leibniz.api.dynamics.propagator import IntegratorConfig
from leibniz.api.mission.instruments.instrument import Instrument
from leibniz.api.analysis.coverage import CoverageAnalyzer
from leibniz.api.mission.ground_stations import get_ground_station

ctx = Context()
earth = ctx.bodies().get("earth")
R = earth.radius_km

# ---------------------------------------------------------------------------
# 1. Propagate a sun-synchronous LEO orbit
# ---------------------------------------------------------------------------
print("=== Coverage Analysis Example ===")

alt = 600.0
r = R + alt
v = math.sqrt(earth.mu / r)
inc = math.radians(97.8)

scenario = (
    Scenario(epoch=0.0)
    .add_body("earth", central=True)
    .add_body("sun")
    .set_two_body(body="earth")
    .add_gravity("earth", degree=4)
)

camera = Instrument.circular("nadir_cam", half_angle_deg=30, pointing="nadir")
spacecraft = Spacecraft("obs-sat", mass_kg=500, area_m2=10).add_instrument(camera)
state = SpacecraftState.translational(
    [r, 0, 0, 0, v * math.cos(inc), v * math.sin(inc)],
    epoch=0.0,
)

period = 2 * math.pi * math.sqrt(r**3 / earth.mu)
result = Propagator(config=IntegratorConfig(rtol=1e-10)).propagate(
    scenario, spacecraft, state, time_span=(0, period * 3), num_points=1500, ctx=ctx,
)
traj = result.trajectory
print(f"  Orbit: {alt:.0f} km SSO, period={period / 60:.1f} min")
print(f"  Propagated: {traj.n_points} points over {traj.times[-1] / 3600:.1f} hours")

# ---------------------------------------------------------------------------
# 2. Ground track
# ---------------------------------------------------------------------------
frames = Frames("earth")
gt = frames.ground_track(traj, scenario=scenario, ctx=ctx, epoch_et=0.0)
print(f"  Ground track: {len(gt.latitudes)} points")

# ---------------------------------------------------------------------------
# 3. Ground station access windows
# ---------------------------------------------------------------------------
stations = [
    get_ground_station("gs_dss14"),
    get_ground_station("gs_dss43"),
    get_ground_station("gs_dss63"),
]
station_labels = ["Goldstone (DSS-14)", "Canberra (DSS-43)", "Madrid (DSS-63)"]
station_colors = ["tab:blue", "tab:green", "tab:orange"]

analyzer = CoverageAnalyzer(reference_body="earth", body_radius_km=R)

print("\n  Computing access windows...")
try:
    windows_raw = analyzer.access_windows(
        traj, stations, scenario=scenario, ctx=ctx, sample_step_s=30.0,
    )
except Exception as e:
    print(f"  Access windows failed: {e}")
    windows_raw = [[] for _ in stations]

# Parse access windows (adapt to native return type)
windows = []
for ws in windows_raw:
    parsed = []
    if ws:
        for w in ws:
            if hasattr(w, "start_time"):
                parsed.append((w.start_time, w.end_time))
            elif isinstance(w, dict):
                parsed.append((w["start_time"], w["end_time"]))
            elif isinstance(w, (list, tuple)) and len(w) >= 2:
                parsed.append((w[0], w[1]))
    windows.append(parsed)

for label, ws in zip(station_labels, windows):
    total = sum(e - s for s, e in ws)
    print(f"  {label}: {len(ws)} pass(es), {total / 60:.1f} min total contact")

# ---------------------------------------------------------------------------
# 4. Plot: Ground track with stations
# ---------------------------------------------------------------------------
fig, ax = plt.subplots(figsize=(14, 7))

times_arr = np.array(traj.times) / 60.0
sc = ax.scatter(gt.longitudes, gt.latitudes, c=times_arr, s=3, cmap="viridis", zorder=2)
plt.colorbar(sc, ax=ax, label="Time (min)", shrink=0.7)

if gt.terminator:
    term = np.array(gt.terminator)
    ax.plot(term[:, 1], term[:, 0], "r--", lw=1.5, alpha=0.6, label="Terminator")

for station, label, color in zip(stations, station_labels, station_colors):
    ax.plot(station.lon_deg, station.lat_deg, "^", color=color, ms=12, zorder=5)
    ax.annotate(label, (station.lon_deg, station.lat_deg), fontsize=7,
                xytext=(5, 5), textcoords="offset points")

ax.set_xlabel("Longitude (deg)")
ax.set_ylabel("Latitude (deg)")
ax.set_title("Ground Track with DSN Station Locations")
ax.set_xlim(-180, 180)
ax.set_ylim(-90, 90)
ax.grid(True, alpha=0.3)
ax.legend(fontsize=8)
fig.tight_layout()

# ---------------------------------------------------------------------------
# 5. Plot: Access window Gantt chart
# ---------------------------------------------------------------------------
fig2, ax2 = plt.subplots(figsize=(12, 4))

for i, (label, ws, color) in enumerate(zip(station_labels, windows, station_colors)):
    for s, e in ws:
        ax2.barh(i, (e - s) / 60, left=s / 60, height=0.6, color=color, alpha=0.8)

ax2.set_yticks(range(len(station_labels)))
ax2.set_yticklabels(station_labels)
ax2.set_xlabel("Time (min)")
ax2.set_title("Ground Station Access Windows")
ax2.grid(True, alpha=0.3, axis="x")
ax2.invert_yaxis()
fig2.tight_layout()

plt.show()
