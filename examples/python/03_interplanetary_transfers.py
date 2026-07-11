"""Interplanetary Transfers -- Lambert solver and porkchop plots.

Demonstrates:
  - Single-shot Lambert transfer between planets
  - Porkchop scan over departure/arrival windows
  - Gravity-assist flyby analysis
"""

import matplotlib.pyplot as plt
import numpy as np

from _init_spice import init_spice

init_spice()

from leibniz.api import Context, Transfer

ctx = Context.spice()

# ---------------------------------------------------------------------------
# 1. Lambert transfer: Earth -> Mars
# ---------------------------------------------------------------------------
print("=== Lambert Transfer: Earth -> Mars ===")

transfer = (
    Transfer("earth", "mars", central_body="sun")
    .depart_at(0.0)
    .arrive_at(2.5e7)
    .set_direction("prograde")
    .set_path("short")
)

lambert = transfer.lambert(ctx=ctx)
print(f"  Departure C3:      {lambert.c3_departure:.2f} km^2/s^2")
print(f"  Arrival V_inf:     {lambert.v_inf_arrival_mag:.4f} km/s")
print(f"  Transfer time:     {lambert.tof_seconds / 86400:.1f} days")
print(f"  Departure V_inf:   [{', '.join(f'{v:.4f}' for v in lambert.v_inf_departure)}] km/s")

# Departure and arrival delta-V from/to circular parking orbits
dep_dv = transfer.departure_dv(altitude_km=200, ctx=ctx)
arr_dv = transfer.arrival_dv(altitude_km=300, ctx=ctx)
print(f"  Departure dv (200 km): {dep_dv.delta_v:.4f} km/s")
print(f"  Arrival dv (300 km):   {arr_dv.delta_v:.4f} km/s")

# ---------------------------------------------------------------------------
# 2. Porkchop plot: scan a launch window
# ---------------------------------------------------------------------------
print("\n=== Porkchop Scan ===")

porkchop = transfer.porkchop(
    ctx=ctx,
    departure_window_days=60,
    arrival_window_days=60,
    departure_grid_size=11,
    arrival_grid_size=11,
)

print(f"  Grid size:         {porkchop.c3_departure_grid.shape}")
print(f"  Best departure C3: {porkchop.best_c3_departure:.2f} km^2/s^2")
print(f"  Best arrival Vinf: {porkchop.best_v_inf_arrival:.4f} km/s")
print(f"  Best TOF:          {porkchop.best_tof_days:.1f} days")

# ---------------------------------------------------------------------------
# 3. Gravity-assist flyby analysis
# ---------------------------------------------------------------------------
print("\n=== Gravity Assist: Venus flyby ===")

v_inf_in = [5.0, 3.0, 1.0]

flyby = transfer.flyby(
    "venus",
    v_inf_in,
    ctx=ctx,
    periapsis_radius_km=6351.0 + 300,
)

print(f"  V_inf outgoing:   [{', '.join(f'{v:.4f}' for v in flyby.v_inf_out)}] km/s")
print(f"  V_inf magnitude:  {flyby.v_inf_mag:.4f} km/s")
print(f"  Turning angle:    {flyby.turning_angle_deg:.2f} deg")
print(f"  Eccentricity:     {flyby.eccentricity:.4f}")
print(f"  Periapsis:        {flyby.periapsis_radius_km:.1f} km")

# ---------------------------------------------------------------------------
# 4. Porkchop contour plots
# ---------------------------------------------------------------------------
dep_idx = np.arange(porkchop.c3_departure_grid.shape[1])
arr_idx = np.arange(porkchop.c3_departure_grid.shape[0])

fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(14, 6))
fig.suptitle("Earth-Mars Porkchop Plot", fontsize=15)

cf1 = ax1.contourf(dep_idx, arr_idx, porkchop.c3_departure_grid, levels=20, cmap="viridis")
fig.colorbar(cf1, ax=ax1, label=r"C3 (km$^2$/s$^2$)")
ax1.plot(porkchop.best_departure_index, porkchop.best_arrival_index, "r*", ms=14)
ax1.set_xlabel("Departure Epoch Index")
ax1.set_ylabel("Arrival Epoch Index")
ax1.set_title("Departure C3")

cf2 = ax2.contourf(dep_idx, arr_idx, porkchop.v_inf_arrival_grid, levels=20, cmap="magma")
fig.colorbar(cf2, ax=ax2, label=r"V$_{\infty}$ (km/s)")
ax2.plot(porkchop.best_departure_index, porkchop.best_arrival_index, "r*", ms=14)
ax2.set_xlabel("Departure Epoch Index")
ax2.set_ylabel("Arrival Epoch Index")
ax2.set_title(r"Arrival V$_{\infty}$")

plt.tight_layout()
plt.show()
