"""Perturbation Effects -- comparing force models in LEO and GEO.

Demonstrates:
  - Side-by-side comparison of Keplerian vs J2 vs full perturbation models
  - Orbital element drift over 7 days
  - LEO: drag decay, J2 precession, SRP effects
  - GEO: J2 and lunisolar perturbation effects
"""

import matplotlib.pyplot as plt
import numpy as np

from _init_spice import init_spice

init_spice()

import math

from leibniz.api import Context, IntegratorConfig, Scenario, Spacecraft, SpacecraftState, run_simulation
from leibniz.api.dynamics.elements import CartesianElements, to_keplerian

ctx = Context.spice()
earth = ctx.bodies().get("earth")
R = earth.radius_km
mu = earth.mu

T_DAYS = 7
T_SEC = T_DAYS * 86400
N_PTS = 3000


def propagate_and_convert(scenario, state_vec, label):
    """Propagate and return times (days) + Keplerian element arrays."""
    sc = Spacecraft(label, mass_kg=1000, area_m2=20, cd=2.2, cr=1.2)
    st = SpacecraftState.translational(state_vec, epoch=0.0)
    traj = run_simulation(
        scenario,
        [(sc, st)],
        time_span=(0, T_SEC),
        num_points=N_PTS,
        ctx=ctx,
        config=IntegratorConfig(rtol=1e-12, atol=1e-12),
    )[label].trajectory
    t_days = np.array(traj.times) / 86400.0
    sma, ecc, inc, raan = [], [], [], []
    for s in traj.states:
        k = to_keplerian(CartesianElements.from_list(s[:6]), mu)
        sma.append(k.a)
        ecc.append(k.e)
        inc.append(k.inclination)
        raan.append(k.right_ascension_of_ascending_node)
    return t_days, np.array(sma), np.array(ecc), np.array(inc), np.array(raan)


# ============================================================================
# LEO: 400 km, 51.6 deg inclination
# ============================================================================
print("=== LEO Perturbation Comparison (400 km, i=51.6 deg) ===")

r_leo = R + 400
v_leo = math.sqrt(mu / r_leo)
inc_leo = math.radians(51.6)
state_leo = [r_leo, 0, 0, 0, v_leo * math.cos(inc_leo), v_leo * math.sin(inc_leo)]

# Keplerian
scen_kep = Scenario(epoch=0.0).add_body("earth", central=True).set_two_body(body="earth")
t, sma_k, ecc_k, inc_k, raan_k = propagate_and_convert(scen_kep, state_leo, "kep")
print(f"  Keplerian:  SMA const (endpoint drift = {sma_k[-1] - sma_k[0]:.6f} km)")

# J2 only
scen_j2 = Scenario(epoch=0.0).add_body("earth", central=True).set_two_body(body="earth").add_gravity("earth", degree=2)
t, sma_j2, ecc_j2, inc_j2, raan_j2 = propagate_and_convert(scen_j2, state_leo, "j2")
# Unwrap RAAN to handle 360->0 crossings
raan_j2 = np.unwrap(np.deg2rad(raan_j2))
raan_j2 = np.rad2deg(raan_j2)
raan_drift = raan_j2[-1] - raan_j2[0]
print(f"  J2:         RAAN drift = {raan_drift:.2f} deg over {T_DAYS} days ({raan_drift / T_DAYS:.2f} deg/day)")
print(f"              (literature: ~-5 deg/day for ISS orbit)")
# J2 causes short-period SMA oscillations (NOT secular drift)
sma_j2_amp = (np.max(sma_j2) - np.min(sma_j2)) / 2
print(f"              SMA oscillation amplitude: +/-{sma_j2_amp:.2f} km (J2 short-period, not decay)")

# Drag only (to isolate secular SMA decay from J2 oscillation)
scen_drag = Scenario(epoch=0.0).add_body("earth", central=True).set_two_body(body="earth").add_drag("earth")
t_d, sma_d, ecc_d, inc_d, raan_d = propagate_and_convert(scen_drag, state_leo, "drag")
drag_drift = sma_d[-1] - sma_d[0]
print(f"  Drag only:  SMA decay = {drag_drift * 1000:.1f} m over {T_DAYS} days ({drag_drift * 1000 / T_DAYS:.1f} m/day)")
print(f"              (exponential atmosphere model — lower density than NRLMSISE at 400 km)")

# Full: J2 + drag + SRP
scen_full = (
    Scenario(epoch=0.0)
    .add_body("earth", central=True)
    .add_body("sun")
    .set_two_body(body="earth")
    .add_gravity("earth", degree=4)
    .add_drag("earth")
    .add_srp("earth")
)
t, sma_f, ecc_f, inc_f, raan_f = propagate_and_convert(scen_full, state_leo, "full")
raan_f = np.rad2deg(np.unwrap(np.deg2rad(raan_f)))
raan_k = np.rad2deg(np.unwrap(np.deg2rad(raan_k)))

# ============================================================================
# GEO: 35786 km, 0.1 deg inclination
# ============================================================================
print("\n=== GEO Perturbation Comparison (35786 km, i=0.1 deg) ===")

r_geo = R + 35786
v_geo = math.sqrt(mu / r_geo)
inc_geo = math.radians(0.1)
state_geo = [r_geo, 0, 0, 0, v_geo * math.cos(inc_geo), v_geo * math.sin(inc_geo)]

# Keplerian
t_g, sma_gk, ecc_gk, inc_gk, raan_gk = propagate_and_convert(scen_kep, state_geo, "gkep")

# J2 + lunisolar
scen_geo = (
    Scenario(epoch=0.0)
    .add_body("earth", central=True)
    .add_body("sun")
    .add_body("moon")
    .set_two_body(body="earth")
    .add_gravity("earth", degree=2)
)
t_g, sma_gj, ecc_gj, inc_gj, raan_gj = propagate_and_convert(scen_geo, state_geo, "gj2")
raan_gk = np.rad2deg(np.unwrap(np.deg2rad(raan_gk)))
raan_gj = np.rad2deg(np.unwrap(np.deg2rad(raan_gj)))
inc_drift_week = inc_gj[-1] - inc_gj[0]
inc_drift_year = inc_drift_week * 365.25 / T_DAYS
print(f"  Keplerian:     inc drift = {inc_gk[-1] - inc_gk[0]:.6f} deg")
print(f"  J2+lunisolar:  inc drift = {inc_drift_week:.6f} deg/week  (~{abs(inc_drift_year):.2f} deg/year)")
print(f"              (literature: ~0.85 deg/year long-term avg; short samples vary with lunar phase)")

# ============================================================================
# Figure 1: LEO element drift
# ============================================================================
fig, axes = plt.subplots(2, 2, figsize=(14, 9), sharex=True)
fig.suptitle(f"LEO Perturbation Effects (400 km, 51.6 deg) over {T_DAYS} days", fontsize=14)

raan_d = np.rad2deg(np.unwrap(np.deg2rad(raan_d)))
styles = [
    (sma_k, ecc_k, inc_k, raan_k, "k--", "Keplerian"),
    (sma_j2, ecc_j2, inc_j2, raan_j2, "b-", "J2"),
    (sma_d, ecc_d, inc_d, raan_d, "g-", "Drag only"),
    (sma_f, ecc_f, inc_f, raan_f, "r-", "J2+Drag+SRP"),
]

labels_y = ["Semi-major axis (km)", "Eccentricity", "Inclination (deg)", "RAAN (deg)"]
for i, (ax, ylabel) in enumerate(zip(axes.flat, labels_y)):
    for sma_arr, ecc_arr, inc_arr, raan_arr, style, name in styles:
        data = [sma_arr, ecc_arr, inc_arr, raan_arr][i]
        ax.plot(t, data, style, lw=1, label=name)
    ax.set_ylabel(ylabel)
    ax.legend(fontsize=8)
    ax.grid(True, alpha=0.3)
    ax.ticklabel_format(useOffset=False, axis="y")
axes[1, 0].set_xlabel("Time (days)")
axes[1, 1].set_xlabel("Time (days)")
fig.tight_layout()

# ============================================================================
# Figure 2: GEO element drift
# ============================================================================
fig2, axes2 = plt.subplots(2, 2, figsize=(14, 9), sharex=True)
fig2.suptitle(f"GEO Perturbation Effects (35786 km, 0.1 deg) over {T_DAYS} days", fontsize=14)

geo_styles = [
    (sma_gk, ecc_gk, inc_gk, raan_gk, "k--", "Keplerian"),
    (sma_gj, ecc_gj, inc_gj, raan_gj, "b-", "J2+Lunisolar"),
]

for i, (ax, ylabel) in enumerate(zip(axes2.flat, labels_y)):
    for sma_arr, ecc_arr, inc_arr, raan_arr, style, name in geo_styles:
        data = [sma_arr, ecc_arr, inc_arr, raan_arr][i]
        ax.plot(t_g, data, style, lw=1, label=name)
    ax.set_ylabel(ylabel)
    ax.legend(fontsize=8)
    ax.grid(True, alpha=0.3)
    ax.ticklabel_format(useOffset=False, axis="y")
axes2[1, 0].set_xlabel("Time (days)")
axes2[1, 1].set_xlabel("Time (days)")
fig2.tight_layout()

# ============================================================================
# Figure 3: 3D LEO trajectory comparison
# ============================================================================
fig3 = plt.figure(figsize=(10, 8))
ax3 = fig3.add_subplot(111, projection="3d")

# Earth wireframe
u = np.linspace(0, 2 * np.pi, 24)
v = np.linspace(0, np.pi, 12)
ax3.plot_wireframe(
    R * np.outer(np.cos(u), np.sin(v)),
    R * np.outer(np.sin(u), np.sin(v)),
    R * np.outer(np.ones_like(u), np.cos(v)),
    color="steelblue", alpha=0.2, lw=0.4,
)

# Re-propagate short segment for 3D viz (1 day, fewer points)
for scen, label, color in [
    (scen_kep, "Keplerian", "black"),
    (scen_j2, "J2", "blue"),
    (scen_full, "Full", "red"),
]:
    sc = Spacecraft(label, mass_kg=1000, area_m2=20, cd=2.2, cr=1.2)
    st = SpacecraftState.translational(state_leo, epoch=0.0)
    traj = run_simulation(
        scen,
        [(sc, st)],
        time_span=(0, 86400),
        num_points=1000,
        ctx=ctx,
        config=IntegratorConfig(rtol=1e-12, atol=1e-12),
    )[label].trajectory
    pos = np.array([s[:3] for s in traj.states])
    ax3.plot(pos[:, 0], pos[:, 1], pos[:, 2], color=color, lw=0.6, label=label, alpha=0.8)

ax3.set_xlabel("X (km)")
ax3.set_ylabel("Y (km)")
ax3.set_zlabel("Z (km)")
ax3.set_title("LEO Trajectory Comparison (1 day)")
ax3.legend()

plt.show()
