"""Constellation Design -- Walker sizing and repeat ground track orbits.

Demonstrates:
  - Walker/Streets-of-Coverage constellation sizing
  - J2 secular drift rates (RAAN, argument of periapsis)
  - Repeat ground track orbit design
"""

import matplotlib.pyplot as plt
import numpy as np

from _init_spice import init_spice

init_spice()

from leibniz.api.mission.constellation import (
    size_walker,
    j2_secular_rates,
    rgt_sma,
)

# ---------------------------------------------------------------------------
# 1. Walker constellation for continuous coverage
# ---------------------------------------------------------------------------
print("=== Walker Constellation Sizing ===")
print("    Scenario: LEO imaging constellation, 5 deg min elevation\n")

for alt in [400, 600, 800]:
    walker = size_walker(
        altitude_km=alt,
        elevation_deg=5.0,
        inclination_deg=55.0,
        body="earth",
    )
    print(f"  Altitude {alt} km:")
    print(f"    Theta (half-angle):     {walker['theta_deg']:.2f} deg")
    print(f"    Street width:           {walker['theta_street_deg']:.2f} deg")
    print(f"    Min satellites (T):     {walker['min_t']}")
    print(f"    Min planes (P):         {walker['min_p']}")
    print(f"    Min sats/plane (S):     {walker['min_s']}")
    cands = walker.get("candidates", [])
    if cands:
        print(f"    Walker candidates:      {cands[:3]}")
    print()

# ---------------------------------------------------------------------------
# 2. J2 secular perturbation rates
# ---------------------------------------------------------------------------
print("=== J2 Secular Rates ===")
print("    ISS-like orbit: 400 km alt, e=0.001, i=51.6 deg\n")

from leibniz.api import Context

ctx = Context.spice()
earth = ctx.bodies().get("earth")

a_iss = earth.radius_km + 400.0
rates = j2_secular_rates(
    a=a_iss,
    e=0.001,
    inclination_deg=51.6,
    body="earth",
)

print(f"  Rate keys: {list(rates.keys())}")
for key, val in rates.items():
    print(f"  {key}: {val}")

# Sun-synchronous condition
print("\n  Sun-synchronous check (i=97.8 deg, 600 km):")
rates_sso = j2_secular_rates(
    a=earth.radius_km + 600.0,
    e=0.001,
    inclination_deg=97.8,
    body="earth",
)
for key, val in rates_sso.items():
    print(f"    {key}: {val}")

# ---------------------------------------------------------------------------
# 3. Repeat ground track orbit
# ---------------------------------------------------------------------------
print("\n=== Repeat Ground Track Orbit ===")
print("    14 revolutions per day, i=51.6 deg\n")

rgt = rgt_sma(
    revolutions=14,
    days=1,
    inclination_deg=51.6,
    body="earth",
    ecc=0.001,
)

print(f"  RGT result keys: {list(rgt.keys()) if isinstance(rgt, dict) else type(rgt)}")
for key, val in (rgt.items() if isinstance(rgt, dict) else [(k, getattr(rgt, k)) for k in dir(rgt) if not k.startswith('_')]):
    print(f"  {key}: {val}")

# ---------------------------------------------------------------------------
# 4. Plot: Walker constellation sizing vs altitude
# ---------------------------------------------------------------------------
altitudes = list(range(300, 1201, 50))
total_sats = []
n_planes = []
swath_angles = []

for alt in altitudes:
    w = size_walker(altitude_km=alt, elevation_deg=5.0, inclination_deg=55.0, body="earth")
    total_sats.append(w["min_t"])
    n_planes.append(w["min_p"])
    swath_angles.append(w["theta_deg"])

fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(14, 5))
fig.suptitle("Walker Constellation Sizing vs Altitude (i=55 deg, elev=5 deg)", fontsize=13)

ax1.plot(altitudes, total_sats, "b-o", ms=3, label="Total satellites (T)")
ax1.plot(altitudes, n_planes, "r-s", ms=3, label="Planes (P)")
ax1.set_xlabel("Altitude (km)")
ax1.set_ylabel("Count")
ax1.set_title("Minimum Constellation Size")
ax1.legend()
ax1.grid(True, alpha=0.3)

ax2.plot(altitudes, swath_angles, "g-o", ms=3)
ax2.set_xlabel("Altitude (km)")
ax2.set_ylabel("Swath Half-Angle (deg)")
ax2.set_title("Coverage Geometry")
ax2.grid(True, alpha=0.3)

plt.tight_layout()

# ---------------------------------------------------------------------------
# 5. Plot: J2 RAAN precession rate vs inclination
# ---------------------------------------------------------------------------
inclinations = np.arange(1, 180, 1)
raan_rates = []
for inc in inclinations:
    r = j2_secular_rates(a=earth.radius_km + 600, e=0.001, inclination_deg=float(inc), body="earth")
    raan_rates.append(r["d_raan_deg_day"])

fig2, ax3 = plt.subplots(figsize=(10, 5))
ax3.plot(inclinations, raan_rates, "b-", lw=1.5)
ax3.axhline(0.9856, color="red", ls="--", lw=1, label="Sun-sync rate (+0.9856 deg/day)")
ax3.axhline(-0.9856, color="red", ls="--", lw=1)
ax3.axhline(0, color="gray", ls=":", lw=0.5)

# Mark SSO inclination
sso_idx = np.argmin(np.abs(np.array(raan_rates) - 0.9856))
ax3.plot(inclinations[sso_idx], raan_rates[sso_idx], "ro", ms=8, label=f"SSO (i={inclinations[sso_idx]} deg)")

ax3.set_xlabel("Inclination (deg)")
ax3.set_ylabel("RAAN drift rate (deg/day)")
ax3.set_title("J2 RAAN Precession Rate vs Inclination (600 km altitude)")
ax3.legend()
ax3.grid(True, alpha=0.3)
fig2.tight_layout()

# ---------------------------------------------------------------------------
# 6. Plot: RGT altitude vs inclination
# ---------------------------------------------------------------------------
incs_rgt = np.arange(30, 100, 2)
alts_rgt = []

for inc_val in incs_rgt:
    try:
        r = rgt_sma(revolutions=14, days=1, inclination_deg=float(inc_val), body="earth", ecc=0.001)
        alts_rgt.append(r["altitude_km"])
    except Exception:
        alts_rgt.append(np.nan)

fig3, ax4 = plt.subplots(figsize=(10, 5))
ax4.plot(incs_rgt, alts_rgt, "m-o", ms=3, lw=1.5)
ax4.set_xlabel("Inclination (deg)")
ax4.set_ylabel("J2-corrected Altitude (km)")
ax4.set_title("Repeat Ground Track Altitude (14 rev/day) vs Inclination")
ax4.grid(True, alpha=0.3)
fig3.tight_layout()

plt.show()
