"""Constellation Design -- Walker sizing and repeat ground track orbits.

Demonstrates:
  - Walker/Streets-of-Coverage constellation sizing
  - J2 secular drift rates (RAAN, argument of periapsis)
  - Repeat ground track orbit design
"""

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

ctx = Context()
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
