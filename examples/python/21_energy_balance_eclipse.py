"""Energy Balance + Eclipse -- fast Wh bookkeeping over a LEO eclipse.

Demonstrates (power energy-balance tier):
  - PowerSubsystem WITHOUT an electrical block (the bit-frozen C7
    energy_balance fidelity): area x efficiency x irradiance x
    incidence x shadow, charge/discharge efficiencies, DoD floor
  - Body-fixed LVLH array pointing (normal along +R / zenith in the
    frozen M4 RSW triad) versus the default sun-tracking analytic
  - Side-by-side cylindrical (binary umbra) vs conical (penumbra)
    eclipse models on the same orbit and load timeline
  - PayloadDutyLoad on the FROZEN channel name ``payload:imager``

FROZEN conventions: power W, battery energy Wh; SoC in [0,1] over FULL
capacity (usable floor soc_floor = 1 - depth_of_discharge_limit);
times are absolute TDB ``et`` seconds past J2000; the EnergyBalance
tier carries None electrical channels; the march is fully deterministic.

NOTE: example 20 is the electrical-tier budget; this is the simpler
entry point for mission energy sizing.
"""

from _init_spice import init_spice

init_spice()

import math

import matplotlib.pyplot as plt
import numpy as np

from leibniz.api import (
    Context,
    IntegratorConfig,
    PowerAnalyzer,
    Scenario,
    Spacecraft,
    SpacecraftState,
    run_simulation,
)
from leibniz.api.power.specs import (
    BaseLoad,
    Battery,
    Loads,
    PayloadDutyLoad,
    PowerSubsystem,
    SolarArray,
)

ctx = Context.spice()
earth = ctx.bodies().get("earth")
R = earth.radius_km

# ---------------------------------------------------------------------------
# 1. Propagate a 550 km / 51.6 deg LEO for two orbits
# ---------------------------------------------------------------------------
print("=== Energy Balance + Eclipse Example ===")

ALT_KM = 550.0
INC_DEG = 51.6
r = R + ALT_KM
v = math.sqrt(earth.mu / r)
inc = math.radians(INC_DEG)
period = 2.0 * math.pi * math.sqrt(r**3 / earth.mu)

scenario = Scenario(epoch=0.0).add_body("earth", central=True).set_two_body(body="earth")
spacecraft = Spacecraft("power-sat", mass_kg=500, area_m2=10)
state = SpacecraftState.translational(
    [r, 0.0, 0.0, 0.0, v * math.cos(inc), v * math.sin(inc)],
    epoch=0.0,
)
traj = run_simulation(
    scenario,
    [(spacecraft, state)],
    time_span=(0.0, 2.0 * period),
    num_points=401,
    ctx=ctx,
    config=IntegratorConfig(rtol=1e-10),
)["power-sat"].trajectory
print(f"  Orbit: {ALT_KM:.0f} km / {INC_DEG:.1f} deg, period={period / 60:.1f} min")
print(f"  Propagated: {traj.n_points} points over {2.0 * period / 3600:.2f} hours")

# ---------------------------------------------------------------------------
# 2. Energy-balance subsystem (no electrical block) + body-fixed LVLH array
# ---------------------------------------------------------------------------
# A 4 m^2 / 30% array fixed to +R (zenith) in LVLH, a 420 Wh battery
# usable to 80% DoD (soc_floor = 0.2), and a 120 W platform base load.
SOC_FLOOR = 0.2
power = PowerSubsystem(
    solar_array=SolarArray(
        area_m2=4.0,
        cell_efficiency=0.3,
        pointing="body_fixed_lvlh",
        normal_lvlh=(1.0, 0.0, 0.0),  # +R / zenith in frozen M4 RSW
    ),
    battery=Battery(
        capacity_wh=420.0,
        depth_of_discharge_limit=0.8,
        charge_efficiency=0.95,
        discharge_efficiency=0.92,
    ),
    loads=Loads(base_load_w=120.0),
)

# Constant base + one imaging window per orbit on payload:imager.
loads = [
    BaseLoad(load_w=120.0),
    PayloadDutyLoad(
        name="imager",
        power_w=40.0,
        windows=((600.0, 1200.0), (600.0 + period, 1200.0 + period)),
    ),
]

# ---------------------------------------------------------------------------
# 3. March twice: cylindrical (binary) vs conical (penumbra)
# ---------------------------------------------------------------------------
analyzer = PowerAnalyzer()
cyl = analyzer.simulate(
    traj, power, ctx=ctx, eclipse_model="cylindrical", loads=loads, sample_step_s=30.0
)
con = analyzer.simulate(
    traj, power, ctx=ctx, eclipse_model="conical", loads=loads, sample_step_s=30.0
)

# EnergyBalance tier: electrical channels stay None.
assert cyl.battery_v is None and con.battery_v is None

for label, result in (("cylindrical", cyl), ("conical", con)):
    shadow = result.shadow_fraction
    umbra = int((shadow == 0.0).sum())
    penumbra = int(((shadow > 0.0) & (shadow < 1.0)).sum())
    sunlit = int((shadow == 1.0).sum())
    print(f"\n  [{label}] samples={result.sample_count}")
    print(f"    Shadow: umbra={umbra}, penumbra={penumbra}, sunlit={sunlit}")
    print(f"    Array power: peak {result.array_p_w.max():6.1f} W, "
          f"mean {result.array_p_w.mean():5.1f} W")
    print(f"    Min SoC: {result.min_soc:.4f} (DoD margin {result.dod_margin:.4f})")
    print(f"    Eclipse count: {result.eclipse_count}")
    if result.worst_eclipse_duration_s is not None:
        print(f"    Worst eclipse: {result.worst_eclipse_duration_s:.0f} s, "
              f"depth {result.worst_eclipse_depth:.4f}")

# Cylindrical is binary; conical admits penumbra samples on this LEO.
assert np.all((cyl.shadow_fraction == 0.0) | (cyl.shadow_fraction == 1.0))
assert ((con.shadow_fraction > 0.0) & (con.shadow_fraction < 1.0)).any(), (
    "conical eclipse should produce penumbra samples on this LEO"
)

print("\n  Per-source energy shares (cylindrical):")
print(f"    {'Channel':<16} {'Energy (Wh)':>12} {'Share':>8}")
print(f"    {'-' * 16} {'-' * 12} {'-' * 8}")
for name, energy_wh, fraction in cyl.energy_shares:
    print(f"    {name:<16} {energy_wh:>12.2f} {fraction:>7.1%}")

assert np.all((cyl.soc >= 0.0) & (cyl.soc <= 1.0))
assert cyl.min_soc > SOC_FLOOR
assert "payload:imager" in cyl.load_channel_names

# ---------------------------------------------------------------------------
# 4. Plots: cylindrical vs conical eclipse and SoC
# ---------------------------------------------------------------------------
t_cyl = cyl.times_et_s / 60.0
t_con = con.times_et_s / 60.0

fig, axes = plt.subplots(3, 1, figsize=(12, 9), sharex=True)
fig.suptitle("Energy Balance — body-fixed LVLH array, cylindrical vs conical", fontsize=13)

axes[0].plot(t_cyl, cyl.shadow_fraction, label="cylindrical", lw=1.2)
axes[0].plot(t_con, con.shadow_fraction, label="conical", lw=1.0, alpha=0.85)
axes[0].set_ylabel("Shadow fraction")
axes[0].set_ylim(-0.05, 1.05)
axes[0].legend(loc="lower right", fontsize=8)
axes[0].grid(True, alpha=0.3)

axes[1].plot(t_cyl, cyl.array_p_w, label="cylindrical", lw=1.2)
axes[1].plot(t_con, con.array_p_w, label="conical", lw=1.0, alpha=0.85)
axes[1].plot(t_cyl, cyl.load_p_w, color="0.35", ls="--", lw=1, label="load")
axes[1].set_ylabel("Power (W)")
axes[1].legend(loc="upper right", fontsize=8)
axes[1].grid(True, alpha=0.3)

axes[2].plot(t_cyl, cyl.soc, label="cylindrical", lw=1.2)
axes[2].plot(t_con, con.soc, label="conical", lw=1.0, alpha=0.85)
axes[2].axhline(SOC_FLOOR, color="tab:red", ls="--", lw=1, label=f"floor ({SOC_FLOOR})")
axes[2].set_ylabel("SoC")
axes[2].set_xlabel("Time (min)")
axes[2].set_ylim(0.0, 1.05)
axes[2].legend(loc="lower right", fontsize=8)
axes[2].grid(True, alpha=0.3)

fig.tight_layout()
plt.show()

print("\nDone.")
