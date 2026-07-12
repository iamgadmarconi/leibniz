"""Power Budget -- LEO electrical-tier march with eclipse and a load timeline.

Demonstrates (power P8 surface):
  - PowerSubsystem on the ELECTRICAL fidelity tier: an IV-curve solar
    array (20x8 triple-junction-like cells with a flat-plate thermal
    model), an 8s3p Li-ion equivalent-circuit pack, and a
    peak-power-tracking EPS bus
  - The P5 load timeline: a constant base load, an idle/imaging mode
    schedule, and a comms transmit window resolving its wattage from the
    subsystem transmit_loads_w entry (FROZEN channel names base / modes
    / comms:x)
  - The conical eclipse model (penumbra) over a 550 km LEO
  - PowerAnalyzer.simulate and the P6 energy-budget metrics: min SoC +
    epoch, DoD margin, per-source energy shares, worst eclipse
    duration/depth, battery throughput (full equivalent cycles)

FROZEN conventions: power W, battery energy Wh, voltage V, current A,
temperature K; SoC in [0,1] over FULL capacity (usable floor
soc_floor = 1 - depth_of_discharge_limit); battery current positive =
CHARGING; times are absolute TDB `et` seconds past J2000; gate/shed
decisions at step START (ZOH); the march is fully deterministic.

GOLDEN CASE: this exact configuration is frozen by the P8 python golden
(validation/baselines/power_p8_python_golden.json) -- every numeric
literal below is part of the golden case; do not change them.

NOTE: examples 11-19 are taken by the ADCS/RPO/comms tracks (numbers
11/13/14 are duplicated across tracks); 20 is the power budget example.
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
    ArrayCircuit,
    ArrayThermal,
    BaseLoad,
    Battery,
    BatteryCell,
    BatteryPack,
    CommsTransmitLoad,
    ElectricalPower,
    Eps,
    Loads,
    ModeScheduleLoad,
    PowerSubsystem,
    SolarArray,
    SolarCell,
)

ctx = Context.spice()
earth = ctx.bodies().get("earth")
R = earth.radius_km

# ---------------------------------------------------------------------------
# 1. Propagate a 550 km / 51.6 deg LEO for two orbits (epoch et 0.0)
# ---------------------------------------------------------------------------
print("=== Power Budget Example (electrical-tier LEO march) ===")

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
# 2. Power subsystem (the canonical simulate-power electrical config)
# ---------------------------------------------------------------------------
# Energy-balance frame: a 4 m^2 / 30% array, a 420 Wh battery usable to
# 80% DoD (soc_floor = 0.2) with 95%/92% charge/discharge efficiency,
# a 150 W platform base load, and an 80 W X-band transmit load keyed to
# transmitter "x-tx" (the mission single home of transmit wattage).
power = PowerSubsystem(
    solar_array=SolarArray(area_m2=4.0, cell_efficiency=0.3),
    battery=Battery(
        capacity_wh=420.0,
        depth_of_discharge_limit=0.8,
        charge_efficiency=0.95,
        discharge_efficiency=0.92,
    ),
    loads=Loads(base_load_w=150.0, transmit_loads_w=(("x-tx", 80.0),)),
    # Attaching the electrical block selects the ELECTRICAL fidelity
    # tier (energy_balance stays the bit-frozen C7 math):
    # - cell: triple-junction-like IV curve at 1361 W/m^2 / 298.15 K
    #   reference conditions (Voc 2.7 V, Isc 0.52 A, Vmp 2.4 V,
    #   Imp 0.50 A) with temperature coefficients alpha_isc
    #   +0.32 mA/K and beta_voc -6.2 mV/K
    # - array: 20 series cells x 8 parallel strings
    # - thermal: flat plate (absorptivity 0.92, effective emissivity
    #   0.85, 3 K sink, 9000 J/(m^2 K) areal heat capacity)
    # - pack: 8s3p Li-ion, 5.2 Ah cells with a monotone five-point Voc
    #   curve (3.0-4.2 V), 50 mOhm internal resistance, 99% coulombic
    #   efficiency
    # - EPS: peak-power tracking (97% MPPT), 98% harness, charge taper
    #   above SoC 0.9
    electrical=ElectricalPower(
        solar_cell=SolarCell(
            voc_v=2.7,
            isc_a=0.52,
            vmp_v=2.4,
            imp_a=0.50,
            g_ref_w_m2=1361.0,
            t_ref_k=298.15,
            alpha_isc_a_per_k=0.00032,
            beta_voc_v_per_k=-0.0062,
        ),
        array_circuit=ArrayCircuit(cells_per_string=20, strings=8),
        array_thermal=ArrayThermal(
            absorptivity=0.92,
            emissivity_effective=0.85,
            sink_temperature_k=3.0,
            areal_heat_capacity_j_per_m2_k=9000.0,
        ),
        battery_cell=BatteryCell(
            voc_points=((0.0, 3.0), (0.25, 3.45), (0.5, 3.7), (0.75, 3.95), (1.0, 4.2)),
            r_int_ohm=0.05,
            capacity_ah=5.2,
            coulombic_efficiency=0.99,
        ),
        battery_pack=BatteryPack(series=8, parallel=3),
        eps=Eps(
            topology="peak_power_tracking",
            harness_efficiency=0.98,
            soc_taper_start=0.9,
            mppt_efficiency=0.97,
        ),
    ),
)

# ---------------------------------------------------------------------------
# 3. Load timeline (absolute et seconds, half-open windows, FROZEN
#    channel names base / modes / comms:x-tx)
# ---------------------------------------------------------------------------
# On top of the 150 W base: an idle (10 W) / imaging (55 W) mode
# schedule with one imaging window per orbit, and one 600 s X-band
# downlink pass per orbit drawing the 80 W "x-tx" transmit load.
loads = [
    BaseLoad(load_w=150.0),
    ModeScheduleLoad(
        modes=(("idle", 10.0), ("imaging", 55.0)),
        schedule=(
            ("idle", 0.0, 600.0),
            ("imaging", 600.0, 1500.0),
            ("idle", 1500.0, 6300.0),
            ("imaging", 6300.0, 7200.0),
            ("idle", 7200.0, 11400.0),
        ),
    ),
    CommsTransmitLoad(transmitter="x-tx", schedule=((1800.0, 2400.0), (7500.0, 8100.0))),
]

# ---------------------------------------------------------------------------
# 4. March the power subsystem (conical eclipse, 30 s ZOH grid)
# ---------------------------------------------------------------------------
result = PowerAnalyzer().simulate(
    traj,
    power,
    ctx=ctx,
    eclipse_model="conical",
    loads=loads,
    sample_step_s=30.0,
)

soc = result.soc
shadow = result.shadow_fraction
print(f"\n  Samples: {result.sample_count} (step 30.0 s, conical eclipse)")
print(f"  Array power:  peak {result.array_p_w.max():7.1f} W, "
      f"mean {result.array_p_w.mean():6.1f} W")
print(f"  Served load:  peak {result.load_p_w.max():7.1f} W, "
      f"mean {result.load_p_w.mean():6.1f} W")
print(f"  Battery volt: {result.battery_v.min():.1f} - {result.battery_v.max():.1f} V "
      f"(bus {result.bus_v.min():.1f} - {result.bus_v.max():.1f} V)")
print(f"  Eclipse samples: {int((shadow < 1.0).sum())} "
      f"(penumbra only: {int(((shadow > 0.0) & (shadow < 1.0)).sum())})")
if result.shed_events:
    print(f"  LOAD SHED events: {result.shed_events}")
else:
    print("  No load shed (SoC never reached the usable floor)")

# ---------------------------------------------------------------------------
# 5. Energy budget summary (the P6 metrics)
# ---------------------------------------------------------------------------
SOC_FLOOR = 0.2  # 1 - depth_of_discharge_limit (single home: core BatterySpec)
print("\n  Energy budget:")
print(f"    {'Metric':<28} {'Value':>14}")
print(f"    {'-' * 28} {'-' * 14}")
print(f"    {'Min SoC':<28} {result.min_soc:>14.4f}")
print(f"    {'Min SoC epoch (et s)':<28} {result.min_soc_epoch_et_s:>14.1f}")
print(f"    {'DoD margin above floor':<28} {result.dod_margin:>14.4f}")
print(f"    {'Battery throughput (FEC)':<28} {result.battery_throughput_fec:>14.4f}")
print(f"    {'Eclipse count':<28} {result.eclipse_count:>14d}")
if result.worst_eclipse_duration_s is not None:
    print(f"    {'Worst eclipse duration (s)':<28} {result.worst_eclipse_duration_s:>14.1f}")
    print(f"    {'Worst eclipse peak depth':<28} {result.worst_eclipse_depth:>14.4f}")

# Per-source consumed-energy shares (FROZEN channel names).
print("\n  Per-source energy shares:")
print(f"    {'Channel':<16} {'Energy (Wh)':>12} {'Share':>8}")
print(f"    {'-' * 16} {'-' * 12} {'-' * 8}")
for name, energy_wh, fraction in result.energy_shares:
    print(f"    {name:<16} {energy_wh:>12.2f} {fraction:>7.1%}")

# The march is deterministic and the SoC window is a hard invariant:
# fail loudly if the budget leaves the frozen SoC conventions.
assert np.all((soc >= 0.0) & (soc <= 1.0)), "SoC left [0,1] -- convention violation"
assert soc[0] == 1.0, "default initial_soc must start the march full"
assert result.min_soc > SOC_FLOOR, (
    f"min SoC {result.min_soc:.4f} fell to the usable floor {SOC_FLOOR} -- "
    "this configuration is sized to keep a positive DoD margin"
)

# ---------------------------------------------------------------------------
# 6. Plots: power, SoC, eclipse, and bus voltage
# ---------------------------------------------------------------------------
t_min = result.times_et_s / 60.0

fig, axes = plt.subplots(4, 1, figsize=(12, 10), sharex=True)
fig.suptitle("Power Budget — LEO electrical-tier march (conical eclipse)", fontsize=13)

axes[0].plot(t_min, result.array_p_w, label="array", lw=1.2)
axes[0].plot(t_min, result.load_p_w, label="served load", lw=1.2)
axes[0].set_ylabel("Power (W)")
axes[0].legend(loc="upper right", fontsize=8)
axes[0].grid(True, alpha=0.3)

axes[1].plot(t_min, soc, color="tab:green", lw=1.2, label="SoC")
axes[1].axhline(SOC_FLOOR, color="tab:red", ls="--", lw=1, label=f"floor ({SOC_FLOOR})")
axes[1].axhline(result.min_soc, color="tab:orange", ls=":", lw=1, label=f"min ({result.min_soc:.3f})")
axes[1].set_ylabel("SoC")
axes[1].set_ylim(0.0, 1.05)
axes[1].legend(loc="lower right", fontsize=8)
axes[1].grid(True, alpha=0.3)

axes[2].fill_between(t_min, 0.0, 1.0 - shadow, color="0.6", alpha=0.5, label="eclipse depth")
axes[2].plot(t_min, shadow, color="tab:blue", lw=1, label="shadow fraction")
axes[2].set_ylabel("Shadow")
axes[2].set_ylim(-0.05, 1.05)
axes[2].legend(loc="lower right", fontsize=8)
axes[2].grid(True, alpha=0.3)

axes[3].plot(t_min, result.battery_v, label="battery V", lw=1.2)
axes[3].plot(t_min, result.bus_v, label="bus V", lw=1.0, alpha=0.8)
axes[3].set_ylabel("Voltage (V)")
axes[3].set_xlabel("Time (min)")
axes[3].legend(loc="upper right", fontsize=8)
axes[3].grid(True, alpha=0.3)

fig.tight_layout()
plt.show()

print("\nDone.")
