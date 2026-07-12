"""Power Load Shed -- undersized battery hits the DoD floor under burst load.

Demonstrates (power electrical tier + P5 load timeline):
  - An electrical-tier EPS sized for nominal ops, then a mode-schedule
    burst that drives SoC to the usable floor (soc_floor = 1 - DoD limit)
  - Load shed events (result.shed / result.shed_events) when the bus
    cannot serve the requested timeline
  - All four FROZEN P5 channels: base / modes / comms:x / payload:y
  - Starting below full (initial_soc) to leave less eclipse margin

FROZEN conventions: power W, battery energy Wh, voltage V, current A;
SoC in [0,1] over FULL capacity; battery current positive = CHARGING;
gate/shed decisions at step START (ZOH); the march is fully deterministic.

NOTE: example 20 keeps a positive DoD margin; this example deliberately
trips shed so you can inspect the brownout response.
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
    BaseLoad,
    Battery,
    BatteryCell,
    BatteryPack,
    CommsTransmitLoad,
    ElectricalPower,
    Eps,
    Loads,
    ModeScheduleLoad,
    PayloadDutyLoad,
    PowerSubsystem,
    SolarArray,
    SolarCell,
)

ctx = Context.spice()
earth = ctx.bodies().get("earth")
R = earth.radius_km

# ---------------------------------------------------------------------------
# 1. Propagate a 550 km / 51.6 deg LEO for two orbits
# ---------------------------------------------------------------------------
print("=== Power Load Shed Example ===")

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

# ---------------------------------------------------------------------------
# 2. Electrical subsystem starting at 65% SoC (less eclipse margin)
# ---------------------------------------------------------------------------
SOC_FLOOR = 0.2  # 1 - depth_of_discharge_limit
INITIAL_SOC = 0.65
BURST_W = 1200.0  # high enough to hit the floor on this LEO

power = PowerSubsystem(
    solar_array=SolarArray(area_m2=4.0, cell_efficiency=0.3),
    battery=Battery(
        capacity_wh=420.0,
        depth_of_discharge_limit=0.8,
        charge_efficiency=0.95,
        discharge_efficiency=0.92,
    ),
    loads=Loads(base_load_w=150.0, transmit_loads_w=(("x-tx", 80.0),)),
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
    initial_soc=INITIAL_SOC,
)

# ---------------------------------------------------------------------------
# 3. Four-channel load timeline with a late-orbit burst
# ---------------------------------------------------------------------------
# Imaging early in each orbit, then a 600 s / 1200 W burst near the
# second eclipse that drives SoC to the usable floor.
loads = [
    BaseLoad(load_w=150.0),
    ModeScheduleLoad(
        modes=(("imaging", 90.0), ("burst", BURST_W)),
        schedule=(
            ("imaging", 1200.0, 1800.0),
            ("burst", 8100.0, 8700.0),
        ),
    ),
    CommsTransmitLoad(transmitter="x-tx", schedule=((1800.0, 2400.0),)),
    PayloadDutyLoad(name="cam", power_w=60.0, windows=((900.0, 1500.0),)),
]

# ---------------------------------------------------------------------------
# 4. March and report shed
# ---------------------------------------------------------------------------
result = PowerAnalyzer().simulate(
    traj,
    power,
    ctx=ctx,
    eclipse_model="cylindrical",
    loads=loads,
    sample_step_s=30.0,
)

print(f"\n  Samples: {result.sample_count} (step 30.0 s)")
print(f"  Load channels: {result.load_channel_names}")
print(f"  Array power:  peak {result.array_p_w.max():7.1f} W, "
      f"mean {result.array_p_w.mean():6.1f} W")
print(f"  Served load:  peak {result.load_p_w.max():7.1f} W, "
      f"mean {result.load_p_w.mean():6.1f} W")
print(f"  Requested peak (modes burst): {BURST_W:.0f} W")
print(f"  Min SoC: {result.min_soc:.4f} at et={result.min_soc_epoch_et_s:.1f} s "
      f"(floor {SOC_FLOOR})")
print(f"  DoD margin: {result.dod_margin:.4f}")
print(f"  Shed samples: {int(result.shed.sum())} / {result.sample_count}")

if result.shed_events:
    print("\n  Load shed events (start_et, end_et):")
    for start, end in result.shed_events:
        print(f"    [{start:8.1f}, {end:8.1f})  duration={end - start:.0f} s")
else:
    print("\n  No shed events (unexpected for this undersized case)")

print("\n  Per-source energy shares:")
print(f"    {'Channel':<16} {'Energy (Wh)':>12} {'Share':>8}")
print(f"    {'-' * 16} {'-' * 12} {'-' * 8}")
for name, energy_wh, fraction in result.energy_shares:
    print(f"    {name:<16} {energy_wh:>12.2f} {fraction:>7.1%}")

assert result.soc[0] == INITIAL_SOC
assert np.all((result.soc >= 0.0) & (result.soc <= 1.0))
assert result.shed_events, (
    "this configuration is sized to trip at least one shed event -- "
    f"min SoC was {result.min_soc:.4f}"
)
assert result.load_channel_names == ["base", "modes", "comms:x-tx", "payload:cam"]
# During shed, served load drops below the requested channel sum.
shed_idx = np.where(result.shed)[0]
assert len(shed_idx) > 0
requested = sum(result.load_channel(n) for n in result.load_channel_names)
assert np.any(result.load_p_w[shed_idx] < requested[shed_idx])

# ---------------------------------------------------------------------------
# 5. Plots: SoC floor hit, shed windows, and load channels
# ---------------------------------------------------------------------------
t_min = result.times_et_s / 60.0

fig, axes = plt.subplots(3, 1, figsize=(12, 9), sharex=True)
fig.suptitle("Power Load Shed — burst drives SoC to the usable floor", fontsize=13)

axes[0].plot(t_min, result.soc, color="tab:green", lw=1.2, label="SoC")
axes[0].axhline(SOC_FLOOR, color="tab:red", ls="--", lw=1, label=f"floor ({SOC_FLOOR})")
axes[0].axhline(INITIAL_SOC, color="0.5", ls=":", lw=1, label=f"initial ({INITIAL_SOC})")
for start, end in result.shed_events:
    axes[0].axvspan(start / 60.0, max(end, start + 1.0) / 60.0, color="tab:red", alpha=0.2)
axes[0].set_ylabel("SoC")
axes[0].set_ylim(0.0, 1.05)
axes[0].legend(loc="lower left", fontsize=8)
axes[0].grid(True, alpha=0.3)

axes[1].plot(t_min, requested, color="0.4", ls="--", lw=1, label="requested")
axes[1].plot(t_min, result.load_p_w, color="tab:orange", lw=1.2, label="served")
axes[1].plot(t_min, result.array_p_w, color="tab:blue", lw=1.0, label="array")
for start, end in result.shed_events:
    axes[1].axvspan(start / 60.0, max(end, start + 1.0) / 60.0, color="tab:red", alpha=0.2)
axes[1].set_ylabel("Power (W)")
axes[1].legend(loc="upper right", fontsize=8)
axes[1].grid(True, alpha=0.3)

for name in result.load_channel_names:
    axes[2].plot(t_min, result.load_channel(name), lw=1.0, label=name)
axes[2].set_ylabel("Channel (W)")
axes[2].set_xlabel("Time (min)")
axes[2].legend(loc="upper right", fontsize=8, ncol=2)
axes[2].grid(True, alpha=0.3)

fig.tight_layout()
plt.show()

print("\nDone.")
