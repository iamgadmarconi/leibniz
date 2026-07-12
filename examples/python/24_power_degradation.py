"""Power Degradation -- mission-life array and battery fade (P9).

Demonstrates (power electrical tier + P9 degradation):
  - PowerDegradation with ArrayDegradation (annual fractional power
    fade) and BatteryDegradation (calendar + cycle FEC fade)
  - Hardware aged five Julian years before the trajectory epoch via
    mission_start_et_s (elapsed life in years of exactly 31 557 600 s)
  - Degradation channels: array_degradation_factor,
    battery_capacity_factor, battery_fec
  - Side-by-side BOL (no degradation block) vs aged hardware on the
    same orbit -- lower array power and capacity at EOL-like age

FROZEN conventions: power W, battery energy Wh; SoC in [0,1] over FULL
capacity; degradation requires the electrical fidelity tier
(energy_balance is the bit-frozen C7 path); factors are dimensionless
multipliers in (0, 1] evaluated at step START; battery_fec[0] equals
the configured initial_fec; an absent degradation block is ZERO fade
and bit-identical to a run that never mentioned degradation.

NOTE: example 20 is begin-of-life hardware; this example ages the EPS.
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
    ArrayDegradation,
    Battery,
    BatteryCell,
    BatteryDegradation,
    BatteryPack,
    ElectricalPower,
    Eps,
    Loads,
    PowerDegradation,
    PowerSubsystem,
    SolarArray,
    SolarCell,
)

ctx = Context.spice()
earth = ctx.bodies().get("earth")
R = earth.radius_km

# ---------------------------------------------------------------------------
# 1. Propagate a 550 km / 51.6 deg LEO for one orbit
# ---------------------------------------------------------------------------
print("=== Power Degradation Example (P9 mission-life fade) ===")

ALT_KM = 550.0
INC_DEG = 51.6
r = R + ALT_KM
v = math.sqrt(earth.mu / r)
inc = math.radians(INC_DEG)
period = 2.0 * math.pi * math.sqrt(r**3 / earth.mu)

# Frozen Julian-year length (single home: core degradation module).
JULIAN_YEAR_S = 31_557_600.0
ARRAY_RATE_PER_YEAR = 0.02  # 2%/yr compounded
MISSION_YEARS = 5.0
MISSION_START_ET_S = -MISSION_YEARS * JULIAN_YEAR_S
INITIAL_FEC = 200.0  # prior cycle life at mission start

scenario = Scenario(epoch=0.0).add_body("earth", central=True).set_two_body(body="earth")
spacecraft = Spacecraft("power-sat", mass_kg=500, area_m2=10)
state = SpacecraftState.translational(
    [r, 0.0, 0.0, 0.0, v * math.cos(inc), v * math.sin(inc)],
    epoch=0.0,
)
traj = run_simulation(
    scenario,
    [(spacecraft, state)],
    time_span=(0.0, period),
    num_points=201,
    ctx=ctx,
    config=IntegratorConfig(rtol=1e-10),
)["power-sat"].trajectory
print(f"  Orbit: {ALT_KM:.0f} km / {INC_DEG:.1f} deg, period={period / 60:.1f} min")
print(f"  Hardware age at epoch: {MISSION_YEARS:.0f} Julian years "
      f"(mission_start_et={MISSION_START_ET_S:.0f} s)")

# ---------------------------------------------------------------------------
# 2. Shared electrical block; BOL vs aged degradation attachment
# ---------------------------------------------------------------------------


def _electrical() -> ElectricalPower:
    return ElectricalPower(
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
    )


def _subsystem(degradation: PowerDegradation | None = None) -> PowerSubsystem:
    return PowerSubsystem(
        solar_array=SolarArray(area_m2=4.0, cell_efficiency=0.3),
        battery=Battery(
            capacity_wh=420.0,
            depth_of_discharge_limit=0.8,
            charge_efficiency=0.95,
            discharge_efficiency=0.92,
        ),
        loads=Loads(base_load_w=20.0),
        electrical=_electrical(),
        degradation=degradation,
    )


aged = PowerDegradation(
    mission_start_et_s=MISSION_START_ET_S,
    array=ArrayDegradation(rate_per_year=ARRAY_RATE_PER_YEAR),
    battery=BatteryDegradation(
        calendar_fade_per_year=0.01,
        cycle_fade_per_fec=5e-5,
        initial_fec=INITIAL_FEC,
    ),
)

# Alternate array model: BOL/EOL anchors (shown as a second aged run).
bol_eol = PowerDegradation(
    mission_start_et_s=MISSION_START_ET_S,
    array=ArrayDegradation(bol_factor=1.0, eol_factor=0.85, eol_years=15.0),
    battery=BatteryDegradation(
        calendar_fade_per_year=0.01,
        cycle_fade_per_fec=5e-5,
        initial_fec=INITIAL_FEC,
    ),
)

# ---------------------------------------------------------------------------
# 3. March BOL (no degradation) vs annual-rate aged vs BOL/EOL aged
# ---------------------------------------------------------------------------
analyzer = PowerAnalyzer()
bol = analyzer.simulate(traj, _subsystem(), ctx=ctx, sample_step_s=60.0)
rate = analyzer.simulate(traj, _subsystem(degradation=aged), ctx=ctx, sample_step_s=60.0)
anchor = analyzer.simulate(
    traj, _subsystem(degradation=bol_eol), ctx=ctx, sample_step_s=60.0
)

print("\n  Begin-of-life (no degradation block):")
print(f"    Mean array power: {bol.array_p_w.mean():6.1f} W")
print(f"    Min SoC:          {bol.min_soc:.4f}")
assert bol.array_degradation_factor is None
assert bol.battery_capacity_factor is None
assert bol.battery_fec is None

print("\n  Aged (2%/yr array, calendar+cycle battery, 5 yr + 200 FEC):")
print(f"    Array factor:     {rate.array_degradation_factor[0]:.4f} -> "
      f"{rate.array_degradation_factor[-1]:.4f}")
print(f"    Capacity factor:  {rate.battery_capacity_factor[0]:.4f} -> "
      f"{rate.battery_capacity_factor[-1]:.4f}")
print(f"    Battery FEC:      {rate.battery_fec[0]:.1f} -> {rate.battery_fec[-1]:.4f}")
print(f"    Mean array power: {rate.array_p_w.mean():6.1f} W "
      f"({rate.array_p_w.mean() / bol.array_p_w.mean():.1%} of BOL)")
print(f"    Min SoC:          {rate.min_soc:.4f}")

# Closed-form check on the annual-rate array factor at the last sample.
t_last = float(rate.times_et_s[-1])
years = (t_last - MISSION_START_ET_S) / JULIAN_YEAR_S
expected = (1.0 - ARRAY_RATE_PER_YEAR) ** years
actual = float(rate.array_degradation_factor[-1])
print(f"    Closed-form array factor at t_last: expected {expected:.6f}, "
      f"got {actual:.6f}")

print("\n  Aged (BOL/EOL anchors 1.0 -> 0.85 over 15 yr):")
print(f"    Array factor:     {anchor.array_degradation_factor[0]:.4f}")
print(f"    Mean array power: {anchor.array_p_w.mean():6.1f} W "
      f"({anchor.array_p_w.mean() / bol.array_p_w.mean():.1%} of BOL)")

# Invariants.
assert abs(actual - expected) <= 1e-12
assert rate.battery_fec[0] == INITIAL_FEC
assert np.all(rate.array_degradation_factor < 1.0)
assert np.all(rate.battery_capacity_factor < 1.0)
assert rate.array_p_w.mean() < bol.array_p_w.mean()
assert np.all(np.diff(rate.battery_fec) >= 0.0)
assert np.array_equal(bol.times_et_s, rate.times_et_s)

# ---------------------------------------------------------------------------
# 4. Plots: BOL vs aged power, degradation factors, and SoC
# ---------------------------------------------------------------------------
t_min = bol.times_et_s / 60.0

fig, axes = plt.subplots(3, 1, figsize=(12, 9), sharex=True)
fig.suptitle("Power Degradation — BOL vs 5-year aged hardware", fontsize=13)

axes[0].plot(t_min, bol.array_p_w, label="BOL (no fade)", lw=1.2)
axes[0].plot(t_min, rate.array_p_w, label="aged 2%/yr", lw=1.2)
axes[0].plot(t_min, anchor.array_p_w, label="aged BOL/EOL anchors", lw=1.0, alpha=0.85)
axes[0].set_ylabel("Array power (W)")
axes[0].legend(loc="upper right", fontsize=8)
axes[0].grid(True, alpha=0.3)

axes[1].plot(t_min, rate.array_degradation_factor, label="array factor (2%/yr)", lw=1.2)
axes[1].plot(t_min, rate.battery_capacity_factor, label="battery capacity factor", lw=1.2)
axes[1].plot(t_min, anchor.array_degradation_factor, label="array factor (BOL/EOL)", lw=1.0, alpha=0.85)
axes[1].set_ylabel("Factor")
axes[1].set_ylim(0.85, 1.02)
axes[1].legend(loc="lower right", fontsize=8)
axes[1].grid(True, alpha=0.3)

axes[2].plot(t_min, bol.soc, label="BOL", lw=1.2)
axes[2].plot(t_min, rate.soc, label="aged 2%/yr", lw=1.2)
axes[2].fill_between(
    t_min, 0.0, 1.0 - bol.shadow_fraction, color="0.6", alpha=0.35, label="eclipse"
)
axes[2].set_ylabel("SoC")
axes[2].set_xlabel("Time (min)")
axes[2].set_ylim(0.9, 1.02)
axes[2].legend(loc="lower right", fontsize=8)
axes[2].grid(True, alpha=0.3)

fig.tight_layout()
plt.show()

print("\nDone.")
