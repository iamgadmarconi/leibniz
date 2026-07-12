"""Power Panels + Attitude -- multi-panel incidence from quaternion telemetry.

Demonstrates (power electrical tier + P4 geometry):
  - PanelArray with two body-fixed panels (opposing +Z / -Z normals)
  - AttitudeTelemetry driving attitude-first incidence via the shared
    AttitudeSource seam (scalar-first Hamilton [qw, qx, qy, qz] BODY-to-
    INERTIAL quaternions)
  - Comparison against the analytic sun-tracking fallback (no attitude /
    panels): perfect incidence on sunlit samples vs body-fixed panels
    that see only half the orbit each
  - The P4 incidence oracle: incidence = max(0, dot(R(q_bi) * normal_b,
    sun_dir_inertial))

FROZEN conventions: power W, voltage V, current A, temperature K; SoC
in [0,1] over FULL capacity; attitude requires panels (electrical tier
only); times are absolute TDB ``et`` seconds past J2000; the march is
fully deterministic.

NOTE: example 20 uses the analytic pointing fallback; this example
feeds explicit panel geometry and attitude.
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
    AttitudeTelemetry,
    Battery,
    BatteryCell,
    BatteryPack,
    ElectricalPower,
    Eps,
    Loads,
    Panel,
    PanelArray,
    PowerSubsystem,
    SolarArray,
    SolarCell,
)

ctx = Context.spice()
earth = ctx.bodies().get("earth")
sun = ctx.bodies().get("sun")
R = earth.radius_km

# ---------------------------------------------------------------------------
# 1. Propagate a 550 km / 51.6 deg LEO for one orbit
# ---------------------------------------------------------------------------
print("=== Power Panels + Attitude Example ===")

ALT_KM = 550.0
INC_DEG = 51.6
r = R + ALT_KM
v = math.sqrt(earth.mu / r)
inc = math.radians(INC_DEG)
period = 2.0 * math.pi * math.sqrt(r**3 / earth.mu)
SAMPLE_STEP_S = 60.0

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

# ---------------------------------------------------------------------------
# 2. Electrical subsystem (low base load so SoC recovers in sun)
# ---------------------------------------------------------------------------
power = PowerSubsystem(
    solar_array=SolarArray(area_m2=4.0, cell_efficiency=0.3),
    battery=Battery(
        capacity_wh=420.0,
        depth_of_discharge_limit=0.8,
        charge_efficiency=0.95,
        discharge_efficiency=0.92,
    ),
    loads=Loads(base_load_w=20.0),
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
)

# ---------------------------------------------------------------------------
# 3. Analytic sun-tracking baseline (no attitude / panels)
# ---------------------------------------------------------------------------
analyzer = PowerAnalyzer()
tracking = analyzer.simulate(traj, power, ctx=ctx, sample_step_s=SAMPLE_STEP_S)
times = np.asarray(tracking.times_et_s, dtype=np.float64)
sunlit = tracking.shadow_fraction == 1.0
print(f"\n  [sun-tracking analytic] samples={tracking.sample_count}")
print(f"    Mean incidence (sunlit): {tracking.incidence[sunlit].mean():.4f}")
print(f"    Mean array power:        {tracking.array_p_w.mean():6.1f} W")
print(f"    Min SoC:                 {tracking.min_soc:.4f}")

# ---------------------------------------------------------------------------
# 4. Body-fixed dual-panel array with nadir-locked attitude
# ---------------------------------------------------------------------------
# Hold the body +Z axis anti-aligned with the Earth-direction (nadir
# lock): +Z panel faces deep space, -Z faces Earth. Build identity-to-
# nadir quaternions that rotate body +Z onto -r_hat (anti-radial).


def _quat_align(from_b: np.ndarray, to_i: np.ndarray) -> np.ndarray:
    """Scalar-first Hamilton quaternion rotating from_b onto to_i."""
    cross = np.cross(from_b, to_i)
    dot = float(np.dot(from_b, to_i))
    cross_norm = float(np.linalg.norm(cross))
    if cross_norm < 1e-15:
        return np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)
    axis = cross / cross_norm
    half = 0.5 * math.atan2(cross_norm, dot)
    return np.array(
        [math.cos(half), *(axis * math.sin(half))],
        dtype=np.float64,
    )


quats = np.empty((len(times), 4), dtype=np.float64)
body_z = np.array([0.0, 0.0, 1.0])
for i, t in enumerate(times):
    sc_pos = np.array(traj.state_at(float(t)).position)
    r_hat = sc_pos / np.linalg.norm(sc_pos)
    # Nadir lock: body +Z -> -r_hat (anti-Earth / zenith in body).
    quats[i] = _quat_align(body_z, -r_hat)

attitude = AttitudeTelemetry(times_s=times, q_bi=quats, epoch_et_s=0.0)
# Two 2 m^2 panels on opposite faces (total area matches the 4 m^2 array).
panels = PanelArray(
    panels=(
        Panel(name="zenith", normal_b=(0.0, 0.0, 1.0), area_m2=2.0),
        Panel(name="nadir", normal_b=(0.0, 0.0, -1.0), area_m2=2.0),
    )
)

body_fixed = analyzer.simulate(
    traj,
    power,
    ctx=ctx,
    attitude=attitude,
    panels=panels,
    sample_step_s=SAMPLE_STEP_S,
)

print(f"\n  [body-fixed dual panel + nadir attitude] samples={body_fixed.sample_count}")
print(f"    Mean incidence (sunlit): {body_fixed.incidence[sunlit].mean():.4f}")
print(f"    Mean array power:        {body_fixed.array_p_w.mean():6.1f} W")
print(f"    Min SoC:                 {body_fixed.min_soc:.4f}")
print(f"    Array power ratio vs tracking: "
      f"{body_fixed.array_p_w.mean() / tracking.array_p_w.mean():.2%}")

# ---------------------------------------------------------------------------
# 5. Sun-aligning attitude oracle (incidence exactly 1.0 on sunlit samples)
# ---------------------------------------------------------------------------
oracle_quats = np.empty((len(times), 4), dtype=np.float64)
for i, t in enumerate(times):
    sc_pos = np.array(traj.state_at(float(t)).position)
    sun_pos = np.array(sun.state_at(float(t), earth, ctx.native, "J2000")[:3])
    sun_dir = sun_pos - sc_pos
    sun_dir /= np.linalg.norm(sun_dir)
    oracle_quats[i] = _quat_align(body_z, sun_dir)

oracle = analyzer.simulate(
    traj,
    power,
    ctx=ctx,
    attitude=AttitudeTelemetry(times_s=times, q_bi=oracle_quats, epoch_et_s=0.0),
    panels=PanelArray(
        panels=(Panel(name="array", normal_b=(0.0, 0.0, 1.0), area_m2=4.0),)
    ),
    sample_step_s=SAMPLE_STEP_S,
)
oracle_sunlit = oracle.shadow_fraction == 1.0
incidence_err = np.abs(oracle.incidence[oracle_sunlit] - 1.0).max()
print(f"\n  [sun-aligning oracle] max |incidence - 1| on sunlit: {incidence_err:.2e}")

assert incidence_err <= 1e-12, f"P4 incidence oracle off by {incidence_err}"
assert body_fixed.array_p_w.mean() < tracking.array_p_w.mean(), (
    "nadir-locked dual panels should collect less mean power than sun-tracking"
)
assert np.array_equal(tracking.times_et_s, body_fixed.times_et_s)

# ---------------------------------------------------------------------------
# 6. Plots: incidence and array power across pointing modes
# ---------------------------------------------------------------------------
t_min = times / 60.0

fig, axes = plt.subplots(3, 1, figsize=(12, 9), sharex=True)
fig.suptitle("Power Panels + Attitude — tracking vs body-fixed vs oracle", fontsize=13)

axes[0].plot(t_min, tracking.incidence, label="sun-tracking analytic", lw=1.2)
axes[0].plot(t_min, body_fixed.incidence, label="nadir-locked dual panel", lw=1.2)
axes[0].plot(t_min, oracle.incidence, label="sun-aligning oracle", lw=1.0, alpha=0.85)
axes[0].set_ylabel("Incidence")
axes[0].set_ylim(-0.05, 1.05)
axes[0].legend(loc="lower right", fontsize=8)
axes[0].grid(True, alpha=0.3)

axes[1].plot(t_min, tracking.array_p_w, label="sun-tracking", lw=1.2)
axes[1].plot(t_min, body_fixed.array_p_w, label="body-fixed dual", lw=1.2)
axes[1].plot(t_min, oracle.array_p_w, label="oracle", lw=1.0, alpha=0.85)
axes[1].set_ylabel("Array power (W)")
axes[1].legend(loc="upper right", fontsize=8)
axes[1].grid(True, alpha=0.3)

axes[2].plot(t_min, tracking.soc, label="sun-tracking", lw=1.2)
axes[2].plot(t_min, body_fixed.soc, label="body-fixed dual", lw=1.2)
axes[2].fill_between(
    t_min, 0.0, 1.0 - tracking.shadow_fraction, color="0.6", alpha=0.35, label="eclipse"
)
axes[2].set_ylabel("SoC")
axes[2].set_xlabel("Time (min)")
axes[2].set_ylim(0.9, 1.02)
axes[2].legend(loc="lower right", fontsize=8)
axes[2].grid(True, alpha=0.3)

fig.tight_layout()
plt.show()

print("\nDone.")
