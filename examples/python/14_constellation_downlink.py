"""Constellation Downlink -- scheduling, data flow, and power gating.

Demonstrates (comms C10 surface):
  - A 4-spacecraft LEO constellation (equal altitude, RAAN spaced 90 deg)
  - CommsAnalyzer.schedule: deterministic greedy-priority contact
    scheduling against per-station antenna capacity (1 antenna per
    station, 60 s setup/teardown) with visible contention: scheduled vs
    rejected opportunities and station utilization
  - CommsAnalyzer.simulate for one spacecraft: recorder fill/drain gated
    by its scheduled intervals, with a power subsystem (sun-tracking
    array, battery, base + transmit loads) gating the transmitter
  - Plot-ready numpy channels emitted as aligned text columns

FROZEN conventions: margin_db = achieved - required (the link closes iff
margin_db >= closure_threshold_db); downlink = space to ground; times
are absolute TDB `et` seconds past J2000; throughput integrates
rate * (1 - FER) over scheduled INTERSECT link-closed intervals; the
scheduler and data-flow sim are fully deterministic.

NOTE: examples 11 and 12 are reserved for the in-flight ADCS milestone
surface (do NOT renumber this file).
"""

from _init_spice import init_spice

init_spice()

import dataclasses
import math

import numpy as np

from leibniz.api import CommsAnalyzer, Context, Propagator, Scenario, Spacecraft, SpacecraftState
from leibniz.api.dynamics.propagator import IntegratorConfig
from leibniz.api.mission.ground_stations import get_ground_station
from leibniz.api.comms.specs import (
    Antenna,
    Battery,
    CommsSubsystem,
    DataGeneration,
    GainPattern,
    LinkSelection,
    Loads,
    PowerSubsystem,
    Recorder,
    RfPropagation,
    ScheduleSpacecraft,
    SolarArray,
    Transmitter,
    terminal_from_catalog,
)

ctx = Context()
earth = ctx.bodies().get("earth")
R = earth.radius_km

# ---------------------------------------------------------------------------
# 1. Propagate a 4-spacecraft constellation (RAAN spaced 90 deg)
# ---------------------------------------------------------------------------
print("=== Constellation Downlink Example (scheduling + data flow + power) ===")

ALT_KM = 550.0
INC_DEG = 51.6
r = R + ALT_KM
v = math.sqrt(earth.mu / r)
inc = math.radians(INC_DEG)
period = 2.0 * math.pi * math.sqrt(r**3 / earth.mu)

scenario = Scenario(epoch=0.0).add_body("earth", central=True).set_two_body(body="earth")
propagator = Propagator(config=IntegratorConfig(rtol=1e-10))


def circular_state(raan_deg: float, arg_lat_deg: float) -> list[float]:
    """J2000 cartesian state of a circular orbit from RAAN and argument
    of latitude (constellation plane geometry)."""
    raan = math.radians(raan_deg)
    u = math.radians(arg_lat_deg)
    cos_o, sin_o = math.cos(raan), math.sin(raan)
    cos_u, sin_u = math.cos(u), math.sin(u)
    cos_i, sin_i = math.cos(inc), math.sin(inc)
    pos = [
        r * (cos_o * cos_u - sin_o * sin_u * cos_i),
        r * (sin_o * cos_u + cos_o * sin_u * cos_i),
        r * (sin_u * sin_i),
    ]
    vel = [
        v * (-cos_o * sin_u - sin_o * cos_u * cos_i),
        v * (-sin_o * sin_u + cos_o * cos_u * cos_i),
        v * (cos_u * sin_i),
    ]
    return pos + vel


# sat-2's phase is chosen so its first DSS-14 pass OVERLAPS sat-1's --
# with one antenna at DSS-14 the lower-priority spacecraft loses the
# contention (rejected or trimmed).
SAT_GEOMETRY = [  # (id, raan_deg, arg_lat_deg, priority): higher priority wins
    ("sat-1", 0.0, 0.0, 4.0),
    ("sat-2", 90.0, -70.0, 3.0),
    ("sat-3", 180.0, 60.0, 2.0),
    ("sat-4", 270.0, 90.0, 1.0),
]

trajectories = {}
for sat_id, raan_deg, arg_lat_deg, _priority in SAT_GEOMETRY:
    sc = Spacecraft(sat_id, mass_kg=250, area_m2=4)
    state = SpacecraftState.translational(circular_state(raan_deg, arg_lat_deg), epoch=0.0)
    response = propagator.propagate(
        scenario, sc, state, time_span=(0.0, 2.0 * period), num_points=401, ctx=ctx,
    )
    trajectories[sat_id] = response.trajectory
print(f"  Constellation: {len(SAT_GEOMETRY)} spacecraft at {ALT_KM:.0f} km / "
      f"{INC_DEG:.1f} deg, RAAN spaced 90 deg, {2.0 * period / 3600:.2f} h horizon")

# ---------------------------------------------------------------------------
# 2. RF configuration: shared downlink, two single-antenna stations
# ---------------------------------------------------------------------------
FREQUENCY_HZ = 8.425e9
SETUP_S = 60.0
TEARDOWN_S = 60.0

# DSS-14 straight from the catalog (70 m, G/T 61.0 dB/K).
dss14 = dataclasses.replace(
    terminal_from_catalog(get_ground_station("gs_dss14"), frequency_hz=FREQUENCY_HZ),
    antenna_count=1, setup_s=SETUP_S, teardown_s=TEARDOWN_S,
)

# Cebreros (ESTRACK DSA-2, 35 m): the catalog carries no public G/T
# reference for ESTRACK stations, so we OVERRIDE g_over_t_db_k with a
# representative 50.8 dB/K X-band figure (35 m class) before building
# the terminal. Values are user-overridable per station by design.
cebreros_station = dataclasses.replace(
    get_ground_station("gs_esa_cebreros"), g_over_t_db_k=50.8,
)
cebreros = dataclasses.replace(
    terminal_from_catalog(cebreros_station, frequency_hz=FREQUENCY_HZ),
    antenna_count=1, setup_s=SETUP_S, teardown_s=TEARDOWN_S,
)

terminals = [dss14, cebreros]

# Every spacecraft flies the same RF chain (a 0.5 m X-band downlink dish).
comms = CommsSubsystem(
    antennas=(
        Antenna(
            name="hga",
            boresight_b=(0.0, 0.0, 1.0),
            reference_b=(1.0, 0.0, 0.0),
            pattern=GainPattern.parabolic(0.5, 0.55),
            polarization="rhcp",
        ),
    ),
    transmitters=(
        Transmitter(
            name="x-tx",
            frequency_hz=FREQUENCY_HZ,
            rf_power_w=20.0,
            antenna="hga",
            line_loss_db=1.0,
        ),
    ),
)

link = LinkSelection(
    direction="downlink",
    transmitter="x-tx",
    receiver="rx",
    bit_rate_bps=1.0e7,
    required_ebn0_db=2.5,
)
rf_propagation = RfPropagation.itu_analytic()

# ---------------------------------------------------------------------------
# 3. Constellation schedule with station contention
# ---------------------------------------------------------------------------
analyzer = CommsAnalyzer()

spacecraft_entries = [
    ScheduleSpacecraft(id=sat_id, trajectory=trajectories[sat_id], comms=comms, priority=priority)
    for sat_id, _raan, _arg_lat, priority in SAT_GEOMETRY
]

schedule = analyzer.schedule(
    spacecraft_entries, terminals, link,
    ctx=ctx,
    rf_propagation=rf_propagation,
    central_mu_km3_s2=earth.mu,
    sample_step_s=30.0,
)

print(f"\n  Opportunities: {schedule.opportunity_count} "
      f"(scheduled: {schedule.scheduled_count}, rejected: {schedule.rejected_count}, "
      f"conflicts: {schedule.conflict_count})")

print("\n  Scheduled contacts (deterministic greedy priority, "
      f"setup/teardown {SETUP_S:.0f}/{TEARDOWN_S:.0f} s):")
print(f"    {'spacecraft':<10} {'station':<8} {'start (et s)':>12} {'end (et s)':>12} "
      f"{'dur (s)':>8} {'prio':>5} {'trimmed':>8}")
for c in schedule.scheduled:
    print(f"    {c.spacecraft_id:<10} {c.station_id:<8} {c.start_et_s:>12.1f} "
          f"{c.end_et_s:>12.1f} {c.duration_s:>8.0f} {c.priority:>5.1f} "
          f"{str(c.trimmed):>8}")

print("\n  Rejected opportunities (with reasons):")
if not schedule.rejected:
    print("    (none)")
for rj in schedule.rejected:
    print(f"    {rj.spacecraft_id:<10} {rj.station_id:<8} {rj.start_et_s:>12.1f} "
          f"{rj.end_et_s:>12.1f} {rj.duration_s:>8.0f} {rj.priority:>5.1f} "
          f"reason={rj.reason}")

print("\n  Station utilization over the horizon:")
for u in schedule.utilization:
    print(f"    {u.station_id:<8} contacts={u.scheduled_contacts:<3} "
          f"busy={u.busy_s:>7.0f} s  utilization={u.utilization:.3f}")

# ---------------------------------------------------------------------------
# 4. Data-flow + power simulation for sat-1, gated by its schedule
# ---------------------------------------------------------------------------
SIM_SAT = "sat-1"
sat_intervals = [
    (c.start_et_s, c.end_et_s) for c in schedule.scheduled if c.spacecraft_id == SIM_SAT
]
print(f"\n  Simulating '{SIM_SAT}' against '{dss14.station.code}' with "
      f"{len(sat_intervals)} scheduled interval(s) as the drain gate")

power = PowerSubsystem(
    solar_array=SolarArray.sun_tracking(4.0, 0.3),
    battery=Battery(
        capacity_wh=500.0,
        depth_of_discharge_limit=0.7,
        charge_efficiency=0.95,
        discharge_efficiency=0.95,
    ),
    loads=Loads(base_load_w=150.0, transmit_loads=(("x-tx", 200.0),)),
)

sim = analyzer.simulate(
    trajectories[SIM_SAT], dss14, comms, link,
    Recorder(capacity_bits=2.0e9),
    DataGeneration.constant_rate(2.0e6),
    ctx=ctx,
    rf_propagation=rf_propagation,
    central_mu_km3_s2=earth.mu,
    power=power,
    schedule=sat_intervals,
    sample_step_s=30.0,
)

print(f"\n  Data-flow summary ('{SIM_SAT}'):")
print(f"    generated:    {sim.total_generated_bits / 1e9:>8.3f} Gbit")
print(f"    downlinked:   {sim.total_downlinked_bits / 1e9:>8.3f} Gbit")
print(f"    dropped:      {sim.total_dropped_bits / 1e9:>8.3f} Gbit")
print(f"    peak backlog: {sim.peak_fill_bits / 1e9:>8.3f} Gbit "
      f"(capacity {sim.capacity_bits / 1e9:.1f} Gbit)")
print(f"    final fill:   {sim.final_fill_bits / 1e9:>8.3f} Gbit over "
      f"{sim.sample_count} samples, {sim.pass_count} pass(es)")

# ---------------------------------------------------------------------------
# 5. Plot-ready channels as aligned text columns (no matplotlib needed)
# ---------------------------------------------------------------------------
# FROZEN naming: the `_et_s` suffix marks ABSOLUTE TDB epochs (a bare
# `_s` suffix means sim-relative seconds elsewhere on this surface).
times_et_s = sim.times_et_s
fill_bits = sim.recorder_fill_bits
battery_wh = sim.battery_wh  # present because a power subsystem was passed
link_closed = sim.link_closed

N_PREVIEW = 12
print(f"\n  Plot-ready channels (first {N_PREVIEW} of {len(times_et_s)} samples):\n")
print(f"    {'t (et s)':>10} {'fill (Mbit)':>12} {'battery (Wh)':>13} {'link_closed':>12}")
for k in range(min(N_PREVIEW, len(times_et_s))):
    print(f"    {times_et_s[k]:>10.1f} {fill_bits[k] / 1e6:>12.3f} "
          f"{battery_wh[k]:>13.2f} {str(bool(link_closed[k])):>12}")
print("    ...")
print(f"    {'min':>10} {np.min(fill_bits) / 1e6:>12.3f} {np.min(battery_wh):>13.2f} "
      f"{str(bool(np.min(link_closed))):>12}")
print(f"    {'max':>10} {np.max(fill_bits) / 1e6:>12.3f} {np.max(battery_wh):>13.2f} "
      f"{str(bool(np.max(link_closed))):>12}")

print("\nDone.")
