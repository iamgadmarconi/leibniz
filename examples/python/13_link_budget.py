"""Link Budget -- LEO X-band downlink to a DSN 70 m station.

Demonstrates (comms C10 surface):
  - terminal_from_catalog: DSS-14 (70 m, G/T 61.0 dB/K from the 810-005
    representative catalog values)
  - CommsAnalyzer.link_budget: the full per-term dB chain (EIRP, FSPL,
    ITU analytic atmosphere, polarization, G/T, C/N0, Eb/N0, margin)
  - CommsAnalyzer.contacts: RF-feasible contact windows with az/el,
    range, and Doppler at the window edges
  - The C4 modem layer: a DVB-S2 MODCOD ladder (most robust first) under
    threshold-hysteresis ACM

FROZEN conventions: margin_db = achieved - required (the link closes iff
margin_db >= closure_threshold_db); uplink = ground to space, downlink =
space to ground (every link selection is unidirectional); Doppler
f_rx = f_tx * (1 - range_rate/c) with positive range rate = opening;
times are absolute TDB `et` seconds past J2000; degrees at the python
boundary; dB chain math lives in core comms/link/units.rs.

NOTE: examples 11 and 12 are reserved for the in-flight ADCS milestone
surface (do NOT renumber this file).
"""

from _init_spice import init_spice

init_spice()

import math

import numpy as np

from leibniz.api import (
    CommsAnalyzer,
    Context,
    IntegratorConfig,
    Scenario,
    Spacecraft,
    SpacecraftState,
    run_simulation,
)
from leibniz.api.mission.ground_stations import get_ground_station
from leibniz.api.comms.specs import (
    Acm,
    Antenna,
    CommsSubsystem,
    GainPattern,
    LinkSelection,
    Modem,
    RfPropagation,
    Transmitter,
    terminal_from_catalog,
)

ctx = Context.spice()
earth = ctx.bodies().get("earth")
R = earth.radius_km

# ---------------------------------------------------------------------------
# 1. Propagate a 550 km / 51.6 deg LEO for about 2 orbits
# ---------------------------------------------------------------------------
print("=== Link Budget Example (X-band LEO downlink to DSS-14) ===")

ALT_KM = 550.0
INC_DEG = 51.6
r = R + ALT_KM
v = math.sqrt(earth.mu / r)
inc = math.radians(INC_DEG)
period = 2.0 * math.pi * math.sqrt(r**3 / earth.mu)

scenario = Scenario(epoch=0.0).add_body("earth", central=True).set_two_body(body="earth")
spacecraft = Spacecraft("comm-sat", mass_kg=500, area_m2=10)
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
)["comm-sat"].trajectory
print(f"  Orbit: {ALT_KM:.0f} km / {INC_DEG:.1f} deg, period={period / 60:.1f} min")
print(f"  Propagated: {traj.n_points} points over {2.0 * period / 3600:.2f} hours")

# ---------------------------------------------------------------------------
# 2. RF configuration
# ---------------------------------------------------------------------------
FREQUENCY_HZ = 8.425e9  # X-band downlink carrier
BIT_RATE_BPS = 1.0e7
REQUIRED_EBN0_DB = 2.5

# Ground: DSS-14 from the catalog (70 m dish, G/T 61.0 dB/K -- 810-005
# representative X-band values).
terminal = terminal_from_catalog(get_ground_station("gs_dss14"), frequency_hz=FREQUENCY_HZ)

# Space: a 20 W X-band transmitter (1.0 dB line loss) on a 1.5 m
# parabolic high-gain antenna (aperture efficiency 0.55, RHCP).
comms = CommsSubsystem(
    antennas=(
        Antenna(
            name="hga",
            boresight_b=(0.0, 0.0, 1.0),
            reference_b=(1.0, 0.0, 0.0),
            pattern=GainPattern.parabolic(1.5, 0.55),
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

# FROZEN direction convention: downlink = space to ground.
link = LinkSelection(
    direction="downlink",
    transmitter="x-tx",
    receiver="rx",
    bit_rate_bps=BIT_RATE_BPS,
    required_ebn0_db=REQUIRED_EBN0_DB,
)

# ITU analytic atmosphere at its native defaults (7.5 g/m^3 water vapor,
# no rain) and a most-robust-first DVB-S2 ladder from the embedded
# registry under threshold-hysteresis ACM (up 5.0 dB, down 1.0 dB: the
# 4 dB hold band clears this ladder's worst adjacent-rung margin delta,
# the core no-chatter guarantee).
rf_propagation = RfPropagation.itu_analytic()
modem = Modem(
    symbol_rate_hz=5.0e6,
    modcods=(
        "dvbs2-qpsk-1/2",
        "dvbs2-qpsk-3/4",
        "dvbs2-8psk-3/4",
        "dvbs2-16apsk-3/4",
    ),
    acm=Acm.threshold_hysteresis(5.0, 1.0),
)

# ---------------------------------------------------------------------------
# 3. Link budget series + RF-feasible contact windows
# ---------------------------------------------------------------------------
analyzer = CommsAnalyzer()

budget = analyzer.link_budget(
    traj, terminal, comms, link,
    ctx=ctx,
    rf_propagation=rf_propagation,
    modem=modem,
    central_mu_km3_s2=earth.mu,
    sample_step_s=10.0,
)
contacts = analyzer.contacts(
    traj, [terminal], comms, link,
    ctx=ctx,
    rf_propagation=rf_propagation,
    modem=modem,
    central_mu_km3_s2=earth.mu,
    sample_step_s=10.0,
)[0]

windows = contacts.windows
print(f"\n  Samples: {budget.sample_count} "
      f"(visible: {budget.visible_sample_count}, closed: {budget.closed_sample_count})")
print(f"  RF-feasible contact windows at '{contacts.station_id}': {len(windows)}")
if not windows:
    raise SystemExit("no contact window found -- unexpected for this geometry")

# ---------------------------------------------------------------------------
# 4. Per-term budget table at the max-elevation sample of the first window
# ---------------------------------------------------------------------------
times = budget.times_et_s
elevation = budget.elevation_rad
first = windows[0]
in_window = (times >= first.start_epoch_et) & (times <= first.end_epoch_et)
peak = int(np.flatnonzero(in_window)[np.argmax(elevation[in_window])])

selected = budget.selected_modcod
achieved_bps = budget.achieved_info_rate_bps

print(f"\n  First window: [{first.start_epoch_et:.1f}, {first.end_epoch_et:.1f}] et s "
      f"({first.duration_s:.0f} s)")
print(f"  Budget at max elevation (t={times[peak]:.1f} et s, "
      f"el={math.degrees(elevation[peak]):.1f} deg, "
      f"range={budget.range_km[peak]:.1f} km):\n")

# NOTE (composite G/T mode): the receiver was built from the catalog's
# composite G/T figure, so the chain uses only the off-boresight DELTA
# of the rx pattern (0 dB at boresight) and `budget.rx_gain_dbi` (about
# 73 dBi here) is informational-only — it is NOT added to C/N0. The
# table therefore omits it (matching the rust twin example): printing
# it between the loss rows and G/T would make a hand-sum of the table
# double-count the rx gain by about 73 dB.
rows = [
    ("Tx power", budget.tx_power_dbw[peak], "dBW"),
    ("Tx line loss", -budget.tx_line_loss_db[peak], "dB"),
    ("Tx antenna gain", budget.tx_gain_dbi[peak], "dBi"),
    ("EIRP", budget.eirp_dbw[peak], "dBW"),
    ("FSPL", -budget.fspl_db[peak], "dB"),
    ("Atmospheric loss", -budget.atmospheric_db[peak], "dB"),
    ("Polarization loss", -budget.polarization_db[peak], "dB"),
    ("G/T", budget.g_over_t_db_k[peak], "dB/K"),
    ("C/N0", budget.cn0_dbhz[peak], "dB-Hz"),
    ("Eb/N0 (achieved)", budget.ebn0_db[peak], "dB"),
    ("Eb/N0 (required)", budget.required_ebn0_db[peak], "dB"),
    ("Margin", budget.margin_db[peak], "dB"),
]
print(f"    {'Term':<20} {'Value':>12}  Unit")
print(f"    {'-' * 20} {'-' * 12}  {'-' * 5}")
for term, value, unit in rows:
    print(f"    {term:<20} {value:>12.2f}  {unit}")

# The printed table hand-sums by construction (the FROZEN dB chain):
# summing EVERY row from EIRP through G/T (losses carry their minus
# signs in the table) plus the Boltzmann constant reproduces the C/N0
# row — with the exact CODATA k = 1.380649e-23 J/K — then
# Eb/N0 = C/N0 - 10*log10(bit rate) and margin = achieved - required.
# A row inserted into that span that the chain does not actually add
# (e.g. the informational rx antenna gain under composite G/T) breaks
# this identity and the example fails loudly.
MINUS_BOLTZMANN_DBW_PER_K_HZ = 228.599167173218  # -10*log10(1.380649e-23)
labels = [term for term, _value, _unit in rows]
values = {term: value for term, value, _unit in rows}
summed_span = rows[labels.index("EIRP"):labels.index("C/N0")]
hand_sum_cn0 = sum(value for _t, value, _u in summed_span) + MINUS_BOLTZMANN_DBW_PER_K_HZ
assert abs(hand_sum_cn0 - values["C/N0"]) < 1e-9, (
    f"budget table does not hand-sum: rows EIRP..G/T give C/N0 {hand_sum_cn0}, "
    f"chain gives {values['C/N0']} (a row is missing, double-counted, or "
    "informational-only and must not be printed in the summed span)"
)
hand_sum_margin = (
    values["C/N0"] - 10.0 * math.log10(BIT_RATE_BPS) - values["Eb/N0 (required)"]
)
assert abs(hand_sum_margin - values["Margin"]) < 1e-9, (
    f"budget table does not hand-sum: rows give margin {hand_sum_margin}, "
    f"chain gives {values['Margin']}"
)
print("\n    (table verified: EIRP-FSPL-atm-pol+G/T-10log10(k) = C/N0 to 1e-9 dB)")
if selected is not None:
    print(f"\n    ACM selected MODCOD: {selected[peak]} "
          f"(achieved info rate {achieved_bps[peak] / 1e6:.2f} Mbit/s)")

# ---------------------------------------------------------------------------
# 5. Contact-window table: az/el/range/Doppler at the window edges
# ---------------------------------------------------------------------------
azimuth = budget.azimuth_rad
range_km = budget.range_km
doppler = budget.doppler_hz

print(f"\n  Contact windows ('{contacts.station_id}', downlink at "
      f"{FREQUENCY_HZ / 1e9:.3f} GHz):\n")
print(f"    {'#':>2} {'edge':<5} {'t (et s)':>10} {'az (deg)':>9} "
      f"{'el (deg)':>9} {'range (km)':>11} {'Doppler (kHz)':>14}")
for i, window in enumerate(windows):
    for edge_name, edge_t in (("start", window.start_epoch_et), ("end", window.end_epoch_et)):
        k = int(np.argmin(np.abs(times - edge_t)))
        print(f"    {i:>2} {edge_name:<5} {edge_t:>10.1f} "
              f"{math.degrees(azimuth[k]):>9.2f} {math.degrees(elevation[k]):>9.2f} "
              f"{range_km[k]:>11.1f} {doppler[k] / 1e3:>14.2f}")

print("\nDone.")
