"""C10 link-budget closed-form tests over the python facade (SPICE
kernels loaded by the session conftest).

MILESTONE KEY TEST: with isotropic antennas on both ends, zero line
losses, a composite-G/T receiver, and free space, the exported margin
channel must equal the closed-form chain

    margin_db = eirp_dbw - fspl_db + g_over_t_db_k + 228.59916717321767
                - 10*log10(bit_rate_bps) - required_ebn0_db

at every above-mask sample within 1e-9 dB, and the FSPL channel must
equal 20*log10(4*pi*d_m*f/c) recomputed from range_km within 1e-9 dB.

FROZEN conventions under test: margin_db = achieved - required; dB chain
math single-homed in core comms/link/units.rs; range km with ONE km-to-m
conversion inside FSPL; times absolute TDB `et` seconds past J2000.
"""

import math

import numpy as np
import pytest

from leibniz.api import (
    CommsAnalyzer,
    Context,
    IntegratorConfig,
    Scenario,
    Spacecraft,
    SpacecraftState,
    run_simulation,
)
from leibniz.api.mission.ground_stations import GroundStation
from leibniz.api.comms.specs import (
    Antenna,
    CommsSubsystem,
    GainPattern,
    GroundTerminal,
    LinkSelection,
    Receiver,
    Transmitter,
)

# The exact core constants (comms/link/units.rs).
MINUS_BOLTZMANN_DBW_PER_K_HZ = 228.59916717321767
SPEED_OF_LIGHT_M_S = 299_792_458.0

FREQUENCY_HZ = 8.425e9
BIT_RATE_BPS = 1.0e6
REQUIRED_EBN0_DB = 2.5
G_OVER_T_DB_K = 30.0
MIN_ELEVATION_DEG = 5.0


@pytest.fixture(scope="module")
def ctx():
    return Context.spice()


@pytest.fixture(scope="module")
def leo_trajectory(ctx):
    """A 550 km / 51.6 deg circular LEO over one orbit (epoch et 0.0)."""
    earth = ctx.bodies().get("earth")
    r = earth.radius_km + 550.0
    v = math.sqrt(earth.mu / r)
    inc = math.radians(51.6)
    period = 2.0 * math.pi * math.sqrt(r**3 / earth.mu)
    scenario = (
        Scenario(epoch=0.0).add_body("earth", central=True).set_two_body(body="earth")
    )
    spacecraft = Spacecraft("chain-sat", mass_kg=500, area_m2=10)
    state = SpacecraftState.translational(
        [r, 0.0, 0.0, 0.0, v * math.cos(inc), v * math.sin(inc)], epoch=0.0
    )
    run = run_simulation(
        scenario,
        [(spacecraft, state)],
        time_span=(0.0, period),
        num_points=201,
        ctx=ctx,
        config=IntegratorConfig(rtol=1e-10),
    )
    return run["chain-sat"].trajectory


def _isotropic_antenna(name: str) -> Antenna:
    return Antenna(
        name=name,
        boresight_b=(0.0, 0.0, 1.0),
        reference_b=(1.0, 0.0, 0.0),
        pattern=GainPattern.isotropic(),
        polarization="rhcp",
    )


@pytest.fixture(scope="module")
def closed_form_budget(ctx, leo_trajectory):
    """Isotropic ends, zero line losses, G/T receiver, free space."""
    terminal = GroundTerminal(
        station=GroundStation(
            name="chain-station",
            lat_deg=35.0,
            lon_deg=-116.0,
            min_elevation_deg=MIN_ELEVATION_DEG,
        ),
        antennas=(_isotropic_antenna("dish"),),
        receivers=(
            Receiver(
                name="rx", antenna="dish", g_over_t_db_k=G_OVER_T_DB_K, line_loss_db=0.0
            ),
        ),
    )
    comms = CommsSubsystem(
        antennas=(_isotropic_antenna("omni"),),
        transmitters=(
            Transmitter(
                name="x-tx",
                frequency_hz=FREQUENCY_HZ,
                rf_power_w=20.0,
                antenna="omni",
                line_loss_db=0.0,
            ),
        ),
    )
    link = LinkSelection(
        direction="downlink",
        transmitter="x-tx",
        receiver="rx",
        bit_rate_bps=BIT_RATE_BPS,
        required_ebn0_db=REQUIRED_EBN0_DB,
    )
    # rf_propagation=None selects the free-space-only model (atmospheric
    # term exactly 0.0 dB); no modem block.
    return CommsAnalyzer().link_budget(
        leo_trajectory, terminal, comms, link, ctx=ctx, sample_step_s=30.0
    )


def test_central_mu_defaults_to_none_and_rejects_negative(ctx, leo_trajectory):
    """`central_mu_km3_s2` defaults to ``None`` (resolve the trajectory
    central body's mu, matching the CLI) instead of ``0.0``; an explicit
    negative value is rejected by the resolver, and explicit ``0.0`` stays
    force-free. The resolution precedence mirrors the JSON transport's
    ``resolve_central_mu`` so an omitted value agrees across CLI and Python.
    """
    terminal = GroundTerminal(
        station=GroundStation(
            name="mu-station",
            lat_deg=35.0,
            lon_deg=-116.0,
            min_elevation_deg=MIN_ELEVATION_DEG,
        ),
        antennas=(_isotropic_antenna("dish"),),
        receivers=(
            Receiver(
                name="rx", antenna="dish", g_over_t_db_k=G_OVER_T_DB_K, line_loss_db=0.0
            ),
        ),
    )
    comms = CommsSubsystem(
        antennas=(_isotropic_antenna("omni"),),
        transmitters=(
            Transmitter(
                name="x-tx",
                frequency_hz=FREQUENCY_HZ,
                rf_power_w=20.0,
                antenna="omni",
                line_loss_db=0.0,
            ),
        ),
    )
    link = LinkSelection(
        direction="downlink",
        transmitter="x-tx",
        receiver="rx",
        bit_rate_bps=BIT_RATE_BPS,
        required_ebn0_db=REQUIRED_EBN0_DB,
    )

    # Omitted (None default): the earth-centered trajectory resolves earth's
    # mu — the call succeeds rather than being forced force-free.
    CommsAnalyzer().link_budget(
        leo_trajectory, terminal, comms, link, ctx=ctx, sample_step_s=30.0
    )
    # Explicit 0.0 stays a valid force-free request.
    CommsAnalyzer().link_budget(
        leo_trajectory,
        terminal,
        comms,
        link,
        ctx=ctx,
        sample_step_s=30.0,
        central_mu_km3_s2=0.0,
    )
    # A negative mu is rejected by the resolver.
    with pytest.raises(ValueError, match="central_mu_km3_s2 must be finite"):
        CommsAnalyzer().link_budget(
            leo_trajectory,
            terminal,
            comms,
            link,
            ctx=ctx,
            sample_step_s=30.0,
            central_mu_km3_s2=-1.0,
        )


def test_closed_form_margin_chain(closed_form_budget):
    """MILESTONE KEY TEST: margin equals the closed-form dB chain at
    every above-mask sample within 1e-9 dB."""
    budget = closed_form_budget
    above = budget.above_min_elevation
    assert above.any(), "the pass geometry must rise above the mask"

    eirp = budget.eirp_dbw
    fspl = budget.fspl_db
    margin = budget.margin_db
    expected = (
        eirp
        - fspl
        + G_OVER_T_DB_K
        + MINUS_BOLTZMANN_DBW_PER_K_HZ
        - 10.0 * math.log10(BIT_RATE_BPS)
        - REQUIRED_EBN0_DB
    )
    error = np.abs(margin[above] - expected[above])
    assert error.max() <= 1e-9, f"closed-form margin mismatch: {error.max()} dB"

    # The isotropic/zero-loss chain also pins the sub-terms exactly.
    assert np.all(budget.tx_gain_dbi == 0.0)
    assert np.all(budget.tx_line_loss_db == 0.0)
    assert np.all(budget.rx_line_loss_db == 0.0)
    assert np.all(budget.atmospheric_db == 0.0), "free space means exactly 0.0 dB"
    assert np.all(budget.polarization_db == 0.0), "rhcp-to-rhcp is lossless"
    assert np.all(budget.g_over_t_db_k == G_OVER_T_DB_K)
    assert np.all(budget.required_ebn0_db == REQUIRED_EBN0_DB)


def test_fspl_matches_closed_form(closed_form_budget):
    """MILESTONE KEY TEST: fspl_db equals 20*log10(4*pi*d_m*f/c)
    recomputed from range_km within 1e-9 dB (ONE km-to-m conversion)."""
    budget = closed_form_budget
    range_m = budget.range_km * 1000.0
    expected = 20.0 * np.log10(
        4.0 * math.pi * range_m * FREQUENCY_HZ / SPEED_OF_LIGHT_M_S
    )
    error = np.abs(budget.fspl_db - expected)
    assert error.max() <= 1e-9, f"FSPL closed-form mismatch: {error.max()} dB"


def test_above_min_elevation_consistent_with_mask(closed_form_budget):
    """above_min_elevation is exactly elevation_rad >= the mask."""
    budget = closed_form_budget
    mask_rad = math.radians(MIN_ELEVATION_DEG)
    expected = budget.elevation_rad >= mask_rad
    assert np.array_equal(budget.above_min_elevation, expected)


def test_channel_lengths_all_equal_sample_count(closed_form_budget):
    """Every exported channel is parallel to the time channel."""
    budget = closed_form_budget
    n = budget.sample_count
    assert n > 0
    channels = [
        budget.times_et_s,
        budget.azimuth_rad,
        budget.elevation_rad,
        budget.range_km,
        budget.range_rate_km_s,
        budget.doppler_hz,
        budget.doppler_rate_hz_s,
        budget.tx_power_dbw,
        budget.tx_line_loss_db,
        budget.tx_gain_dbi,
        budget.eirp_dbw,
        budget.fspl_db,
        budget.atmospheric_db,
        budget.polarization_db,
        budget.rx_gain_dbi,
        budget.rx_line_loss_db,
        budget.g_over_t_db_k,
        budget.cn0_dbhz,
        budget.ebn0_db,
        budget.required_ebn0_db,
        budget.margin_db,
        budget.above_min_elevation,
    ]
    for k, channel in enumerate(channels):
        assert len(channel) == n, f"channel {k} length {len(channel)} != {n}"
    # No modem block: the modem channels are absent (None, never empty).
    assert budget.selected_modcod is None
    assert budget.achieved_info_rate_bps is None
    # The counting getters agree with the boolean channel.
    assert budget.visible_sample_count == int(budget.above_min_elevation.sum())
    closed = budget.above_min_elevation & (budget.margin_db >= 0.0)
    assert budget.closed_sample_count == int(closed.sum())
