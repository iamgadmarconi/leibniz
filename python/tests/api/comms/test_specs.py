"""C10 comms spec dataclass tests: to_native() lowering, degree-to-radian
conversion, string-enum rejection, receiver noise exclusivity, and the
terminal_from_catalog bridge.

No SPICE access is needed here (construction only); the session-wide
conftest SPICE initialization is harmless.

FROZEN conventions under test: degrees at the python boundary (radians
in core); the antenna frame {position_b (m), boresight_b, reference_b};
uplink = ground to space, downlink = space to ground.
"""

import dataclasses
import math
import re

import pytest

import leibniz._native as _native
from leibniz.api.mission.ground_stations import GroundStation, get_ground_station
from leibniz.api.comms.specs import (
    Acm,
    Antenna,
    AttitudeTelemetry,
    Battery,
    CommsSubsystem,
    DataGeneration,
    GainPattern,
    GroundTerminal,
    LinkSelection,
    Loads,
    Modem,
    PowerSubsystem,
    Receiver,
    Recorder,
    RfPropagation,
    ScheduleSpacecraft,
    SolarArray,
    TrackingLimits,
    Transmitter,
    Transponder,
    terminal_from_catalog,
)


def _antenna(name: str = "hga") -> Antenna:
    return Antenna(
        name=name,
        boresight_b=(0.0, 0.0, 1.0),
        reference_b=(1.0, 0.0, 0.0),
        pattern=GainPattern.parabolic(1.5, 0.55),
    )


def test_every_dataclass_to_native_constructs():
    """Every spec dataclass lowers to its `_native` DTO (no SPICE)."""
    antenna = _antenna()
    transmitter = Transmitter(
        name="x-tx", frequency_hz=8.425e9, rf_power_w=20.0, antenna="hga", line_loss_db=1.0
    )
    receiver = Receiver(name="rx", antenna="hga", system_noise_temperature_k=150.0)
    transponder = Transponder(
        name="bent-pipe",
        receive_antenna="hga",
        transmit_antenna="hga",
        translation_frequency_hz=1.0e8,
        gain_db=100.0,
    )
    comms = CommsSubsystem(
        antennas=(antenna,),
        transmitters=(transmitter,),
        receivers=(receiver,),
        transponders=(transponder,),
    )
    station = GroundStation(name="test-station", lat_deg=35.0, lon_deg=-116.0)
    terminal = GroundTerminal(
        station=station,
        antennas=(_antenna("dish"),),
        receivers=(Receiver(name="rx", antenna="dish", g_over_t_db_k=40.0),),
        antenna_count=2,
        setup_s=60.0,
        teardown_s=30.0,
    )
    link = LinkSelection(
        direction="downlink",
        transmitter="x-tx",
        receiver="rx",
        bit_rate_bps=1.0e7,
        required_ebn0_db=2.5,
    )
    lowered = {
        "GainPattern": GainPattern.isotropic().to_native(),
        "GainPattern-gaussian": GainPattern.gaussian(20.0, 4.0).to_native(),
        "GainPattern-tabulated": GainPattern.tabulated(
            [(0.0, 5.0), (90.0, 0.0), (180.0, -10.0)]
        ).to_native(),
        "Antenna": antenna.to_native(),
        "Transmitter": transmitter.to_native(),
        "Receiver": receiver.to_native(),
        "Transponder": transponder.to_native(),
        "CommsSubsystem": comms.to_native(),
        "GroundTerminal": terminal.to_native(),
        "LinkSelection": link.to_native(),
        "Acm": Acm.fixed("dvbs2-qpsk-1/2").to_native(),
        "Acm-hysteresis": Acm.threshold_hysteresis(5.0, 1.0).to_native(),
        "Modem": Modem(
            symbol_rate_hz=5.0e6,
            modcods=("dvbs2-qpsk-1/2", "dvbs2-qpsk-3/4"),
            acm=Acm.threshold_hysteresis(5.0, 1.0),
        ).to_native(),
        "TrackingLimits": TrackingLimits(max_abs_doppler_hz=2.5e5).to_native(),
        "RfPropagation-fso": RfPropagation.free_space_only().to_native(),
        "RfPropagation-itu": RfPropagation.itu_analytic().to_native(),
        "Recorder": Recorder(capacity_bits=2.0e9, initial_fill_bits=1.0e6).to_native(),
        "DataGeneration-const": DataGeneration.constant_rate(2.0e6).to_native(),
        "DataGeneration-duty": DataGeneration.duty_cycled(2.0e6, 600.0, 0.5).to_native(),
        "DataGeneration-piecewise": DataGeneration.piecewise(
            [(0.0, 1.0e6), (600.0, 0.0)]
        ).to_native(),
        "SolarArray-sun": SolarArray.sun_tracking(4.0, 0.3).to_native(),
        "SolarArray-lvlh": SolarArray.body_fixed_lvlh(4.0, 0.3, (0.0, 0.0, 1.0)).to_native(),
        "Battery": Battery(
            capacity_wh=500.0,
            depth_of_discharge_limit=0.7,
            charge_efficiency=0.95,
            discharge_efficiency=0.95,
        ).to_native(),
        "Loads": Loads(base_load_w=150.0, transmit_loads=(("x-tx", 200.0),)).to_native(),
        "AttitudeTelemetry": AttitudeTelemetry(
            times_s=[0.0, 10.0],
            q_bi=[[1.0, 0.0, 0.0, 0.0], [1.0, 0.0, 0.0, 0.0]],
            epoch_et_s=100.0,
        ).to_native(),
    }
    lowered["PowerSubsystem"] = PowerSubsystem(
        solar_array=SolarArray.sun_tracking(4.0, 0.3),
        battery=Battery(
            capacity_wh=500.0,
            depth_of_discharge_limit=0.7,
            charge_efficiency=0.95,
            discharge_efficiency=0.95,
        ),
        loads=Loads(base_load_w=150.0),
    ).to_native()
    for label, native in lowered.items():
        assert native is not None, f"{label}.to_native() returned None"

    # ScheduleSpacecraft carries a native trajectory; lowering the comms
    # block alone proves the dataclass wiring (the trajectory is a
    # pass-through object exercised by the SPICE-backed tests).
    entry = ScheduleSpacecraft(id="sat-1", trajectory=None, comms=comms, priority=1.0)
    assert entry.comms.to_native() is not None


def test_gaussian_pattern_lowers_degrees_to_radians():
    """MILESTONE KEY TEST (deg-to-rad lowering): the gaussian pattern's
    half-power beamwidth crosses the python boundary in DEGREES and is
    stored in core as RADIANS (asserted via the native repr fields; the
    -3 dB point at half the HPBW is asserted bindings-side)."""
    native = GainPattern.gaussian(20.0, 4.0).to_native()
    text = repr(native)
    match = re.search(r"half_power_beamwidth_rad:\s*([0-9.eE+-]+)", text)
    assert match is not None, f"repr should expose the stored radians: {text}"
    stored_rad = float(match.group(1))
    assert stored_rad == pytest.approx(math.radians(4.0), abs=1e-12)
    peak = re.search(r"peak_gain_dbi:\s*([0-9.eE+-]+)", text)
    assert peak is not None and float(peak.group(1)) == 20.0

    # Tabulated points lower degree angles the same way.
    tab = repr(GainPattern.tabulated([(0.0, 5.0), (90.0, 0.0), (180.0, -10.0)]).to_native())
    assert f"{math.radians(90.0)}" in tab or "1.5707963267948966" in tab


def test_invalid_polarization_raises_listing_accepted_values():
    antenna = dataclasses.replace(_antenna(), polarization="bogus")
    with pytest.raises(ValueError) as err:
        antenna.to_native()
    message = str(err.value)
    for accepted in ("rhcp", "lhcp", "linear"):
        assert accepted in message, f"message should list '{accepted}': {message}"


def test_invalid_direction_raises_listing_accepted_values():
    link = LinkSelection(
        direction="sideways",
        transmitter="x-tx",
        receiver="rx",
        bit_rate_bps=1.0e7,
        required_ebn0_db=2.5,
    )
    with pytest.raises(ValueError) as err:
        link.to_native()
    message = str(err.value)
    for accepted in ("uplink", "downlink"):
        assert accepted in message, f"message should list '{accepted}': {message}"


def test_invalid_rain_polarization_raises_listing_accepted_values():
    rf = RfPropagation.itu_analytic(rain_polarization="diagonal")
    with pytest.raises(ValueError) as err:
        rf.to_native()
    message = str(err.value)
    for accepted in ("horizontal", "vertical", "circular"):
        assert accepted in message, f"message should list '{accepted}': {message}"


def test_rf_propagation_and_data_generation_validate_at_construction():
    """MILESTONE KEY TEST (constructor delegation): the native
    RfPropagation.itu_analytic and DataGeneration constructors delegate
    to the core validators, so a bad field is rejected AT the DTO
    boundary (with the core message) instead of surfacing later inside
    analyzer.link_budget/simulate."""
    with pytest.raises(ValueError, match="rain_rate_mm_h"):
        _native.RfPropagation.itu_analytic(7.5, -3.0, 0.01, 4.0, "circular")
    with pytest.raises(ValueError, match="DutyCycled"):
        _native.DataGeneration.duty_cycled(1.0e6, -5.0, 2.0)
    with pytest.raises(ValueError, match="ConstantRate"):
        _native.DataGeneration.constant_rate(-1.0)
    with pytest.raises(ValueError, match="PiecewiseTimeline"):
        _native.DataGeneration.piecewise([])

    # The api dataclasses surface the same core rejections when lowered.
    with pytest.raises(ValueError, match="rain_rate_mm_h"):
        RfPropagation.itu_analytic(rain_rate_mm_h=-3.0).to_native()
    with pytest.raises(ValueError, match="DutyCycled"):
        DataGeneration.duty_cycled(1.0e6, -5.0, 2.0).to_native()


def test_receiver_noise_exclusivity():
    """MILESTONE KEY TEST (noise exclusivity): exactly one of the two
    noise figures must be given; zero or two raise ValueError."""
    with pytest.raises(ValueError, match="exactly one"):
        Receiver(name="rx", antenna="dish").to_native()
    with pytest.raises(ValueError, match="exactly one"):
        Receiver(
            name="rx",
            antenna="dish",
            system_noise_temperature_k=150.0,
            g_over_t_db_k=30.0,
        ).to_native()
    assert Receiver(name="rx", antenna="dish", system_noise_temperature_k=150.0).to_native()
    assert Receiver(name="rx", antenna="dish", g_over_t_db_k=30.0).to_native()


def test_rf_propagation_itu_defaults_mirror_native():
    """The itu_analytic classmethod defaults mirror the native defaults
    (7.5 g/m^3, 0.0 mm/h, 0.01 percent, 4.0 km, circular)."""
    rf = RfPropagation.itu_analytic()
    assert rf.water_vapor_density_g_m3 == 7.5
    assert rf.rain_rate_mm_h == 0.0
    assert rf.rain_exceedance_percent == 0.01
    assert rf.rain_height_km == 4.0
    assert rf.rain_polarization == "circular"
    assert repr(rf.to_native()) == repr(
        _native.RfPropagation.itu_analytic(7.5, 0.0, 0.01, 4.0, "circular")
    )


def test_terminal_from_catalog_dss14():
    """MILESTONE KEY TEST (catalog bridge): gs_dss14 builds a terminal
    whose receiver G/T is exactly the 810-005 representative 61.0 dB/K
    and whose antenna is a 70 m parabolic dish."""
    station = get_ground_station("gs_dss14")
    terminal = terminal_from_catalog(station, frequency_hz=8.425e9)

    assert terminal.station is station
    assert len(terminal.receivers) == 1 and len(terminal.antennas) == 1
    receiver = terminal.receivers[0]
    assert receiver.name == "rx"
    assert receiver.antenna == "dish"
    assert receiver.g_over_t_db_k == 61.0
    assert receiver.system_noise_temperature_k is None
    antenna = terminal.antennas[0]
    assert antenna.name == "dish"
    assert antenna.pattern.kind == "parabolic"
    assert antenna.pattern.diameter_m == 70.0
    assert antenna.pattern.aperture_efficiency == 0.55
    # Placeholders: ground pointing is handled by the topocentric chain.
    assert antenna.boresight_b == (0.0, 0.0, 1.0)
    assert antenna.reference_b == (1.0, 0.0, 0.0)
    assert antenna.polarization == "rhcp"
    # Scheduling capacity defaults.
    assert terminal.antenna_count == 1
    assert terminal.setup_s == 0.0 and terminal.teardown_s == 0.0
    # And the whole terminal lowers to native.
    assert terminal.to_native() is not None


def test_terminal_from_catalog_rejects_band_mismatched_g_over_t():
    """MILESTONE KEY TEST (band bookkeeping): the catalog G/T figures
    are 810-005 X-band values, so requesting a terminal at an S-band
    carrier must raise instead of silently applying the X-band-only
    61.0 dB/K composite G/T (about 10 dB optimistic at S-band)."""
    dss14 = get_ground_station("gs_dss14")
    with pytest.raises(ValueError) as err:
        terminal_from_catalog(dss14, frequency_hz=2.2e9)
    message = str(err.value)
    assert "gs_dss14" in message
    assert "g_over_t" in message
    assert "X" in message and "S" in message

    # Overriding BOTH the figure and its band builds an S-band terminal.
    s_band_station = dataclasses.replace(dss14, g_over_t_db_k=51.0, g_over_t_band="S")
    terminal = terminal_from_catalog(s_band_station, frequency_hz=2.2e9)
    assert terminal.receivers[0].g_over_t_db_k == 51.0

    # Clearing the band constraint (None) also disables the check —
    # the documented override path for custom configurations.
    unconstrained = dataclasses.replace(dss14, g_over_t_band=None)
    assert terminal_from_catalog(unconstrained, frequency_hz=2.2e9) is not None


def test_terminal_from_catalog_rejects_frequency_outside_declared_bands():
    """A carrier outside the station's declared bands raises naming the
    station key, the mapped band, and the supported bands."""
    # DSS-13 declares (X, Ka) only: an S-band carrier is rejected by the
    # bands check itself (no G/T figure involved).
    dss13 = get_ground_station("gs_dss13")
    with pytest.raises(ValueError) as err:
        terminal_from_catalog(dss13, frequency_hz=2.2e9)
    message = str(err.value)
    assert "gs_dss13" in message
    assert "S" in message and "Ka" in message

    # A carrier outside every mapped band is called out as unmapped.
    dss14 = get_ground_station("gs_dss14")
    with pytest.raises(ValueError, match="unmapped"):
        terminal_from_catalog(dss14, frequency_hz=100.0e9)

    # A station with NO declared bands (custom entry) skips both checks.
    custom = GroundStation(
        name="custom", code="CST", antenna_diameter_m=5.0, g_over_t_db_k=20.0
    )
    assert terminal_from_catalog(custom, frequency_hz=2.2e9) is not None

    # The deep-space X-band uplink allocation (7.1x GHz) classifies as X
    # (space-comms usage), so DSS-14 accepts it.
    assert terminal_from_catalog(dss14, frequency_hz=7.15e9) is not None


def test_terminal_from_catalog_missing_rf_metadata_names_key_and_field():
    """A catalog station without RF metadata raises ValueError naming the
    station key and the missing field."""
    # ESTRACK catalog stations carry no public G/T reference.
    nnorcia = get_ground_station("gs_esa_nnorcia")
    with pytest.raises(ValueError) as err:
        terminal_from_catalog(nnorcia, frequency_hz=8.425e9)
    message = str(err.value)
    assert "gs_esa_nnorcia" in message
    assert "g_over_t_db_k" in message

    # A station without a dish diameter names antenna_diameter_m.
    bare = GroundStation(name="bare", code="BARE", g_over_t_db_k=40.0)
    with pytest.raises(ValueError) as err:
        terminal_from_catalog(bare, frequency_hz=8.425e9)
    message = str(err.value)
    assert "BARE" in message
    assert "antenna_diameter_m" in message

    # A bad carrier is rejected before the metadata checks.
    with pytest.raises(ValueError, match="frequency_hz"):
        terminal_from_catalog(get_ground_station("gs_dss14"), frequency_hz=0.0)
