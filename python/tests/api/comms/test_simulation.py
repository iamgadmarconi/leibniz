"""C10 data-flow simulation tests over the python facade (SPICE kernels
loaded by the session conftest).

MILESTONE KEY TEST: the FROZEN conservation identity

    total_generated_bits = total_downlinked_bits
                           + (final_fill_bits - initial_fill_bits)
                           + total_dropped_bits

within 1e-6 bits. Also: an EMPTY schedule gate yields zero downlinked
bits, and the C7 power channels are present iff a power subsystem was
passed (the empty-means-absent convention).

FROZEN conventions under test: throughput integrates rate * (1 - FER)
over scheduled INTERSECT link-closed intervals; times absolute TDB `et`
seconds past J2000; the simulation is fully deterministic.
"""

import math

import pytest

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
    Receiver,
    Recorder,
    SolarArray,
    Transmitter,
    terminal_from_catalog,
)

INITIAL_FILL_BITS = 1.0e6


@pytest.fixture(scope="module")
def ctx():
    return Context()


@pytest.fixture(scope="module")
def case(ctx):
    """Trajectory + terminal + comms + link shared by every sim test."""
    earth = ctx.bodies().get("earth")
    r = earth.radius_km + 550.0
    v = math.sqrt(earth.mu / r)
    inc = math.radians(51.6)
    period = 2.0 * math.pi * math.sqrt(r**3 / earth.mu)
    scenario = Scenario(epoch=0.0).add_body("earth", central=True).set_two_body(body="earth")
    spacecraft = Spacecraft("sim-sat", mass_kg=500, area_m2=10)
    state = SpacecraftState.translational(
        [r, 0.0, 0.0, 0.0, v * math.cos(inc), v * math.sin(inc)], epoch=0.0
    )
    trajectory = (
        Propagator(config=IntegratorConfig(rtol=1e-10))
        .propagate(scenario, spacecraft, state, time_span=(0.0, 2.0 * period), num_points=401, ctx=ctx)
        .trajectory
    )
    terminal = terminal_from_catalog(get_ground_station("gs_dss14"), frequency_hz=8.425e9)
    comms = CommsSubsystem(
        antennas=(
            Antenna(
                name="hga",
                boresight_b=(0.0, 0.0, 1.0),
                reference_b=(1.0, 0.0, 0.0),
                pattern=GainPattern.parabolic(1.5, 0.55),
            ),
        ),
        transmitters=(
            Transmitter(
                name="x-tx",
                frequency_hz=8.425e9,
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
    return trajectory, terminal, comms, link


def _simulate(ctx, case, **kwargs):
    trajectory, terminal, comms, link = case
    return CommsAnalyzer().simulate(
        trajectory,
        terminal,
        comms,
        link,
        Recorder(capacity_bits=5.0e8, initial_fill_bits=INITIAL_FILL_BITS),
        DataGeneration.constant_rate(1.0e6),
        ctx=ctx,
        sample_step_s=30.0,
        **kwargs,
    )


def _assert_conservation(sim):
    generated = sim.total_generated_bits
    accounted = (
        sim.total_downlinked_bits
        + (sim.final_fill_bits - INITIAL_FILL_BITS)
        + sim.total_dropped_bits
    )
    assert generated == pytest.approx(accounted, abs=1e-6), (
        f"conservation violated: generated={generated} "
        f"downlinked={sim.total_downlinked_bits} final={sim.final_fill_bits} "
        f"dropped={sim.total_dropped_bits}"
    )


def test_conservation_identity(ctx, case):
    """MILESTONE KEY TEST: generated = downlinked + stored + dropped
    within 1e-6 bits."""
    sim = _simulate(ctx, case)
    assert sim.pass_count >= 1, "the fixture geometry must produce a pass"
    assert sim.total_downlinked_bits > 0.0, "the pass must drain the recorder"
    _assert_conservation(sim)


def test_conservation_holds_with_power_and_schedule(ctx, case):
    """Conservation is invariant to the C7/C8 gates."""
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
    sim = _simulate(ctx, case, power=power, schedule=[(0.0, 1.0e5)])
    _assert_conservation(sim)


def test_empty_schedule_yields_zero_downlink(ctx, case):
    """An empty schedule list gates the drain everywhere: zero bits
    downlinked, everything stored or dropped."""
    sim = _simulate(ctx, case, schedule=[])
    assert sim.total_downlinked_bits == 0.0
    assert not sim.link_closed.any(), "no sample may be drain-gated open"
    _assert_conservation(sim)


def test_time_channel_is_named_times_et_s(ctx, case):
    """FROZEN python name: the simulation time channel is ``times_et_s``
    (absolute TDB ``et`` seconds, matching CommsLinkBudgetResult and
    CommsContactsResult); the ambiguous bare ``times_s`` name — which
    means SIM-RELATIVE seconds elsewhere on this surface (e.g.
    ``DataGeneration.piecewise`` steps) — must NOT be exposed."""
    sim = _simulate(ctx, case)
    times = sim.times_et_s
    assert len(times) == sim.sample_count
    assert not hasattr(sim, "times_s"), (
        "CommsSimulationResult must not expose a bare `times_s` channel: "
        "the absolute-epoch channel is FROZEN as `times_et_s`"
    )


def test_power_channels_present_iff_power_passed(ctx, case):
    """The C7 channels follow the empty-means-absent convention: None
    without a power subsystem, parallel numpy arrays with one."""
    without = _simulate(ctx, case)
    assert without.battery_wh is None
    assert without.solar_input_w is None
    assert without.load_w is None
    assert without.transmit_gated is None
    assert without.transmit_gate_events == []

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
    with_power = _simulate(ctx, case, power=power)
    n = with_power.sample_count
    for name in ("battery_wh", "solar_input_w", "load_w", "transmit_gated"):
        channel = getattr(with_power, name)
        assert channel is not None, f"{name} must be present with a power subsystem"
        assert len(channel) == n, f"{name} must be parallel to times_et_s"
    _assert_conservation(with_power)
