"""C10 scheduling tests over the python facade (SPICE kernels loaded by
the session conftest).

MILESTONE KEY TEST (contention): two spacecraft with overlapping passes
over ONE single-antenna station — the higher-priority spacecraft is
scheduled, the loser is rejected (or trimmed), and the per-station
no-overlap invariant holds with setup/teardown gaps respected.

FROZEN conventions under test: the greedy-priority scheduler is fully
deterministic (bit-identical replay); times are absolute TDB `et`
seconds past J2000; busy time = [start - setup_s, end + teardown_s].
"""

import dataclasses
import math
from collections import defaultdict

import pytest

import leibniz._native as _native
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
    Antenna,
    CommsSubsystem,
    GainPattern,
    LinkSelection,
    ScheduleSpacecraft,
    Transmitter,
    terminal_from_catalog,
)

SETUP_S = 60.0
TEARDOWN_S = 60.0
HIGH_PRIORITY_ID = "sat-high"
LOW_PRIORITY_ID = "sat-low"


def test_python_comms_preflight_runs_before_native_entry_conversion():
    class MustNotLower:
        def to_native(self):
            raise AssertionError("oversized contact entries must not be lowered")

    oversized = [MustNotLower()] * (int(_native.MAX_CONTACT_BATCH_SIZE) + 1)
    analyzer = CommsAnalyzer()

    with pytest.raises(ValueError, match="contact batch size"):
        analyzer.contacts(None, oversized, None, None, ctx=None)
    with pytest.raises(ValueError, match="contact batch size"):
        analyzer.schedule(oversized, [MustNotLower()], None, ctx=None)


@pytest.fixture(scope="module")
def ctx():
    return Context.spice()


@pytest.fixture(scope="module")
def contention_case(ctx):
    """Two spacecraft whose DSS-14 passes overlap, one 1-antenna station.

    The phasing (RAAN 0 / u 0 vs RAAN 90 / u -70 at 550 km, 51.6 deg)
    puts the two first Goldstone passes on top of each other (verified
    overlap: roughly [2197, 2481] vs [2301, 2623] et s).
    """
    earth = ctx.bodies().get("earth")
    r = earth.radius_km + 550.0
    v = math.sqrt(earth.mu / r)
    inc = math.radians(51.6)
    period = 2.0 * math.pi * math.sqrt(r**3 / earth.mu)
    scenario = (
        Scenario(epoch=0.0).add_body("earth", central=True).set_two_body(body="earth")
    )

    def circular_state(raan_deg, arg_lat_deg):
        raan, u = math.radians(raan_deg), math.radians(arg_lat_deg)
        cos_o, sin_o = math.cos(raan), math.sin(raan)
        cos_u, sin_u = math.cos(u), math.sin(u)
        cos_i, sin_i = math.cos(inc), math.sin(inc)
        return [
            r * (cos_o * cos_u - sin_o * sin_u * cos_i),
            r * (sin_o * cos_u + cos_o * sin_u * cos_i),
            r * (sin_u * sin_i),
            v * (-cos_o * sin_u - sin_o * cos_u * cos_i),
            v * (-sin_o * sin_u + cos_o * cos_u * cos_i),
            v * (cos_u * sin_i),
        ]

    def trajectory(sat_id, raan_deg, arg_lat_deg):
        sc = Spacecraft(sat_id, mass_kg=250, area_m2=4)
        state = SpacecraftState.translational(
            circular_state(raan_deg, arg_lat_deg), epoch=0.0
        )
        return run_simulation(
            scenario,
            [(sc, state)],
            time_span=(0.0, 2.0 * period),
            num_points=401,
            ctx=ctx,
            config=IntegratorConfig(rtol=1e-10),
        )[sat_id].trajectory

    comms = CommsSubsystem(
        antennas=(
            Antenna(
                name="hga",
                boresight_b=(0.0, 0.0, 1.0),
                reference_b=(1.0, 0.0, 0.0),
                pattern=GainPattern.parabolic(0.5, 0.55),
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
    spacecraft = [
        ScheduleSpacecraft(
            id=HIGH_PRIORITY_ID,
            trajectory=trajectory(HIGH_PRIORITY_ID, 0.0, 0.0),
            comms=comms,
            priority=5.0,
        ),
        ScheduleSpacecraft(
            id=LOW_PRIORITY_ID,
            trajectory=trajectory(LOW_PRIORITY_ID, 90.0, -70.0),
            comms=comms,
            priority=1.0,
        ),
    ]
    terminal = dataclasses.replace(
        terminal_from_catalog(get_ground_station("gs_dss14"), frequency_hz=8.425e9),
        antenna_count=1,
        setup_s=SETUP_S,
        teardown_s=TEARDOWN_S,
    )
    link = LinkSelection(
        direction="downlink",
        transmitter="x-tx",
        receiver="rx",
        bit_rate_bps=1.0e7,
        required_ebn0_db=2.5,
    )
    return spacecraft, [terminal], link


def _schedule(ctx, contention_case, **kwargs):
    spacecraft, terminals, link = contention_case
    return CommsAnalyzer().schedule(
        spacecraft, terminals, link, ctx=ctx, sample_step_s=30.0, **kwargs
    )


def _contact_key(contact):
    return (
        contact.spacecraft_id,
        contact.station_id,
        contact.antenna_index,
        contact.start_et_s,
        contact.end_et_s,
        contact.busy_start_et_s,
        contact.busy_end_et_s,
        contact.trimmed,
        contact.priority,
        contact.mean_rate_bps,
        contact.peak_rate_bps,
        contact.scheduled_volume_bits,
    )


def test_contention_priority_and_no_overlap(ctx, contention_case):
    """MILESTONE KEY TEST: the higher-priority spacecraft wins the
    overlapping pass; the loser is rejected or trimmed; the per-station
    schedule has no antenna-time overlap (setup/teardown respected)."""
    result = _schedule(ctx, contention_case)

    scheduled = result.scheduled
    rejected = result.rejected
    assert result.scheduled_count == len(scheduled)
    assert result.rejected_count == len(rejected)
    assert result.opportunity_count == len(scheduled) + len(rejected)

    # The higher-priority spacecraft keeps (at least) its contested pass.
    high_ids = [c.spacecraft_id for c in scheduled]
    assert HIGH_PRIORITY_ID in high_ids, (
        "the high-priority spacecraft must be scheduled"
    )

    # The loser lost the contested overlap: it shows up rejected with a
    # stable reason, or survives only trimmed.
    lost = [r for r in rejected if r.spacecraft_id == LOW_PRIORITY_ID]
    trimmed = [c for c in scheduled if c.spacecraft_id == LOW_PRIORITY_ID and c.trimmed]
    assert lost or trimmed, "the low-priority overlap must be rejected or trimmed"
    for r in lost:
        assert r.reason in ("no_free_antenna", "spacecraft_busy", "trim_below_floor")
    assert result.conflict_count >= 1, "the contention must be counted as a conflict"

    # Per-(station, antenna) no-overlap invariant: sorted busy intervals
    # never overlap, and busy = [start - setup, end + teardown] exactly.
    by_antenna = defaultdict(list)
    for c in scheduled:
        assert c.busy_start_et_s == pytest.approx(c.start_et_s - SETUP_S, abs=1e-9)
        assert c.busy_end_et_s == pytest.approx(c.end_et_s + TEARDOWN_S, abs=1e-9)
        assert c.end_et_s > c.start_et_s
        by_antenna[(c.station_id, c.antenna_index)].append(c)
    for key, contacts in by_antenna.items():
        contacts.sort(key=lambda c: c.busy_start_et_s)
        for previous, following in zip(contacts, contacts[1:]):
            assert following.busy_start_et_s >= previous.busy_end_et_s, (
                f"antenna {key} double-booked: "
                f"[{previous.busy_start_et_s}, {previous.busy_end_et_s}] then "
                f"[{following.busy_start_et_s}, {following.busy_end_et_s}]"
            )


@pytest.fixture(scope="module")
def schedule_entry(ctx):
    """Factory for ScheduleSpacecraft entries sharing one valid LEO
    trajectory and RF chain — used to exercise the per-spacecraft entry
    validation, which runs BEFORE any propagation."""
    earth = ctx.bodies().get("earth")
    r = earth.radius_km + 550.0
    v = math.sqrt(earth.mu / r)
    period = 2.0 * math.pi * math.sqrt(r**3 / earth.mu)
    scenario = (
        Scenario(epoch=0.0).add_body("earth", central=True).set_two_body(body="earth")
    )
    sc = Spacecraft("factory-sat", mass_kg=250, area_m2=4)
    state = SpacecraftState.translational([r, 0.0, 0.0, 0.0, v, 0.0], epoch=0.0)
    trajectory = run_simulation(
        scenario,
        [(sc, state)],
        time_span=(0.0, period),
        num_points=61,
        ctx=ctx,
        config=IntegratorConfig(rtol=1e-10),
    )["factory-sat"].trajectory
    comms = CommsSubsystem(
        antennas=(
            Antenna(
                name="hga",
                boresight_b=(0.0, 0.0, 1.0),
                reference_b=(1.0, 0.0, 0.0),
                pattern=GainPattern.parabolic(0.5, 0.55),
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

    def make(entry_id, priority=1.0):
        return ScheduleSpacecraft(
            id=entry_id, trajectory=trajectory, comms=comms, priority=priority
        )

    return make


def test_schedule_rejects_bad_spacecraft_entries(ctx, contention_case, schedule_entry):
    """The scheduler keys occupancy and the per-spacecraft volume summary by
    spacecraft id, so blank/duplicate ids and non-finite priorities are
    rejected up front — parity with the JSON comms-schedule transport (the
    PyO3 path formerly only checked for an empty list, so a duplicate id
    could silently block or merge another spacecraft's contacts)."""
    _, terminals, link = contention_case

    with pytest.raises(ValueError, match="duplicate spacecraft id"):
        CommsAnalyzer().schedule(
            [schedule_entry("dup"), schedule_entry("dup")],
            terminals,
            link,
            ctx=ctx,
            sample_step_s=30.0,
        )
    with pytest.raises(ValueError, match="non-empty"):
        CommsAnalyzer().schedule(
            [schedule_entry("   ")], terminals, link, ctx=ctx, sample_step_s=30.0
        )
    with pytest.raises(ValueError, match="priority must be finite"):
        CommsAnalyzer().schedule(
            [schedule_entry("sat", float("nan"))],
            terminals,
            link,
            ctx=ctx,
            sample_step_s=30.0,
        )


def test_deterministic_replay(ctx, contention_case):
    """Two schedule() calls give identical scheduled/rejected lists
    (bit-identical floats — the frozen determinism invariant)."""
    first = _schedule(ctx, contention_case)
    second = _schedule(ctx, contention_case)

    assert [_contact_key(c) for c in first.scheduled] == [
        _contact_key(c) for c in second.scheduled
    ]
    assert [
        (r.spacecraft_id, r.station_id, r.start_et_s, r.end_et_s, r.priority, r.reason)
        for r in first.rejected
    ] == [
        (r.spacecraft_id, r.station_id, r.start_et_s, r.end_et_s, r.priority, r.reason)
        for r in second.rejected
    ]
    assert [
        (u.station_id, u.scheduled_contacts, u.busy_s, u.utilization)
        for u in first.utilization
    ] == [
        (u.station_id, u.scheduled_contacts, u.busy_s, u.utilization)
        for u in second.utilization
    ]
