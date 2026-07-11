"""P9 mission-life degradation tests over the python facade (SPICE
kernels loaded by the session conftest — the simulate tests skip with it
exactly as ``test_simulation.py`` does).

FROZEN conventions under test: ``mission_start_et_s`` is an absolute
TDB epoch in seconds past J2000; elapsed mission life is measured in
Julian years of exactly 31 557 600 s; degradation factors are
dimensionless multipliers in (0, 1] evaluated at step START; battery
cycle fade is booked per FEC (full equivalent cycle — SoC throughput
over FULL capacity) with ``battery_fec[0]`` equal to the configured
``initial_fec``; mission-life degradation requires the ``electrical``
fidelity tier (``energy_balance`` is the bit-frozen C7 path); an
absent degradation block is ZERO degradation and bit-identical to a
run that never mentioned degradation.
"""

import math

import numpy as np
import pytest

import leibniz._native as _native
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

SAMPLE_STEP_S = 60.0
# The frozen Julian-year length (single home
# native/core/src/power/degradation/mod.rs::SECONDS_PER_JULIAN_YEAR).
JULIAN_YEAR_S = 31_557_600.0
ARRAY_RATE_PER_YEAR = 0.02
# Mission start five Julian years before the trajectory epoch (et 0.0):
# the march sees a hardware age of ~5 years, so the factors are
# meaningfully below 1.0.
MISSION_START_ET_S = -5.0 * JULIAN_YEAR_S
INITIAL_FEC = 2.0


# ---------------------------------------------------------------------------
# Spec-lowering tests (unconditional — no SPICE, no trajectory)
# ---------------------------------------------------------------------------


def test_degradation_specs_lower_to_native():
    """Each of the three P9 dataclasses lowers without error for valid
    inputs — both array variants, battery with and without prior FEC
    history, and the components-absent zero-degradation block."""
    annual = ArrayDegradation(rate_per_year=ARRAY_RATE_PER_YEAR)
    assert isinstance(annual.to_native(), _native.ArrayDegradation)
    bol_eol = ArrayDegradation(bol_factor=1.0, eol_factor=0.85, eol_years=15.0)
    assert isinstance(bol_eol.to_native(), _native.ArrayDegradation)

    fresh = BatteryDegradation(calendar_fade_per_year=0.01, cycle_fade_per_fec=5e-5)
    assert isinstance(fresh.to_native(), _native.BatteryDegradation)
    aged = BatteryDegradation(
        calendar_fade_per_year=0.01, cycle_fade_per_fec=5e-5, initial_fec=120.0
    )
    assert isinstance(aged.to_native(), _native.BatteryDegradation)

    block = PowerDegradation(mission_start_et_s=0.0, array=annual, battery=aged)
    assert isinstance(block.to_native(), _native.PowerDegradation)
    # Both components None is legal — zero degradation.
    empty = PowerDegradation(mission_start_et_s=0.0)
    assert isinstance(empty.to_native(), _native.PowerDegradation)


def test_array_degradation_parameter_groups_are_mutually_exclusive():
    """NEITHER group, BOTH groups, and a partial BOL/EOL trio each
    raise ``ValueError`` naming the two legal parameter groups."""
    for spec in (
        ArrayDegradation(),
        ArrayDegradation(
            rate_per_year=ARRAY_RATE_PER_YEAR,
            bol_factor=1.0,
            eol_factor=0.85,
            eol_years=15.0,
        ),
        ArrayDegradation(bol_factor=1.0),
    ):
        with pytest.raises(ValueError, match=r"rate_per_year alone") as exc_info:
            spec.to_native()
        assert "bol_factor + eol_factor + eol_years" in str(exc_info.value)


def test_degradation_validation_errors_name_the_field():
    """Invalid parameters raise ``ValueError`` carrying the CORE
    field-naming message (validation is delegated via ``to_py_err``,
    never re-derived at the binding)."""
    # A fade rate of exactly 1.0 violates the half-open [0, 1) window.
    with pytest.raises(ValueError, match="rate_per_year"):
        ArrayDegradation(rate_per_year=1.0).to_native()

    # Negative FEC counts reject naming the field.
    with pytest.raises(ValueError, match="initial_fec"):
        BatteryDegradation(
            calendar_fade_per_year=0.01, cycle_fade_per_fec=5e-5, initial_fec=-1.0
        ).to_native()
    # Negative fade rates reject too (the same [0, 1) window).
    with pytest.raises(ValueError, match="cycle_fade_per_fec"):
        BatteryDegradation(
            calendar_fade_per_year=0.01, cycle_fade_per_fec=-5e-5
        ).to_native()

    # A NaN mission start rejects naming the field.
    with pytest.raises(ValueError, match="mission_start_et_s"):
        PowerDegradation(mission_start_et_s=float("nan")).to_native()


def _battery() -> Battery:
    return Battery(
        capacity_wh=420.0,
        depth_of_discharge_limit=0.8,
        charge_efficiency=0.95,
        discharge_efficiency=0.92,
    )


def _electrical() -> ElectricalPower:
    """The canonical simulate-power electrical block (no thermal)."""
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


def _degradation(
    *, rate_per_year: float = ARRAY_RATE_PER_YEAR, battery_fade: float = 0.01
) -> PowerDegradation:
    return PowerDegradation(
        mission_start_et_s=MISSION_START_ET_S,
        array=ArrayDegradation(rate_per_year=rate_per_year),
        battery=BatteryDegradation(
            calendar_fade_per_year=battery_fade,
            cycle_fade_per_fec=5e-4 if battery_fade > 0.0 else 0.0,
            initial_fec=INITIAL_FEC if battery_fade > 0.0 else 0.0,
        ),
    )


def _subsystem(degradation: PowerDegradation | None = None) -> PowerSubsystem:
    """Electrical tier (the block flips the fidelity), 20 W base load."""
    return PowerSubsystem(
        solar_array=SolarArray(area_m2=4.0, cell_efficiency=0.3),
        battery=_battery(),
        loads=Loads(base_load_w=20.0, transmit_loads_w=(("x-tx", 80.0),)),
        electrical=_electrical(),
        degradation=degradation,
    )


def test_power_subsystem_degradation_requires_electrical_tier():
    """A degradation block on a subsystem WITHOUT an electrical block
    (the EnergyBalance tier) raises the core Electrical-tier message;
    with the electrical block it lowers."""
    with pytest.raises(ValueError, match="mission-life degradation requires"):
        PowerSubsystem(
            solar_array=SolarArray(area_m2=4.0, cell_efficiency=0.3),
            battery=_battery(),
            loads=Loads(base_load_w=20.0),
            degradation=_degradation(),
        ).to_native()

    degraded = _subsystem(degradation=_degradation()).to_native()
    assert isinstance(degraded, _native.PowerSubsystem)
    assert degraded.fidelity == "electrical"


# ---------------------------------------------------------------------------
# End-to-end simulate tests (SPICE via the session conftest, exactly the
# test_simulation.py harness)
# ---------------------------------------------------------------------------


@pytest.fixture(scope="module")
def ctx():
    return Context()


@pytest.fixture(scope="module")
def leo_trajectory(ctx):
    """A 550 km / 51.6 deg circular LEO over one orbit (epoch et 0.0)."""
    earth = ctx.bodies().get("earth")
    r = earth.radius_km + 550.0
    v = math.sqrt(earth.mu / r)
    inc = math.radians(51.6)
    period = 2.0 * math.pi * math.sqrt(r**3 / earth.mu)
    scenario = Scenario(epoch=0.0).add_body("earth", central=True).set_two_body(body="earth")
    spacecraft = Spacecraft("power-sat", mass_kg=500, area_m2=10)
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
    return run["power-sat"].trajectory


def _simulate(ctx, trajectory, degradation: PowerDegradation | None = None):
    return PowerAnalyzer().simulate(
        trajectory,
        _subsystem(degradation=degradation),
        ctx=ctx,
        sample_step_s=SAMPLE_STEP_S,
    )


@pytest.fixture(scope="module")
def plain_result(ctx, leo_trajectory):
    """The electrical run WITHOUT a degradation block."""
    return _simulate(ctx, leo_trajectory)


@pytest.fixture(scope="module")
def degraded_result(ctx, leo_trajectory):
    """The SAME electrical run WITH the degradation block attached."""
    return _simulate(ctx, leo_trajectory, degradation=_degradation())


def _shared_channels(result):
    """Every non-degradation per-sample channel (the P8 set)."""
    channels = {
        "times_et_s": result.times_et_s,
        "array_p_w": result.array_p_w,
        "solar_incident_w": result.solar_incident_w,
        "load_p_w": result.load_p_w,
        "soc": result.soc,
        "shadow_fraction": result.shadow_fraction,
        "incidence": result.incidence,
        "shed": result.shed,
        "battery_v": result.battery_v,
        "battery_i_a": result.battery_i_a,
        "bus_v": result.bus_v,
        "shunt_p_w": result.shunt_p_w,
    }
    for name in result.load_channel_names:
        channels[f"load:{name}"] = result.load_channel(name)
    return channels


def _assert_channels_bit_identical(first, second):
    """numpy ``array_equal`` on the raw float64/bool views — the
    bit-level regression comparator (no tolerance)."""
    a = _shared_channels(first)
    b = _shared_channels(second)
    assert a.keys() == b.keys()
    for name, channel in a.items():
        assert np.array_equal(channel, b[name]), f"channel {name} differs"


def test_degraded_run_exposes_degradation_channels(degraded_result):
    """MILESTONE KEY TEST (P9 python surface): the degraded electrical
    run exposes all three degradation getters as numpy float64 arrays
    parallel to ``times_et_s``, with factors in (0, 1], a non-decreasing
    FEC count, and ``battery_fec[0]`` equal to the configured
    ``initial_fec``."""
    result = degraded_result
    n = result.sample_count
    times = result.times_et_s
    assert len(times) == n

    factors = result.array_degradation_factor
    capacity = result.battery_capacity_factor
    fec = result.battery_fec
    for name, channel in (
        ("array_degradation_factor", factors),
        ("battery_capacity_factor", capacity),
        ("battery_fec", fec),
    ):
        assert channel is not None, f"{name} must be present on a degraded run"
        assert channel.dtype == np.float64
        assert len(channel) == n, f"{name} must be parallel to times_et_s"

    assert np.all((factors > 0.0) & (factors <= 1.0)), "array factors must be in (0,1]"
    assert np.all((capacity > 0.0) & (capacity <= 1.0)), "capacity factors must be in (0,1]"
    # Five years into mission life the factors sit strictly below 1.
    assert np.all(factors < 1.0)
    assert np.all(capacity < 1.0)
    assert np.all(np.diff(fec) >= 0.0), "the FEC count must be non-decreasing"
    assert fec[0] == INITIAL_FEC, "battery_fec[0] must equal the configured initial_fec"


def test_absent_degradation_is_none_and_bit_stable(ctx, leo_trajectory, plain_result, degraded_result):
    """MILESTONE KEY TEST (P9 zero-impact regression, python level):
    the run without degradation returns ``None`` from all three
    getters, shares the degraded run's grid, and replays bit-identically
    on every shared channel through the P9-touched code path."""
    result = plain_result
    assert result.array_degradation_factor is None
    assert result.battery_capacity_factor is None
    assert result.battery_fec is None

    # Identical deterministic grid across the degraded / plain runs.
    assert np.array_equal(result.times_et_s, degraded_result.times_et_s)

    # Bit-identical replay of the no-degradation run (numpy array_equal
    # on the raw float64 views).
    replay = _simulate(ctx, leo_trajectory)
    assert replay.array_degradation_factor is None
    _assert_channels_bit_identical(result, replay)


def test_zero_rate_degradation_is_bit_identical_to_absent(ctx, leo_trajectory, plain_result):
    """MILESTONE KEY TEST (P9 zero-rate closed form): a degradation
    block with every rate exactly 0.0 yields factors of exactly 1.0 at
    every sample and every shared channel bit-identical to the
    absent-degradation run."""
    zero = _simulate(
        ctx, leo_trajectory, degradation=_degradation(rate_per_year=0.0, battery_fade=0.0)
    )
    assert np.all(zero.array_degradation_factor == 1.0)
    assert np.all(zero.battery_capacity_factor == 1.0)
    _assert_channels_bit_identical(zero, plain_result)


def test_annual_rate_closed_form_at_last_sample(degraded_result):
    """MILESTONE KEY TEST (P9 constant-rate closed form): the array
    factor at the LAST sample equals
    ``(1 - r)^((t_last - mission_start) / JULIAN_YEAR_S)`` within
    1e-12 (the frozen Julian year of 31 557 600 s; factors evaluated at
    step START on the deterministic grid)."""
    result = degraded_result
    t_last = float(result.times_et_s[-1])
    years = (t_last - MISSION_START_ET_S) / JULIAN_YEAR_S
    expected = (1.0 - ARRAY_RATE_PER_YEAR) ** years
    actual = float(result.array_degradation_factor[-1])
    assert abs(actual - expected) <= 1e-12, (
        f"closed-form mismatch: got {actual}, expected {expected}"
    )
