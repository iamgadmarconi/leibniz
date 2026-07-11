"""P8 power simulation tests over the python facade (SPICE kernels
loaded by the session conftest).

A propagated 550 km / 51.6 deg circular LEO (epoch et 0.0) marched
through ``PowerAnalyzer.simulate`` on both fidelity tiers.

FROZEN conventions under test: SoC in [0,1] over FULL capacity with
``soc[0] = initial_soc``; the ``EnergyBalance`` tier carries ``None``
electrical channels; cylindrical eclipse is binary (``shadow_fraction``
dips to exactly 0.0 in umbra); the load-channel left-to-right sum equals
the requested total (1e-12 relative) and the served ``load_p_w`` exactly
on non-shed samples; the march is fully deterministic (bit-identical
replay); attitude-first incidence via the shared ``AttitudeSource`` seam
(``max(0, dot(R(q_bi) * normal_b, sun_dir_inertial))`` — the P4 oracle);
times absolute TDB ``et`` seconds past J2000.
"""

import math

import numpy as np
import pytest

import leibniz._native as _native
from leibniz.api import (
    CommsAnalyzer,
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
    ArrayThermal,
    AttitudeTelemetry,
    BaseLoad,
    Battery,
    BatteryCell,
    BatteryPack,
    CommsTransmitLoad,
    ElectricalPower,
    Eps,
    Loads,
    ModeScheduleLoad,
    Panel,
    PanelArray,
    PayloadDutyLoad,
    PowerSubsystem,
    SolarArray,
    SolarCell,
)

SAMPLE_STEP_S = 60.0
INITIAL_SOC = 0.75  # dyadic: soc[0] round-trips the Wh conversion exactly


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


def _battery() -> Battery:
    return Battery(
        capacity_wh=420.0,
        depth_of_discharge_limit=0.8,
        charge_efficiency=0.95,
        discharge_efficiency=0.92,
    )


def _electrical() -> ElectricalPower:
    """The canonical simulate-power electrical block (no thermal: the
    array is held at the cell reference temperature)."""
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


def _energy_subsystem() -> PowerSubsystem:
    """EnergyBalance tier (no electrical block), 150 W base load."""
    return PowerSubsystem(
        solar_array=SolarArray(area_m2=4.0, cell_efficiency=0.3),
        battery=_battery(),
        loads=Loads(base_load_w=150.0, transmit_loads_w=(("x-tx", 80.0),)),
        initial_soc=INITIAL_SOC,
    )


def _electrical_subsystem(base_load_w: float = 20.0) -> PowerSubsystem:
    """Electrical tier (the block flips the fidelity); low base load."""
    return PowerSubsystem(
        solar_array=SolarArray(area_m2=4.0, cell_efficiency=0.3),
        battery=_battery(),
        loads=Loads(base_load_w=base_load_w, transmit_loads_w=(("x-tx", 80.0),)),
        electrical=_electrical(),
    )


def _four_source_loads() -> list:
    """The four FROZEN P5 channels: base / modes / comms:x / payload:y."""
    return [
        BaseLoad(load_w=150.0),
        ModeScheduleLoad(
            modes=(("safe", 20.0), ("science", 60.0)),
            schedule=(("science", 300.0, 900.0), ("safe", 900.0, 1500.0)),
        ),
        CommsTransmitLoad(transmitter="x-tx", schedule=((1800.0, 2400.0),)),
        PayloadDutyLoad(name="imager", power_w=45.0, windows=((600.0, 1200.0),)),
    ]


@pytest.fixture(scope="module")
def energy_result(ctx, leo_trajectory):
    return PowerAnalyzer().simulate(
        leo_trajectory, _energy_subsystem(), ctx=ctx, sample_step_s=SAMPLE_STEP_S
    )


@pytest.fixture(scope="module")
def electrical_result(ctx, leo_trajectory):
    return PowerAnalyzer().simulate(
        leo_trajectory, _electrical_subsystem(), ctx=ctx, sample_step_s=SAMPLE_STEP_S
    )


@pytest.fixture(scope="module")
def loaded_result(ctx, leo_trajectory):
    """Electrical tier with the full four-source load timeline."""
    return PowerAnalyzer().simulate(
        leo_trajectory,
        _electrical_subsystem(),
        ctx=ctx,
        loads=_four_source_loads(),
        sample_step_s=SAMPLE_STEP_S,
    )


def _required_channels(result):
    return {
        "times_et_s": result.times_et_s,
        "array_p_w": result.array_p_w,
        "solar_incident_w": result.solar_incident_w,
        "load_p_w": result.load_p_w,
        "soc": result.soc,
        "shadow_fraction": result.shadow_fraction,
        "incidence": result.incidence,
    }


def test_energy_tier_leo_run_channels(energy_result):
    """MILESTONE KEY TEST: channel shapes/dtypes, soc window, the
    initial-SoC seed, and the cylindrical binary eclipse dip."""
    result = energy_result
    n = result.sample_count
    assert n > 10
    channels = _required_channels(result)
    for name, channel in channels.items():
        assert len(channel) == n, f"channel {name} length {len(channel)} != {n}"
        assert channel.dtype == np.float64, f"channel {name} dtype {channel.dtype}"
    assert len(result.shed) == n
    assert result.shed.dtype == np.bool_

    soc = result.soc
    assert np.all((soc >= 0.0) & (soc <= 1.0)), "soc must stay in [0,1]"
    assert soc[0] == INITIAL_SOC, "first soc must equal initial_soc"

    # Cylindrical eclipse is binary: the LEO pass dips to exactly 0.0.
    shadow = result.shadow_fraction
    assert np.all((shadow == 0.0) | (shadow == 1.0)), "cylindrical is binary"
    assert (shadow == 0.0).any(), "the 51.6 deg LEO must see an eclipse"
    assert (shadow == 1.0).any(), "the pass must also see full sun"


def test_electrical_tier_leo_run_channels(electrical_result):
    """MILESTONE KEY TEST: the electrical channels are present, the
    battery voltage is positive, and soc marches the right way — it is
    non-increasing across full-shadow steps and non-decreasing across
    full-sun low-load steps (decisions at step START, ZOH)."""
    result = electrical_result
    n = result.sample_count
    for name in ("battery_v", "battery_i_a", "bus_v", "shunt_p_w"):
        channel = getattr(result, name)
        assert channel is not None, f"electrical channel {name} must be present"
        assert len(channel) == n
        assert channel.dtype == np.float64
    assert np.all(result.battery_v > 0.0), "battery terminal voltage must be positive"

    # Step i spans sample i -> i+1 with step-START geometry (ZOH).
    soc = result.soc
    shadow = result.shadow_fraction
    diffs = soc[1:] - soc[:-1]
    in_shadow = shadow[:-1] == 0.0
    in_sun = shadow[:-1] == 1.0
    assert in_shadow.any() and in_sun.any(), "need both shadow and sun steps"
    assert np.all(diffs[in_shadow] <= 0.0), "soc must not rise on full-shadow steps"
    assert np.all(diffs[in_sun] >= 0.0), "soc must not drop on full-sun low-load steps"


def test_energy_tier_electrical_channels_are_none(energy_result):
    """The EnergyBalance tier carries ``None`` electrical channels
    (never empty arrays)."""
    assert energy_result.battery_v is None
    assert energy_result.battery_i_a is None
    assert energy_result.bus_v is None
    assert energy_result.shunt_p_w is None


def test_load_channels_sum_to_total(loaded_result):
    """MILESTONE KEY TEST: the left-to-right load-channel sum equals the
    requested total (1e-12 relative) and equals the served ``load_p_w``
    EXACTLY on non-shed samples."""
    result = loaded_result
    names = result.load_channel_names
    assert names == ["base", "modes", "comms:x-tx", "payload:imager"]

    # Left-to-right sum in declaration order (the FROZEN core summation
    # order — bit-identical to the timeline total).
    total = np.zeros(result.sample_count, dtype=np.float64)
    for name in names:
        total = total + result.load_channel(name)

    # Requested total recomputed from the configured sources (half-open
    # windows, absolute et seconds, ZOH at the sample times).
    t = result.times_et_s
    requested = np.full(result.sample_count, 150.0)
    requested += np.where((t >= 300.0) & (t < 900.0), 60.0, 0.0)  # science
    requested += np.where((t >= 900.0) & (t < 1500.0), 20.0, 0.0)  # safe
    requested += np.where((t >= 1800.0) & (t < 2400.0), 80.0, 0.0)  # comms x-tx
    requested += np.where((t >= 600.0) & (t < 1200.0), 45.0, 0.0)  # imager
    error = np.abs(total - requested)
    bound = 1e-12 * np.maximum(1.0, np.abs(requested))
    assert np.all(error <= bound), f"channel sum off by {error.max()} W"

    # Served load equals the requested sum exactly where not shed.
    not_shed = ~result.shed
    assert not_shed.any()
    assert np.array_equal(result.load_p_w[not_shed], total[not_shed]), (
        "served load must equal the channel sum exactly on non-shed samples"
    )


def test_back_to_back_runs_bitwise_identical(ctx, leo_trajectory, loaded_result):
    """MILESTONE KEY TEST (determinism): two identical simulate calls
    are bit-identical on every channel, the shed events, and the metric
    scalars — no RNG anywhere in the march."""
    replay = PowerAnalyzer().simulate(
        leo_trajectory,
        _electrical_subsystem(),
        ctx=ctx,
        loads=_four_source_loads(),
        sample_step_s=SAMPLE_STEP_S,
    )
    first = loaded_result

    for name, channel in _required_channels(first).items():
        assert np.array_equal(channel, getattr(replay, name)), f"channel {name} differs"
    assert np.array_equal(first.shed, replay.shed)
    for name in ("battery_v", "battery_i_a", "bus_v", "shunt_p_w"):
        assert np.array_equal(getattr(first, name), getattr(replay, name)), (
            f"electrical channel {name} differs"
        )
    for name in first.load_channel_names:
        assert np.array_equal(first.load_channel(name), replay.load_channel(name))

    assert first.shed_events == replay.shed_events
    assert first.min_soc == replay.min_soc
    assert first.min_soc_epoch_et_s == replay.min_soc_epoch_et_s
    assert first.min_soc_sample_index == replay.min_soc_sample_index
    assert first.dod_margin == replay.dod_margin
    assert first.battery_throughput_fec == replay.battery_throughput_fec
    assert first.eclipse_count == replay.eclipse_count
    assert first.worst_eclipse_duration_s == replay.worst_eclipse_duration_s
    assert first.worst_eclipse_depth == replay.worst_eclipse_depth
    assert first.worst_eclipse_start_et_s == replay.worst_eclipse_start_et_s
    assert first.worst_eclipse_end_et_s == replay.worst_eclipse_end_et_s
    assert first.energy_shares == replay.energy_shares


def _sun_aligning_quat(normal_b, sun_dir_i):
    """Scalar-first Hamilton body-to-inertial quaternion rotating
    ``normal_b`` exactly onto ``sun_dir_i``."""
    cross = np.cross(normal_b, sun_dir_i)
    dot = float(np.dot(normal_b, sun_dir_i))
    cross_norm = float(np.linalg.norm(cross))
    if cross_norm < 1e-15:
        return np.array([1.0, 0.0, 0.0, 0.0])
    axis = cross / cross_norm
    half = 0.5 * math.atan2(cross_norm, dot)
    return np.array(
        [math.cos(half), *(axis * math.sin(half))],
        dtype=np.float64,
    )


def test_attitude_first_incidence(ctx, leo_trajectory, electrical_result):
    """MILESTONE KEY TEST (the P4 oracle end-to-end): synthetic
    sun-tracking quaternion telemetry on one panel yields an incidence
    channel of exactly 1.0 (within 1e-12) on sunlit samples —
    ``incidence = max(0, dot(R(q_bi) * normal_b, sun_dir_inertial))``.
    """
    earth = ctx.bodies().get("earth")
    sun = ctx.bodies().get("sun")
    normal_b = np.array([0.0, 0.0, 1.0])

    # The march grid of the analytic run (same span/step: identical
    # deterministic grid); build one exact-node quaternion per sample.
    times = np.asarray(electrical_result.times_et_s, dtype=np.float64)
    quats = np.empty((len(times), 4), dtype=np.float64)
    for i, t in enumerate(times):
        sc_pos = np.array(leo_trajectory.state_at(float(t)).position)
        sun_pos = np.array(sun.state_at(float(t), earth, ctx.native, "J2000")[:3])
        sun_dir = sun_pos - sc_pos
        sun_dir /= np.linalg.norm(sun_dir)
        quats[i] = _sun_aligning_quat(normal_b, sun_dir)

    attitude = AttitudeTelemetry(times_s=times, q_bi=quats, epoch_et_s=0.0)
    panels = PanelArray(
        panels=(Panel(name="array", normal_b=(0.0, 0.0, 1.0), area_m2=4.0),)
    )
    # The tier rule: attitude requires panels (electrical tier only).
    result = PowerAnalyzer().simulate(
        leo_trajectory,
        _electrical_subsystem(),
        ctx=ctx,
        attitude=attitude,
        panels=panels,
        sample_step_s=SAMPLE_STEP_S,
    )
    assert np.array_equal(result.times_et_s, times), "grids must be identical"

    sunlit = result.shadow_fraction == 1.0
    assert sunlit.any()
    error = np.abs(result.incidence[sunlit] - 1.0)
    assert error.max() <= 1e-12, f"sun-tracking incidence oracle off by {error.max()}"


def test_comms_analyzer_surface_unchanged():
    """The live comms surface stays intact and the retired data-flow
    simulate surface stays absent."""
    assert hasattr(CommsAnalyzer, "link_budget")
    assert hasattr(CommsAnalyzer, "contacts")
    assert hasattr(CommsAnalyzer, "schedule")
    assert not hasattr(CommsAnalyzer, "simulate")
    assert not hasattr(_native, "simulate_comms")
