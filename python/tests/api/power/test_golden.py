"""P8 python-side power golden baseline test (SPICE kernels loaded by
the session conftest).

The frozen golden case is the EXACT example-20 configuration
(examples/python/20_power_budget.py, identical numbers): a 550 km /
51.6 deg circular LEO propagated for two orbits from epoch et 0.0,
marched through ``PowerAnalyzer.simulate`` on the ELECTRICAL fidelity
tier with the conical eclipse model, the three-source load timeline
(base 150 W, idle/imaging mode schedule, two ``x-tx`` transmit passes),
and a 30 s ZOH grid over the full trajectory span. The committed
baseline lives at validation/baselines/power_p8_python_golden.json.

REGENERATION (after an INTENDED behavior change only): run with the env
guard LEIBNIZ_REGEN_GOLDEN=1 — the test then REWRITES the baseline file
instead of asserting, e.g.

    LEIBNIZ_REGEN_GOLDEN=1 .venv/bin/pytest \
        python/tests/api/power/test_golden.py -q

Assertion tolerances (FROZEN; also recorded in the file's `tolerances`
block): times 1e-9 s absolute; soc 1e-12; powers 1e-9 W; volts 1e-9 V;
amps 1e-9 A; fractions (shadow/incidence/shares/FEC) 1e-12; counts,
indices, and shed flags exact.

Determinism note: the power march uses NO stochastic model — the P6
pipeline is deterministic by construction, so two back-to-back
in-process runs must agree BITWISE (numpy array_equal), asserted
separately below.

python-vs-CLI parity: `test_parity_python_vs_cli` is marked `external`
and runs only when BOTH env vars LEIBNIZ_CLI (path to a built `leibniz`
binary) and LEIBNIZ_CSPICE (path to a libcspice shared library) are
set; when skipped, the milestone summary records python-vs-CLI parity
as deferred (tooling-policy compliant). The in-process Rust fallback
`native/config/tests/power_python_parity_p8.rs`
(`config_op_matches_committed_python_baseline`) replays the same
fixture through the config-op lowering wherever the python suite can
run.
"""

import json
import math
import os
import subprocess
from pathlib import Path

import numpy as np
import pytest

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
    ArrayThermal,
    BaseLoad,
    Battery,
    BatteryCell,
    BatteryPack,
    CommsTransmitLoad,
    ElectricalPower,
    Eps,
    Loads,
    ModeScheduleLoad,
    PowerSubsystem,
    SolarArray,
    SolarCell,
)

REPO_ROOT = Path(__file__).resolve().parents[4]
GOLDEN_PATH = REPO_ROOT / "validation" / "baselines" / "power_p8_python_golden.json"

# ---------------------------------------------------------------------------
# The FROZEN golden case: the exact example-20 numbers.
# ---------------------------------------------------------------------------
EPOCH_ET_S = 0.0
ALT_KM = 550.0
INC_DEG = 51.6
NUM_POINTS = 401
INTEGRATOR_RTOL = 1e-10
SAMPLE_STEP_S = 30.0
ECLIPSE_MODEL = "conical"

# Power subsystem (energy-balance frame).
ARRAY_AREA_M2 = 4.0
CELL_EFFICIENCY = 0.3
BATTERY_CAPACITY_WH = 420.0
BATTERY_DOD_LIMIT = 0.8
BATTERY_CHARGE_EFF = 0.95
BATTERY_DISCHARGE_EFF = 0.92
BASE_LOAD_W = 150.0
TRANSMIT_NAME = "x-tx"
TRANSMIT_LOAD_W = 80.0

# Electrical tier (the exact example-20 electrical block).
SOLAR_CELL = {
    "voc_v": 2.7,
    "isc_a": 0.52,
    "vmp_v": 2.4,
    "imp_a": 0.50,
    "g_ref_w_m2": 1361.0,
    "t_ref_k": 298.15,
    "alpha_isc_a_per_k": 0.00032,
    "beta_voc_v_per_k": -0.0062,
}
ARRAY_CIRCUIT = {"cells_per_string": 20, "strings": 8}
ARRAY_THERMAL = {
    "absorptivity": 0.92,
    "emissivity_effective": 0.85,
    "sink_temperature_k": 3.0,
    "areal_heat_capacity_j_per_m2_k": 9000.0,
}
VOC_POINTS = ((0.0, 3.0), (0.25, 3.45), (0.5, 3.7), (0.75, 3.95), (1.0, 4.2))
BATTERY_CELL_R_INT_OHM = 0.05
BATTERY_CELL_CAPACITY_AH = 5.2
BATTERY_CELL_COULOMBIC_EFF = 0.99
BATTERY_PACK = {"series": 8, "parallel": 3}
EPS_TOPOLOGY = "peak_power_tracking"
EPS_HARNESS_EFF = 0.98
EPS_SOC_TAPER_START = 0.9
EPS_MPPT_EFF = 0.97

# Load timeline (absolute et seconds, half-open windows, FROZEN channel
# names base / modes / comms:x-tx).
MODES = (("idle", 10.0), ("imaging", 55.0))
MODE_SCHEDULE = (
    ("idle", 0.0, 600.0),
    ("imaging", 600.0, 1500.0),
    ("idle", 1500.0, 6300.0),
    ("imaging", 6300.0, 7200.0),
    ("idle", 7200.0, 11400.0),
)
TRANSMIT_SCHEDULE = ((1800.0, 2400.0), (7500.0, 8100.0))

# FROZEN replay tolerances (the plan table), recorded in the artifact.
TOLERANCES = {
    "t_et_s_abs_s": 1e-9,
    "soc_abs": 1e-12,
    "power_abs_w": 1e-9,
    "volt_abs_v": 1e-9,
    "amp_abs_a": 1e-9,
    "fraction_abs": 1e-12,
    "counts_indices_flags": "exact",
}

# Pinned channel -> its tolerance key (shed compares exact).
CHANNEL_TOLERANCE_KEY = {
    "t_et_s": "t_et_s_abs_s",
    "soc": "soc_abs",
    "battery_v": "volt_abs_v",
    "bus_v": "volt_abs_v",
    "battery_i_a": "amp_abs_a",
    "array_p_w": "power_abs_w",
    "load_p_w": "power_abs_w",
    "shadow_fraction": "fraction_abs",
    "incidence": "fraction_abs",
}

# CROSS-SURFACE per-channel bounds for the python-vs-CLI parity test
# ONLY (never for the same-surface golden replay above). The CLI
# propagates through ``PropagationService`` (one continuous adaptive
# dop853 pass) while the python surface propagates through the unified
# ``SimulationKernel`` (an incremental node-to-node trajectory lane) —
# the DOCUMENTED integrator-roundoff residue of the Rust twin
# ``native/config/tests/power_python_parity_p8.rs`` (module docs). The
# ~1.2e-8 km node residue is amplified ONLY through the
# conical-penumbra flux samples; measured on this fixture over ALL 383
# rows: a boundary sample's shadow_fraction moves ~8e-10, feeding
# ~1.2e-7 W of array power, ~3.7e-9 A of battery current, ~5e-10 V of
# terminal/bus voltage, and ~2.2e-12 of SoC. Each loosened bound below
# is the measured residue with about one order of headroom (soc uses
# the Rust twin's CROSS_SURFACE_SOC_ABS = 1e-11) while staying ORDERS
# below any real lowering divergence; channels the residue cannot
# reach (grid times, the deterministic load schedules, incidence under
# sun tracking) hold the artifact's same-surface tolerances verbatim,
# and shed flags compare exact.
CROSS_SURFACE_TOLERANCES = {
    "t_et_s": TOLERANCES["t_et_s_abs_s"],
    "soc": 1e-11,
    "battery_v": 1e-8,
    "bus_v": 1e-8,
    "battery_i_a": 1e-7,
    "array_p_w": 1e-6,
    "load_p_w": TOLERANCES["power_abs_w"],
    "shadow_fraction": 1e-8,
    "incidence": TOLERANCES["fraction_abs"],
}

# Result getter per pinned channel (row column name -> result attr).
CHANNEL_GETTER = {
    "t_et_s": "times_et_s",
    "soc": "soc",
    "battery_v": "battery_v",
    "bus_v": "bus_v",
    "battery_i_a": "battery_i_a",
    "array_p_w": "array_p_w",
    "load_p_w": "load_p_w",
    "shadow_fraction": "shadow_fraction",
    "incidence": "incidence",
}


def _kernel_list() -> list[str]:
    """Kernel basenames the conftest loads (the repo-kernel manifest)."""
    kernel_dir = REPO_ROOT / "data" / "kernels"
    names: list[str] = []
    for pattern in ("*.tls", "*.tpc", "de440s.bsp", "*.bpc"):
        names.extend(sorted(kf.name for kf in kernel_dir.glob(pattern)))
    return names


def _pinned_indices(sample_count: int) -> list[int]:
    """The comms pinned_indices idiom (comms_golden_c10.rs): first,
    second, quarter, half, last — sorted, deduplicated."""
    indices = sorted(
        {0, 1, sample_count // 4, sample_count // 2, sample_count - 1}
    )
    return indices


@pytest.fixture(scope="module")
def ctx():
    return Context()


@pytest.fixture(scope="module")
def golden_case(ctx):
    """Build the frozen case pieces plus the echoed `case` block.

    The `case` block carries the EXACT `simulate-power` config-op spec
    blocks (propagation / power / eclipse_model / loads /
    sample_step_s), so the Rust parity test
    (`power_python_parity_p8.rs`) and `_parity_envelope` below rebuild
    the envelope verbatim — including the exact f64 initial-state
    components computed here (JSON round-trips shortest-repr floats
    exactly)."""
    earth = ctx.bodies().get("earth")
    r = earth.radius_km + ALT_KM
    v = math.sqrt(earth.mu / r)
    period = 2.0 * math.pi * math.sqrt(r**3 / earth.mu)
    inc = math.radians(INC_DEG)

    scenario = (
        Scenario(epoch=EPOCH_ET_S).add_body("earth", central=True).set_two_body(body="earth")
    )
    spacecraft = Spacecraft("power-sat", mass_kg=500, area_m2=10)
    state_vector = [r, 0.0, 0.0, 0.0, v * math.cos(inc), v * math.sin(inc)]
    state = SpacecraftState.translational(state_vector, epoch=EPOCH_ET_S)
    trajectory = run_simulation(
        scenario,
        [(spacecraft, state)],
        time_span=(0.0, 2.0 * period),
        num_points=NUM_POINTS,
        ctx=ctx,
        config=IntegratorConfig(rtol=INTEGRATOR_RTOL),
    )["power-sat"].trajectory

    power = PowerSubsystem(
        solar_array=SolarArray(area_m2=ARRAY_AREA_M2, cell_efficiency=CELL_EFFICIENCY),
        battery=Battery(
            capacity_wh=BATTERY_CAPACITY_WH,
            depth_of_discharge_limit=BATTERY_DOD_LIMIT,
            charge_efficiency=BATTERY_CHARGE_EFF,
            discharge_efficiency=BATTERY_DISCHARGE_EFF,
        ),
        loads=Loads(
            base_load_w=BASE_LOAD_W,
            transmit_loads_w=((TRANSMIT_NAME, TRANSMIT_LOAD_W),),
        ),
        electrical=ElectricalPower(
            solar_cell=SolarCell(**SOLAR_CELL),
            array_circuit=ArrayCircuit(**ARRAY_CIRCUIT),
            array_thermal=ArrayThermal(**ARRAY_THERMAL),
            battery_cell=BatteryCell(
                voc_points=VOC_POINTS,
                r_int_ohm=BATTERY_CELL_R_INT_OHM,
                capacity_ah=BATTERY_CELL_CAPACITY_AH,
                coulombic_efficiency=BATTERY_CELL_COULOMBIC_EFF,
            ),
            battery_pack=BatteryPack(**BATTERY_PACK),
            eps=Eps(
                topology=EPS_TOPOLOGY,
                harness_efficiency=EPS_HARNESS_EFF,
                soc_taper_start=EPS_SOC_TAPER_START,
                mppt_efficiency=EPS_MPPT_EFF,
            ),
        ),
    )
    loads = [
        BaseLoad(load_w=BASE_LOAD_W),
        ModeScheduleLoad(modes=MODES, schedule=MODE_SCHEDULE),
        CommsTransmitLoad(transmitter=TRANSMIT_NAME, schedule=TRANSMIT_SCHEDULE),
    ]

    # The echoed case: the exact `simulate-power` spec blocks.
    case_echo = {
        "epoch_et_s": EPOCH_ET_S,
        "orbit": {
            "altitude_km": ALT_KM,
            "inclination_deg": INC_DEG,
            "earth_radius_km": earth.radius_km,
            "earth_mu_km3_s2": earth.mu,
            "orbit_radius_km": r,
            "circular_speed_km_s": v,
            "period_s": period,
        },
        "propagation": {
            "spacecraft": {"mass_kg": 500.0, "area_m2": 10.0, "cd": 2.2, "cr": 1.2},
            "initial_state": {
                "time": {"type": "ephemeris_time", "epoch_et_s": EPOCH_ET_S},
                "frame": {"name": "J2000", "semantics": "physical_cartesian"},
                "layout": {
                    "type": "translational",
                    "position_km": state_vector[:3],
                    "velocity_kms": state_vector[3:],
                },
            },
            "scenario": {
                "dynamics": {"type": "two_body"},
                "frame": "J2000",
                "epoch_et_s": EPOCH_ET_S,
                "central_body": "earth",
                "body_ids": ["earth"],
                "perturbations": [],
            },
            "options": {
                "t_eval_s": {"start": 0.0, "stop": 2.0 * period, "num": NUM_POINTS},
                "integrator": {
                    "method": "dop853",
                    "rtol": INTEGRATOR_RTOL,
                    "atol": 1e-12,
                    "max_step": 1e300,
                    "min_step": 1e-15,
                    "max_steps": 10_000_000,
                    "order": 4,
                },
            },
        },
        "power": {
            "solar_array": {
                "area_m2": ARRAY_AREA_M2,
                "cell_efficiency": CELL_EFFICIENCY,
                "pointing": {"type": "sun_tracking"},
            },
            "battery": {
                "capacity_wh": BATTERY_CAPACITY_WH,
                "depth_of_discharge_limit": BATTERY_DOD_LIMIT,
                "charge_efficiency": BATTERY_CHARGE_EFF,
                "discharge_efficiency": BATTERY_DISCHARGE_EFF,
            },
            "loads": {
                "base_load_w": BASE_LOAD_W,
                "transmit_loads_w": [
                    {"name": TRANSMIT_NAME, "power_w": TRANSMIT_LOAD_W}
                ],
            },
            "electrical": {
                "solar_cell": SOLAR_CELL,
                "array_circuit": ARRAY_CIRCUIT,
                "array_thermal": ARRAY_THERMAL,
                "battery_cell": {
                    "voc_points": [list(point) for point in VOC_POINTS],
                    "r_int_ohm": BATTERY_CELL_R_INT_OHM,
                    "capacity_ah": BATTERY_CELL_CAPACITY_AH,
                    "coulombic_efficiency": BATTERY_CELL_COULOMBIC_EFF,
                },
                "battery_pack": BATTERY_PACK,
                "eps": {
                    "topology": {
                        "type": EPS_TOPOLOGY,
                        "mppt_efficiency": EPS_MPPT_EFF,
                    },
                    "harness_efficiency": EPS_HARNESS_EFF,
                    "soc_taper_start": EPS_SOC_TAPER_START,
                },
            },
        },
        "eclipse_model": ECLIPSE_MODEL,
        "loads": [
            {"type": "base", "load_w": BASE_LOAD_W},
            {
                "type": "mode_schedule",
                "modes": [{"name": name, "load_w": load_w} for name, load_w in MODES],
                "schedule": [
                    {"mode": mode, "start_et_s": start, "end_et_s": end}
                    for mode, start, end in MODE_SCHEDULE
                ],
            },
            {
                "type": "comms_transmit",
                "transmitter": TRANSMIT_NAME,
                "schedule": [
                    {"start_et_s": start, "end_et_s": end}
                    for start, end in TRANSMIT_SCHEDULE
                ],
            },
        ],
        "sample_step_s": SAMPLE_STEP_S,
        "evaluation": {
            # time_span is omitted on BOTH surfaces: each defaults to
            # the propagated trajectory's absolute span.
            "time_span_et_s": None,
            "sample_step_s": SAMPLE_STEP_S,
        },
        "kernels": _kernel_list(),
    }
    return {
        "trajectory": trajectory,
        "power": power,
        "loads": loads,
        "case_echo": case_echo,
    }


def _run_case(ctx, case):
    """One golden run: the electrical-tier march of the frozen case."""
    return PowerAnalyzer().simulate(
        case["trajectory"],
        case["power"],
        ctx=ctx,
        eclipse_model=ECLIPSE_MODEL,
        loads=case["loads"],
        sample_step_s=SAMPLE_STEP_S,
    )


def _payload(ctx, case) -> dict:
    """The golden-file payload for a fresh run of the frozen case."""
    result = _run_case(ctx, case)
    n = result.sample_count
    indices = _pinned_indices(n)
    channels = {
        name: [float(getattr(result, getter)[i]) for i in indices]
        for name, getter in CHANNEL_GETTER.items()
    }
    channels["shed"] = [bool(result.shed[i]) for i in indices]
    return {
        "description": (
            "P8 python-side power golden baseline: the exact example-20 "
            "configuration (electrical-tier 550 km LEO, conical eclipse, "
            "base + mode-schedule + x-tx transmit loads) run through "
            "PowerAnalyzer.simulate on a 30 s ZOH grid over two orbits. "
            "Regenerate ONLY after an intended behavior change via "
            "LEIBNIZ_REGEN_GOLDEN=1 (see python/tests/api/power/test_golden.py)."
        ),
        "determinism": (
            "The power march uses no stochastic model - the P6 pipeline is "
            "deterministic by construction; back-to-back in-process runs are "
            "asserted bitwise-identical in test_golden.py."
        ),
        "status": "pending-external-comparison",
        "status_note": (
            "STK/GMAT-class cross-checks could not run in this environment; "
            "the Leibniz-side numbers are stored for later external "
            "comparison (the ADCS M12 policy analog)."
        ),
        "case": case["case_echo"],
        "sample_count": n,
        "pinned_samples": {
            "indices": indices,
            "channels": channels,
        },
        "summary": {
            "min_soc": result.min_soc,
            "min_soc_epoch_et_s": result.min_soc_epoch_et_s,
            "min_soc_sample_index": result.min_soc_sample_index,
            "dod_margin": result.dod_margin,
            "battery_throughput_fec": result.battery_throughput_fec,
            "eclipse_count": result.eclipse_count,
            "worst_eclipse_duration_s": result.worst_eclipse_duration_s,
            "worst_eclipse_depth": result.worst_eclipse_depth,
            "worst_eclipse_start_et_s": result.worst_eclipse_start_et_s,
            "worst_eclipse_end_et_s": result.worst_eclipse_end_et_s,
            "energy_shares": [
                {"name": name, "energy_wh": energy_wh, "fraction": fraction}
                for name, energy_wh, fraction in result.energy_shares
            ],
            "shed_events": [
                {"start_et_s": start, "end_et_s": end}
                for start, end in result.shed_events
            ],
        },
        "tolerances": TOLERANCES,
    }


def _assert_close(fresh, stored, tol: float, what: str):
    assert fresh is not None and stored is not None, f"{what}: missing value"
    error = abs(float(fresh) - float(stored))
    assert error <= tol, f"{what}: abs error {error} exceeds {tol}"


def test_golden_reproduces_committed_baseline(ctx, golden_case):
    """MILESTONE KEY TEST (golden replay): a fresh run reproduces the
    committed baseline within the FROZEN tolerances (times 1e-9 s,
    soc 1e-12, W/V/A 1e-9, fractions 1e-12; counts/flags exact) — or
    rewrites it under LEIBNIZ_REGEN_GOLDEN=1."""
    payload = _payload(ctx, golden_case)

    if os.environ.get("LEIBNIZ_REGEN_GOLDEN") == "1":
        GOLDEN_PATH.write_text(json.dumps(payload, indent=2) + "\n")
        return

    assert GOLDEN_PATH.is_file(), (
        f"missing golden baseline {GOLDEN_PATH}; generate it with "
        "LEIBNIZ_REGEN_GOLDEN=1"
    )
    stored = json.loads(GOLDEN_PATH.read_text())

    # The echoed inputs must match exactly: a drift here means the case
    # itself changed (regenerate deliberately, never loosen).
    assert payload["case"] == stored["case"], "the frozen case inputs drifted"
    assert stored["status"] == "pending-external-comparison"
    assert stored["tolerances"] == TOLERANCES

    # Sample grid: count and pinned indices exact.
    assert payload["sample_count"] == stored["sample_count"], "sample count drifted"
    fresh_pinned = payload["pinned_samples"]
    stored_pinned = stored["pinned_samples"]
    assert fresh_pinned["indices"] == stored_pinned["indices"], "pinned indices drifted"

    # Pinned channel samples within the per-channel frozen tolerances.
    for name, tol_key in CHANNEL_TOLERANCE_KEY.items():
        tol = TOLERANCES[tol_key]
        fresh_channel = fresh_pinned["channels"][name]
        stored_channel = stored_pinned["channels"][name]
        assert len(fresh_channel) == len(stored_channel), name
        for k, (fresh, kept) in enumerate(zip(fresh_channel, stored_channel)):
            _assert_close(fresh, kept, tol, f"{name}[pin {k}]")
    assert fresh_pinned["channels"]["shed"] == stored_pinned["channels"]["shed"], (
        "shed flags must replay exactly"
    )

    # Summary scalars: counts/indices exact, floats within tolerance.
    fresh_summary = payload["summary"]
    stored_summary = stored["summary"]
    assert fresh_summary["min_soc_sample_index"] == stored_summary["min_soc_sample_index"]
    assert fresh_summary["eclipse_count"] == stored_summary["eclipse_count"]
    _assert_close(
        fresh_summary["min_soc"], stored_summary["min_soc"],
        TOLERANCES["soc_abs"], "min_soc",
    )
    _assert_close(
        fresh_summary["min_soc_epoch_et_s"], stored_summary["min_soc_epoch_et_s"],
        TOLERANCES["t_et_s_abs_s"], "min_soc_epoch_et_s",
    )
    _assert_close(
        fresh_summary["dod_margin"], stored_summary["dod_margin"],
        TOLERANCES["soc_abs"], "dod_margin",
    )
    _assert_close(
        fresh_summary["battery_throughput_fec"],
        stored_summary["battery_throughput_fec"],
        TOLERANCES["fraction_abs"], "battery_throughput_fec",
    )
    for key, tol_key in (
        ("worst_eclipse_duration_s", "t_et_s_abs_s"),
        ("worst_eclipse_depth", "fraction_abs"),
        ("worst_eclipse_start_et_s", "t_et_s_abs_s"),
        ("worst_eclipse_end_et_s", "t_et_s_abs_s"),
    ):
        if stored_summary[key] is None:
            assert fresh_summary[key] is None, key
        else:
            _assert_close(fresh_summary[key], stored_summary[key], TOLERANCES[tol_key], key)

    fresh_shares = fresh_summary["energy_shares"]
    stored_shares = stored_summary["energy_shares"]
    assert [s["name"] for s in fresh_shares] == [s["name"] for s in stored_shares], (
        "energy-share channel names drifted (FROZEN P5 names)"
    )
    for fresh, kept in zip(fresh_shares, stored_shares):
        _assert_close(
            fresh["energy_wh"], kept["energy_wh"],
            TOLERANCES["power_abs_w"], f"energy_shares[{kept['name']}].energy_wh",
        )
        _assert_close(
            fresh["fraction"], kept["fraction"],
            TOLERANCES["fraction_abs"], f"energy_shares[{kept['name']}].fraction",
        )

    # Shed events: grid-quantized epochs within the time tolerance.
    fresh_events = fresh_summary["shed_events"]
    stored_events = stored_summary["shed_events"]
    assert len(fresh_events) == len(stored_events), "shed event count drifted"
    for k, (fresh, kept) in enumerate(zip(fresh_events, stored_events)):
        _assert_close(
            fresh["start_et_s"], kept["start_et_s"],
            TOLERANCES["t_et_s_abs_s"], f"shed_events[{k}].start_et_s",
        )
        _assert_close(
            fresh["end_et_s"], kept["end_et_s"],
            TOLERANCES["t_et_s_abs_s"], f"shed_events[{k}].end_et_s",
        )


def test_back_to_back_runs_are_bitwise_identical(ctx, golden_case):
    """Determinism: the march uses no stochastic model, so two
    in-process runs agree BITWISE on every channel, the shed events,
    and the metric scalars."""
    result_a = _run_case(ctx, golden_case)
    result_b = _run_case(ctx, golden_case)

    for getter in (
        "times_et_s",
        "soc",
        "battery_v",
        "battery_i_a",
        "bus_v",
        "shunt_p_w",
        "array_p_w",
        "solar_incident_w",
        "load_p_w",
        "shadow_fraction",
        "incidence",
        "shed",
    ):
        assert np.array_equal(getattr(result_a, getter), getattr(result_b, getter)), (
            f"channel {getter} differs between back-to-back runs"
        )
    assert result_a.load_channel_names == result_b.load_channel_names
    for name in result_a.load_channel_names:
        assert np.array_equal(result_a.load_channel(name), result_b.load_channel(name)), (
            f"load channel {name} differs between back-to-back runs"
        )
    assert result_a.shed_events == result_b.shed_events
    assert result_a.min_soc == result_b.min_soc
    assert result_a.min_soc_epoch_et_s == result_b.min_soc_epoch_et_s
    assert result_a.min_soc_sample_index == result_b.min_soc_sample_index
    assert result_a.dod_margin == result_b.dod_margin
    assert result_a.battery_throughput_fec == result_b.battery_throughput_fec
    assert result_a.eclipse_count == result_b.eclipse_count
    assert result_a.worst_eclipse_duration_s == result_b.worst_eclipse_duration_s
    assert result_a.worst_eclipse_depth == result_b.worst_eclipse_depth
    assert result_a.worst_eclipse_start_et_s == result_b.worst_eclipse_start_et_s
    assert result_a.worst_eclipse_end_et_s == result_b.worst_eclipse_end_et_s
    assert result_a.energy_shares == result_b.energy_shares


# ---------------------------------------------------------------------------
# python-vs-CLI parity (external tooling: a built `leibniz` binary plus
# a libcspice shared library, both passed via env vars).
# ---------------------------------------------------------------------------


def _parity_envelope(case_echo: dict) -> dict:
    """The `simulate-power` operation envelope (schema_version 1)
    equivalent to the frozen golden case: the case block already
    carries the exact config-op spec blocks, so the envelope is a
    verbatim assembly (the same one `power_python_parity_p8.rs`
    performs in-process)."""
    return {
        "schema_version": "1",
        "operation": "simulate-power",
        "spec": {
            "propagation": case_echo["propagation"],
            "power": case_echo["power"],
            "eclipse_model": case_echo["eclipse_model"],
            "loads": case_echo["loads"],
            "sample_step_s": case_echo["sample_step_s"],
        },
    }


@pytest.mark.external
@pytest.mark.skipif(
    not (os.environ.get("LEIBNIZ_CLI") and os.environ.get("LEIBNIZ_CSPICE")),
    reason=(
        "python-vs-CLI parity needs LEIBNIZ_CLI (built leibniz binary) and "
        "LEIBNIZ_CSPICE (libcspice shared library) env vars; parity is "
        "recorded as deferred when skipped"
    ),
)
def test_parity_python_vs_cli(ctx, golden_case, tmp_path):
    """python-vs-CLI parity: the equivalent simulate-power envelope
    through `leibniz power` reproduces every per-sample channel of all
    383 rows within the documented CROSS-SURFACE bounds
    (`CROSS_SURFACE_TOLERANCES`: the `PropagationService`-vs-
    `SimulationKernel` integrator-roundoff residue that the Rust twin
    `power_python_parity_p8.rs` documents keeps the same-surface
    artifact tolerances from applying verbatim on the soc family and
    the penumbra-boundary flux channels); shed flags exact.
    Skipped-equals-recorded-deferral: without LEIBNIZ_CLI +
    LEIBNIZ_CSPICE this test skips and the milestone summary records
    python-vs-CLI parity as deferred (the in-process Rust fallback
    `power_python_parity_p8.rs` covers the same fixture wherever the
    python suite can run)."""
    result = _run_case(ctx, golden_case)

    envelope = _parity_envelope(golden_case["case_echo"])
    envelope_path = tmp_path / "simulate_power_envelope.json"
    envelope_path.write_text(json.dumps(envelope, indent=2))
    # The `leibniz power <file>` subcommand takes the RAW spec and wraps
    # it into the schema_version-1 envelope itself (envelope_from_spec
    # in native/cli/src/main.rs); the full envelope above is the
    # documented equivalent of what the CLI executes.
    spec_path = tmp_path / "simulate_power_spec.json"
    spec_path.write_text(json.dumps(envelope["spec"], indent=2))

    completed = subprocess.run(
        [
            os.environ["LEIBNIZ_CLI"],
            "power",
            str(spec_path),
            "--cspice",
            os.environ["LEIBNIZ_CSPICE"],
            "--kernels-dir",
            str(REPO_ROOT / "data" / "kernels"),
            "--format",
            "ndjson",
            "--quiet",
        ],
        capture_output=True,
        text=True,
        cwd=REPO_ROOT,
        timeout=600,
    )
    output = f"{completed.stderr}\n{completed.stdout}"
    if completed.returncode != 0 and "NOSUCHFILE" in output:
        # The CLI eagerly loads the FULL standard kernel manifest (see
        # native/core/src/environment/spice/native.rs); an incompletely
        # provisioned kernels dir is a tooling gap, not a parity failure.
        pytest.skip(
            "CLI kernel set incomplete (run scripts/download_kernels.py); "
            "python-vs-CLI parity deferred"
        )
    assert completed.returncode == 0, (
        f"CLI failed (exit {completed.returncode}):\n{output}"
    )

    # NDJSON: a meta header, one flat object per march sample, a summary
    # footer. Rows are the ones carrying t_et_s.
    rows = []
    for line in completed.stdout.splitlines():
        line = line.strip()
        if not line:
            continue
        obj = json.loads(line)
        if isinstance(obj, dict) and "t_et_s" in obj:
            rows.append(obj)
    assert rows, f"no sample rows parsed from CLI output:\n{completed.stdout[:2000]}"
    assert len(rows) == result.sample_count, (
        f"sample-grid mismatch: CLI {len(rows)} vs python {result.sample_count}"
    )

    # Every pinned float channel gets a cross-surface bound (no silent
    # coverage gap if one dict drifts).
    assert set(CROSS_SURFACE_TOLERANCES) == set(CHANNEL_GETTER)
    for name, tol in CROSS_SURFACE_TOLERANCES.items():
        python_channel = getattr(result, CHANNEL_GETTER[name])
        for k, row in enumerate(rows):
            _assert_close(row[name], python_channel[k], tol, f"CLI {name}[{k}]")
    python_shed = result.shed
    for k, row in enumerate(rows):
        assert row["shed"] == bool(python_shed[k]), f"CLI shed[{k}] mismatch"
