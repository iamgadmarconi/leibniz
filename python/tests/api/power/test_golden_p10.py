"""P10 python twin golden baseline test (SPICE kernels loaded by the
session conftest).

The twin of the Rust P10 golden (`native/core/tests/power_golden_p10.rs`)
on REAL repo ephemerides — the exact C10 precedent where
`comms_c10_golden.json` (transport artifact, stub geometry) coexists
with `comms_c10_python_golden.json` (python artifact, real ephemerides):
separate numbers, same scenario intent. The frozen case reuses the P8
golden trajectory VERBATIM (550 km / 51.6 deg circular LEO, epoch et
0.0, two orbits, 401 points, dop853 rtol 1e-10 — the same
`run_simulation` plumbing as `test_golden.py`, so the two files share
the scenario by construction) and marches it through
``PowerAnalyzer.simulate`` on a 30 s ZOH grid with the CYLINDRICAL
eclipse model over the full trajectory span, twice:

- RUN E (``energy_balance``): the bit-frozen C7 tier — no electrical
  block, no explicit fidelity, ``loads=None`` (subsystem base load
  only). Previously uncovered python-side.
- RUN L (``electrical``): the same subsystem plus the electrical block
  (DET EPS, flat-plate array thermal, 8s4p pack), ``initial_soc=0.65``,
  and the three-source load timeline (base 150 W, imaging/burst mode
  schedule, ``payload:cam`` duty windows).

The power config deliberately matches the Rust golden RUN E / RUN L
(only the trajectory and sun differ) with ONE documented exception:
the mode-schedule burst wattage. The spec fixture's 900 W does not
reach the SoC floor on the real-ephemeris run (min SoC 0.3166, no shed
event), so it is raised to 1200.0 W here, which trips a robust
three-event shed list; the stub-sun Rust twin independently raised its
burst to 1400.0 W (``BURST_LOAD_W`` in
native/core/tests/power_golden_p10.rs) to trip its own floor.
The final value is recorded in the artifact ``case`` block.

The committed baseline lives at
validation/baselines/power_p10_python_golden.json.

REGENERATION (after an INTENDED behavior change only): run with the env
guard LEIBNIZ_REGEN_GOLDEN=1 — the golden tests then REWRITE the
baseline file instead of asserting, e.g.

    LEIBNIZ_REGEN_GOLDEN=1 .venv/bin/pytest \
        python/tests/api/power/test_golden_p10.py -q

Assertion tolerances (FROZEN; also recorded in the file's `tolerances`
block): times 1e-9 s absolute; soc 1e-12; powers 1e-9 W; volts 1e-9 V;
amps 1e-9 A; fractions (shadow/incidence/shares/FEC) 1e-12; counts,
indices, and shed flags exact.

Determinism note: the power march uses NO stochastic model — the P6
pipeline is deterministic by construction, so two back-to-back
in-process electrical runs must agree BITWISE (numpy array_equal),
asserted separately below.
"""

import json
import math
import os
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
    ElectricalPower,
    Eps,
    Loads,
    ModeScheduleLoad,
    PayloadDutyLoad,
    PowerSubsystem,
    SolarArray,
    SolarCell,
)

REPO_ROOT = Path(__file__).resolve().parents[4]
GOLDEN_PATH = REPO_ROOT / "validation" / "baselines" / "power_p10_python_golden.json"

# ---------------------------------------------------------------------------
# The FROZEN twin case: the P8 golden orbit verbatim, cylindrical
# eclipse, the Rust-P10-golden power config (burst raised to 1200 W).
# ---------------------------------------------------------------------------
EPOCH_ET_S = 0.0
ALT_KM = 550.0
INC_DEG = 51.6
NUM_POINTS = 401
INTEGRATOR_RTOL = 1e-10
SAMPLE_STEP_S = 30.0
ECLIPSE_MODEL = "cylindrical"

# Shared power subsystem (both runs; the Rust golden RUN E numbers).
ARRAY_AREA_M2 = 4.0
CELL_EFFICIENCY = 0.3
BATTERY_CAPACITY_WH = 420.0
BATTERY_DOD_LIMIT = 0.8
BATTERY_CHARGE_EFF = 0.95
BATTERY_DISCHARGE_EFF = 0.92
BASE_LOAD_W = 150.0
TRANSMIT_NAME = "x-tx"
TRANSMIT_LOAD_W = 80.0

# Electrical tier (RUN L; the Rust golden electrical block).
SOLAR_CELL = {
    "voc_v": 2.70,
    "isc_a": 0.52,
    "vmp_v": 2.41,
    "imp_a": 0.50,
    "g_ref_w_m2": 1361.0,
    "t_ref_k": 301.15,
    "alpha_isc_a_per_k": 0.0004,
    "beta_voc_v_per_k": -0.0062,
}
ARRAY_CIRCUIT = {"cells_per_string": 20, "strings": 30}
ARRAY_THERMAL = {
    "absorptivity": 0.90,
    "emissivity_effective": 1.62,
    "sink_temperature_k": 210.0,
    "areal_heat_capacity_j_per_m2_k": 9000.0,
}
VOC_POINTS = ((0.0, 3.0), (0.5, 3.6), (1.0, 4.1))
BATTERY_CELL_R_INT_OHM = 0.05
BATTERY_CELL_CAPACITY_AH = 3.0
BATTERY_CELL_COULOMBIC_EFF = 0.99
BATTERY_PACK = {"series": 8, "parallel": 4}
EPS_TOPOLOGY = "direct_energy_transfer"
EPS_HARNESS_EFF = 0.96
EPS_SOC_TAPER_START = 0.90
INITIAL_SOC = 0.65

# RUN L load timeline (absolute et seconds, half-open windows, FROZEN
# channel names base / modes / payload:cam). The burst wattage is the
# ONE documented divergence from the Rust twin: the spec fixture's
# 900 W does not trip a shed event on the real-ephemeris trajectory
# (min SoC 0.3166), so it is raised to 1200 W (three shed events at
# 8580/8640/8700 s); the stub-sun Rust twin uses 1400 W for the same
# reason on its own trajectory.
RUST_TWIN_BURST_LOAD_W = 1400.0
BURST_LOAD_W = 1200.0
MODES = (("imaging", 90.0), ("burst", BURST_LOAD_W))
MODE_SCHEDULE = (
    ("imaging", 1200.0, 1800.0),
    ("burst", 8100.0, 8700.0),
)
PAYLOAD_NAME = "cam"
PAYLOAD_LOAD_W = 60.0
PAYLOAD_WINDOWS = ((900.0, 1500.0),)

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

# Subsampled channel -> its tolerance key, per run (RUN E carries no
# electrical channels; the getters are None on the energy tier).
ENERGY_CHANNEL_TOLERANCE_KEY = {
    "times_et_s": "t_et_s_abs_s",
    "soc": "soc_abs",
    "array_p_w": "power_abs_w",
    "load_p_w": "power_abs_w",
    "shadow_fraction": "fraction_abs",
}
ELECTRICAL_CHANNEL_TOLERANCE_KEY = {
    **ENERGY_CHANNEL_TOLERANCE_KEY,
    "battery_v": "volt_abs_v",
    "battery_i_a": "amp_abs_a",
    "bus_v": "volt_abs_v",
    "shunt_p_w": "power_abs_w",
    "incidence": "fraction_abs",
}

SUBSAMPLE_STRIDE = 10


def _kernel_list() -> list[str]:
    """Kernel basenames the conftest loads (the repo-kernel manifest)."""
    kernel_dir = REPO_ROOT / "data" / "kernels"
    names: list[str] = []
    for pattern in ("*.tls", "*.tpc", "de440s.bsp", "*.bpc"):
        names.extend(sorted(kf.name for kf in kernel_dir.glob(pattern)))
    return names


def _subsample_indices(sample_count: int) -> list[int]:
    """Stride-10 subsample: indices 0, 10, 20, ... plus the last."""
    indices = list(range(0, sample_count, SUBSAMPLE_STRIDE))
    if indices[-1] != sample_count - 1:
        indices.append(sample_count - 1)
    return indices


@pytest.fixture(scope="module")
def ctx():
    return Context()


@pytest.fixture(scope="module")
def golden_case(ctx):
    """Build the frozen twin-case pieces plus the echoed `case` block.

    The trajectory construction is the P8 golden's verbatim (identical
    constants and `run_simulation` plumbing), so the two golden files
    share the scenario by construction."""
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

    # Shared subsystem pieces (both runs; RUN E attaches nothing else).
    def subsystem(**extra) -> PowerSubsystem:
        return PowerSubsystem(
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
            **extra,
        )

    power_energy = subsystem()
    power_electrical = subsystem(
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
            ),
        ),
        initial_soc=INITIAL_SOC,
    )
    loads_electrical = [
        BaseLoad(load_w=BASE_LOAD_W),
        ModeScheduleLoad(modes=MODES, schedule=MODE_SCHEDULE),
        PayloadDutyLoad(name=PAYLOAD_NAME, power_w=PAYLOAD_LOAD_W, windows=PAYLOAD_WINDOWS),
    ]

    # The echoed case: full config echo (the P8 artifact idiom) plus
    # the per-run divergences and the documented burst raise.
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
        },
        "runs": {
            "energy_balance": {
                # The bit-frozen C7 tier: no electrical block, no
                # explicit fidelity, no load-source timeline (loads
                # argument None composes the subsystem base load only).
                "electrical": None,
                "fidelity": None,
                "initial_soc": None,
                "loads": None,
            },
            "electrical": {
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
                        "topology": {"type": EPS_TOPOLOGY},
                        "harness_efficiency": EPS_HARNESS_EFF,
                        "soc_taper_start": EPS_SOC_TAPER_START,
                    },
                },
                "initial_soc": INITIAL_SOC,
                "loads": [
                    {"type": "base", "load_w": BASE_LOAD_W},
                    {
                        "type": "mode_schedule",
                        "modes": [
                            {"name": name, "load_w": load_w} for name, load_w in MODES
                        ],
                        "schedule": [
                            {"mode": mode, "start_et_s": start, "end_et_s": end}
                            for mode, start, end in MODE_SCHEDULE
                        ],
                    },
                    {
                        "type": "payload_duty",
                        "name": PAYLOAD_NAME,
                        "power_w": PAYLOAD_LOAD_W,
                        "windows": [
                            {"start_et_s": start, "end_et_s": end}
                            for start, end in PAYLOAD_WINDOWS
                        ],
                    },
                ],
                "burst_load_w": BURST_LOAD_W,
                "burst_load_w_note": (
                    "The ONE documented divergence from the Rust P10 golden "
                    f"twin (stub-sun burst {RUST_TWIN_BURST_LOAD_W} W): the "
                    "real-ephemeris run does not trip a shed event at the "
                    "spec fixture's 900 W (min SoC 0.3166), so the burst is "
                    f"{BURST_LOAD_W} W here."
                ),
            },
        },
        "eclipse_model": ECLIPSE_MODEL,
        "sample_step_s": SAMPLE_STEP_S,
        "evaluation": {
            # time_span omitted: defaults to the propagated trajectory's
            # absolute span (the full-span twin convention).
            "time_span_et_s": None,
            "sample_step_s": SAMPLE_STEP_S,
        },
        "kernels": _kernel_list(),
    }
    return {
        "trajectory": trajectory,
        "power_energy": power_energy,
        "power_electrical": power_electrical,
        "loads_electrical": loads_electrical,
        "case_echo": case_echo,
    }


def _run_energy(ctx, case):
    """RUN E: the energy-balance tier march (loads argument None)."""
    return PowerAnalyzer().simulate(
        case["trajectory"],
        case["power_energy"],
        ctx=ctx,
        eclipse_model=ECLIPSE_MODEL,
        loads=None,
        sample_step_s=SAMPLE_STEP_S,
    )


def _run_electrical(ctx, case):
    """RUN L: the electrical tier march with the load timeline."""
    return PowerAnalyzer().simulate(
        case["trajectory"],
        case["power_electrical"],
        ctx=ctx,
        eclipse_model=ECLIPSE_MODEL,
        loads=case["loads_electrical"],
        sample_step_s=SAMPLE_STEP_S,
    )


def _dark_sample_count(result) -> int:
    """Samples in full umbra (shadow_fraction exactly 0.0 — the
    cylindrical model is binary, so full-dark compares exact)."""
    return int(np.count_nonzero(np.asarray(result.shadow_fraction) == 0.0))


def _run_block(result, channel_tolerance_key: dict) -> dict:
    """One per-run baseline block from a fresh result."""
    n = result.sample_count
    indices = _subsample_indices(n)
    channels = {
        name: [float(getattr(result, name)[i]) for i in indices]
        for name in channel_tolerance_key
    }
    return {
        "sample_count": n,
        "subsample": {
            "stride": SUBSAMPLE_STRIDE,
            "indices": indices,
            "channels": channels,
            "shed": [bool(result.shed[i]) for i in indices],
        },
        "soc_extrema": {
            "min_soc": result.min_soc,
            "min_soc_epoch_et_s": result.min_soc_epoch_et_s,
            "min_soc_sample_index": result.min_soc_sample_index,
        },
        "shed_events": [
            {"start_et_s": start, "end_et_s": end}
            for start, end in result.shed_events
        ],
        "dark_sample_count": _dark_sample_count(result),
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
        },
    }


@pytest.fixture(scope="module")
def fresh_payload(ctx, golden_case) -> dict:
    """The golden-file payload for fresh runs of both frozen tiers."""
    result_energy = _run_energy(ctx, golden_case)
    result_electrical = _run_electrical(ctx, golden_case)
    return {
        "description": (
            "P10 python twin golden baseline: the P8 golden orbit (550 km / "
            "51.6 deg LEO, two orbits, real repo ephemerides) marched through "
            "PowerAnalyzer.simulate on a 30 s ZOH grid with the CYLINDRICAL "
            "eclipse model, once per fidelity tier: energy_balance (the "
            "bit-frozen C7 math, loads None) and electrical (DET EPS, "
            "flat-plate thermal, initial_soc 0.65, base + imaging/burst "
            "mode-schedule + payload:cam loads). The real-sun twin of the "
            "stub-sun Rust golden native/core/tests/power_golden_p10.rs "
            "(the comms_c10_golden vs comms_c10_python_golden precedent). "
            "Regenerate ONLY after an intended behavior change via "
            "LEIBNIZ_REGEN_GOLDEN=1 (see python/tests/api/power/"
            "test_golden_p10.py)."
        ),
        "determinism": (
            "The power march uses no stochastic model - the P6 pipeline is "
            "deterministic by construction; back-to-back in-process runs are "
            "asserted bitwise-identical in test_golden_p10.py."
        ),
        "status": "pending-external-comparison",
        "status_note": (
            "STK/GMAT-class cross-checks could not run in this environment; "
            "the Leibniz-side numbers are stored for later external "
            "comparison (the ADCS M12 policy analog)."
        ),
        "case": golden_case["case_echo"],
        "tolerances": TOLERANCES,
        "energy_balance": _run_block(result_energy, ENERGY_CHANNEL_TOLERANCE_KEY),
        "electrical": _run_block(result_electrical, ELECTRICAL_CHANNEL_TOLERANCE_KEY),
    }


def _assert_close(fresh, stored, tol: float, what: str):
    assert fresh is not None and stored is not None, f"{what}: missing value"
    error = abs(float(fresh) - float(stored))
    assert error <= tol, f"{what}: abs error {error} exceeds {tol}"


def _regen_or_load(fresh_payload) -> dict | None:
    """Under LEIBNIZ_REGEN_GOLDEN=1 rewrite the baseline (returns None);
    otherwise load and return the committed baseline."""
    if os.environ.get("LEIBNIZ_REGEN_GOLDEN") == "1":
        GOLDEN_PATH.write_text(json.dumps(fresh_payload, indent=2) + "\n")
        return None
    assert GOLDEN_PATH.is_file(), (
        f"missing golden baseline {GOLDEN_PATH}; generate it with "
        "LEIBNIZ_REGEN_GOLDEN=1"
    )
    return json.loads(GOLDEN_PATH.read_text())


def _assert_run_block_matches(fresh_block: dict, stored_block: dict,
                              channel_tolerance_key: dict, run: str):
    """One per-run block replays within the FROZEN tolerances."""
    assert fresh_block["sample_count"] == stored_block["sample_count"], (
        f"{run}: sample count drifted"
    )
    fresh_sub = fresh_block["subsample"]
    stored_sub = stored_block["subsample"]
    assert fresh_sub["stride"] == stored_sub["stride"] == SUBSAMPLE_STRIDE, run
    assert fresh_sub["indices"] == stored_sub["indices"], (
        f"{run}: subsample indices drifted"
    )

    # Exactly the run's channel set (no silent coverage gap).
    assert set(fresh_sub["channels"]) == set(stored_sub["channels"]) == set(
        channel_tolerance_key
    ), f"{run}: channel set drifted"
    for name, tol_key in channel_tolerance_key.items():
        tol = TOLERANCES[tol_key]
        fresh_channel = fresh_sub["channels"][name]
        stored_channel = stored_sub["channels"][name]
        assert len(fresh_channel) == len(stored_channel), f"{run}.{name}"
        for k, (fresh, kept) in enumerate(zip(fresh_channel, stored_channel)):
            _assert_close(fresh, kept, tol, f"{run}.{name}[sub {k}]")
    assert fresh_sub["shed"] == stored_sub["shed"], (
        f"{run}: shed flags must replay exactly"
    )

    # SoC extrema: index exact, value/epoch within tolerance.
    fresh_extrema = fresh_block["soc_extrema"]
    stored_extrema = stored_block["soc_extrema"]
    assert (
        fresh_extrema["min_soc_sample_index"]
        == stored_extrema["min_soc_sample_index"]
    ), f"{run}: min-SoC sample index drifted"
    _assert_close(
        fresh_extrema["min_soc"], stored_extrema["min_soc"],
        TOLERANCES["soc_abs"], f"{run}.soc_extrema.min_soc",
    )
    _assert_close(
        fresh_extrema["min_soc_epoch_et_s"], stored_extrema["min_soc_epoch_et_s"],
        TOLERANCES["t_et_s_abs_s"], f"{run}.soc_extrema.min_soc_epoch_et_s",
    )

    # Shed events: count exact, grid-quantized epochs within time tol.
    fresh_events = fresh_block["shed_events"]
    stored_events = stored_block["shed_events"]
    assert len(fresh_events) == len(stored_events), f"{run}: shed event count drifted"
    for k, (fresh, kept) in enumerate(zip(fresh_events, stored_events)):
        _assert_close(
            fresh["start_et_s"], kept["start_et_s"],
            TOLERANCES["t_et_s_abs_s"], f"{run}.shed_events[{k}].start_et_s",
        )
        _assert_close(
            fresh["end_et_s"], kept["end_et_s"],
            TOLERANCES["t_et_s_abs_s"], f"{run}.shed_events[{k}].end_et_s",
        )

    # Dark samples: an exact count (cylindrical umbra is binary).
    assert fresh_block["dark_sample_count"] == stored_block["dark_sample_count"], (
        f"{run}: dark-sample count drifted"
    )

    # Summary scalars: counts/indices exact, floats within tolerance.
    fresh_summary = fresh_block["summary"]
    stored_summary = stored_block["summary"]
    assert (
        fresh_summary["min_soc_sample_index"]
        == stored_summary["min_soc_sample_index"]
    ), run
    assert fresh_summary["eclipse_count"] == stored_summary["eclipse_count"], run
    for key, tol_key in (
        ("min_soc", "soc_abs"),
        ("min_soc_epoch_et_s", "t_et_s_abs_s"),
        ("dod_margin", "soc_abs"),
        ("battery_throughput_fec", "fraction_abs"),
    ):
        _assert_close(
            fresh_summary[key], stored_summary[key],
            TOLERANCES[tol_key], f"{run}.summary.{key}",
        )
    for key, tol_key in (
        ("worst_eclipse_duration_s", "t_et_s_abs_s"),
        ("worst_eclipse_depth", "fraction_abs"),
        ("worst_eclipse_start_et_s", "t_et_s_abs_s"),
        ("worst_eclipse_end_et_s", "t_et_s_abs_s"),
    ):
        if stored_summary[key] is None:
            assert fresh_summary[key] is None, f"{run}.summary.{key}"
        else:
            _assert_close(
                fresh_summary[key], stored_summary[key],
                TOLERANCES[tol_key], f"{run}.summary.{key}",
            )

    fresh_shares = fresh_summary["energy_shares"]
    stored_shares = stored_summary["energy_shares"]
    assert [s["name"] for s in fresh_shares] == [s["name"] for s in stored_shares], (
        f"{run}: energy-share channel names drifted (FROZEN P5 names)"
    )
    for fresh, kept in zip(fresh_shares, stored_shares):
        _assert_close(
            fresh["energy_wh"], kept["energy_wh"],
            TOLERANCES["power_abs_w"],
            f"{run}.energy_shares[{kept['name']}].energy_wh",
        )
        _assert_close(
            fresh["fraction"], kept["fraction"],
            TOLERANCES["fraction_abs"],
            f"{run}.energy_shares[{kept['name']}].fraction",
        )


def test_golden_energy_tier_matches_committed_baseline(ctx, golden_case, fresh_payload):
    """MILESTONE KEY TEST (energy-balance golden replay): a fresh RUN E
    reproduces the committed baseline within the FROZEN tolerances — or
    rewrites it under LEIBNIZ_REGEN_GOLDEN=1. Non-vacuity: the energy
    tier carries EMPTY electrical channels (the getters are None), an
    empty shed-event list, and a non-zero dark-sample count."""
    # Non-vacuity on the fresh result itself (never on the artifact).
    result = _run_energy(ctx, golden_case)
    assert result.battery_v is None, "energy tier must carry no battery_v channel"
    assert result.battery_i_a is None, "energy tier must carry no battery_i_a channel"
    assert result.bus_v is None, "energy tier must carry no bus_v channel"
    assert result.shunt_p_w is None, "energy tier must carry no shunt_p_w channel"
    assert fresh_payload["energy_balance"]["shed_events"] == [], (
        "the frozen energy-tier case must not shed"
    )
    assert fresh_payload["energy_balance"]["dark_sample_count"] > 0, (
        "the frozen case must sample the umbra (vacuous eclipse otherwise)"
    )

    stored = _regen_or_load(fresh_payload)
    if stored is None:
        return

    # The echoed inputs must match exactly: a drift here means the case
    # itself changed (regenerate deliberately, never loosen).
    assert fresh_payload["case"] == stored["case"], "the frozen case inputs drifted"
    assert stored["status"] == "pending-external-comparison"
    assert stored["tolerances"] == TOLERANCES

    _assert_run_block_matches(
        fresh_payload["energy_balance"],
        stored["energy_balance"],
        ENERGY_CHANNEL_TOLERANCE_KEY,
        "energy_balance",
    )


def test_golden_electrical_tier_matches_committed_baseline(ctx, golden_case, fresh_payload):
    """MILESTONE KEY TEST (electrical golden replay): a fresh RUN L
    reproduces the committed baseline within the FROZEN tolerances — or
    rewrites it under LEIBNIZ_REGEN_GOLDEN=1. Non-vacuity: the frozen
    case trips a NON-EMPTY shed-event list (the documented 1200 W burst)
    and a non-zero dark-sample count."""
    assert fresh_payload["electrical"]["shed_events"], (
        "the frozen electrical case must trip at least one shed event "
        f"(burst {BURST_LOAD_W} W is sized to breach the SoC floor)"
    )
    assert fresh_payload["electrical"]["dark_sample_count"] > 0, (
        "the frozen case must sample the umbra (vacuous eclipse otherwise)"
    )

    stored = _regen_or_load(fresh_payload)
    if stored is None:
        return

    assert fresh_payload["case"] == stored["case"], "the frozen case inputs drifted"
    assert stored["status"] == "pending-external-comparison"
    assert stored["tolerances"] == TOLERANCES

    _assert_run_block_matches(
        fresh_payload["electrical"],
        stored["electrical"],
        ELECTRICAL_CHANNEL_TOLERANCE_KEY,
        "electrical",
    )


def test_determinism_bitwise_replay(ctx, golden_case):
    """Determinism: the march uses no stochastic model, so two
    back-to-back in-process ELECTRICAL runs agree BITWISE (numpy
    array_equal) on every channel, the shed events, and the metric
    scalars."""
    result_a = _run_electrical(ctx, golden_case)
    result_b = _run_electrical(ctx, golden_case)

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
