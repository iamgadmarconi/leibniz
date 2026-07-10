"""C10 python-side golden baseline test (SPICE kernels loaded by the
session conftest).

The frozen golden case is the EXACT example-13 configuration
(examples/python/13_link_budget.py, identical numbers) evaluated over
the span et 0..5400 s at sample_step_s 30.0, run through CommsAnalyzer
with the repo kernels. The committed baseline lives at
validation/baselines/comms_c10_python_golden.json.

REGENERATION (after an INTENDED behavior change only): run with the env
guard LEIBNIZ_REGEN_GOLDEN=1 — the test then REWRITES the baseline file
instead of asserting, e.g.

    LEIBNIZ_REGEN_GOLDEN=1 .venv/bin/pytest \
        python/tests/api/comms/test_golden.py -q

Assertion tolerances (also recorded in the file's `tolerances` block):
window epochs 1e-3 s absolute; margin 1e-6 dB; Doppler 1e-6 Hz;
elevation 1e-9 rad; summary counts exact; min/max margin 1e-6 dB.

Determinism note: the case uses NO stochastic model — the comms pipeline
is deterministic by construction, so two back-to-back in-process runs
must agree BITWISE (numpy array_equal), asserted separately below.

python-vs-CLI parity: `test_parity_python_vs_cli` is marked `external`
and runs only when BOTH env vars LEIBNIZ_CLI (path to a built `leibniz`
binary) and LEIBNIZ_CSPICE (path to a libcspice shared library) are set;
when skipped, the milestone summary records python-vs-CLI parity as
deferred (tooling-policy compliant).
"""

import json
import math
import os
import subprocess
from pathlib import Path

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

REPO_ROOT = Path(__file__).resolve().parents[4]
GOLDEN_PATH = REPO_ROOT / "validation" / "baselines" / "comms_c10_python_golden.json"

# ---------------------------------------------------------------------------
# The FROZEN golden case: the exact example-13 numbers.
# ---------------------------------------------------------------------------
EPOCH_ET_S = 0.0
ALT_KM = 550.0
INC_DEG = 51.6
NUM_POINTS = 401
INTEGRATOR_RTOL = 1e-10
FREQUENCY_HZ = 8.425e9
RF_POWER_W = 20.0
TX_LINE_LOSS_DB = 1.0
SC_DISH_DIAMETER_M = 1.5
APERTURE_EFFICIENCY = 0.55
BIT_RATE_BPS = 1.0e7
REQUIRED_EBN0_DB = 2.5
SYMBOL_RATE_HZ = 5.0e6
MODCOD_LADDER = (
    "dvbs2-qpsk-1/2",
    "dvbs2-qpsk-3/4",
    "dvbs2-8psk-3/4",
    "dvbs2-16apsk-3/4",
)
ACM_UP_DB = 5.0
ACM_DOWN_DB = 1.0
STATION_KEY = "gs_dss14"
EVAL_SPAN_ET_S = (0.0, 5400.0)
EVAL_STEP_S = 30.0
SERIES_STRIDE = 10

TOLERANCES = {
    "window_epochs_abs_s": 1e-3,
    "margin_abs_db": 1e-6,
    "doppler_abs_hz": 1e-6,
    "elevation_abs_rad": 1e-9,
    "summary_counts": "exact",
    "margin_summary_abs_db": 1e-6,
}


def _kernel_list() -> list[str]:
    """Kernel basenames the conftest loads (the repo-kernel manifest)."""
    kernel_dir = REPO_ROOT / "data" / "kernels"
    names: list[str] = []
    for pattern in ("*.tls", "*.tpc", "de440s.bsp", "*.bpc"):
        names.extend(sorted(kf.name for kf in kernel_dir.glob(pattern)))
    return names


@pytest.fixture(scope="module")
def ctx():
    return Context.spice()


@pytest.fixture(scope="module")
def golden_case(ctx):
    """Build the frozen case pieces plus the echoed `case` block."""
    earth = ctx.bodies().get("earth")
    r = earth.radius_km + ALT_KM
    v = math.sqrt(earth.mu / r)
    period = 2.0 * math.pi * math.sqrt(r**3 / earth.mu)
    inc = math.radians(INC_DEG)

    scenario = (
        Scenario(epoch=EPOCH_ET_S)
        .add_body("earth", central=True)
        .set_two_body(body="earth")
    )
    spacecraft = Spacecraft("comm-sat", mass_kg=500, area_m2=10)
    state = SpacecraftState.translational(
        [r, 0.0, 0.0, 0.0, v * math.cos(inc), v * math.sin(inc)], epoch=EPOCH_ET_S
    )
    trajectory = run_simulation(
        scenario,
        [(spacecraft, state)],
        time_span=(0.0, 2.0 * period),
        num_points=NUM_POINTS,
        ctx=ctx,
        config=IntegratorConfig(rtol=INTEGRATOR_RTOL),
    )["comm-sat"].trajectory

    station = get_ground_station(STATION_KEY)
    terminal = terminal_from_catalog(station, frequency_hz=FREQUENCY_HZ)
    comms = CommsSubsystem(
        antennas=(
            Antenna(
                name="hga",
                boresight_b=(0.0, 0.0, 1.0),
                reference_b=(1.0, 0.0, 0.0),
                pattern=GainPattern.parabolic(SC_DISH_DIAMETER_M, APERTURE_EFFICIENCY),
                polarization="rhcp",
            ),
        ),
        transmitters=(
            Transmitter(
                name="x-tx",
                frequency_hz=FREQUENCY_HZ,
                rf_power_w=RF_POWER_W,
                antenna="hga",
                line_loss_db=TX_LINE_LOSS_DB,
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
    rf_propagation = RfPropagation.itu_analytic()
    modem = Modem(
        symbol_rate_hz=SYMBOL_RATE_HZ,
        modcods=MODCOD_LADDER,
        acm=Acm.threshold_hysteresis(ACM_UP_DB, ACM_DOWN_DB),
    )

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
            "time_span_et_s": [0.0, 2.0 * period],
            "num_points": NUM_POINTS,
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
        "ground_terminal": {
            "catalog_key": STATION_KEY,
            "station_id": station.code,
            "lat_deg": station.lat_deg,
            "lon_deg": station.lon_deg,
            "alt_km": station.alt_km,
            "min_elevation_deg": station.min_elevation_deg,
            "body_name": station.body_name,
            "body_radius_km": station.body_radius_km,
            "antenna_diameter_m": station.antenna_diameter_m,
            "aperture_efficiency": APERTURE_EFFICIENCY,
            "g_over_t_db_k": station.g_over_t_db_k,
            "polarization": "rhcp",
            "antenna_name": "dish",
            "receiver_name": "rx",
        },
        "spacecraft_comms": {
            "antenna_name": "hga",
            "dish_diameter_m": SC_DISH_DIAMETER_M,
            "aperture_efficiency": APERTURE_EFFICIENCY,
            "polarization": "rhcp",
            "transmitter_name": "x-tx",
            "frequency_hz": FREQUENCY_HZ,
            "rf_power_w": RF_POWER_W,
            "tx_line_loss_db": TX_LINE_LOSS_DB,
        },
        "link": {
            "direction": "downlink",
            "transmitter": "x-tx",
            "receiver": "rx",
            "bit_rate_bps": BIT_RATE_BPS,
            "required_ebn0_db": REQUIRED_EBN0_DB,
        },
        "rf_propagation": {
            "kind": "itu_analytic",
            "water_vapor_density_g_m3": 7.5,
            "rain_rate_mm_h": 0.0,
            "rain_exceedance_percent": 0.01,
            "rain_height_km": 4.0,
            "rain_polarization": "circular",
        },
        "modem": {
            "symbol_rate_hz": SYMBOL_RATE_HZ,
            "modcods": list(MODCOD_LADDER),
            "acm": {
                "kind": "threshold_hysteresis",
                "up_threshold_db": ACM_UP_DB,
                "down_threshold_db": ACM_DOWN_DB,
                "initial_modcod": None,
            },
        },
        "central_mu_km3_s2": earth.mu,
        "evaluation": {
            "time_span_et_s": list(EVAL_SPAN_ET_S),
            "sample_step_s": EVAL_STEP_S,
            "closure_threshold_db": 0.0,
        },
        "kernels": _kernel_list(),
    }
    return {
        "trajectory": trajectory,
        "terminal": terminal,
        "comms": comms,
        "link": link,
        "rf_propagation": rf_propagation,
        "modem": modem,
        "central_mu_km3_s2": earth.mu,
        "case_echo": case_echo,
    }


def _run_case(ctx, case):
    """One golden run: the link-budget series plus the contact windows."""
    analyzer = CommsAnalyzer()
    budget = analyzer.link_budget(
        case["trajectory"],
        case["terminal"],
        case["comms"],
        case["link"],
        ctx=ctx,
        rf_propagation=case["rf_propagation"],
        modem=case["modem"],
        central_mu_km3_s2=case["central_mu_km3_s2"],
        time_span=EVAL_SPAN_ET_S,
        sample_step_s=EVAL_STEP_S,
    )
    contacts = analyzer.contacts(
        case["trajectory"],
        [case["terminal"]],
        case["comms"],
        case["link"],
        ctx=ctx,
        rf_propagation=case["rf_propagation"],
        modem=case["modem"],
        central_mu_km3_s2=case["central_mu_km3_s2"],
        time_span=EVAL_SPAN_ET_S,
        sample_step_s=EVAL_STEP_S,
    )[0]
    return budget, contacts


def _payload(ctx, case) -> dict:
    """The golden-file payload for a fresh run of the frozen case."""
    budget, contacts = _run_case(ctx, case)
    subsample = slice(None, None, SERIES_STRIDE)
    return {
        "description": (
            "C10 python-side golden baseline: the exact example-13 "
            "configuration (X-band LEO downlink to DSS-14) run through "
            "CommsAnalyzer.link_budget/contacts over et 0..5400 s at 30 s. "
            "Regenerate ONLY after an intended behavior change via "
            "LEIBNIZ_REGEN_GOLDEN=1 (see python/tests/api/comms/test_golden.py)."
        ),
        "determinism": (
            "The case uses no stochastic model - the comms pipeline is "
            "deterministic by construction; back-to-back in-process runs are "
            "asserted bitwise-identical in test_golden.py."
        ),
        "status": "pending-external-comparison",
        "status_note": (
            "STK/GMAT cross-checks could not run in this environment; the "
            "Leibniz-side numbers are stored for later external comparison "
            "(the ADCS M12 policy analog)."
        ),
        "case": case["case_echo"],
        "windows": [
            {"start_et_s": w.start_epoch_et, "end_et_s": w.end_epoch_et}
            for w in contacts.windows
        ],
        "series_subsample": {
            "stride": SERIES_STRIDE,
            "times_et_s": budget.times_et_s[subsample].tolist(),
            "margin_db": budget.margin_db[subsample].tolist(),
            "doppler_hz": budget.doppler_hz[subsample].tolist(),
            "elevation_rad": budget.elevation_rad[subsample].tolist(),
        },
        "summary": {
            "sample_count": budget.sample_count,
            "visible_sample_count": budget.visible_sample_count,
            "closed_sample_count": budget.closed_sample_count,
            "min_margin_db": budget.min_margin_db,
            "max_margin_db": budget.max_margin_db,
        },
        "tolerances": TOLERANCES,
    }


def _assert_series_close(fresh: list, stored: list, tol: float, channel: str):
    assert len(fresh) == len(stored), f"{channel}: length {len(fresh)} != {len(stored)}"
    error = np.max(np.abs(np.asarray(fresh) - np.asarray(stored))) if fresh else 0.0
    assert error <= tol, f"{channel}: max abs error {error} exceeds {tol}"


def test_golden_reproduces_committed_baseline(ctx, golden_case):
    """MILESTONE KEY TEST (golden replay): a fresh run reproduces the
    committed baseline within the documented tolerances — or rewrites it
    under LEIBNIZ_REGEN_GOLDEN=1."""
    if os.environ.get("LEIBNIZ_REGEN_GOLDEN") == "1":
        payload = _payload(ctx, golden_case)
        GOLDEN_PATH.write_text(json.dumps(payload, indent=2) + "\n")
        return

    assert GOLDEN_PATH.is_file(), (
        f"missing golden baseline {GOLDEN_PATH}; generate it with "
        "LEIBNIZ_REGEN_GOLDEN=1"
    )
    stored = json.loads(GOLDEN_PATH.read_text())
    expected_kernels = stored["case"]["kernels"]
    actual_kernels = _kernel_list()
    if actual_kernels != expected_kernels:
        missing = [name for name in expected_kernels if name not in actual_kernels]
        unexpected = [name for name in actual_kernels if name not in expected_kernels]
        pytest.skip(
            "frozen comms golden requires its exact SPICE kernel manifest; "
            f"missing={missing}, unexpected={unexpected}"
        )

    payload = _payload(ctx, golden_case)

    # The echoed inputs must match exactly: a drift here means the case
    # itself changed (regenerate deliberately, never loosen).
    assert payload["case"] == stored["case"], "the frozen case inputs drifted"
    assert stored["status"] == "pending-external-comparison"
    assert stored["tolerances"] == TOLERANCES

    # Windows: same count, epochs within 1e-3 s.
    fresh_windows = payload["windows"]
    stored_windows = stored["windows"]
    assert len(fresh_windows) == len(stored_windows)
    for fresh_w, stored_w in zip(fresh_windows, stored_windows):
        assert (
            abs(fresh_w["start_et_s"] - stored_w["start_et_s"])
            <= TOLERANCES["window_epochs_abs_s"]
        )
        assert (
            abs(fresh_w["end_et_s"] - stored_w["end_et_s"])
            <= TOLERANCES["window_epochs_abs_s"]
        )

    # Series subsample (stride 10).
    fresh_series = payload["series_subsample"]
    stored_series = stored["series_subsample"]
    assert fresh_series["stride"] == stored_series["stride"] == SERIES_STRIDE
    _assert_series_close(
        fresh_series["times_et_s"], stored_series["times_et_s"], 1e-9, "times_et_s"
    )
    _assert_series_close(
        fresh_series["margin_db"],
        stored_series["margin_db"],
        TOLERANCES["margin_abs_db"],
        "margin_db",
    )
    _assert_series_close(
        fresh_series["doppler_hz"],
        stored_series["doppler_hz"],
        TOLERANCES["doppler_abs_hz"],
        "doppler_hz",
    )
    _assert_series_close(
        fresh_series["elevation_rad"],
        stored_series["elevation_rad"],
        TOLERANCES["elevation_abs_rad"],
        "elevation_rad",
    )

    # Summary: counts exact, margin extrema within 1e-6 dB.
    fresh_summary = payload["summary"]
    stored_summary = stored["summary"]
    for count_key in ("sample_count", "visible_sample_count", "closed_sample_count"):
        assert fresh_summary[count_key] == stored_summary[count_key], count_key
    for margin_key in ("min_margin_db", "max_margin_db"):
        assert (
            abs(fresh_summary[margin_key] - stored_summary[margin_key])
            <= TOLERANCES["margin_summary_abs_db"]
        ), margin_key


def test_back_to_back_runs_are_bitwise_identical(ctx, golden_case):
    """Determinism: the pipeline uses no stochastic model, so two
    in-process runs agree BITWISE on every channel and window epoch."""
    budget_a, contacts_a = _run_case(ctx, golden_case)
    budget_b, contacts_b = _run_case(ctx, golden_case)

    assert np.array_equal(budget_a.times_et_s, budget_b.times_et_s)
    assert np.array_equal(budget_a.margin_db, budget_b.margin_db)
    assert np.array_equal(budget_a.doppler_hz, budget_b.doppler_hz)
    assert np.array_equal(budget_a.elevation_rad, budget_b.elevation_rad)
    assert np.array_equal(budget_a.fspl_db, budget_b.fspl_db)
    assert np.array_equal(budget_a.above_min_elevation, budget_b.above_min_elevation)
    assert [(w.start_epoch_et, w.end_epoch_et) for w in contacts_a.windows] == [
        (w.start_epoch_et, w.end_epoch_et) for w in contacts_b.windows
    ]


def test_golden_case_trajectory_carries_derivatives(golden_case):
    """K8 regression guard (golden fidelity): the run_simulation trajectory
    feeding the golden case MUST carry derivative columns. The committed
    baseline was generated with derivative-bearing (cubic-Hermite-sampled)
    trajectories; when the run surface drops the derivatives, the comms
    evaluation silently degrades to LINEAR interpolation of the ~28 s output
    grid (~0.7 km position error on this LEO orbit), which moves the contact
    window edges by ~0.57 s against the 1e-3 s replay tolerance and breaks
    python-vs-config-op parity. If this assert fires, fix the trajectory
    fidelity — do NOT regenerate the golden."""
    trajectory = golden_case["trajectory"]
    assert trajectory.has_derivatives, (
        "run_simulation returned a trajectory without derivative columns; "
        "downstream comms sampling degrades from cubic Hermite to linear "
        "interpolation and the committed golden cannot be reproduced"
    )


# ---------------------------------------------------------------------------
# python-vs-CLI parity (external tooling: a built `leibniz` binary plus a
# libcspice shared library, both passed via env vars).
# ---------------------------------------------------------------------------


def _parity_envelope(case_echo: dict) -> dict:
    """The `comms-link-budget` operation envelope (schema_version 1)
    equivalent to the frozen golden case."""
    orbit = case_echo["orbit"]
    integrator = case_echo["propagation"]["integrator"]
    r = orbit["orbit_radius_km"]
    v = orbit["circular_speed_km_s"]
    inc = math.radians(orbit["inclination_deg"])
    return {
        "schema_version": "1",
        "operation": "comms-link-budget",
        "spec": {
            "propagation": {
                "spacecraft": {"mass_kg": 500.0, "area_m2": 10.0, "cd": 2.2, "cr": 1.2},
                "initial_state": {
                    "time": {
                        "type": "ephemeris_time",
                        "epoch_et_s": case_echo["epoch_et_s"],
                    },
                    "frame": {"name": "J2000", "semantics": "physical_cartesian"},
                    "layout": {
                        "type": "translational",
                        "position_km": [r, 0.0, 0.0],
                        "velocity_kms": [0.0, v * math.cos(inc), v * math.sin(inc)],
                    },
                },
                "scenario": {
                    "dynamics": {"type": "two_body"},
                    "frame": "J2000",
                    "epoch_et_s": case_echo["epoch_et_s"],
                    "central_body": "earth",
                    "body_ids": ["earth"],
                    "perturbations": [],
                },
                "options": {
                    "t_eval_s": {
                        "start": case_echo["propagation"]["time_span_et_s"][0],
                        "stop": case_echo["propagation"]["time_span_et_s"][1],
                        "num": case_echo["propagation"]["num_points"],
                    },
                    "integrator": integrator,
                },
            },
            "ground_terminal": {
                "station": {
                    "id": case_echo["ground_terminal"]["station_id"],
                    "lat_deg": case_echo["ground_terminal"]["lat_deg"],
                    "lon_deg": case_echo["ground_terminal"]["lon_deg"],
                    "alt_km": case_echo["ground_terminal"]["alt_km"],
                    "min_elevation_deg": case_echo["ground_terminal"][
                        "min_elevation_deg"
                    ],
                    "body": case_echo["ground_terminal"]["body_name"],
                    "body_radius_km": case_echo["ground_terminal"]["body_radius_km"],
                },
                "antennas": [
                    {
                        "name": "dish",
                        "boresight_b": [0.0, 0.0, 1.0],
                        "reference_b": [1.0, 0.0, 0.0],
                        "pattern": {
                            "type": "parabolic",
                            "diameter_m": case_echo["ground_terminal"][
                                "antenna_diameter_m"
                            ],
                            "aperture_efficiency": case_echo["ground_terminal"][
                                "aperture_efficiency"
                            ],
                        },
                        "polarization": "rhcp",
                    }
                ],
                "receivers": [
                    {
                        "name": "rx",
                        "antenna": "dish",
                        "noise": {
                            "type": "g_over_t",
                            "g_over_t_db_k": case_echo["ground_terminal"][
                                "g_over_t_db_k"
                            ],
                        },
                        "line_loss_db": 0.0,
                    }
                ],
            },
            "spacecraft_comms": {
                "antennas": [
                    {
                        "name": "hga",
                        "boresight_b": [0.0, 0.0, 1.0],
                        "reference_b": [1.0, 0.0, 0.0],
                        "pattern": {
                            "type": "parabolic",
                            "diameter_m": case_echo["spacecraft_comms"][
                                "dish_diameter_m"
                            ],
                            "aperture_efficiency": case_echo["spacecraft_comms"][
                                "aperture_efficiency"
                            ],
                        },
                        "polarization": "rhcp",
                    }
                ],
                "transmitters": [
                    {
                        "name": "x-tx",
                        "frequency_hz": case_echo["spacecraft_comms"]["frequency_hz"],
                        "rf_power_w": case_echo["spacecraft_comms"]["rf_power_w"],
                        "line_loss_db": case_echo["spacecraft_comms"][
                            "tx_line_loss_db"
                        ],
                        "antenna": "hga",
                    }
                ],
            },
            "link": case_echo["link"],
            "rf_propagation": {
                "type": "itu_analytic",
                "water_vapor_density_g_m3": 7.5,
                "rain_rate_mm_h": 0.0,
                "rain_exceedance_percent": 0.01,
                "rain_height_km": 4.0,
                "rain_polarization": "circular",
            },
            "modem": {
                "symbol_rate_hz": case_echo["modem"]["symbol_rate_hz"],
                "modcods": case_echo["modem"]["modcods"],
                "acm": {
                    "type": "threshold_hysteresis",
                    "up_threshold_db": case_echo["modem"]["acm"]["up_threshold_db"],
                    "down_threshold_db": case_echo["modem"]["acm"]["down_threshold_db"],
                },
            },
            "central_mu_km3_s2": case_echo["central_mu_km3_s2"],
            "time_span_et_s": case_echo["evaluation"]["time_span_et_s"],
            "sample_step_s": case_echo["evaluation"]["sample_step_s"],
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
    """python-vs-CLI parity: the equivalent comms-link-budget envelope
    through `leibniz comms link-budget` reproduces margin_db and fspl_db
    per matching t_et_s sample within 1e-6 dB."""
    budget, _contacts = _run_case(ctx, golden_case)

    envelope = _parity_envelope(golden_case["case_echo"])
    envelope_path = tmp_path / "comms_link_budget_envelope.json"
    envelope_path.write_text(json.dumps(envelope, indent=2))
    # The `leibniz comms link-budget <file>` subcommand takes the RAW spec
    # and wraps it into the schema_version-1 envelope itself
    # (envelope_from_spec in native/cli/src/main.rs); the full envelope
    # above is the documented equivalent of what the CLI executes.
    spec_path = tmp_path / "comms_link_budget_spec.json"
    spec_path.write_text(json.dumps(envelope["spec"], indent=2))

    completed = subprocess.run(
        [
            os.environ["LEIBNIZ_CLI"],
            "comms",
            "link-budget",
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

    # NDJSON: a meta header, one flat object per sample row, a summary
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

    cli_by_time = {round(row["t_et_s"], 6): row for row in rows}
    times = budget.times_et_s
    margin = budget.margin_db
    fspl = budget.fspl_db
    assert len(cli_by_time) == len(times), (
        f"sample-grid mismatch: CLI {len(cli_by_time)} vs python {len(times)}"
    )
    for k, t in enumerate(times):
        row = cli_by_time.get(round(float(t), 6))
        assert row is not None, f"CLI has no row at t_et_s={t}"
        assert abs(row["margin_db"] - margin[k]) <= 1e-6, (
            f"margin mismatch at t={t}: CLI {row['margin_db']} vs python {margin[k]}"
        )
        assert abs(row["fspl_db"] - fspl[k]) <= 1e-6, (
            f"fspl mismatch at t={t}: CLI {row['fspl_db']} vs python {fspl[k]}"
        )
