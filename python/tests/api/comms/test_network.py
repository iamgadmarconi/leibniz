"""N4 python-side golden baseline + parity tests for the comms network
surface (SPICE kernels loaded by the session conftest).

The frozen golden case is the canonical `simulate-comms-network` example
scenario (the 3-node line ``sc-a -ISL-> sc-b -downlink-> gs-eq`` with
the half-duplex ISL pair, the C7 power block on the relay ``sc-b``, and
the Tx-to-Rx contention block — identical numbers to the Rust
``simulate_comms_network_example``) run through
``CommsAnalyzer.simulate_network`` with the repo kernels. The committed
baseline lives at ``validation/baselines/comms_n4_python_golden.json``.

REGENERATION (after an INTENDED behavior change only): run with the env
guard ``LEIBNIZ_REGEN_GOLDEN=1`` — the test then REWRITES the baseline
file instead of asserting, e.g.

    LEIBNIZ_REGEN_GOLDEN=1 .venv/bin/pytest \
        python/tests/api/comms/test_network.py -q

Assertion tolerances (also recorded in the file's ``tolerances`` block):
INTEGER-BIT channels exact (the FROZEN integer-bit accounting — no float
tolerance anywhere on a bit count); window and schedule epochs 1e-3 s
absolute; times 1e-9 s; rates 1e-6 bit/s; battery 1e-6 Wh.

Determinism note: the pipeline uses NO stochastic model, so two
back-to-back in-process runs must agree BITWISE (numpy ``array_equal``
on the float channels and ``==`` on the whole parsed response),
asserted separately below.

python-vs-CLI parity: ``test_parity_python_vs_cli`` is marked
``external`` and runs only when BOTH env vars ``LEIBNIZ_CLI`` (path to
a built ``leibniz`` binary) and ``LEIBNIZ_CSPICE`` (path to a libcspice
shared library) are set; when skipped, the milestone summary records
python-vs-CLI parity as deferred (tooling-policy compliant). The python
binding and the CLI dispatch the SAME transport operation
(``simulate-comms-network``), so every integer-bit total must agree
EXACTLY and every float channel BITWISE.
"""

import json
import os
import subprocess
from pathlib import Path

import numpy as np
import pytest

from leibniz.api import CommsAnalyzer, Context
from leibniz.api.comms.specs import (
    Battery,
    DataGeneration,
    DuplexSpec,
    Loads,
    NetworkBufferSpec,
    NetworkContentionSpec,
    NetworkDemandSpec,
    NetworkEdgeSpec,
    NetworkNodeSpec,
    NetworkReceiverSpec,
    PowerSubsystem,
    SolarArray,
)

REPO_ROOT = Path(__file__).resolve().parents[4]
GOLDEN_PATH = REPO_ROOT / "validation" / "baselines" / "comms_n4_python_golden.json"

# ---------------------------------------------------------------------------
# The FROZEN golden case: the canonical simulate-comms-network example
# numbers (native/config/src/operations/comms.rs,
# simulate_comms_network_example — keep the two in lockstep).
# ---------------------------------------------------------------------------
TIME_SPAN_ET_S = (0.0, 5400.0)
SAMPLE_STEP_S = 60.0
OVERHEAD_EFFICIENCY = 0.96
SERIES_STRIDE = 10

# sc-b flies the shared circular LEO (6678 km, equatorial); sc-a the
# same orbit 30 degrees of phase ahead (LOS clears the Earth limb by
# ~72 km, so the "earth" occluder is exercised without blocking).
SC_B_POSITION_KM = [6678.0, 0.0, 0.0]
SC_B_VELOCITY_KMS = [0.0, 7.72585, 0.0]
SC_A_POSITION_KM = [5783.317646472482, 3339.0, 0.0]
SC_A_VELOCITY_KMS = [-3.862925, 6.690782365828006, 0.0]

TOLERANCES = {
    "integer_bits": "exact",
    "window_epochs_abs_s": 1e-3,
    "schedule_epochs_abs_s": 1e-3,
    "times_abs_s": 1e-9,
    "rate_abs_bps": 1e-6,
    "battery_abs_wh": 1e-6,
}


def _propagation(position_km, velocity_kms) -> dict:
    """One trajectory-producing propagation fragment (the transport
    ``AnalysisPropagationDto`` shape — the CLI ``leo_propagation_block``
    with a caller-chosen initial state)."""
    return {
        "spacecraft": {"mass_kg": 500.0, "area_m2": 10.0, "cd": 2.2, "cr": 1.2},
        "initial_state": {
            "time": {"type": "ephemeris_time", "epoch_et_s": 0.0},
            "frame": {"name": "J2000", "semantics": "physical_cartesian"},
            "layout": {
                "type": "translational",
                "position_km": list(position_km),
                "velocity_kms": list(velocity_kms),
            },
        },
        "scenario": {
            "dynamics": {"type": "two_body"},
            "frame": "J2000",
            "epoch_et_s": 0.0,
            "central_body": "earth",
            "body_ids": ["earth"],
            "perturbations": [],
        },
        "options": {
            "t_eval_s": {"start": 0.0, "stop": 5400.0, "num": 181},
            "integrator": {
                "method": "dop853",
                "order": 8,
                "rtol": 1e-9,
                "atol": 1e-9,
                "max_step": 60.0,
                "min_step": 1e-6,
                "max_steps": 100000,
            },
        },
    }


def _spacecraft_comms() -> dict:
    """The shared spacecraft RF chain fragment: an X-band downlink
    transmitter plus a K-band ISL transmit/receive pair."""
    return {
        "antennas": [
            {
                "name": "hga",
                "boresight_b": [0.0, 0.0, 1.0],
                "reference_b": [1.0, 0.0, 0.0],
                "pattern": {
                    "type": "gaussian",
                    "peak_gain_dbi": 27.0,
                    "half_power_beamwidth_deg": 4.0,
                },
                "polarization": "rhcp",
            },
            {
                "name": "isl-ant",
                "boresight_b": [0.0, 1.0, 0.0],
                "reference_b": [1.0, 0.0, 0.0],
                "pattern": {
                    "type": "gaussian",
                    "peak_gain_dbi": 30.0,
                    "half_power_beamwidth_deg": 3.0,
                },
                "polarization": "rhcp",
            },
        ],
        "transmitters": [
            {
                "name": "x-tx",
                "frequency_hz": 8.425e9,
                "rf_power_w": 20.0,
                "line_loss_db": 1.5,
                "antenna": "hga",
            },
            {
                "name": "isl-tx",
                "frequency_hz": 23.0e9,
                "rf_power_w": 5.0,
                "line_loss_db": 1.0,
                "antenna": "isl-ant",
            },
        ],
        "receivers": [
            {
                "name": "isl-rx",
                "antenna": "isl-ant",
                "noise": {"type": "system_noise_temperature", "temp_k": 500.0},
                "line_loss_db": 0.5,
            }
        ],
    }


def _ground_terminal() -> dict:
    """The 34 m ground terminal fragment: an equatorial station placed
    under the shared equatorial LEO's mid-span overhead pass (one ~394 s
    RF window near et 2500-2890 s — the example orbit never rises over a
    mid-latitude site)."""
    return {
        "station": {
            "id": "gs-eq",
            "lat_deg": 0.0,
            "lon_deg": -112.8,
            "alt_km": 0.0,
            "min_elevation_deg": 6.0,
        },
        "antennas": [
            {
                "name": "dish-34m",
                "boresight_b": [0.0, 0.0, 1.0],
                "reference_b": [1.0, 0.0, 0.0],
                "pattern": {
                    "type": "parabolic",
                    "diameter_m": 34.0,
                    "aperture_efficiency": 0.7,
                },
                "polarization": "rhcp",
            }
        ],
        "receivers": [
            {
                "name": "x-down",
                "antenna": "dish-34m",
                "noise": {"type": "system_noise_temperature", "temp_k": 21.0},
                "line_loss_db": 0.2,
            }
        ],
    }


def _crosslink(tx_state, rx_state) -> dict:
    """One ISL engine-spec fragment between the two spacecraft."""
    return {
        "tx_propagation": _propagation(*tx_state),
        "tx_comms": _spacecraft_comms(),
        "transmitter": "isl-tx",
        "rx_propagation": _propagation(*rx_state),
        "rx_comms": _spacecraft_comms(),
        "receiver": "isl-rx",
        "bit_rate_bps": 2.0e6,
        "required_ebn0_db": 4.4,
        "occluders": ["earth"],
        "closure_threshold_db": 0.0,
    }


def _relay_power() -> PowerSubsystem:
    """The C7 power block on the relay sc-b (both Tx-edge transmitters
    carry named transmit loads — the FROZEN N4 power rule)."""
    return PowerSubsystem(
        solar_array=SolarArray.sun_tracking(4.0, 0.3),
        battery=Battery(
            capacity_wh=200.0,
            depth_of_discharge_limit=0.6,
            charge_efficiency=0.95,
            discharge_efficiency=0.95,
        ),
        loads=Loads(
            base_load_w=20.0,
            transmit_loads=(("x-tx", 60.0), ("isl-tx", 40.0)),
        ),
    )


def _network_case() -> dict:
    """The frozen case pieces (spec dataclasses, not yet lowered)."""
    sc_a_state = (SC_A_POSITION_KM, SC_A_VELOCITY_KMS)
    sc_b_state = (SC_B_POSITION_KM, SC_B_VELOCITY_KMS)
    nodes = [
        NetworkNodeSpec(
            id="sc-a",
            kind="spacecraft",
            buffers=(NetworkBufferSpec(destination="gs", capacity_bits=8_589_934_592),),
        ),
        NetworkNodeSpec(
            id="sc-b",
            kind="spacecraft",
            buffers=(NetworkBufferSpec(destination="gs", capacity_bits=8_589_934_592),),
            power=_relay_power(),
        ),
        NetworkNodeSpec(
            id="gs",
            kind="ground_station",
            buffers=(NetworkBufferSpec(destination="gs"),),
        ),
    ]
    edges = [
        NetworkEdgeSpec(
            from_node="sc-a",
            to_node="sc-b",
            crosslink=_crosslink(sc_a_state, sc_b_state),
            duplex=DuplexSpec.half_duplex(0.6),
            priority=2.0,
        ),
        NetworkEdgeSpec(
            from_node="sc-b",
            to_node="sc-a",
            crosslink=_crosslink(sc_b_state, sc_a_state),
            duplex=DuplexSpec.half_duplex(0.4),
            priority=1.5,
        ),
        NetworkEdgeSpec(
            from_node="sc-b",
            to_node="gs",
            ground={
                "propagation": _propagation(*sc_b_state),
                "ground_terminal": _ground_terminal(),
                "spacecraft_comms": _spacecraft_comms(),
                "link": {
                    "direction": "downlink",
                    "transmitter": "x-tx",
                    "receiver": "x-down",
                    "bit_rate_bps": 1.0e6,
                    "required_ebn0_db": 4.4,
                },
                "closure_threshold_db": 0.0,
            },
            duplex=DuplexSpec.fdd(),
            priority=3.0,
        ),
    ]
    demands = [
        NetworkDemandSpec(
            origin="sc-a",
            destination="gs",
            generation=DataGeneration.constant_rate(2.0e5),
        )
    ]
    contention = NetworkContentionSpec(
        receivers=(
            NetworkReceiverSpec(node="gs", antenna_count=1, setup_s=60.0, teardown_s=60.0),
            NetworkReceiverSpec(node="sc-b", antenna_count=1),
            NetworkReceiverSpec(node="sc-a", antenna_count=1),
        ),
        min_contact_s=60.0,
    )
    return {
        "nodes": nodes,
        "edges": edges,
        "demands": demands,
        "contention": contention,
    }


def _spec_payload(case: dict) -> dict:
    """The exact transport payload ``simulate_network`` marshals (used
    for the golden ``spec`` echo and the CLI parity envelope)."""
    return {
        "nodes": [node.to_payload() for node in case["nodes"]],
        "edges": [edge.to_payload() for edge in case["edges"]],
        "demands": [demand.to_payload() for demand in case["demands"]],
        "policy": "greedy",
        "time_span_et_s": list(TIME_SPAN_ET_S),
        "sample_step_s": SAMPLE_STEP_S,
        "overhead_efficiency": OVERHEAD_EFFICIENCY,
        "contention": case["contention"].to_payload(),
    }


@pytest.fixture(scope="module")
def ctx():
    return Context()


def _run_case(ctx, case: dict | None = None) -> dict:
    case = _network_case() if case is None else case
    return CommsAnalyzer().simulate_network(
        case["nodes"],
        case["edges"],
        case["demands"],
        ctx=ctx,
        time_span_et_s=TIME_SPAN_ET_S,
        sample_step_s=SAMPLE_STEP_S,
        policy="greedy",
        contention=case["contention"],
        overhead_efficiency=OVERHEAD_EFFICIENCY,
    )


def _payload(ctx) -> dict:
    """The golden-file payload for a fresh run of the frozen case."""
    result = _run_case(ctx)
    subsample = slice(None, None, SERIES_STRIDE)
    return {
        "description": (
            "N4 python-side golden baseline: the canonical simulate-comms-network "
            "example scenario (3-node line sc-a -ISL-> sc-b -downlink-> gs-eq "
            "with the half-duplex ISL pair, the C7 power block on sc-b, and the "
            "Tx-to-Rx contention block) run through "
            "CommsAnalyzer.simulate_network over et 0..5400 s at 60 s. "
            "Regenerate ONLY after an intended behavior change via "
            "LEIBNIZ_REGEN_GOLDEN=1 (see python/tests/api/comms/test_network.py)."
        ),
        "determinism": (
            "The case uses no stochastic model - the network pipeline is "
            "deterministic by construction; back-to-back in-process runs are "
            "asserted bitwise-identical in test_network.py."
        ),
        "status": "pending-external-comparison",
        "spec": _spec_payload(_network_case()),
        "summary": result["summary"],
        "edges": [
            {
                "from": edge["from"],
                "to": edge["to"],
                "direction": edge["direction"],
                "duplex": edge["duplex"],
                "pass_count": edge["pass_count"],
                "windows": edge["windows"],
                "total_transferred_bits": edge["total_transferred_bits"],
            }
            for edge in result["edges"]
        ],
        "latency": result["latency"],
        "power": [
            {
                "node": report["node"],
                "min_battery_wh": report["min_battery_wh"],
                "transmit_suppressed_steps": report["transmit_suppressed_steps"],
                "battery_wh_subsample": report["battery_wh"][subsample],
            }
            for report in result["power"]
        ],
        "schedule": result["schedule"],
        "series_subsample": {
            "stride": SERIES_STRIDE,
            "times_et_s": result["times_et_s"][subsample],
            "downlink_rate_bps": result["edges"][2]["rate_bps"][subsample],
            "sc_a_gs_fill_bits": next(
                series["fill_bits"]
                for series in result["buffers"]
                if series["node"] == "sc-a" and series["destination"] == "gs"
            )[subsample],
        },
        "tolerances": TOLERANCES,
    }


def _assert_series_close(fresh: list, stored: list, tol: float, channel: str):
    assert len(fresh) == len(stored), f"{channel}: length {len(fresh)} != {len(stored)}"
    error = np.max(np.abs(np.asarray(fresh, dtype=np.float64) - np.asarray(stored, dtype=np.float64))) if fresh else 0.0
    assert error <= tol, f"{channel}: max abs error {error} exceeds {tol}"


# ---------------------------------------------------------------------------
# to_payload validation (loud, SPICE-free).
# ---------------------------------------------------------------------------


def test_spec_payloads_have_the_frozen_transport_shape():
    payload = _spec_payload(_network_case())
    assert [node["id"] for node in payload["nodes"]] == ["sc-a", "sc-b", "gs"]
    assert payload["nodes"][2]["buffers"][0] == {"destination": "gs"}, (
        "an omitted capacity_bits means INFINITE (the ground source/sink)"
    )
    assert "power" in payload["nodes"][1] and "power" not in payload["nodes"][0]
    assert payload["edges"][0]["from"] == "sc-a" and payload["edges"][0]["to"] == "sc-b"
    assert payload["edges"][0]["duplex"] == {"type": "half_duplex", "share": 0.6}
    assert payload["edges"][2]["duplex"] == {"type": "fdd"}
    assert "crosslink" in payload["edges"][0] and "ground" in payload["edges"][2]
    assert payload["demands"][0]["generation"] == {
        "type": "constant_rate",
        "rate_bps": 2.0e5,
    }
    assert payload["contention"]["receivers"][0]["node"] == "gs"
    assert payload["contention"]["min_contact_s"] == 60.0


def test_edge_engine_exclusivity_is_loud():
    case = _network_case()
    edge = case["edges"][0]
    with pytest.raises(ValueError, match="exactly one of ground or crosslink"):
        NetworkEdgeSpec(
            from_node=edge.from_node,
            to_node=edge.to_node,
            ground={"stub": True},
            crosslink=edge.crosslink,
        ).to_payload()
    with pytest.raises(ValueError, match="exactly one of ground or crosslink"):
        NetworkEdgeSpec(from_node="a", to_node="b").to_payload()


def test_spec_validation_is_loud():
    """The python-side SHAPE checks (the charter: types, finiteness,
    integrality, exclusivity — never semantic rules, which belong to
    the transport/core chain and are asserted across the boundary
    below)."""
    with pytest.raises(ValueError, match="non-empty node id"):
        NetworkBufferSpec(destination=" ").to_payload()
    with pytest.raises(ValueError, match="unknown network node kind"):
        NetworkNodeSpec(id="x", kind="relay").to_payload()
    with pytest.raises(ValueError, match="requires a share"):
        DuplexSpec(kind="half_duplex").to_payload()
    with pytest.raises(ValueError, match="non-empty"):
        NetworkContentionSpec(receivers=()).to_payload()


def test_non_finite_scalars_are_rejected_naming_the_field():
    """NaN/inf must never reach the JSON transport (the non-standard
    `NaN`/`Infinity` tokens die deep in serde with a useless `/spec`
    parse error) — every spec scalar is checked at to_payload() time
    with the offending field named."""
    with pytest.raises(ValueError, match="DataGeneration.rate_bps must be finite"):
        NetworkDemandSpec(
            origin="sc-a",
            destination="gs",
            generation=DataGeneration.constant_rate(float("nan")),
        ).to_payload()
    with pytest.raises(ValueError, match=r"NetworkEdgeSpec.schedule\[0\].end_et_s must be finite"):
        NetworkEdgeSpec(
            from_node="a",
            to_node="b",
            ground={"stub": True},
            schedule=((0.0, float("inf")),),
        ).to_payload()
    with pytest.raises(ValueError, match="NetworkEdgeSpec.priority must be finite"):
        NetworkEdgeSpec(
            from_node="a", to_node="b", ground={"stub": True}, priority=float("nan")
        ).to_payload()
    with pytest.raises(ValueError, match="DuplexSpec.share must be finite"):
        DuplexSpec.half_duplex(float("nan")).to_payload()
    with pytest.raises(ValueError, match="NetworkReceiverSpec.setup_s must be finite"):
        NetworkReceiverSpec(node="gs", setup_s=float("inf")).to_payload()
    with pytest.raises(ValueError, match="NetworkContentionSpec.min_contact_s must be finite"):
        NetworkContentionSpec(
            receivers=(NetworkReceiverSpec(node="gs"),), min_contact_s=float("nan")
        ).to_payload()
    with pytest.raises(ValueError, match="SolarArray.area_m2 must be finite"):
        PowerSubsystem(
            solar_array=SolarArray.sun_tracking(float("inf"), 0.3),
            battery=_relay_power().battery,
            loads=_relay_power().loads,
        ).to_payload()


def test_fractional_bit_counts_are_rejected_naming_the_field():
    """WHOLE bits is FROZEN: a bare int() would silently truncate
    1000.7 to 1000 — non-integral values are rejected loudly instead
    (integral floats still lower)."""
    with pytest.raises(ValueError, match="NetworkBufferSpec.capacity_bits must be a whole number"):
        NetworkBufferSpec(destination="gs", capacity_bits=1000.7).to_payload()
    with pytest.raises(
        ValueError, match="NetworkBufferSpec.initial_fill_bits must be a whole number"
    ):
        NetworkBufferSpec(destination="gs", initial_fill_bits=0.5).to_payload()
    with pytest.raises(
        ValueError, match="NetworkReceiverSpec.antenna_count must be a whole number"
    ):
        NetworkReceiverSpec(node="gs", antenna_count=1.5).to_payload()
    assert NetworkBufferSpec(destination="gs", capacity_bits=1000.0).to_payload() == {
        "destination": "gs",
        "capacity_bits": 1000,
    }


def test_unknown_policy_is_loud(ctx):
    case = _network_case()
    with pytest.raises(ValueError, match="unknown routing policy"):
        CommsAnalyzer().simulate_network(
            case["nodes"],
            case["edges"],
            case["demands"],
            ctx=ctx,
            time_span_et_s=TIME_SPAN_ET_S,
            sample_step_s=SAMPLE_STEP_S,
            policy="fastest",
        )


# ---------------------------------------------------------------------------
# Semantic rules cross the boundary: the python layer does SHAPE checks
# only, so these invalid specs must reach the native JSON transport and
# come back as ValueError with the /spec pointer naming the field (the
# core/transport chain is the single semantic validation source).
# ---------------------------------------------------------------------------


def test_core_rejects_demand_self_loop_across_the_boundary(ctx):
    """origin == destination passes the python shape checks and is
    rejected BY CORE across the JSON transport, naming the demand."""
    case = _network_case()
    case["demands"][0].origin = "gs"  # destination is already "gs"
    with pytest.raises(
        ValueError, match=r"/spec/demands/0.*origin and destination must differ.*'gs'"
    ):
        _run_case(ctx, case)


def test_core_rejects_degenerate_schedule_interval_across_the_boundary(ctx):
    """An empty [start, start] schedule interval passes the python
    finiteness check and is rejected BY CORE, naming the interval."""
    case = _network_case()
    case["edges"][2].schedule = ((10.0, 10.0),)
    with pytest.raises(ValueError, match=r"/spec/edges/2/schedule/0.*start < end"):
        _run_case(ctx, case)


def test_core_rejects_zero_antenna_count_across_the_boundary(ctx):
    """antenna_count = 0 is integral (python shape check passes) and is
    rejected BY CORE with the 1..=128 bound, naming the receiver."""
    case = _network_case()
    case["contention"].receivers[0].antenna_count = 0
    with pytest.raises(
        ValueError,
        match=r"/spec/contention/receivers/0/antenna_count.*must be within 1",
    ):
        _run_case(ctx, case)


def test_non_finite_float_in_raw_engine_fragment_is_loud(ctx):
    """The ground/crosslink engine fragments are RAW transport dicts
    (unvalidated python-side), so a NaN there reaches serialization —
    json.dumps(allow_nan=False) turns the non-standard `NaN` token into
    a loud ValueError instead of a useless deep serde parse error."""
    case = _network_case()
    case["edges"][2].ground["link"]["bit_rate_bps"] = float("nan")
    with pytest.raises(ValueError, match="non-finite float"):
        _run_case(ctx, case)


# ---------------------------------------------------------------------------
# Golden replay, conservation, determinism.
# ---------------------------------------------------------------------------


def test_golden_reproduces_committed_baseline(ctx):
    """MILESTONE KEY TEST (N4 golden replay): a fresh run reproduces the
    committed baseline — INTEGER-BIT channels EXACTLY, float channels
    within the documented tolerances — or rewrites it under
    LEIBNIZ_REGEN_GOLDEN=1."""
    payload = _payload(ctx)

    if os.environ.get("LEIBNIZ_REGEN_GOLDEN") == "1":
        GOLDEN_PATH.write_text(json.dumps(payload, indent=2) + "\n")
        return

    assert GOLDEN_PATH.is_file(), (
        f"missing golden baseline {GOLDEN_PATH}; generate it with "
        "LEIBNIZ_REGEN_GOLDEN=1"
    )
    stored = json.loads(GOLDEN_PATH.read_text())

    # The echoed request must match exactly: a drift here means the case
    # itself changed (regenerate deliberately, never loosen).
    assert payload["spec"] == stored["spec"], "the frozen case inputs drifted"
    assert stored["status"] == "pending-external-comparison"
    assert stored["tolerances"] == TOLERANCES

    # Summary: EXACT integer-bit conservation channels (never a float
    # tolerance on a bit count).
    assert payload["summary"] == stored["summary"]

    # Per-edge digests: identity/duplex/pass counts and the EXACT
    # integer transferred totals; window epochs within 1e-3 s.
    assert len(payload["edges"]) == len(stored["edges"])
    for fresh_edge, stored_edge in zip(payload["edges"], stored["edges"]):
        for key in ("from", "to", "direction", "duplex", "pass_count",
                    "total_transferred_bits"):
            assert fresh_edge[key] == stored_edge[key], key
        assert len(fresh_edge["windows"]) == len(stored_edge["windows"])
        for fresh_w, stored_w in zip(fresh_edge["windows"], stored_edge["windows"]):
            for epoch_key in ("start_et_s", "end_et_s"):
                assert abs(fresh_w[epoch_key] - stored_w[epoch_key]) <= TOLERANCES[
                    "window_epochs_abs_s"
                ], epoch_key

    # Latency rows: exact (integer bits, integer steps, the u128
    # accumulator as a decimal string; mean seconds derived from them).
    assert payload["latency"] == stored["latency"]

    # Power digests: suppressed steps exact, battery within 1e-6 Wh.
    assert len(payload["power"]) == len(stored["power"])
    for fresh_p, stored_p in zip(payload["power"], stored["power"]):
        assert fresh_p["node"] == stored_p["node"]
        assert fresh_p["transmit_suppressed_steps"] == stored_p["transmit_suppressed_steps"]
        assert abs(fresh_p["min_battery_wh"] - stored_p["min_battery_wh"]) <= TOLERANCES[
            "battery_abs_wh"
        ]
        _assert_series_close(
            fresh_p["battery_wh_subsample"], stored_p["battery_wh_subsample"],
            TOLERANCES["battery_abs_wh"], "battery_wh_subsample",
        )

    # Schedule report: strategy/reasons/ids exact, epochs within 1e-3 s.
    fresh_schedule, stored_schedule = payload["schedule"], stored["schedule"]
    assert (fresh_schedule is None) == (stored_schedule is None)
    if fresh_schedule is not None:
        assert fresh_schedule["strategy_id"] == stored_schedule["strategy_id"]
        for group in ("contacts", "rejected"):
            fresh_rows, stored_rows = fresh_schedule[group], stored_schedule[group]
            assert len(fresh_rows) == len(stored_rows), group
            for fresh_row, stored_row in zip(fresh_rows, stored_rows):
                for key, value in fresh_row.items():
                    if isinstance(value, float):
                        assert abs(value - stored_row[key]) <= TOLERANCES[
                            "schedule_epochs_abs_s"
                        ], f"{group}.{key}"
                    else:
                        assert value == stored_row[key], f"{group}.{key}"

    # Series subsample (stride 10).
    fresh_series = payload["series_subsample"]
    stored_series = stored["series_subsample"]
    assert fresh_series["stride"] == stored_series["stride"] == SERIES_STRIDE
    _assert_series_close(
        fresh_series["times_et_s"], stored_series["times_et_s"],
        TOLERANCES["times_abs_s"], "times_et_s",
    )
    _assert_series_close(
        fresh_series["downlink_rate_bps"], stored_series["downlink_rate_bps"],
        TOLERANCES["rate_abs_bps"], "downlink_rate_bps",
    )
    # Buffer fills are WHOLE bits: exact.
    assert fresh_series["sc_a_gs_fill_bits"] == stored_series["sc_a_gs_fill_bits"]


def test_exact_integer_bit_conservation(ctx):
    """MILESTONE KEY TEST (the FROZEN conservation identity, EXACT ==):
    with zero initial fills, generated == delivered + in_transit_end +
    dropped on python integers (no tolerance), and the per-destination
    drops sum to the total."""
    result = _run_case(ctx)
    summary = result["summary"]
    assert isinstance(summary["generated_bits"], int)
    assert summary["generated_bits"] == (
        summary["delivered_bits"]
        + summary["in_transit_end_bits"]
        + summary["dropped_bits"]
    )
    assert summary["dropped_bits"] == sum(
        row["dropped_bits"] for row in summary["dropped_bits_by_destination"]
    )
    # The march moved SOMETHING end to end (a vacuous zero-delivery
    # conservation pass would hide a dead pipeline).
    assert summary["delivered_bits"] > 0
    # Per-edge integer series re-sum to the reported exact totals.
    for edge in result["edges"]:
        assert sum(edge["transferred_bits_step"]) == edge["total_transferred_bits"]


def test_n4_blocks_present_in_response(ctx):
    """The N4 surface blocks ride the response: one power report for the
    powered relay, a schedule report with the frozen strategy id, and
    the per-edge duplex echo."""
    result = _run_case(ctx)
    assert [edge["duplex"]["type"] for edge in result["edges"]] == [
        "half_duplex",
        "half_duplex",
        "fdd",
    ]
    assert [report["node"] for report in result["power"]] == ["sc-b"]
    assert result["schedule"] is not None
    assert result["schedule"]["strategy_id"] == "greedy-txrx-v1"
    assert result["ok"] is True
    assert result["operation"] == "simulate-comms-network"
    assert result["policy"] == "greedy"


def test_back_to_back_runs_are_bitwise_identical(ctx):
    """Determinism: no stochastic model exists in the pipeline, so two
    in-process runs agree BITWISE on every channel (dict equality over
    the parsed JSON is bit-exact for floats; numpy array_equal asserted
    on the key float channels explicitly)."""
    result_a = _run_case(ctx)
    result_b = _run_case(ctx)
    assert np.array_equal(
        np.asarray(result_a["times_et_s"]), np.asarray(result_b["times_et_s"])
    )
    for edge_a, edge_b in zip(result_a["edges"], result_b["edges"]):
        assert np.array_equal(np.asarray(edge_a["rate_bps"]), np.asarray(edge_b["rate_bps"]))
        assert edge_a["transferred_bits_step"] == edge_b["transferred_bits_step"]
    for power_a, power_b in zip(result_a["power"], result_b["power"]):
        assert np.array_equal(
            np.asarray(power_a["battery_wh"]), np.asarray(power_b["battery_wh"])
        )
    assert result_a == result_b, "bit-identical replay is the FROZEN invariant"


# ---------------------------------------------------------------------------
# python-vs-CLI parity (external tooling: a built `leibniz` binary plus a
# libcspice shared library, both passed via env vars).
# ---------------------------------------------------------------------------


@pytest.mark.external
@pytest.mark.skipif(
    not (os.environ.get("LEIBNIZ_CLI") and os.environ.get("LEIBNIZ_CSPICE")),
    reason=(
        "python-vs-CLI parity needs LEIBNIZ_CLI (built leibniz binary) and "
        "LEIBNIZ_CSPICE (libcspice shared library) env vars; parity is "
        "recorded as deferred when skipped"
    ),
)
def test_parity_python_vs_cli(ctx, tmp_path):
    """MILESTONE KEY TEST (python-vs-CLI parity): the SAME spec through
    the CLI `simulate-comms-network` operation (`leibniz run`) and the
    python binding must agree on every integer-bit total EXACTLY and on
    every float channel BITWISE — both surfaces dispatch the one frozen
    transport operation, so the responses are the same serialization."""
    py_result = _run_case(ctx)

    envelope = {
        "schema_version": "1",
        "operation": "simulate-comms-network",
        "spec": _spec_payload(_network_case()),
    }
    envelope_path = tmp_path / "comms_network_envelope.json"
    envelope_path.write_text(json.dumps(envelope, indent=2))

    completed = subprocess.run(
        [
            os.environ["LEIBNIZ_CLI"],
            "run",
            str(envelope_path),
            "--cspice",
            os.environ["LEIBNIZ_CSPICE"],
            "--kernels-dir",
            str(REPO_ROOT / "data" / "kernels"),
            "--format",
            "json",
            "--quiet",
        ],
        capture_output=True,
        text=True,
        cwd=REPO_ROOT,
        timeout=600,
    )
    output = f"{completed.stderr}\n{completed.stdout}"
    if completed.returncode != 0 and "NOSUCHFILE" in output:
        # The CLI eagerly loads the FULL standard kernel manifest; an
        # incompletely provisioned kernels dir is a tooling gap, not a
        # parity failure.
        pytest.skip(
            "CLI kernel set incomplete (run scripts/download_kernels.py); "
            "python-vs-CLI parity deferred"
        )
    assert completed.returncode == 0, f"CLI failed (exit {completed.returncode}):\n{output}"
    cli_result = json.loads(completed.stdout)

    # Integer-bit totals: EXACT (python ints on both sides).
    assert cli_result["summary"] == py_result["summary"]
    for cli_edge, py_edge in zip(cli_result["edges"], py_result["edges"]):
        assert cli_edge["transferred_bits_step"] == py_edge["transferred_bits_step"]
        assert cli_edge["total_transferred_bits"] == py_edge["total_transferred_bits"]
    assert cli_result["latency"] == py_result["latency"]
    assert cli_result["buffers"] == py_result["buffers"]

    # Float channels: BITWISE (== on JSON-parsed doubles — serde_json's
    # shortest-roundtrip formatting makes textual equality bit equality).
    assert cli_result["times_et_s"] == py_result["times_et_s"]
    for cli_edge, py_edge in zip(cli_result["edges"], py_result["edges"]):
        assert cli_edge["rate_bps"] == py_edge["rate_bps"]
        assert cli_edge["windows"] == py_edge["windows"]
    assert cli_result["power"] == py_result["power"]
    assert cli_result["schedule"] == py_result["schedule"]

    # The whole envelope, for good measure: one frozen serialization.
    assert cli_result == py_result
