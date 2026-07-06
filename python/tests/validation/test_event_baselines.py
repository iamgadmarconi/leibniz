"""Manifest-driven event timing and event-state validation."""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import pytest

from leibniz.api.mission.scenario import Scenario
from leibniz.api.mission.simulation import EventConfig, IntegratorConfig, run_simulation
from leibniz.api.mission.spacecraft import Spacecraft, SpacecraftState
from leibniz.api.runtime.context import Context


pytestmark = pytest.mark.validation


ROOT = Path(__file__).resolve().parents[3]
BASELINES = ROOT / "validation" / "baselines"
MANIFEST = BASELINES / "event_cases.json"


def _load_cases() -> list[dict]:
    manifest = json.loads(MANIFEST.read_text(encoding="utf-8"))
    assert manifest["schema_version"] == 1
    cases = manifest.get("cases", [])
    ids = [case["id"] for case in cases]
    duplicates = sorted({case_id for case_id in ids if ids.count(case_id) > 1})
    assert not duplicates, f"duplicate event baseline ids: {duplicates}"
    return cases


def _generate_leibniz_two_body_event(generator: dict) -> dict:
    time_span = generator["time_span"]
    start_s = float(time_span["start_s"])
    end_s = float(time_span["end_s"])
    num_points = int(time_span.get("num_points", 800))
    central_body = generator["central_body"]
    integrator = generator.get("integrator", {})
    spacecraft = generator.get("spacecraft", {})
    ctx = Context()
    scenario = (
        Scenario(epoch=start_s)
        .add_body(central_body, central=True)
        .set_two_body(body=central_body)
    )
    state = SpacecraftState.translational(
        generator["initial_state"],
        frame=generator.get("frame", "J2000"),
        epoch=start_s,
    )
    spacecraft_id = spacecraft.get("name", "validation-event")
    result = run_simulation(
        scenario,
        [
            (
                Spacecraft(
                    spacecraft_id,
                    mass_kg=spacecraft.get("mass_kg", 500.0),
                ),
                state,
            )
        ],
        time_span=(start_s, end_s),
        num_points=num_points,
        ctx=ctx,
        config=IntegratorConfig(
            method=integrator.get("method", "dop853"),
            rtol=integrator.get("rtol", 1.0e-12),
            atol=integrator.get("atol", 1.0e-12),
            max_step=integrator.get("max_step", 1.0e300),
        ),
        event=EventConfig(**generator["event"]),
    )[spacecraft_id]

    assert result.event is not None, "expected event detector to terminate propagation"
    event_state = np.asarray(result.event.state, dtype=np.float64)
    return {
        "time_s": float(result.event.time),
        "state": event_state[:6],
        "edge": result.event.edge,
    }


def _generate_actual(case: dict) -> dict:
    generator = case["generator"]
    kind = generator["kind"]
    if kind == "leibniz_two_body_event":
        return _generate_leibniz_two_body_event(generator)
    raise AssertionError(f"unknown event baseline generator kind: {kind}")


def _surface_residual(generator: dict, state: np.ndarray) -> float:
    event = generator["event"]
    if event["event_type"] == "plane_crossing":
        return float(state[int(event["event_component"])] - float(event["event_value"]))
    if event["event_type"] == "sphere_crossing":
        return float(np.linalg.norm(state[:3]) - float(event["event_value"]))
    raise AssertionError(f"unknown event_type: {event['event_type']}")


@pytest.mark.parametrize("case", _load_cases(), ids=lambda case: case["id"])
def test_event_baseline_case(case: dict):
    expected = json.loads((BASELINES / case["expected"]).read_text(encoding="utf-8"))
    actual = _generate_actual(case)

    expected_state = np.asarray(expected["state"], dtype=np.float64)
    actual_state = np.asarray(actual["state"], dtype=np.float64)
    max_time_abs = abs(actual["time_s"] - float(expected["time_s"]))
    position_rss = float(np.linalg.norm(actual_state[:3] - expected_state[:3]))
    velocity_rss = float(np.linalg.norm(actual_state[3:6] - expected_state[3:6]))
    surface_abs = abs(_surface_residual(case["generator"], actual_state))
    tolerances = case["tolerances"]

    assert actual["edge"] == expected["edge"]
    assert max_time_abs <= tolerances["time_abs_s"], (
        f"{case['id']} event time drift exceeded tolerance: "
        f"{max_time_abs:.6e} > {tolerances['time_abs_s']:.6e}"
    )
    assert position_rss <= tolerances["position_rss_km"], (
        f"{case['id']} event position RSS drift exceeded tolerance: "
        f"{position_rss:.6e} > {tolerances['position_rss_km']:.6e}"
    )
    assert velocity_rss <= tolerances["velocity_rss_km_s"], (
        f"{case['id']} event velocity RSS drift exceeded tolerance: "
        f"{velocity_rss:.6e} > {tolerances['velocity_rss_km_s']:.6e}"
    )
    assert surface_abs <= tolerances["surface_abs_km"], (
        f"{case['id']} event surface residual exceeded tolerance: "
        f"{surface_abs:.6e} > {tolerances['surface_abs_km']:.6e}"
    )
