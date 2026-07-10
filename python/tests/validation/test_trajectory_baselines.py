"""Manifest-driven trajectory baseline validation."""

from __future__ import annotations

import importlib.util
import json
import os
from pathlib import Path
from types import ModuleType

import numpy as np
import pytest

from leibniz.api.mission.scenario import Scenario
from leibniz.api.mission.simulation import IntegratorConfig, run_simulation
from leibniz.api.mission.spacecraft import Spacecraft, SpacecraftState
from leibniz.api.runtime.context import Context


pytestmark = pytest.mark.validation


ROOT = Path(__file__).resolve().parents[3]
BASELINES = ROOT / "validation" / "baselines"
MANIFEST = BASELINES / "trajectory_cases.json"
EGM2008_RELATIVE_PATH = Path(
    "gravity/EGM2008_Spherical_Harmonics/EGM2008_to2190_TideFree"
)


def _load_compare_tool() -> ModuleType:
    tool_path = ROOT / "validation" / "tools" / "compare_trajectories.py"
    spec = importlib.util.spec_from_file_location(
        "leibniz_validation_compare", tool_path
    )
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


COMPARE = _load_compare_tool()


def _load_cases() -> list[dict]:
    manifest = json.loads(MANIFEST.read_text(encoding="utf-8"))
    assert manifest["schema_version"] == 1
    cases = manifest.get("cases", [])
    ids = [case["id"] for case in cases]
    duplicates = sorted({case_id for case_id in ids if ids.count(case_id) > 1})
    assert not duplicates, f"duplicate trajectory baseline ids: {duplicates}"
    return cases


def _assert_even_grid(times: list[float]) -> None:
    if len(times) < 2:
        return
    expected = np.linspace(times[0], times[-1], len(times), dtype=np.float64)
    np.testing.assert_allclose(times, expected, rtol=0.0, atol=1.0e-9)


def _generate_leibniz_two_body(generator: dict) -> list[list[float]]:
    return _generate_leibniz_propagation(generator)


def _generate_leibniz_propagation(generator: dict) -> list[list[float]]:
    times = _times_from_generator(generator)
    _assert_even_grid(times)
    perturbations = generator.get("perturbations", [])
    uses_egm2008 = any(
        perturbation.get("kind") == "gravity" and perturbation.get("model") == "egm2008"
        for perturbation in perturbations
    )
    if uses_egm2008:
        data_root = Path(os.environ.setdefault("LEIBNIZ_DATA", str(ROOT / "data")))
        coefficient_path = data_root / EGM2008_RELATIVE_PATH
        if not coefficient_path.is_file():
            pytest.skip(
                f"EGM2008 coefficient prerequisite is not provisioned: {coefficient_path}"
            )
    central_body = generator["central_body"]
    integrator = generator.get("integrator", {})
    spacecraft = generator.get("spacecraft", {})
    dynamics = generator.get("dynamics", {"kind": "two_body"})
    requires_spice = dynamics["kind"] == "n_body" or any(
        perturbation.get("kind") in {"gravity", "drag", "srp"}
        for perturbation in perturbations
    )
    ctx = Context.spice() if requires_spice else Context.analytic()
    scenario = Scenario(epoch=times[0]).add_body(central_body, central=True)
    for body_name in generator.get("bodies", []):
        scenario.add_body(body_name)
    dynamics_kind = dynamics["kind"]
    if dynamics_kind == "two_body":
        scenario.set_two_body(body=central_body)
    elif dynamics_kind == "n_body":
        scenario.set_nbody()
    else:
        raise AssertionError(f"unknown dynamics kind: {dynamics_kind}")
    for perturbation in perturbations:
        kind = perturbation["kind"]
        body = perturbation.get("body", central_body)
        if kind == "gravity":
            scenario.add_gravity(
                body,
                degree=int(perturbation.get("degree", 2)),
                model=perturbation.get("model", "zonal"),
                order=perturbation.get("order"),
            )
        elif kind == "drag":
            scenario.add_drag(
                body, atmosphere=perturbation.get("atmosphere", "exponential")
            )
        elif kind == "srp":
            scenario.add_srp(body, eclipse=perturbation.get("eclipse", "conical"))
        else:
            raise AssertionError(f"unknown perturbation kind: {kind}")
    state_layout = generator.get("state_layout", "translational6")
    if state_layout == "translational6":
        state = SpacecraftState.translational(
            generator["initial_state"],
            frame=generator.get("frame", "J2000"),
            epoch=times[0],
        )
    elif state_layout == "translational_mass7":
        state = SpacecraftState.translational_mass(
            generator["initial_state"],
            frame=generator.get("frame", "J2000"),
            epoch=times[0],
        )
    else:
        raise AssertionError(f"unknown state_layout: {state_layout}")
    spacecraft_id = spacecraft.get("name", "validation-baseline")
    result = run_simulation(
        scenario,
        [
            (
                Spacecraft(
                    spacecraft_id,
                    mass_kg=spacecraft.get("mass_kg", 500.0),
                    area_m2=spacecraft.get("area_m2", 10.0),
                    cd=spacecraft.get("cd", 2.2),
                    cr=spacecraft.get("cr", 1.2),
                ),
                state,
            )
        ],
        time_span=(times[0], times[-1]),
        num_points=len(times),
        ctx=ctx,
        config=IntegratorConfig(
            method=integrator.get("method", "dop853"),
            rtol=integrator.get("rtol", 1.0e-12),
            atol=integrator.get("atol", 1.0e-12),
            max_step=integrator.get("max_step", 1.0e300),
        ),
    )[spacecraft_id]

    trajectory_times = np.asarray(result.trajectory.times, dtype=np.float64)
    trajectory_states = np.asarray(result.trajectory.states, dtype=np.float64)
    return [
        [float(time), *[float(value) for value in state_row[:6]]]
        for time, state_row in zip(trajectory_times, trajectory_states)
    ]


def _times_from_generator(generator: dict) -> list[float]:
    if "times_s" in generator:
        return [float(value) for value in generator["times_s"]]
    if "time_grid" in generator:
        grid = generator["time_grid"]
        return np.linspace(
            float(grid["start_s"]),
            float(grid["end_s"]),
            int(grid["count"]),
            dtype=np.float64,
        ).tolist()
    raise AssertionError("trajectory generator must define times_s or time_grid")


def _generate_actual(case: dict) -> list[list[float]]:
    generator = case["generator"]
    kind = generator["kind"]
    if kind == "leibniz_two_body":
        return _generate_leibniz_two_body(generator)
    if kind == "leibniz_propagation":
        return _generate_leibniz_propagation(generator)
    raise AssertionError(f"unknown trajectory baseline generator kind: {kind}")


@pytest.mark.parametrize("case", _load_cases(), ids=lambda case: case["id"])
def test_trajectory_baseline_case(case: dict):
    expected_path = BASELINES / case["expected"]
    expected = COMPARE.read_matrix(expected_path)
    actual = _generate_actual(case)
    max_time_abs, max_position_rss, max_velocity_rss = COMPARE.compare(actual, expected)
    tolerances = case["tolerances"]

    assert max_time_abs <= tolerances["time_abs_s"], (
        f"{case['id']} time drift exceeded tolerance: "
        f"{max_time_abs:.6e} > {tolerances['time_abs_s']:.6e}"
    )
    assert max_position_rss <= tolerances["position_rss_km"], (
        f"{case['id']} position RSS drift exceeded tolerance: "
        f"{max_position_rss:.6e} > {tolerances['position_rss_km']:.6e}"
    )
    assert max_velocity_rss <= tolerances["velocity_rss_km_s"], (
        f"{case['id']} velocity RSS drift exceeded tolerance: "
        f"{max_velocity_rss:.6e} > {tolerances['velocity_rss_km_s']:.6e}"
    )
