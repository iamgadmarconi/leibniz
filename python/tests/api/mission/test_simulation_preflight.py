"""Preflight guards for the public unified simulation surface."""

from types import SimpleNamespace

import pytest

import leibniz._native as _native
from leibniz.api.mission import simulation as simulation_api
from leibniz.api.mission.simulation import IntegratorConfig, Simulation, run_simulation

from tests.api.mission.test_simulation import (
    _ctx,
    _leo_scenario,
    _leo_spacecraft,
    _leo_state,
)


def test_num_points_limit_is_exported_from_native_core() -> None:
    assert _native.MAX_T_EVAL_POINTS == 250_000


def test_simulation_result_contract_has_no_run_local_cache_telemetry() -> None:
    removed = {"provider_cache_stats", "egm_cache_stats"}

    assert removed.isdisjoint(simulation_api._REQUIRED_SPACECRAFT_RESULT_KEYS)
    assert not hasattr(
        simulation_api.SpacecraftSimulationResult, "provider_cache_stats"
    )
    assert not hasattr(simulation_api.SpacecraftSimulationResult, "egm_cache_stats")


def test_python_has_no_duplicate_lane_output_descriptor_authority() -> None:
    assert not hasattr(simulation_api, "_component_output_work_descriptor")
    assert not hasattr(_native, "validate_simulation_lane_outputs")


def test_native_abi_handshake_is_explicit_and_complete() -> None:
    assert _native.LEIBNIZ_NATIVE_ABI_VERSION == 2
    assert {
        "simulation_run_v3",
        "spacecraft_transport_v1",
    }.issubset(_native.LEIBNIZ_NATIVE_CAPABILITIES)
    simulation_api._validate_native_contract(_native)


@pytest.mark.parametrize(
    "stale_module",
    [
        SimpleNamespace(),
        SimpleNamespace(
            LEIBNIZ_NATIVE_ABI_VERSION=0,
            LEIBNIZ_NATIVE_CAPABILITIES=_native.LEIBNIZ_NATIVE_CAPABILITIES,
        ),
        SimpleNamespace(
            LEIBNIZ_NATIVE_ABI_VERSION=2,
            LEIBNIZ_NATIVE_CAPABILITIES=[],
        ),
    ],
)
def test_stale_native_abi_fails_loud(stale_module) -> None:
    with pytest.raises(ImportError, match="incompatible Leibniz native extension"):
        simulation_api._validate_native_contract(stale_module)


def test_excessive_num_points_fails_before_grid_allocation(monkeypatch) -> None:
    def fail_if_called(*args, **kwargs):
        raise AssertionError("linspace must not run for an invalid point count")

    monkeypatch.setattr(simulation_api.np, "linspace", fail_if_called)

    with pytest.raises(ValueError, match="exceeds the supported limit"):
        simulation_api._build_native_options(
            (0.0, 60.0),
            _native.MAX_T_EVAL_POINTS + 1,
            config=IntegratorConfig(),
            diagnostics=None,
            event=None,
        )


def test_simulation_native_options_are_always_requested_grid() -> None:
    options = simulation_api._build_native_options(
        (0.0, 60.0),
        2,
        config=IntegratorConfig(),
        diagnostics=None,
        event=None,
    )
    assert options.output_sampling == "requested_grid"


def test_unified_simulation_remains_requested_grid_only() -> None:
    simulation = Simulation(_leo_scenario(), ctx=_ctx())
    simulation.add_spacecraft(_leo_spacecraft(), _leo_state())

    with pytest.raises(TypeError, match="output_sampling"):
        simulation.run(
            (0.0, 60.0), num_points=2, output_sampling="runtime_accepted_steps"
        )


@pytest.mark.parametrize("num_points", [True, 2.5, "2"])
def test_non_integer_num_points_fails_before_grid_allocation(
    monkeypatch,
    num_points,
) -> None:
    def fail_if_called(*args, **kwargs):
        raise AssertionError("linspace must not run for an invalid point count")

    monkeypatch.setattr(simulation_api.np, "linspace", fail_if_called)

    with pytest.raises(TypeError, match="num_points must be an integer"):
        simulation_api._build_native_options(
            (0.0, 60.0),
            num_points,
            config=IntegratorConfig(),
            diagnostics=None,
            event=None,
        )


@pytest.mark.parametrize(
    ("num_points", "error_type", "match"),
    [
        (_native.MAX_T_EVAL_POINTS + 1, ValueError, "exceeds the supported limit"),
        (True, TypeError, "num_points must be an integer"),
        (2.5, TypeError, "num_points must be an integer"),
    ],
)
def test_public_run_rejects_point_count_before_native_spacecraft_or_grid(
    monkeypatch,
    num_points,
    error_type,
    match,
) -> None:
    def fail_if_called(*args, **kwargs):
        raise AssertionError(
            "no native spacecraft or grid work may run before preflight"
        )

    monkeypatch.setattr(simulation_api, "_native_spacecraft_object", fail_if_called)
    monkeypatch.setattr(simulation_api.np, "linspace", fail_if_called)

    with pytest.raises(error_type, match=match):
        run_simulation(
            _leo_scenario(),
            [("sat", _leo_spacecraft("sat"), _leo_state())],
            (0.0, 60.0),
            num_points,
            ctx=_ctx(),
        )


def test_public_run_rejects_aggregate_work_before_native_spacecraft_or_grid(
    monkeypatch,
) -> None:
    observed: dict[str, tuple[int, ...]] = {}

    def reject_work(*shape: int) -> None:
        observed["shape"] = shape
        raise ValueError("synthetic aggregate simulation work rejection")

    def fail_if_called(*args, **kwargs):
        raise AssertionError(
            "native spacecraft and grid work must follow budget preflight"
        )

    monkeypatch.setattr(simulation_api._native, "validate_simulation_work", reject_work)
    monkeypatch.setattr(simulation_api, "_native_spacecraft_object", fail_if_called)
    monkeypatch.setattr(simulation_api.np, "linspace", fail_if_called)

    with pytest.raises(ValueError, match="aggregate simulation work"):
        run_simulation(
            _leo_scenario(),
            [("sat", _leo_spacecraft("sat"), _leo_state())],
            (0.0, 60.0),
            2,
            ctx=_ctx(),
        )

    assert observed["shape"] == (1, 1, 1, 2, 6)


@pytest.mark.parametrize(
    ("argument_name", "spacecraft_map"),
    [
        ("dynamics", {"ghost": "scenario"}),
        ("maneuver_plans", {"ghost": object()}),
        ("components", {"ghost": []}),
    ],
)
def test_every_spacecraft_map_rejects_unknown_ids(
    argument_name: str,
    spacecraft_map: dict[str, object],
) -> None:
    kwargs = {argument_name: spacecraft_map}

    with pytest.raises(
        ValueError,
        match=rf"{argument_name}= references unknown spacecraft id",
    ):
        run_simulation(
            _leo_scenario(),
            [("sat", _leo_spacecraft("sat"), _leo_state())],
            (0.0, 60.0),
            2,
            ctx=_ctx(),
            **kwargs,
        )
