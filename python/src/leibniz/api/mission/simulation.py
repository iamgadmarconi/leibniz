from __future__ import annotations

import json
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from operator import index
from typing import Iterator, Optional

import numpy as np
import leibniz._native as _native
from leibniz._native import (
    DiagnosticsConfig as NativeDiagnosticsConfig,
    Integrator as NativeIntegrator,
    PyPropagationOptions,
)

from ...core.errors import NativeError
from ..runtime.context import Context
from .planner import Planner
from .scenario import Scenario
from .spacecraft import Spacecraft, SpacecraftState


_NATIVE_ABI_VERSION = 2
_REQUIRED_NATIVE_CAPABILITIES = frozenset(
    {
        "simulation_run_v3",
        "spacecraft_transport_v1",
        "rigid_body_torque_diagnostics_v1",
        "simulation_budget_v1",
    }
)
_REQUIRED_NATIVE_SYMBOLS = (
    "MAX_INTEGRATOR_STEPS",
    "MAX_DIAGNOSTIC_POINTS",
    "MAX_T_EVAL_POINTS",
    "SimulationComponent",
    "SimulationBudget",
    "SimulationSpacecraft",
    "SimulationRun",
    "SpacecraftSimulationResult",
    "validate_simulation_work",
    "run_simulation",
)


def _validate_native_contract(native_module: object) -> None:
    """Fail closed when Python and the loaded native extension do not match."""
    try:
        abi_version = native_module.LEIBNIZ_NATIVE_ABI_VERSION
        capabilities = frozenset(native_module.LEIBNIZ_NATIVE_CAPABILITIES)
    except (AttributeError, TypeError) as exc:
        raise ImportError(
            "incompatible Leibniz native extension: missing the versioned ABI "
            "handshake; rebuild/install the extension for this Python package"
        ) from exc

    if abi_version != _NATIVE_ABI_VERSION:
        raise ImportError(
            "incompatible Leibniz native extension ABI: "
            f"Python requires {_NATIVE_ABI_VERSION}, loaded {abi_version!r}; "
            "rebuild/install the extension"
        )
    missing_capabilities = _REQUIRED_NATIVE_CAPABILITIES.difference(capabilities)
    if missing_capabilities:
        missing = ", ".join(sorted(missing_capabilities))
        raise ImportError(
            "incompatible Leibniz native extension: missing required "
            f"capabilities {missing}; rebuild/install the extension"
        )
    missing_symbols = [
        name for name in _REQUIRED_NATIVE_SYMBOLS if not hasattr(native_module, name)
    ]
    if missing_symbols:
        raise ImportError(
            "incompatible Leibniz native extension: missing required symbols "
            f"{', '.join(missing_symbols)}; rebuild/install the extension"
        )


_validate_native_contract(_native)

NativeSimulationBudget = _native.SimulationBudget
_MAX_DIAGNOSTIC_POINTS = _native.MAX_DIAGNOSTIC_POINTS
_MAX_T_EVAL_POINTS = _native.MAX_T_EVAL_POINTS
_DEFAULT_NATIVE_SIMULATION_BUDGET = NativeSimulationBudget()

# Sentinel distinguishing "argument not supplied" from explicit ``None``.
# Omission selects scenario dynamics; explicit ``None`` is invalid because
# every spacecraft lane has one required truth-dynamics specification.
_UNSET = object()

_REQUIRED_SIMULATION_RUN_KEYS = frozenset(
    {
        "ok",
        "operation",
        "schema_version",
        "spacecraft_count",
        "time_grid_s",
        "spacecraft",
    }
)
_REQUIRED_SPACECRAFT_RESULT_KEYS = frozenset(
    {
        "id",
        "valid_until_s",
        "trajectory",
        "event",
        "maneuver_report",
        "accel_diagnostics",
        "torque_diagnostics",
        "components",
        "state_records",
        "object_state_samples",
        "object_state_layout",
    }
)


def _require_mapping_keys(
    value: Mapping[str, object],
    required: frozenset[str],
    label: str,
) -> None:
    missing = required.difference(value)
    if missing:
        raise NativeError(
            "native simulation ABI contract violation: "
            f"{label} is missing mandatory fields {', '.join(sorted(missing))}"
        )


@dataclass
class IntegratorConfig:
    method: str = "dop853"
    rtol: float = 1e-12
    atol: float = 1e-12
    max_step: float = 1e300
    min_step: float = 1e-15
    max_steps: int = 10_000_000
    order: int = 4

    def __post_init__(self) -> None:
        self.to_native()

    def to_native(self, *, max_steps: int | None = None) -> NativeIntegrator:
        native_max_steps = self.max_steps if max_steps is None else max_steps
        return NativeIntegrator(
            method=self.method,
            rtol=self.rtol,
            atol=self.atol,
            max_step=self.max_step,
            min_step=self.min_step,
            max_steps=native_max_steps,
            order=self.order,
        )


@dataclass
class SimulationBudget:
    """Finite per-run limits shared by Python preflight and core execution."""

    max_aggregate_work: int = _DEFAULT_NATIVE_SIMULATION_BUDGET.max_aggregate_work
    max_retained_output_bytes: int = (
        _DEFAULT_NATIVE_SIMULATION_BUDGET.max_retained_output_bytes
    )
    max_maneuver_work: int = _DEFAULT_NATIVE_SIMULATION_BUDGET.max_maneuver_work

    def __post_init__(self) -> None:
        self.to_native()

    def to_native(self) -> NativeSimulationBudget:
        return NativeSimulationBudget(
            max_aggregate_work=self.max_aggregate_work,
            max_retained_output_bytes=self.max_retained_output_bytes,
            max_maneuver_work=self.max_maneuver_work,
        )


def _validate_diagnostic_max_points(max_points: int) -> None:
    if max_points < 1:
        raise ValueError(f"max_points must be >= 1, got {max_points}")
    if max_points > _MAX_DIAGNOSTIC_POINTS:
        raise ValueError(
            f"max_points {max_points} exceeds native buffer limit of {_MAX_DIAGNOSTIC_POINTS}"
        )


@dataclass
class PropagationDiagnosticsConfig:
    """Independent acceleration and rigid-body torque diagnostic requests."""

    return_accel_diagnostics: bool = False
    return_torque_diagnostics: bool = False
    max_points: int = 4000

    def __post_init__(self) -> None:
        _validate_diagnostic_max_points(self.max_points)

    def to_native(self) -> NativeDiagnosticsConfig:
        return NativeDiagnosticsConfig(
            enabled=self.return_accel_diagnostics,
            max_points=self.max_points,
            return_torque_diagnostics=self.return_torque_diagnostics,
        )


@dataclass
class EventConfig:
    """Configuration for native propagation event detection."""

    event_type: str
    event_component: int = 0
    event_value: float = 0.0
    direction: int = 0
    terminal: bool = True
    xtol: float = 1e-12
    gtol: float = 1e-12

    def __post_init__(self) -> None:
        event_type = self.event_type.strip().lower()
        if event_type not in {"plane_crossing", "sphere_crossing"}:
            raise ValueError(
                "event_type must be 'plane_crossing' or 'sphere_crossing', "
                f"got {self.event_type!r}"
            )
        if self.event_component < 0:
            raise ValueError(
                f"event_component must be >= 0, got {self.event_component}"
            )
        if not np.isfinite(self.event_value):
            raise ValueError(f"event_value must be finite, got {self.event_value}")
        if self.direction not in (-1, 0, 1):
            raise ValueError(f"direction must be -1, 0, or 1, got {self.direction}")
        if not np.isfinite(self.xtol) or self.xtol <= 0:
            raise ValueError(f"xtol must be finite and positive, got {self.xtol}")
        if not np.isfinite(self.gtol) or self.gtol <= 0:
            raise ValueError(f"gtol must be finite and positive, got {self.gtol}")
        self.event_type = event_type

    def to_native_kwargs(self) -> dict[str, object]:
        return {
            "event_type": self.event_type,
            "event_component": self.event_component,
            "event_value": self.event_value,
            "direction": self.direction,
            "terminal": self.terminal,
            "xtol": self.xtol,
            "gtol": self.gtol,
        }


class SpacecraftSimulationResult:
    """Per-spacecraft mixed simulation outputs."""

    def __init__(self, native_result: object) -> None:
        self._native_result = native_result

    @property
    def id(self) -> str:
        return self._native_result.id

    @property
    def valid_until_s(self) -> float | None:
        """Inclusive simulation-relative time through which this lane's
        physical state is valid.

        This can be earlier than the run's shared schedule end when a
        terminal event stops only this spacecraft lane.
        """
        return self._native_result.valid_until_s

    @property
    def trajectory(self):
        """Propagated trajectory for this spacecraft lane."""
        return self._native_result.trajectory

    @property
    def event(self):
        return self._native_result.event

    @property
    def maneuver_report(self):
        return self._native_result.maneuver_report

    @property
    def accel_diagnostics(self):
        return self._native_result.accel_diagnostics

    @property
    def torque_diagnostics(self):
        """Body-frame rigid-body torque terms, when explicitly requested."""
        return self._native_result.torque_diagnostics

    @property
    def components(self) -> dict[str, object]:
        return dict(self._native_result.components)

    def component(self, component_id: str) -> object | None:
        return self._native_result.component(component_id)

    def components_by_kind(self, kind: str) -> list[object]:
        return list(self._native_result.components_by_kind(kind))

    @property
    def state_records(self) -> list[object]:
        return list(self._native_result.state_records)

    # ── K6 kernel trace surface (authoritative absolute state) ──────────────
    # The SimulationRun trace is the ONLY consumer surface for authoritative
    # absolute state; component payloads carry FSW-derived telemetry only.

    @property
    def object_state_samples(self) -> list[object]:
        """Typed kernel object-state samples. The typed ``state_vector``
        accessor remains available; serialized samples store that value only
        once under ``state.state_vector``."""
        return list(self._native_result.object_state_samples)

    @property
    def object_state_times_s(self):
        """Lane-valid times of the object-state trace (numpy ``(N,)``).

        Samples follow the shared grid until normal completion. An early-ended
        lane's final entry is the exact refined terminal-event epoch. Convert
        these simulation-relative seconds to absolute epochs via the
        trajectory metadata epoch (``trajectory.epoch_et``)."""
        return self._native_result.object_state_times_s

    @property
    def object_state_array(self):
        """Row-major flat object-state matrix (numpy ``(N, dim)``)."""
        return self._native_result.object_state_array

    @property
    def object_state_layout(self):
        """Layout descriptor dict naming the frozen block offsets of the
        flat state vector, or ``None`` only for an empty canonical trace."""
        return self._native_result.object_state_layout

    def to_dict(self) -> dict:
        data = dict(self._native_result.to_dict())
        _require_mapping_keys(
            data, _REQUIRED_SPACECRAFT_RESULT_KEYS, "spacecraft result"
        )
        return data

    def __repr__(self) -> str:
        return repr(self._native_result)


class SimulationRun(Mapping[str, SpacecraftSimulationResult]):
    """Unified simulation result keyed by spacecraft id."""

    def __init__(self, native_run: object) -> None:
        self._native_run = native_run
        self._spacecraft = {
            item.id: SpacecraftSimulationResult(item) for item in native_run.spacecraft
        }

    @property
    def schema_version(self) -> str:
        """Version of the complete serialized Simulation Run contract."""
        return str(self._native_run.schema_version)

    @property
    def time_grid_s(self) -> list[float]:
        """Canonical shared run schedule in simulation-relative seconds."""
        return list(self._native_run.time_grid_s)

    @property
    def spacecraft(self) -> dict[str, SpacecraftSimulationResult]:
        return dict(self._spacecraft)

    @property
    def spacecraft_ids(self) -> list[str]:
        return list(self._spacecraft.keys())

    def by_spacecraft(self, spacecraft_id: str) -> SpacecraftSimulationResult:
        try:
            return self._spacecraft[spacecraft_id]
        except KeyError as exc:
            raise KeyError(
                f"spacecraft '{spacecraft_id}' not in simulation run"
            ) from exc

    def to_dict(self) -> dict:
        data = dict(self._native_run.to_dict())
        _require_mapping_keys(data, _REQUIRED_SIMULATION_RUN_KEYS, "simulation run")
        spacecraft = data["spacecraft"]
        if not isinstance(spacecraft, list):
            raise NativeError(
                "native simulation ABI contract violation: simulation run field "
                "'spacecraft' must be a list"
            )
        for item in spacecraft:
            if not isinstance(item, Mapping):
                raise NativeError(
                    "native simulation ABI contract violation: every spacecraft "
                    "result must be a mapping"
                )
            _require_mapping_keys(
                item,
                _REQUIRED_SPACECRAFT_RESULT_KEYS,
                "spacecraft result",
            )
        return data

    def to_json(self) -> str:
        """Compact canonical JSON, byte-identical to CLI JSON for the same run."""
        return str(self._native_run.to_json())

    def __getitem__(self, spacecraft_id: str) -> SpacecraftSimulationResult:
        return self._spacecraft[spacecraft_id]

    def __iter__(self) -> Iterator[str]:
        return iter(self._spacecraft)

    def __len__(self) -> int:
        return len(self._spacecraft)

    def __repr__(self) -> str:
        return repr(self._native_run)


def _validate_num_points(num_points: int) -> int:
    if isinstance(num_points, bool):
        raise TypeError("num_points must be an integer, not bool")
    try:
        validated_num_points = index(num_points)
    except TypeError as exc:
        raise TypeError("num_points must be an integer") from exc
    if validated_num_points < 2:
        raise ValueError(f"num_points must be at least 2, got {validated_num_points}")
    if validated_num_points > _MAX_T_EVAL_POINTS:
        raise ValueError(
            f"num_points {validated_num_points} exceeds the supported limit "
            f"of {_MAX_T_EVAL_POINTS}"
        )
    return validated_num_points


def _build_native_options(
    time_span: tuple[float, float],
    num_points: int,
    *,
    config: IntegratorConfig,
    diagnostics: PropagationDiagnosticsConfig | None,
    event: EventConfig | None,
) -> PyPropagationOptions:
    validated_num_points = _validate_num_points(num_points)

    native_diag = None if diagnostics is None else diagnostics.to_native()
    event_kwargs = {} if event is None else event.to_native_kwargs()
    t_eval = np.linspace(
        time_span[0],
        time_span[1],
        validated_num_points,
        dtype=np.float64,
    ).tolist()
    return PyPropagationOptions(
        t_eval=t_eval,
        integrator=config.to_native(),
        diagnostics=native_diag,
        output_sampling="requested_grid",
        **event_kwargs,
    )


def _invoke_native_simulation(
    scenario: object,
    spacecraft: list[object],
    options: PyPropagationOptions,
    context: object,
    max_threads: int | None,
    budget: NativeSimulationBudget,
) -> object:
    """The single public-error adapter around the exact native call boundary."""
    try:
        return _native.run_simulation(
            scenario,
            spacecraft,
            options,
            context,
            max_threads,
            budget,
        )
    except NativeError:
        raise
    except Exception as exc:
        raise NativeError(f"native simulation failed: {exc}") from exc


def _validate_spacecraft_map_ids(
    available_ids: Sequence[str],
    **spacecraft_maps: Mapping[str, object],
) -> None:
    available = set(available_ids)
    for argument_name, spacecraft_map in spacecraft_maps.items():
        unknown_ids = set(spacecraft_map).difference(available)
        if not unknown_ids:
            continue
        unknown = ", ".join(repr(key) for key in sorted(unknown_ids, key=repr))
        known = ", ".join(repr(key) for key in available_ids)
        raise ValueError(
            f"{argument_name}= references unknown spacecraft id(s) {unknown}; "
            f"available ids: {known}"
        )


def _normalize_spacecraft_inputs(
    spacecraft: Sequence[
        tuple[str, Spacecraft, SpacecraftState] | tuple[Spacecraft, SpacecraftState]
    ],
) -> list[tuple[str, Spacecraft, SpacecraftState]]:
    normalized: list[tuple[str, Spacecraft, SpacecraftState]] = []
    for item in spacecraft:
        if len(item) == 2:
            sc, state = item
            spacecraft_id = sc.name
        elif len(item) == 3:
            spacecraft_id, sc, state = item
        else:
            raise ValueError(
                "spacecraft entries must be (Spacecraft, SpacecraftState) "
                "or (id, Spacecraft, SpacecraftState)"
            )
        normalized.append((str(spacecraft_id), sc, state))
    return normalized


def _native_maneuver_plan(value: object | None) -> object | None:
    if value is None:
        return None
    if isinstance(value, Planner):
        return value.maneuver_plan.native
    native = getattr(value, "native", None)
    return native if native is not None else value


def _optional_mapping(
    value: object | None,
    *,
    label: str,
) -> Mapping[str, object]:
    if value is None:
        return {}
    if not isinstance(value, Mapping):
        raise TypeError(f"{label} must be a mapping or None")
    return value


def _optional_sequence(
    value: object | None,
    *,
    label: str,
) -> Sequence[object]:
    if value is None:
        return ()
    if isinstance(value, (str, bytes, bytearray)) or not isinstance(value, Sequence):
        raise TypeError(f"{label} must be a sequence or None")
    return value


def _optional_integrator_config(
    value: object | None,
) -> IntegratorConfig:
    if value is None:
        return IntegratorConfig()
    if not isinstance(value, IntegratorConfig):
        raise TypeError("config must be an IntegratorConfig or None")
    return value


def _optional_diagnostics_config(
    value: object | None,
) -> PropagationDiagnosticsConfig | None:
    if value is not None and not isinstance(value, PropagationDiagnosticsConfig):
        raise TypeError("diagnostics must be a PropagationDiagnosticsConfig or None")
    return value


def _optional_simulation_budget(value: object | None) -> SimulationBudget:
    if value is None:
        return SimulationBudget()
    if not isinstance(value, SimulationBudget):
        raise TypeError("budget must be a SimulationBudget or None")
    return value


def _simulation_spec_json(
    value: object | None,
    *,
    label: str,
    spec_kwargs: Mapping[str, object] | None = None,
) -> str | None:
    if value is None:
        return None
    if isinstance(value, str):
        return value
    if isinstance(value, Mapping):
        return json.dumps(value)
    to_component_spec_dict = getattr(value, "to_component_spec_dict", None)
    if callable(to_component_spec_dict):
        kwargs = dict(_optional_mapping(spec_kwargs, label=f"{label} spec_kwargs"))
        return json.dumps(to_component_spec_dict(**kwargs))
    to_spec_dict = getattr(value, "to_spec_dict", None)
    if callable(to_spec_dict):
        kwargs = dict(_optional_mapping(spec_kwargs, label=f"{label} spec_kwargs"))
        return json.dumps(to_spec_dict(**kwargs))
    raise TypeError(
        f"{label} must be a JSON string, mapping, or object with to_spec_dict()"
    )


def _native_simulation_component(
    component: Mapping[str, object],
    *,
    time_span: tuple[float, float],
    spacecraft_id: str,
) -> object:
    component_type = str(component.get("type", "")).strip().lower()
    if not component_type:
        raise ValueError("simulation component requires a non-empty 'type'")
    if component_type not in {"adcs", "rpo"}:
        raise ValueError(
            f"unknown simulation component type {component_type!r}; expected "
            "'adcs' or 'rpo' (trajectory truth belongs in dynamics=)"
        )
    if "maneuver_plan" in component:
        raise ValueError(
            "simulation component maneuver_plan is no longer supported; "
            "trajectory commands belong in the spacecraft dynamics block"
        )
    component_id = component.get("id")
    spec = component.get("spec")
    spec_kwargs = {"time_span": time_span}
    extra_kwargs = component.get("spec_kwargs")
    spec_kwargs.update(
        _optional_mapping(
            extra_kwargs,
            label=f"{component_type} component spec_kwargs",
        )
    )
    spec_json = _simulation_spec_json(
        spec,
        label=f"{component_type} component for {spacecraft_id}",
        spec_kwargs=spec_kwargs,
    )
    return _native.SimulationComponent(
        component_type,
        None if component_id is None else str(component_id),
        spec_json,
    )


def _freeze_simulation_component_spec(
    component: Mapping[str, object],
    *,
    time_span: tuple[float, float],
    spacecraft_id: str,
) -> Mapping[str, object]:
    """Lower a custom component spec exactly once for preflight and runtime."""
    component_type = str(component.get("type", "")).strip().lower()
    spec_kwargs = {"time_span": time_span}
    spec_kwargs.update(
        _optional_mapping(
            component.get("spec_kwargs"),
            label=f"{component_type or 'simulation'} component spec_kwargs",
        )
    )
    spec_json = _simulation_spec_json(
        component.get("spec"),
        label=f"{component_type or 'simulation'} component for {spacecraft_id}",
        spec_kwargs=spec_kwargs,
    )
    frozen = dict(component)
    frozen["spec"] = spec_json
    frozen.pop("spec_kwargs", None)
    return frozen


def _declared_component_tick_count(component: Mapping[str, object]) -> int | None:
    """Read the frozen built-in ``run.tick_count`` without materializing native DTOs.

    Malformed or incomplete component JSON remains the native component
    constructor's validation responsibility. A valid declared clock is used
    only to make the allocation-free aggregate preflight match the final core
    simulation shape.
    """
    spec_json = component.get("spec")
    if not isinstance(spec_json, str):
        return None
    try:
        spec = json.loads(spec_json)
    except (TypeError, ValueError):
        return None
    if not isinstance(spec, Mapping):
        return None
    run = spec.get("run")
    if not isinstance(run, Mapping):
        return None
    tick_count = run.get("tick_count")
    if isinstance(tick_count, bool):
        return None
    try:
        count = index(tick_count)
    except TypeError:
        return None
    return count if count > 0 else None


def _execution_tick_count(
    components_by_spacecraft: Mapping[str, Sequence[Mapping[str, object]]],
    output_tick_count: int,
) -> int:
    component_ticks = [
        tick_count
        for components in components_by_spacecraft.values()
        for component in components
        if (tick_count := _declared_component_tick_count(component)) is not None
    ]
    return max(component_ticks) if component_ticks else output_tick_count


def _normalize_component_inputs(
    components: Sequence[object] | None,
) -> list[Mapping[str, object]]:
    normalized: list[Mapping[str, object]] = []
    for component in _optional_sequence(components, label="components"):
        if not isinstance(component, Mapping):
            raise TypeError("simulation components must be mapping objects")
        normalized.append(component)
    return normalized


def _block_is_scenario(block: Mapping[str, object]) -> bool:
    model = block.get("model")
    if isinstance(model, Mapping):
        return str(model.get("type", "")).strip().lower() == "scenario"
    return False


def _normalize_dynamics_block(mapping: Mapping[str, object]) -> dict[str, object]:
    """Normalize a dynamics mapping into the frozen ``{"model": {...}, ...}`` block.

    Accepts either the full frozen block (already carrying a ``"model"`` key) or
    the ergonomic shorthand (``{"type": "two_body", "mu_km3_s2": ...}`` etc. with
    optional top-level ``"torques"`` / ``"truth_magnetic_field"`` / ``"maneuvers"``).
    """
    if "model" in mapping:
        block = dict(mapping)
        model = block.get("model")
        if not isinstance(model, Mapping) or not str(model.get("type", "")).strip():
            raise ValueError(
                "dynamics block 'model' must be a mapping carrying a non-empty 'type'"
            )
        return block
    model_type = mapping.get("type")
    if model_type is None:
        raise ValueError(
            "dynamics mapping must carry either a 'model' block or a shorthand 'type' "
            "(one of 'scenario', 'two_body', 'reference_orbit')"
        )
    lifted = ("torques", "truth_magnetic_field", "maneuvers")
    model = {key: value for key, value in mapping.items() if key not in lifted}
    block: dict[str, object] = {"model": model}
    for key in lifted:
        if key in mapping:
            block[key] = mapping[key]
    return block


def _normalize_dynamics(value: object) -> dict[str, object]:
    """Normalize a user dynamics value into the required frozen block."""
    if value is None:
        raise ValueError(
            "dynamics cannot be None; omit it for scenario dynamics or provide "
            "a scenario/two_body/reference_orbit dynamics value"
        )
    if isinstance(value, str):
        text = value.strip().lower()
        if text != "scenario":
            raise ValueError(
                f"unknown dynamics preset {value!r}; the only accepted string preset "
                "is 'scenario' (use a mapping for two_body/reference_orbit dynamics)"
            )
        return {"model": {"type": "scenario"}}
    to_spec_dict = getattr(value, "to_spec_dict", None)
    if callable(to_spec_dict):
        value = to_spec_dict()
    if isinstance(value, Mapping):
        return _normalize_dynamics_block(value)
    raise TypeError(
        "dynamics must be the string 'scenario', a mapping, or an object "
        "with to_spec_dict()"
    )


def _resolve_dynamics_choice(*, dynamics: object = _UNSET) -> dict[str, object]:
    """Resolve ``dynamics=``; omission selects required scenario dynamics."""
    if dynamics is _UNSET:
        return {"model": {"type": "scenario"}}
    return _normalize_dynamics(dynamics)


def _native_spacecraft_object(
    *,
    spacecraft_id: str,
    spacecraft: Spacecraft,
    state: SpacecraftState,
    time_span: tuple[float, float],
    maneuver_plan: object | None,
    components: Sequence[object] | None,
    dynamics: Mapping[str, object],
) -> object:
    """Build a native object with one required dynamics block."""
    if maneuver_plan is not None and not _block_is_scenario(dynamics):
        raise ValueError(
            f"spacecraft '{spacecraft_id}' has a maneuver plan but its dynamics "
            "model is not scenario-derived; only scenario dynamics execute a "
            "maneuver plan"
        )
    native_components = [
        _native_simulation_component(
            component,
            time_span=time_span,
            spacecraft_id=spacecraft_id,
        )
        for component in _normalize_component_inputs(components)
    ]
    return _native.SimulationSpacecraft(
        spacecraft_id,
        spacecraft.to_native_spec(),
        state.to_native_state(),
        native_components,
        json.dumps(dynamics),
        _native_maneuver_plan(maneuver_plan),
    )


def run_simulation(
    scenario: Scenario,
    spacecraft: Sequence[
        tuple[str, Spacecraft, SpacecraftState] | tuple[Spacecraft, SpacecraftState]
    ],
    time_span: tuple[float, float],
    num_points: int = 1000,
    *,
    ctx: Context,
    config: IntegratorConfig | None = None,
    diagnostics: PropagationDiagnosticsConfig | None = None,
    event: EventConfig | None = None,
    maneuver_plans: Mapping[str, object] | None = None,
    components: Mapping[str, Sequence[object]] | None = None,
    dynamics: Mapping[str, object] | None = None,
    max_threads: int | None = None,
    budget: SimulationBudget | None = None,
) -> SimulationRun:
    """Run the unified spacecraft-centric simulation API.

    ``dynamics`` is the required lane-truth surface, keyed by spacecraft id:
    ``"scenario"`` (the default for spacecraft without an entry), or a mapping
    (``{"type": "two_body", "mu_km3_s2": ...}`` shorthand or a full
    ``{"model": {...}}`` block). The deprecated boolean lane flag was deleted
    at K8.
    """
    # Resource bounds are the first public-path gate: no spacecraft adapter,
    # native constructor, NumPy allocation, or list materialization may run for
    # a point count the core would reject.
    validated_num_points = _validate_num_points(num_points)
    normalized = _normalize_spacecraft_inputs(spacecraft)
    maneuver_plans = _optional_mapping(maneuver_plans, label="maneuver_plans")
    components = _optional_mapping(components, label="components")
    dynamics = _optional_mapping(dynamics, label="dynamics")
    native_config = _optional_integrator_config(config)
    native_diagnostics = _optional_diagnostics_config(diagnostics)
    native_budget = _optional_simulation_budget(budget).to_native()
    available_ids = [spacecraft_id for spacecraft_id, _, _ in normalized]
    _validate_spacecraft_map_ids(
        available_ids,
        dynamics=dynamics,
        maneuver_plans=maneuver_plans,
        components=components,
    )
    normalized_components = {
        spacecraft_id: [
            _freeze_simulation_component_spec(
                component,
                time_span=time_span,
                spacecraft_id=spacecraft_id,
            )
            for component in _normalize_component_inputs(components.get(spacecraft_id))
        ]
        for spacecraft_id in available_ids
    }
    normalized_dynamics = {
        spacecraft_id: _resolve_dynamics_choice(
            dynamics=dynamics.get(spacecraft_id, _UNSET)
        )
        for spacecraft_id in available_ids
    }
    component_count = len(normalized) + sum(
        len(lane_components) for lane_components in normalized_components.values()
    )
    state_scalars_per_sample = sum(
        len(state.state_vector) for _, _, state in normalized
    )
    execution_tick_count = _execution_tick_count(
        normalized_components,
        validated_num_points - 1,
    )
    # This native function is allocation-free. Keep it before native object
    # construction and NumPy grid generation so aggregate lane/component/tick
    # and retained-output work cannot be amplified in an adapter first.
    _native.validate_simulation_work(
        len(normalized),
        component_count,
        execution_tick_count,
        validated_num_points,
        state_scalars_per_sample,
        native_budget,
    )
    objects = [
        _native_spacecraft_object(
            spacecraft_id=spacecraft_id,
            spacecraft=sc,
            state=state,
            time_span=time_span,
            maneuver_plan=maneuver_plans.get(spacecraft_id),
            components=normalized_components[spacecraft_id],
            dynamics=normalized_dynamics[spacecraft_id],
        )
        for spacecraft_id, sc, state in normalized
    ]
    options = _build_native_options(
        time_span,
        validated_num_points,
        config=native_config,
        diagnostics=native_diagnostics,
        event=event,
    )
    native_run = _invoke_native_simulation(
        scenario.to_native_spec(),
        objects,
        options,
        ctx.native,
        max_threads,
        native_budget,
    )
    return SimulationRun(native_run)


class Simulation:
    """Top-level simulation orchestrator.

    Composes a Scenario and one or more Spacecraft objects, then returns a
    unified per-spacecraft result. Every spacecraft has one propagation lane
    and carries a trajectory plus any requested maneuver, ADCS, or
    RPO/guidance outputs.

    Usage::

        scenario = (
            Scenario(epoch=0.0)
            .add_body("earth")
            .set_two_body(body="earth")
        )

        simulation = Simulation(scenario, ctx=Context())
        simulation.add_spacecraft(Spacecraft("sat-1"), state)
        run = simulation.run(time_span=(0, 86400))

        trajectory = run["sat-1"].trajectory
    """

    def __init__(
        self,
        scenario: Scenario,
        *,
        ctx: Context,
        config: Optional[IntegratorConfig] = None,
        diagnostics: Optional[PropagationDiagnosticsConfig] = None,
        budget: Optional[SimulationBudget] = None,
    ) -> None:
        self._scenario = scenario.with_context(ctx)
        self._ctx = ctx
        self._config = _optional_integrator_config(config)
        self._diagnostics = _optional_diagnostics_config(diagnostics)
        self._budget = _optional_simulation_budget(budget)
        self._spacecraft: dict[str, Spacecraft] = {}
        self._states: dict[str, SpacecraftState] = {}
        self._planners: dict[str, Planner] = {}
        self._components: dict[str, list[Mapping[str, object]]] = {}
        # Per-spacecraft required lane-truth choice: scenario dynamics or a
        # normalized frozen dynamics block.
        self._dynamics: dict[str, object] = {}

    @property
    def scenario(self) -> Scenario:
        return self._scenario

    @property
    def config(self) -> IntegratorConfig:
        return self._config

    @property
    def diagnostics_config(
        self,
    ) -> PropagationDiagnosticsConfig | None:
        return self._diagnostics

    @property
    def spacecraft(self) -> dict[str, Spacecraft]:
        return dict(self._spacecraft)

    @property
    def planners(self) -> dict[str, Planner]:
        return dict(self._planners)

    def add_spacecraft(
        self,
        sc: Spacecraft,
        state: SpacecraftState,
        planner: Optional[Planner] = None,
        *,
        components: Sequence[Mapping[str, object]] | None = None,
        dynamics: object = _UNSET,
    ) -> "Simulation":
        """Add a spacecraft object to the run.

        ``dynamics`` selects this lane's required truth dynamics:

        * ``"scenario"`` (the default) -- scenario-derived auto trajectory.
        * a mapping -- explicit lane dynamics, either the ergonomic shorthand
          (``{"type": "two_body", "mu_km3_s2": ...}``,
          ``{"type": "reference_orbit", "orbit": {...}}``, ``{"type": "scenario"}``
          with optional top-level ``"torques"`` / ``"truth_magnetic_field"``) or
          a full frozen ``{"model": {...}, ...}`` block. Objects exposing
          ``to_spec_dict()`` are also accepted.
        """
        if sc.name in self._spacecraft:
            raise ValueError(f"Spacecraft '{sc.name}' already in simulation.")
        choice = _resolve_dynamics_choice(dynamics=dynamics)
        self._spacecraft[sc.name] = sc
        self._states[sc.name] = state
        if planner is not None:
            self._planners[sc.name] = planner
        self._components[sc.name] = list(
            _optional_sequence(components, label="components")
        )
        self._dynamics[sc.name] = choice
        return self

    def add_spacecraft_many(
        self,
        spacecraft: list[tuple[Spacecraft, SpacecraftState]],
    ) -> "Simulation":
        for sc, state in spacecraft:
            self.add_spacecraft(sc, state)
        return self

    def set_planner(self, spacecraft_name: str, planner: Planner) -> "Simulation":
        if spacecraft_name not in self._spacecraft:
            raise ValueError(f"Spacecraft '{spacecraft_name}' not in simulation.")
        self._planners[spacecraft_name] = planner
        return self

    def add_component(
        self,
        spacecraft_name: str,
        component_type: str,
        spec: object,
        *,
        component_id: str | None = None,
        spec_kwargs: Mapping[str, object] | None = None,
    ) -> "Simulation":
        if spacecraft_name not in self._spacecraft:
            raise ValueError(f"Spacecraft '{spacecraft_name}' not in simulation.")
        normalized_type = component_type.strip().lower()
        if normalized_type not in {"adcs", "rpo"}:
            raise ValueError(
                f"unknown simulation component type {normalized_type!r}; expected "
                "'adcs' or 'rpo' (trajectory truth belongs in dynamics=)"
            )
        self._components.setdefault(spacecraft_name, []).append(
            {
                "type": normalized_type,
                "id": component_id,
                "spec": spec,
                "spec_kwargs": dict(
                    _optional_mapping(spec_kwargs, label="spec_kwargs")
                ),
            }
        )
        return self

    def get_spacecraft(self, name: str) -> Spacecraft:
        spacecraft = self._spacecraft.get(name)
        if spacecraft is None:
            raise ValueError(f"Spacecraft '{name}' not in simulation.")
        return spacecraft

    def get_planner(self, spacecraft_name: str) -> Optional[Planner]:
        return self._planners.get(spacecraft_name)

    def run(
        self,
        time_span: tuple[float, float],
        num_points: int = 1000,
        *,
        max_threads: int | None = None,
        diagnostics: PropagationDiagnosticsConfig | None = None,
        event: EventConfig | None = None,
        budget: SimulationBudget | None = None,
    ) -> SimulationRun:
        """Run all spacecraft and return mixed outputs keyed by spacecraft id."""
        if not self._spacecraft:
            raise ValueError(
                "No spacecraft in simulation. Call add_spacecraft() first."
            )

        names = list(self._spacecraft.keys())
        # Every lane's required truth choice travels on the dynamics= surface:
        # "scenario" (auto trajectory) or a normalized frozen dynamics block.
        dynamics_map: dict[str, object] = {
            name: self._dynamics.get(name, "scenario") for name in names
        }
        return run_simulation(
            self._scenario,
            [(name, self._spacecraft[name], self._states[name]) for name in names],
            time_span,
            num_points,
            ctx=self._ctx,
            config=self._config,
            diagnostics=(
                self._diagnostics
                if diagnostics is None
                else _optional_diagnostics_config(diagnostics)
            ),
            event=event,
            maneuver_plans={
                name: planner.maneuver_plan
                for name, planner in self._planners.items()
                if planner.has_burns
            },
            components=self._components,
            dynamics=dynamics_map,
            max_threads=max_threads,
            budget=self._budget
            if budget is None
            else _optional_simulation_budget(budget),
        )

    def __repr__(self) -> str:
        sc_names = ", ".join(self._spacecraft.keys()) or "none"
        dynamics = self._scenario.dynamics
        dyn_str = dynamics.type if dynamics else "none"
        return f"Simulation(dynamics={dyn_str}, spacecraft=[{sc_names}])"
