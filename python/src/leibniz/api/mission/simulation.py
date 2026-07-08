from __future__ import annotations

import json
import warnings
from collections.abc import Mapping
from dataclasses import dataclass
from typing import Iterator, Optional, Sequence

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

if not hasattr(_native, "MAX_INTEGRATOR_STEPS"):
    setattr(_native, "MAX_INTEGRATOR_STEPS", 10_000_000)
if not hasattr(_native, "MAX_ACCEL_DIAGNOSTIC_POINTS"):
    setattr(_native, "MAX_ACCEL_DIAGNOSTIC_POINTS", 50_000)

_MAX_INTEGRATOR_STEPS = _native.MAX_INTEGRATOR_STEPS
_MAX_DIAGNOSTIC_POINTS = _native.MAX_ACCEL_DIAGNOSTIC_POINTS

# Sentinel distinguishing "argument not supplied" from an explicit ``None``
# (which is a meaningful dynamics value: a component-only lane with no truth
# dynamics, the surface that replaces the deprecated ``propagate=False``).
_UNSET = object()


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
        if self.rtol <= 0:
            raise ValueError(f"rtol must be positive, got {self.rtol}")
        if self.atol <= 0:
            raise ValueError(f"atol must be positive, got {self.atol}")
        if self.max_step <= 0:
            raise ValueError(f"max_step must be positive, got {self.max_step}")
        if not 1 <= self.max_steps <= _MAX_INTEGRATOR_STEPS:
            raise ValueError(
                f"max_steps must be between 1 and {_MAX_INTEGRATOR_STEPS}, got {self.max_steps}"
            )
        if self.order not in (4, 5, 6, 7, 8):
            raise ValueError(f"order must be 4, 5, 6, 7, or 8, got {self.order}")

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
class AccelerationDiagnosticsConfig:
    """Configuration for acceleration diagnostics output."""

    enabled: bool = False
    max_points: int = 4000

    def __post_init__(self) -> None:
        if self.max_points < 1:
            raise ValueError(f"max_points must be >= 1, got {self.max_points}")
        if self.max_points > _MAX_DIAGNOSTIC_POINTS:
            raise ValueError(
                f"max_points {self.max_points} exceeds native buffer limit of {_MAX_DIAGNOSTIC_POINTS}"
            )

    def to_native(self) -> NativeDiagnosticsConfig:
        return NativeDiagnosticsConfig(enabled=self.enabled, max_points=self.max_points)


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
            raise ValueError(f"event_component must be >= 0, got {self.event_component}")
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
    def trajectory(self):
        """Propagated trajectory, or ``None`` for component-only lanes."""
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
    def provider_cache_stats(self):
        return self._native_result.provider_cache_stats

    @property
    def egm_cache_stats(self):
        return self._native_result.egm_cache_stats

    @property
    def components(self) -> dict[str, object]:
        components = getattr(self._native_result, "components", None)
        if components is not None:
            return dict(components)
        return {}

    def component(self, component_id: str) -> object | None:
        component = getattr(self._native_result, "component", None)
        if component is not None:
            return component(component_id)
        return self.components.get(component_id)

    def components_by_kind(self, kind: str) -> list[object]:
        components_by_kind = getattr(self._native_result, "components_by_kind", None)
        if components_by_kind is not None:
            return list(components_by_kind(kind))
        return [
            component
            for component in self.components.values()
            if getattr(component, "kind", None) == kind
        ]

    @property
    def state_records(self) -> list[object]:
        return list(getattr(self._native_result, "state_records", []))

    # ── K6 kernel trace surface (authoritative absolute state) ──────────────
    # The SimulationRun trace is the ONLY consumer surface for authoritative
    # absolute state; component payloads carry FSW-derived telemetry only.

    @property
    def object_state_samples(self) -> list[object]:
        """Typed kernel object-state samples (sample_index, time_s, state,
        state_vector), one per lane trace sample."""
        return list(getattr(self._native_result, "object_state_samples", []))

    @property
    def object_state_times_s(self):
        """Anchored grid times of the object-state trace (numpy ``(N,)``),
        or ``None`` when the native result predates the K6 surface.

        Simulation-relative seconds (``t_start + n * dt``, the same axis as
        ``trajectory.times``); convert to absolute epochs via the trajectory
        metadata epoch (``trajectory.epoch_et``)."""
        return getattr(self._native_result, "object_state_times_s", None)

    @property
    def object_state_array(self):
        """Row-major flat object-state matrix (numpy ``(N, dim)``), or
        ``None`` when the native result predates the K6 surface."""
        return getattr(self._native_result, "object_state_array", None)

    @property
    def object_state_layout(self):
        """Layout descriptor dict naming the frozen block offsets of the
        flat state vector, or ``None`` when absent."""
        return getattr(self._native_result, "object_state_layout", None)

    def to_dict(self) -> dict:
        data = self._native_result.to_dict()
        data.setdefault("components", {
            key: value.to_dict() if hasattr(value, "to_dict") else value
            for key, value in self.components.items()
        })
        data.setdefault("state_records", [
            record.to_dict() if hasattr(record, "to_dict") else record
            for record in self.state_records
        ])
        data.setdefault("object_state_samples", [
            record.to_dict() if hasattr(record, "to_dict") else record
            for record in self.object_state_samples
        ])
        data.setdefault("object_state_layout", self.object_state_layout)
        return data

    def __repr__(self) -> str:
        return repr(self._native_result)


class SimulationRun(Mapping[str, SpacecraftSimulationResult]):
    """Unified simulation result keyed by spacecraft id."""

    def __init__(self, native_run: object) -> None:
        self._native_run = native_run
        self._spacecraft = {
            item.id: SpacecraftSimulationResult(item)
            for item in native_run.spacecraft
        }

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
            raise KeyError(f"spacecraft '{spacecraft_id}' not in simulation run") from exc

    def to_dict(self) -> dict:
        data = self._native_run.to_dict()
        spacecraft = data.get("spacecraft") if isinstance(data, Mapping) else None
        if isinstance(spacecraft, list):
            for item in spacecraft:
                if not isinstance(item, dict):
                    continue
                spacecraft_id = item.get("id")
                if spacecraft_id not in self._spacecraft:
                    continue
                result = self._spacecraft[spacecraft_id]
                item.setdefault("components", {
                    key: value.to_dict() if hasattr(value, "to_dict") else value
                    for key, value in result.components.items()
                })
                item.setdefault("state_records", [
                    record.to_dict() if hasattr(record, "to_dict") else record
                    for record in result.state_records
                ])
                item.setdefault("object_state_samples", [
                    record.to_dict() if hasattr(record, "to_dict") else record
                    for record in result.object_state_samples
                ])
                item.setdefault("object_state_layout", result.object_state_layout)
        return data

    def __getitem__(self, spacecraft_id: str) -> SpacecraftSimulationResult:
        return self._spacecraft[spacecraft_id]

    def __iter__(self) -> Iterator[str]:
        return iter(self._spacecraft)

    def __len__(self) -> int:
        return len(self._spacecraft)

    def __repr__(self) -> str:
        return repr(self._native_run)


def _build_native_options(
    time_span: tuple[float, float],
    num_points: int,
    *,
    config: IntegratorConfig,
    diagnostics: AccelerationDiagnosticsConfig | None,
    event: EventConfig | None,
) -> PyPropagationOptions:
    native_diag = None if diagnostics is None else diagnostics.to_native()
    event_kwargs = {} if event is None else event.to_native_kwargs()
    t_eval = (
        [time_span[0]]
        if num_points < 2
        else np.linspace(time_span[0], time_span[1], num_points, dtype=np.float64).tolist()
    )
    return PyPropagationOptions(
        t_eval=t_eval,
        integrator=config.to_native(),
        diagnostics=native_diag,
        **event_kwargs,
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
        return json.dumps(to_component_spec_dict(**dict(spec_kwargs or {})))
    to_spec_dict = getattr(value, "to_spec_dict", None)
    if callable(to_spec_dict):
        return json.dumps(to_spec_dict(**dict(spec_kwargs or {})))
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
    component_id = component.get("id")
    spec = component.get("spec")
    spec_kwargs = {"time_span": time_span}
    extra_kwargs = component.get("spec_kwargs")
    if isinstance(extra_kwargs, Mapping):
        spec_kwargs.update(extra_kwargs)
    spec_json = _simulation_spec_json(
        spec,
        label=f"{component_type} component for {spacecraft_id}",
        spec_kwargs=spec_kwargs,
    )
    return _native.SimulationComponent(
        component_type,
        None if component_id is None else str(component_id),
        spec_json,
        _native_maneuver_plan(component.get("maneuver_plan")),
    )


def _normalize_component_inputs(components: Sequence[object] | None) -> list[Mapping[str, object]]:
    normalized: list[Mapping[str, object]] = []
    for component in components or []:
        if not isinstance(component, Mapping):
            raise TypeError("simulation components must be mapping objects")
        normalized.append(component)
    return normalized


def _state_supports_trajectory(state: SpacecraftState) -> bool:
    if state.state_layout != "rigid_body":
        return True
    state_dict = state.native.to_dict()
    return "position" in state_dict and "velocity" in state_dict


def _native_components_for_spacecraft(
    *,
    spacecraft_id: str,
    state: SpacecraftState,
    time_span: tuple[float, float],
    maneuver_plan: object | None,
    components: Sequence[object] | None,
    propagate: bool,
) -> list[object]:
    native_components = [
        _native_simulation_component(
            component,
            time_span=time_span,
            spacecraft_id=spacecraft_id,
        )
        for component in _normalize_component_inputs(components)
    ]
    if not propagate or not _state_supports_trajectory(state):
        if maneuver_plan is not None:
            raise ValueError(
                f"spacecraft '{spacecraft_id}' does not have an active trajectory lane; "
                "maneuver plans require an active propagated trajectory lane"
            )
        return native_components
    return [
        _native.SimulationComponent(
            "trajectory",
            "trajectory",
            None,
            _native_maneuver_plan(maneuver_plan),
        ),
        *native_components,
    ]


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


def _normalize_dynamics(value: object) -> object:
    """Normalize a user dynamics value into a lane-truth choice.

    Returns ``None`` (component-only lane), the string ``"scenario"``, or a
    normalized frozen dynamics block dict. Objects exposing ``to_spec_dict()``
    are resolved first, matching the component-spec convention in this module.
    """
    if value is None:
        return None
    if isinstance(value, str):
        text = value.strip().lower()
        if text != "scenario":
            raise ValueError(
                f"unknown dynamics preset {value!r}; the only accepted string preset "
                "is 'scenario' (use a mapping for two_body/reference_orbit dynamics)"
            )
        return "scenario"
    to_spec_dict = getattr(value, "to_spec_dict", None)
    if callable(to_spec_dict):
        value = to_spec_dict()
    if isinstance(value, Mapping):
        return _normalize_dynamics_block(value)
    raise TypeError(
        "dynamics must be None, the string 'scenario', a mapping, or an object "
        "with to_spec_dict()"
    )


def _resolve_dynamics_choice(*, dynamics: object = _UNSET, propagate: object = _UNSET) -> object:
    """Resolve the ``dynamics=``/``propagate=`` inputs into a lane-truth choice.

    Returns ``None`` (component-only lane), ``"scenario"``, or a normalized
    frozen dynamics block. Passing both ``dynamics`` and ``propagate`` is an
    error. This function never emits the deprecation warning; callers that
    accept ``propagate`` from the user emit it at their boundary.
    """
    if dynamics is not _UNSET and propagate is not _UNSET:
        raise ValueError(
            "pass either dynamics= or propagate= for a spacecraft, not both; "
            "propagate= is deprecated in favor of dynamics="
        )
    if propagate is not _UNSET:
        return "scenario" if propagate else None
    if dynamics is _UNSET:
        return "scenario"
    return _normalize_dynamics(dynamics)


def _native_spacecraft_object(
    *,
    spacecraft_id: str,
    spacecraft: Spacecraft,
    state: SpacecraftState,
    time_span: tuple[float, float],
    maneuver_plan: object | None,
    components: Sequence[object] | None,
    dynamics: object,
) -> object:
    """Build a native ``SimulationSpacecraft`` for one resolved dynamics choice."""
    if isinstance(dynamics, Mapping):
        # Explicit dynamics block: the kernel synthesizes the single dynamics
        # component, so we must NOT emit an explicit trajectory component.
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
    # Legacy path: dynamics is "scenario" (auto trajectory) or None (component
    # only). Preserved byte-for-byte from the historical propagate= behavior.
    propagate = dynamics == "scenario"
    native_components = _native_components_for_spacecraft(
        spacecraft_id=spacecraft_id,
        state=state,
        time_span=time_span,
        maneuver_plan=maneuver_plan,
        components=components,
        propagate=propagate,
    )
    return _native.SimulationSpacecraft(
        spacecraft_id,
        spacecraft.to_native_spec(),
        state.to_native_state(),
        native_components,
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
    diagnostics: AccelerationDiagnosticsConfig | None = None,
    event: EventConfig | None = None,
    maneuver_plans: Mapping[str, object] | None = None,
    components: Mapping[str, Sequence[object]] | None = None,
    dynamics: Mapping[str, object] | None = None,
    propagate: Mapping[str, bool] | None = None,
    max_threads: int | None = None,
) -> SimulationRun:
    """Run the unified spacecraft-centric simulation API.

    ``dynamics`` is the lane-truth surface, keyed by spacecraft id: a value of
    ``None`` (component-only lane), ``"scenario"`` (auto trajectory), or a
    dynamics mapping (``{"type": "two_body", "mu_km3_s2": ...}`` shorthand or a
    full ``{"model": {...}}`` block). ``propagate`` is the deprecated boolean
    alias (``True`` == ``"scenario"``, ``False`` == ``None``); passing both for
    the same spacecraft is an error.
    """
    normalized = _normalize_spacecraft_inputs(spacecraft)
    maneuver_plans = maneuver_plans or {}
    components = components or {}
    dynamics = dynamics or {}
    propagate = propagate or {}
    objects = [
        _native_spacecraft_object(
            spacecraft_id=spacecraft_id,
            spacecraft=sc,
            state=state,
            time_span=time_span,
            maneuver_plan=maneuver_plans.get(spacecraft_id),
            components=components.get(spacecraft_id),
            dynamics=_resolve_dynamics_choice(
                dynamics=dynamics.get(spacecraft_id, _UNSET),
                propagate=propagate.get(spacecraft_id, _UNSET),
            ),
        )
        for spacecraft_id, sc, state in normalized
    ]
    options = _build_native_options(
        time_span,
        num_points,
        config=config or IntegratorConfig(),
        diagnostics=diagnostics,
        event=event,
    )
    native_run = _native.run_simulation(
        scenario.to_native_spec(),
        objects,
        options,
        ctx.native,
        max_threads,
    )
    return SimulationRun(native_run)


class Simulation:
    """Top-level simulation orchestrator.

    Composes a Scenario and one or more Spacecraft objects, then returns a
    unified per-spacecraft result. Spacecraft with an active propagation lane
    carry an orbit trajectory plus any requested maneuver, ADCS, or
    RPO/guidance outputs; component-only lanes return their component outputs
    without forcing an extra trajectory.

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
        diagnostics: Optional[AccelerationDiagnosticsConfig] = None,
    ) -> None:
        self._scenario = scenario
        self._ctx = ctx
        self._config = config or IntegratorConfig()
        self._diagnostics = diagnostics
        self._spacecraft: dict[str, Spacecraft] = {}
        self._states: dict[str, SpacecraftState] = {}
        self._planners: dict[str, Planner] = {}
        self._components: dict[str, list[Mapping[str, object]]] = {}
        # Per-spacecraft lane-truth choice: None (component-only lane),
        # "scenario" (auto trajectory), or a normalized frozen dynamics block.
        self._dynamics: dict[str, object] = {}

    @property
    def scenario(self) -> Scenario:
        return self._scenario

    @property
    def config(self) -> IntegratorConfig:
        return self._config

    @property
    def diagnostics_config(self) -> AccelerationDiagnosticsConfig | None:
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
        propagate: object = _UNSET,
    ) -> "Simulation":
        """Add a spacecraft object to the run.

        ``dynamics`` selects this lane's truth dynamics and is the primary
        surface:

        * ``None`` -- component-only lane: the state feeds the components but no
          truth trajectory is integrated (the successor to ``propagate=False``).
        * ``"scenario"`` (the default) -- scenario-derived auto trajectory.
        * a mapping -- explicit lane dynamics, either the ergonomic shorthand
          (``{"type": "two_body", "mu_km3_s2": ...}``,
          ``{"type": "reference_orbit", "orbit": {...}}``, ``{"type": "scenario"}``
          with optional top-level ``"torques"`` / ``"truth_magnetic_field"``) or
          a full frozen ``{"model": {...}, ...}`` block. Objects exposing
          ``to_spec_dict()`` are also accepted.

        ``propagate`` is a deprecated boolean alias (``True`` == ``"scenario"``,
        ``False`` == ``None``); passing both ``dynamics`` and ``propagate`` is an
        error.
        """
        if sc.name in self._spacecraft:
            raise ValueError(f"Spacecraft '{sc.name}' already in simulation.")
        if dynamics is not _UNSET and propagate is not _UNSET:
            raise ValueError(
                "pass either dynamics= or propagate=, not both; propagate= is "
                "deprecated in favor of dynamics="
            )
        if propagate is not _UNSET:
            warnings.warn(
                "Simulation.add_spacecraft(propagate=...) is deprecated; pass "
                "dynamics=None for a component-only lane or dynamics='scenario' "
                "for an auto trajectory instead.",
                DeprecationWarning,
                stacklevel=2,
            )
        choice = _resolve_dynamics_choice(dynamics=dynamics, propagate=propagate)
        self._spacecraft[sc.name] = sc
        self._states[sc.name] = state
        if planner is not None:
            self._planners[sc.name] = planner
        self._components[sc.name] = list(components or [])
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
        self._components.setdefault(spacecraft_name, []).append({
            "type": component_type,
            "id": component_id,
            "spec": spec,
            "spec_kwargs": dict(spec_kwargs or {}),
        })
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
        diagnostics: AccelerationDiagnosticsConfig | None = None,
        event: EventConfig | None = None,
    ) -> SimulationRun:
        """Run all spacecraft and return mixed outputs keyed by spacecraft id."""
        if not self._spacecraft:
            raise ValueError("No spacecraft in simulation. Call add_spacecraft() first.")

        names = list(self._spacecraft.keys())
        # Scenario/component-only lanes travel on the legacy boolean transport;
        # explicit dynamics blocks travel on the dynamics= surface. The dynamics
        # kwarg is only supplied when a block exists so callers that predate it
        # keep working.
        propagate_map: dict[str, bool] = {}
        dynamics_map: dict[str, object] = {}
        for name in names:
            choice = self._dynamics.get(name, "scenario")
            if choice == "scenario":
                propagate_map[name] = True
            elif choice is None:
                propagate_map[name] = False
            else:
                dynamics_map[name] = choice
        dynamics_kwargs = {"dynamics": dynamics_map} if dynamics_map else {}
        try:
            return run_simulation(
                self._scenario,
                [(name, self._spacecraft[name], self._states[name]) for name in names],
                time_span,
                num_points,
                ctx=self._ctx,
                config=self._config,
                diagnostics=diagnostics or self._diagnostics,
                event=event,
                maneuver_plans={
                    name: planner.maneuver_plan
                    for name, planner in self._planners.items()
                    if planner.has_burns
                },
                components=self._components,
                propagate=propagate_map,
                **dynamics_kwargs,
                max_threads=max_threads,
            )
        except Exception as exc:
            if isinstance(exc, (ValueError, NotImplementedError)):
                raise
            raise NativeError(str(exc)) from exc

    def __repr__(self) -> str:
        sc_names = ", ".join(self._spacecraft.keys()) or "none"
        dynamics = self._scenario.dynamics
        dyn_str = dynamics.type if dynamics else "none"
        return f"Simulation(dynamics={dyn_str}, spacecraft=[{sc_names}])"
