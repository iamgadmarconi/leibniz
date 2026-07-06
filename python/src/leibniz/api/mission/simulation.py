from __future__ import annotations

import json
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
    def adcs(self):
        return self._native_result.adcs

    @property
    def rpo(self):
        return self._native_result.rpo

    @property
    def components(self) -> dict[str, object]:
        components = getattr(self._native_result, "components", None)
        if components is not None:
            return dict(components)
        result: dict[str, object] = {}
        if self.adcs is not None:
            result["adcs"] = self.adcs
        if self.rpo is not None:
            result["rpo"] = self.rpo
        return result

    def to_dict(self) -> dict:
        data = self._native_result.to_dict()
        data.setdefault("components", {
            key: value.to_dict() if hasattr(value, "to_dict") else value
            for key, value in self.components.items()
        })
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
                if not isinstance(item, dict) or "components" in item:
                    continue
                spacecraft_id = item.get("id")
                if spacecraft_id not in self._spacecraft:
                    continue
                result = self._spacecraft[spacecraft_id]
                item["components"] = {
                    key: value.to_dict() if hasattr(value, "to_dict") else value
                    for key, value in result.components.items()
                }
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
    to_spec_dict = getattr(value, "to_spec_dict", None)
    if callable(to_spec_dict):
        return json.dumps(to_spec_dict(**dict(spec_kwargs or {})))
    raise TypeError(
        f"{label} must be a JSON string, mapping, or object with to_spec_dict()"
    )


def _materialize_component_specs(
    specs: Mapping[str, object],
    *,
    time_span: tuple[float, float],
    label_prefix: str,
    per_object_kwargs: Mapping[str, Mapping[str, object]] | None = None,
) -> dict[str, str]:
    materialized: dict[str, str] = {}
    per_object_kwargs = per_object_kwargs or {}
    for spacecraft_id, spec in specs.items():
        spec_kwargs = {"time_span": time_span}
        spec_kwargs.update(per_object_kwargs.get(spacecraft_id, {}))
        materialized[spacecraft_id] = _simulation_spec_json(
            spec,
            label=f"{label_prefix} for {spacecraft_id}",
            spec_kwargs=spec_kwargs,
        )
    return materialized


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
    adcs: Mapping[str, object] | None = None,
    rpo: Mapping[str, object] | None = None,
    max_threads: int | None = None,
) -> SimulationRun:
    """Run the unified spacecraft-centric simulation API."""
    normalized = _normalize_spacecraft_inputs(spacecraft)
    maneuver_plans = maneuver_plans or {}
    adcs = adcs or {}
    rpo = rpo or {}
    component_spec_kwargs = {"time_span": time_span}
    objects = [
        _native.SimulationSpacecraft(
            spacecraft_id,
            sc.to_native_spec(),
            state.to_native_state(),
            _native_maneuver_plan(maneuver_plans.get(spacecraft_id)),
            _simulation_spec_json(
                adcs.get(spacecraft_id),
                label=f"ADCS spec for {spacecraft_id}",
                spec_kwargs=component_spec_kwargs,
            ),
            _simulation_spec_json(
                rpo.get(spacecraft_id),
                label=f"RPO spec for {spacecraft_id}",
                spec_kwargs=component_spec_kwargs,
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
    unified per-spacecraft result. Each spacecraft result carries the orbit
    trajectory plus any requested maneuver, ADCS, or RPO/guidance outputs.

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
        self._adcs_specs: dict[str, object] = {}
        self._rpo_specs: dict[str, object] = {}
        self._rpo_run_options: dict[str, dict[str, object]] = {}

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
        adcs: object | None = None,
        rpo: object | None = None,
    ) -> "Simulation":
        if sc.name in self._spacecraft:
            raise ValueError(f"Spacecraft '{sc.name}' already in simulation.")
        self._spacecraft[sc.name] = sc
        self._states[sc.name] = state
        if planner is not None:
            self._planners[sc.name] = planner
        if adcs is not None:
            self._adcs_specs[sc.name] = adcs
        if rpo is not None:
            self._rpo_specs[sc.name] = rpo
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

    def add_adcs(self, spacecraft_name: str, spec: object) -> "Simulation":
        if spacecraft_name not in self._spacecraft:
            raise ValueError(f"Spacecraft '{spacecraft_name}' not in simulation.")
        self._adcs_specs[spacecraft_name] = spec
        return self

    def add_rpo(
        self,
        spacecraft_name: str,
        spec: object,
        *,
        seed: int = 0,
        integrator: dict | None = None,
    ) -> "Simulation":
        if spacecraft_name not in self._spacecraft:
            raise ValueError(f"Spacecraft '{spacecraft_name}' not in simulation.")
        self._rpo_specs[spacecraft_name] = spec
        self._rpo_run_options[spacecraft_name] = {
            "seed": seed,
            "integrator": integrator,
        }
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
        try:
            adcs_specs = _materialize_component_specs(
                self._adcs_specs,
                time_span=time_span,
                label_prefix="ADCS spec",
            )
            rpo_specs = _materialize_component_specs(
                self._rpo_specs,
                time_span=time_span,
                label_prefix="RPO spec",
                per_object_kwargs=self._rpo_run_options,
            )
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
                adcs=adcs_specs,
                rpo=rpo_specs,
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
