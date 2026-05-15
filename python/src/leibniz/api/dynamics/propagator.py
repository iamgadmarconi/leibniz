from __future__ import annotations

from dataclasses import dataclass
from typing import Any

import numpy as np

import leibniz._native as _native

from ..runtime.context import Context
from ..mission.planner import ManeuverPlan
from ..mission.scenario import Scenario
from ..mission.spacecraft import Spacecraft, SpacecraftState
from leibniz._native import (
    Integrator as NativeIntegrator,
    DiagnosticsConfig as NativeDiagnosticsConfig,
    PyPropagationOptions,
)

if not hasattr(_native, "MAX_INTEGRATOR_STEPS"):
    setattr(_native, "MAX_INTEGRATOR_STEPS", 10_000_000)
if not hasattr(_native, "MAX_ACCEL_DIAGNOSTIC_POINTS"):
    setattr(_native, "MAX_ACCEL_DIAGNOSTIC_POINTS", 50_000)

_MAX_INTEGRATOR_STEPS = _native.MAX_INTEGRATOR_STEPS
_MAX_DIAGNOSTIC_POINTS = _native.MAX_ACCEL_DIAGNOSTIC_POINTS


class PropagationResponse:
    def __init__(self, native_response: object) -> None:
        self._native_response = native_response

    @property
    def trajectory(self):
        return self._native_response.trajectory

    @property
    def event(self):
        return self._native_response.event

    @property
    def maneuver_report(self):
        return self._native_response.maneuver_report

    @property
    def accel_diagnostics(self):
        return self._native_response.accel_diagnostics

    @property
    def provider_cache_stats(self):
        return self._native_response.provider_cache_stats

    @property
    def egm_cache_stats(self):
        return self._native_response.egm_cache_stats

    def to_dict(self):
        return self._native_response.to_dict()

    def __repr__(self) -> str:
        return repr(self._native_response)


class BatchItemResult:
    def __init__(self, native_item: object) -> None:
        self._native_item = native_item
        response = native_item.response
        self._response = None if response is None else PropagationResponse(response)
        error = native_item.error
        self._error = error

    @property
    def response(self) -> PropagationResponse | None:
        return self._response

    @property
    def error(self) -> Any | None:
        return self._error

    def is_ok(self) -> bool:
        return self._response is not None

    def is_err(self) -> bool:
        return self._error is not None

    def __repr__(self) -> str:
        return repr(self._native_item)


class BatchPropagationResponse:
    def __init__(self, native_batch: object) -> None:
        self._native_batch = native_batch
        self._results = [BatchItemResult(item) for item in native_batch.results]
        self._wall_time_ms = float(native_batch.wall_time_ms)
        self._success_count = int(native_batch.success_count)
        self._failure_count = int(native_batch.failure_count)

    @property
    def results(self) -> list[BatchItemResult]:
        return self._results

    @property
    def wall_time_ms(self) -> float:
        return self._wall_time_ms

    @property
    def success_count(self) -> int:
        return self._success_count

    @property
    def failure_count(self) -> int:
        return self._failure_count

    def __repr__(self) -> str:
        return repr(self._native_batch)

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

    def to_native_kwargs(self) -> dict[str, Any]:
        return {
            "event_type": self.event_type,
            "event_component": self.event_component,
            "event_value": self.event_value,
            "direction": self.direction,
            "terminal": self.terminal,
            "xtol": self.xtol,
            "gtol": self.gtol,
        }


class Propagator:
    """Stateless propagation engine.

    The Propagator is the sole bridge between the Python API and the Rust
    native backend. It takes a Scenario, Spacecraft, and time span, then
    produces a canonical PropagationResponse.

    Usage::

        prop = Propagator()
        result = prop.propagate(scenario, sc, time_span=(0, 86400))
    """

    def __init__(
        self,
        config: IntegratorConfig | None = None,
        diagnostics: AccelerationDiagnosticsConfig | None = None,
    ) -> None:
        self._config = config or IntegratorConfig()
        self._diagnostics = diagnostics

    @property
    def config(self) -> IntegratorConfig:
        return self._config

    @property
    def diagnostics_config(self) -> AccelerationDiagnosticsConfig | None:
        return self._diagnostics

    # -- Model introspection -------------------------------------------------

    @staticmethod
    def list_models() -> list[dict[str, Any]]:
        return _native.list_models()

    # -- Propagation ---------------------------------------------------------

    def propagate(
        self,
        scenario: Scenario,
        spacecraft: Spacecraft,
        state: SpacecraftState,
        time_span: tuple[float, float],
        num_points: int = 1000,
        *,
        ctx: Context,
        maneuver_plan: ManeuverPlan | None = None,
        diagnostics: AccelerationDiagnosticsConfig | None = None,
        event: EventConfig | None = None,
        max_threads: int | None = None,
    ) -> PropagationResponse:
        request = self._build_native_request(
            scenario,
            spacecraft,
            state,
            time_span,
            num_points,
            maneuver_plan=maneuver_plan,
            diagnostics=diagnostics,
            event=event,
        )
        return PropagationResponse(_native.propagate_typed(request, ctx.native))

    def propagate_batch(
        self,
        scenario: Scenario,
        spacecraft_list: list[Spacecraft],
        states: list[SpacecraftState],
        time_span: tuple[float, float],
        num_points: int = 1000,
        *,
        ctx: Context,
        maneuver_plans_per_spacecraft: list[ManeuverPlan | None] | None = None,
        diagnostics: AccelerationDiagnosticsConfig | None = None,
        event: EventConfig | None = None,
        max_threads: int | None = None,
    ) -> BatchPropagationResponse:
        if len(states) != len(spacecraft_list):
            raise ValueError(
                f"states length ({len(states)}) != spacecraft_list length ({len(spacecraft_list)})"
            )

        maneuver_plans = maneuver_plans_per_spacecraft or [None] * len(spacecraft_list)
        if len(maneuver_plans) != len(spacecraft_list):
            raise ValueError(
                f"maneuver_plans_per_spacecraft length ({len(maneuver_plans)}) "
                f"!= spacecraft_list length ({len(spacecraft_list)})"
            )

        diag_cfg = diagnostics or self._diagnostics
        native_diag = None
        if diag_cfg is not None:
            native_diag = diag_cfg.to_native()
        event_kwargs = {} if event is None else event.to_native_kwargs()

        t_eval = (
            [time_span[0]]
            if num_points < 2
            else np.linspace(time_span[0], time_span[1], num_points, dtype=np.float64).tolist()
        )
        integrator = self._config.to_native()
        scenario_spec = scenario.to_native_spec()
        requests = []
        for sc, state, maneuver_plan in zip(spacecraft_list, states, maneuver_plans):
            requests.append(
                _native.PyPropagationRequest(
                    scenario=scenario_spec,
                    spacecraft=sc.to_native_spec(),
                    state=state.to_native_state(),
                    options=PyPropagationOptions(
                        t_eval=t_eval,
                        integrator=integrator,
                        diagnostics=native_diag,
                        **event_kwargs,
                    ),
                    maneuver_plan=maneuver_plan.native if maneuver_plan is not None else None,
                )
            )

        return BatchPropagationResponse(
            _native.propagate_batch_typed(requests, ctx.native, max_threads)
        )

    def _build_native_request(
        self,
        scenario: Scenario,
        spacecraft: Spacecraft,
        state: SpacecraftState,
        time_span: tuple[float, float],
        num_points: int,
        *,
        maneuver_plan: ManeuverPlan | None,
        diagnostics: AccelerationDiagnosticsConfig | None,
        event: EventConfig | None,
    ):
        diag_cfg = diagnostics or self._diagnostics
        native_diag = None if diag_cfg is None else diag_cfg.to_native()
        event_kwargs = {} if event is None else event.to_native_kwargs()
        t_eval = (
            [time_span[0]]
            if num_points < 2
            else np.linspace(time_span[0], time_span[1], num_points, dtype=np.float64).tolist()
        )
        return _native.PyPropagationRequest(
            scenario=scenario.to_native_spec(),
            spacecraft=spacecraft.to_native_spec(),
            state=state.to_native_state(),
            options=PyPropagationOptions(
                t_eval=t_eval,
                integrator=self._config.to_native(),
                diagnostics=native_diag,
                **event_kwargs,
            ),
            maneuver_plan=maneuver_plan.native if maneuver_plan is not None else None,
        )

    # -- Introspection -------------------------------------------------------

    def __repr__(self) -> str:
        return f"Propagator(method={self._config.method})"
