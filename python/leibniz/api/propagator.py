from __future__ import annotations

from dataclasses import dataclass
from typing import Any

import numpy as np

import leibniz._native as _native

from ..core.errors import ValidationError
from .context import Context
from .planner import ManeuverPlan
from .scenario import Scenario
from .spacecraft import Spacecraft, SpacecraftState
from leibniz._native import (
    Integrator as NativeIntegrator,
    DiagnosticsConfig as NativeDiagnosticsConfig,
    PyPropagationOptions,
    PyPropagationRequest,
)

# Must match native/core propagation::diagnostics::MAX_DIAGNOSTIC_STATE_VALUES
_MAX_DIAGNOSTIC_STATE_VALUES = 12_000_000
_MODEL_DIM = 6
_MAX_DIAGNOSTIC_POINTS = _MAX_DIAGNOSTIC_STATE_VALUES // _MODEL_DIM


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
            raise ValidationError(f"rtol must be positive, got {self.rtol}")
        if self.atol <= 0:
            raise ValidationError(f"atol must be positive, got {self.atol}")
        if self.max_step <= 0:
            raise ValidationError(f"max_step must be positive, got {self.max_step}")
        if not 1 <= self.max_steps <= 100_000_000:
            raise ValidationError(f"max_steps must be between 1 and 100_000_000, got {self.max_steps}")
        if self.order not in (4, 5, 6, 7, 8):
            raise ValidationError(f"order must be 4, 5, 6, 7, or 8, got {self.order}")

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
            raise ValidationError(f"max_points must be >= 1, got {self.max_points}")
        if self.max_points > _MAX_DIAGNOSTIC_POINTS:
            raise ValidationError(
                f"max_points {self.max_points} exceeds native buffer limit of {_MAX_DIAGNOSTIC_POINTS}"
            )

    def to_native(self) -> NativeDiagnosticsConfig:
        return NativeDiagnosticsConfig(enabled=self.enabled, max_points=self.max_points)


class PropagationResult:
    """Result of a single propagation: trajectory + optional diagnostics."""

    def __init__(self, native_result) -> None:
        self._native_result = native_result

    @property
    def native(self):
        return self._native_result

    @property
    def trajectory(self) -> _native.Trajectory:
        return self._native_result.trajectory

    @property
    def acceleration_diagnostics(self):
        return getattr(self._native_result, "accel_diagnostics", None)

    @property
    def maneuver_report(self):
        return getattr(self._native_result, "maneuver_report", None)

    @property
    def event_hit(self) -> bool:
        return bool(getattr(self._native_result, "event_hit", False))

    @property
    def event_time(self) -> float | None:
        return getattr(self._native_result, "event_time", None)

    @property
    def event_state(self):
        return getattr(self._native_result, "event_state", None)

    @property
    def event_edge(self):
        return getattr(self._native_result, "event_edge", None)

    @property
    def event_value(self):
        return getattr(self._native_result, "event_value", None)

    def __repr__(self) -> str:
        diag = "with diagnostics" if self.acceleration_diagnostics else "no diagnostics"
        report = self.maneuver_report
        outcomes = getattr(report, "outcomes", None) if report is not None else None
        maneuvers = f", {len(outcomes)} maneuver outcomes" if outcomes is not None else ""
        return f"PropagationResult({self.trajectory.n_points} points, {diag}{maneuvers})"


class BatchPropagationResult:
    """Thin Python wrapper over the canonical batch propagation envelope."""

    def __init__(
        self,
        *,
        native_result=None,
        results: list[object | None],
        errors: list[str | None],
        wall_time_ms: float,
        success_count: int,
        failure_count: int,
    ) -> None:
        self._native_result = native_result
        self._results = [
            result if result is None or isinstance(result, PropagationResult) else PropagationResult(result)
            for result in results
        ]
        self._errors = [None if error is None else str(error) for error in errors]
        self._wall_time_ms = float(wall_time_ms)
        self._success_count = int(success_count)
        self._failure_count = int(failure_count)

    @classmethod
    def from_native(cls, native_result) -> BatchPropagationResult:
        raw_results = list(getattr(native_result, "results", []))
        raw_errors = list(getattr(native_result, "errors", []))
        success_count = getattr(
            native_result,
            "success_count",
            sum(result is not None for result in raw_results),
        )
        failure_count = getattr(
            native_result,
            "failure_count",
            sum(result is None for result in raw_results),
        )
        wall_time_ms = getattr(native_result, "wall_time_ms", 0.0)
        return cls(
            native_result=native_result,
            results=raw_results,
            errors=raw_errors,
            wall_time_ms=wall_time_ms,
            success_count=success_count,
            failure_count=failure_count,
        )

    @classmethod
    def empty(cls) -> BatchPropagationResult:
        return cls(
            native_result=None,
            results=[],
            errors=[],
            wall_time_ms=0.0,
            success_count=0,
            failure_count=0,
        )

    @property
    def native(self):
        return self._native_result

    @property
    def results(self) -> list[PropagationResult | None]:
        return list(self._results)

    @property
    def errors(self) -> list[str | None]:
        return list(self._errors)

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
        return (
            f"BatchPropagationResult(success={self._success_count}, "
            f"failure={self._failure_count})"
        )

class Propagator:
    """Stateless propagation engine.

    The Propagator is the sole bridge between the Python API and the Rust
    native backend. It takes a Scenario, Spacecraft, and time span, then
    produces a Trajectory.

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

    @staticmethod
    def validate_equations(
        equations: list[str],
        constants: dict[str, float] | None = None,
    ) -> None:
        _native.validate_equations(list(equations), dict(constants or {}))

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
    ) -> PropagationResult:
        batch_result = self.propagate_batch(
            scenario,
            [spacecraft],
            [state],
            time_span,
            num_points,
            ctx=ctx,
            maneuver_plans_per_spacecraft=[maneuver_plan] if maneuver_plan else None,
            diagnostics=diagnostics,
        )
        result = batch_result.results[0]
        if result is None:
            error_msg = batch_result.errors[0] or f"Propagation failed for '{spacecraft.name}'"
            raise ValidationError(error_msg)
        return result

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
    ) -> BatchPropagationResult:
        if not spacecraft_list:
            return BatchPropagationResult.empty()
        if len(states) != len(spacecraft_list):
            raise ValidationError(
                f"states length ({len(states)}) != spacecraft_list length ({len(spacecraft_list)})"
            )

        maneuver_plans = maneuver_plans_per_spacecraft or [None] * len(spacecraft_list)
        if len(maneuver_plans) != len(spacecraft_list):
            raise ValidationError(
                f"maneuver_plans_per_spacecraft length ({len(maneuver_plans)}) "
                f"!= spacecraft_list length ({len(spacecraft_list)})"
            )

        diag_cfg = diagnostics or self._diagnostics
        max_steps = self._config.max_steps
        native_diag = None
        if diag_cfg is not None:
            native_diag = diag_cfg.to_native()
            if diag_cfg.enabled:
                max_steps = min(max_steps, _MAX_DIAGNOSTIC_POINTS)

        t_eval = (
            [time_span[0]]
            if num_points < 2
            else np.linspace(time_span[0], time_span[1], num_points, dtype=np.float64).tolist()
        )
        integrator = self._config.to_native(max_steps=max_steps)
        scenario_spec = scenario.to_native_spec()
        requests = []
        for sc, state, maneuver_plan in zip(spacecraft_list, states, maneuver_plans):
            native_spacecraft = sc.to_native_spec()
            native_state = state.to_native_state()
            requests.append(
                PyPropagationRequest(
                    scenario_spec,
                    native_spacecraft,
                    native_state,
                    PyPropagationOptions(
                        t_eval=t_eval,
                        integrator=integrator,
                        diagnostics=native_diag,
                    ),
                    maneuver_plan.native if maneuver_plan is not None else None,
                )
            )

        native_batch_result = _native.propagate_batch_typed(requests, ctx.native)
        return BatchPropagationResult.from_native(native_batch_result)

    # -- Introspection -------------------------------------------------------

    def __repr__(self) -> str:
        return f"Propagator(method={self._config.method})"
