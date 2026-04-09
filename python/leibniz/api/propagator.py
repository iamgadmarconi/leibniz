from __future__ import annotations

from dataclasses import dataclass
from typing import Any

import numpy as np

import leibniz._native as _native

from ..core.errors import ValidationError
from .scenario import CR3BPDynamics, CustomDynamics, NBodyDynamics, Scenario, TwoBodyDynamics
from .spacecraft import Spacecraft
from leibniz._native import (
    Integrator as NativeIntegrator,
    DiagnosticsConfig as NativeDiagnosticsConfig,
    PyScenarioSpec,
    PySpacecraftSpec,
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


class PropagationResult:
    """Result of a single propagation: trajectory + optional diagnostics."""

    def __init__(
        self,
        trajectory: _native.Trajectory,
        acceleration_diagnostics: _native.AccelerationDiagnostics | None = None,
        resolved_maneuver_epochs: list[float] | None = None,
    ) -> None:
        self.trajectory = trajectory
        self.acceleration_diagnostics = acceleration_diagnostics
        self.resolved_maneuver_epochs = resolved_maneuver_epochs

    def __repr__(self) -> str:
        diag = "with diagnostics" if self.acceleration_diagnostics else "no diagnostics"
        burns = f", {len(self.resolved_maneuver_epochs)} burns" if self.resolved_maneuver_epochs else ""
        return f"PropagationResult({self.trajectory.n_points} points, {diag}{burns})"


def _scenario_to_native(scenario: Scenario) -> PyScenarioSpec:
    """Convert a Python Scenario to a Rust PyScenarioSpec."""
    dynamics = scenario.dynamics
    if dynamics is None:
        raise ValidationError("Scenario has no dynamics set.")

    dynamics_type = dynamics.type
    mu: float | None = None
    cr3bp_system: str | None = None
    cr3bp_mu: float | None = None
    body_names: list[str] = []
    nbody_epoch: float | None = None

    if isinstance(dynamics, TwoBodyDynamics):
        mu = dynamics.mu
    elif isinstance(dynamics, CR3BPDynamics):
        cr3bp_system = dynamics.system
        cr3bp_mu = dynamics.mu
    elif isinstance(dynamics, NBodyDynamics):
        body_names = dynamics.bodies
        nbody_epoch = dynamics.epoch

    return PyScenarioSpec(
        dynamics_type=dynamics_type,
        mu=mu,
        cr3bp_system=cr3bp_system,
        cr3bp_mu=cr3bp_mu,
        body_names=body_names,
        nbody_epoch=nbody_epoch,
        epoch_et=scenario.epoch,
        central_body=scenario.central_body,
        frame=scenario.frame,
        perturbations=scenario.native_perturbations if scenario.native_perturbations else None,
        raw_compat_perturbations=scenario.perturbations if scenario.perturbations else None,
    )


def _spacecraft_to_native(
    spacecraft: Spacecraft,
    burns: list[_native.ImpulsiveBurn] | None = None,
) -> PySpacecraftSpec:
    """Convert a Python Spacecraft to a Rust PySpacecraftSpec."""
    if spacecraft.state is None:
        raise ValidationError(f"Spacecraft '{spacecraft.name}' has no state. Call set_state() first.")
    sat = spacecraft.satellite
    return PySpacecraftSpec(
        name=spacecraft.name,
        y0=list(spacecraft.state.state_vector),
        mass_kg=sat.mass_kg,
        area_m2=sat.area_m2,
        cd=sat.cd,
        cr=sat.cr,
        burns=burns,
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
        self._ctx = _native.Context()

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
        time_span: tuple[float, float],
        num_points: int = 1000,
        *,
        burns: list[_native.ImpulsiveBurn] | None = None,
        diagnostics: AccelerationDiagnosticsConfig | None = None,
    ) -> PropagationResult:
        results = self.propagate_batch(
            scenario, [spacecraft], time_span, num_points,
            burns_per_spacecraft=[burns] if burns else None,
            diagnostics=diagnostics,
        )
        return results[0]

    def propagate_batch(
        self,
        scenario: Scenario,
        spacecraft_list: list[Spacecraft],
        time_span: tuple[float, float],
        num_points: int = 1000,
        *,
        burns_per_spacecraft: list[list[_native.ImpulsiveBurn] | None] | None = None,
        diagnostics: AccelerationDiagnosticsConfig | None = None,
    ) -> list[PropagationResult]:
        if not spacecraft_list:
            return []

        burns_list = burns_per_spacecraft or [None] * len(spacecraft_list)
        if len(burns_list) != len(spacecraft_list):
            raise ValidationError(
                f"burns_per_spacecraft length ({len(burns_list)}) "
                f"!= spacecraft_list length ({len(spacecraft_list)})"
            )

        # Custom ODE dynamics cannot use the batch path (uses integrate_jit)
        if isinstance(scenario.dynamics, CustomDynamics):
            return [
                self._propagate_custom(scenario, sc, time_span, num_points, diagnostics)
                for sc in spacecraft_list
            ]

        # Build native specs and delegate everything to Rust.
        scenario_spec = _scenario_to_native(scenario)
        spacecraft_specs = [
            _spacecraft_to_native(sc, sc_burns)
            for sc, sc_burns in zip(spacecraft_list, burns_list)
        ]

        diag_cfg = diagnostics or self._diagnostics
        native_diag = None
        if diag_cfg and diag_cfg.enabled:
            native_diag = NativeDiagnosticsConfig(enabled=True, max_points=diag_cfg.max_points)

        batch_result = _native.propagate_scenario_batch(
            scenario_spec,
            spacecraft_specs,
            time_span,
            num_points,
            self._ctx,
            integrator=self._build_integrator(diag_cfg),
            diagnostics=native_diag,
        )

        results: list[PropagationResult] = []
        for idx, sc in enumerate(spacecraft_list):
            native_result = batch_result.results[idx]
            if native_result is None:
                error_msg = batch_result.errors[idx]
                raise ValidationError(f"Propagation failed for '{sc.name}': {error_msg}")
            resolved_epochs = native_result.resolved_maneuver_epochs
            if hasattr(resolved_epochs, "tolist"):
                resolved_epochs = resolved_epochs.tolist()
            if resolved_epochs and len(resolved_epochs) > 0:
                resolved_epochs = [float(e) for e in resolved_epochs]
            else:
                resolved_epochs = None
            results.append(PropagationResult(
                trajectory=native_result.trajectory,
                acceleration_diagnostics=native_result.accel_diagnostics,
                resolved_maneuver_epochs=resolved_epochs,
            ))

        return results

    # -- Custom ODE (cannot batch — uses integrate_jit) ----------------------

    def _propagate_custom(
        self,
        scenario: Scenario,
        spacecraft: Spacecraft,
        time_span: tuple[float, float],
        num_points: int,
        diagnostics: AccelerationDiagnosticsConfig | None = None,
    ) -> PropagationResult:
        dynamics: CustomDynamics = scenario.dynamics  # type: ignore[assignment]
        if spacecraft.state is None:
            raise ValidationError(f"Spacecraft '{spacecraft.name}' has no state.")

        y0 = np.array(spacecraft.state.state_vector, dtype=np.float64)
        t_eval = np.linspace(time_span[0], time_span[1], num_points)

        diag_cfg = diagnostics or self._diagnostics
        max_steps = self._config.max_steps
        if diag_cfg and diag_cfg.enabled:
            max_steps = min(max_steps, _MAX_DIAGNOSTIC_POINTS)

        integrator = self._build_integrator_native(max_steps_override=max_steps)
        kwargs: dict[str, Any] = {"integrator": integrator}
        if diag_cfg and diag_cfg.enabled:
            kwargs["return_accel_diagnostics"] = True
            kwargs["diag_max_points"] = diag_cfg.max_points

        kwargs["epoch_et"] = scenario.epoch
        kwargs["central_body"] = scenario.central_body or None
        result = _native.integrate_jit(
            dynamics.equations, dynamics.constants, y0, t_eval, **kwargs,
        )
        traj = result.trajectory
        resolved_epochs = result.resolved_maneuver_epochs
        if hasattr(resolved_epochs, "tolist"):
            resolved_epochs = resolved_epochs.tolist()
        if resolved_epochs and len(resolved_epochs) > 0:
            resolved_epochs = [float(e) for e in resolved_epochs]
        else:
            resolved_epochs = None
        if resolved_epochs and traj.n_points != num_points:
            traj = traj.resample(num_points)
        return PropagationResult(
            trajectory=traj,
            acceleration_diagnostics=result.accel_diagnostics,
            resolved_maneuver_epochs=resolved_epochs,
        )

    # -- Integrator builder ---------------------------------------------------

    def _build_integrator(
        self,
        diag_cfg: AccelerationDiagnosticsConfig | None = None,
    ) -> NativeIntegrator:
        max_steps = self._config.max_steps
        if diag_cfg and diag_cfg.enabled:
            max_steps = min(max_steps, _MAX_DIAGNOSTIC_POINTS)
        return self._build_integrator_native(max_steps_override=max_steps)

    def _build_integrator_native(
        self,
        max_steps_override: int | None = None,
    ) -> NativeIntegrator:
        cfg = self._config
        max_steps = max_steps_override if max_steps_override is not None else cfg.max_steps
        return NativeIntegrator(
            method=cfg.method,
            rtol=cfg.rtol,
            atol=cfg.atol,
            max_step=cfg.max_step,
            min_step=cfg.min_step,
            max_steps=max_steps,
            order=cfg.order,
        )

    # -- Introspection -------------------------------------------------------

    def __repr__(self) -> str:
        return f"Propagator(method={self._config.method})"
