from __future__ import annotations

from dataclasses import dataclass
from typing import Any

import leibniz._native as _native

from ..core.errors import ValidationError
from .context import Context
from .objectives import (
    ManeuverObjective,
    ObjectiveConstraints,
    _unwrap_constraints,
    _unwrap_objective,
)
from .scenario import Scenario
from .spacecraft import Spacecraft, SpacecraftState


def _unwrap_event_trigger(
    trigger: EventTrigger | _native.PyEventTrigger,
) -> _native.PyEventTrigger:
    if isinstance(trigger, EventTrigger):
        return trigger.native
    if isinstance(trigger, _native.PyEventTrigger):
        return trigger
    raise TypeError("trigger must be an EventTrigger")


def _unwrap_burn_trigger(
    trigger: BurnTrigger | _native.PyBurnTrigger,
) -> _native.PyBurnTrigger:
    if isinstance(trigger, BurnTrigger):
        return trigger.native
    if isinstance(trigger, _native.PyBurnTrigger):
        return trigger
    raise TypeError("trigger must be a BurnTrigger")


def _unwrap_impulsive_burn(
    burn: ImpulsiveBurn | _native.PyImpulsiveBurn,
) -> _native.PyImpulsiveBurn:
    if isinstance(burn, ImpulsiveBurn):
        return burn.native
    if isinstance(burn, _native.PyImpulsiveBurn):
        return burn
    raise TypeError("burn must be an ImpulsiveBurn")


def _unwrap_command(
    command: ManeuverCommand | _native.PyManeuverCommand,
) -> _native.PyManeuverCommand:
    if isinstance(command, ManeuverCommand):
        return command.native
    if isinstance(command, _native.PyManeuverCommand):
        return command
    raise TypeError("command must be a ManeuverCommand")


class EventTrigger:
    """Public event-trigger wrapper around the native DTO."""

    def __init__(self, native_trigger: _native.PyEventTrigger) -> None:
        self._native_trigger = native_trigger

    @property
    def native(self) -> _native.PyEventTrigger:
        return self._native_trigger

    @classmethod
    def periapsis(
        cls,
        *,
        occurrence: int | None = None,
        offset: float | None = None,
        window: list[float] | tuple[float, float] | None = None,
    ) -> EventTrigger:
        return cls(
            _native.PyEventTrigger.periapsis(
                occurrence=occurrence,
                offset=offset,
                window=window,
            )
        )

    @classmethod
    def apoapsis(
        cls,
        *,
        occurrence: int | None = None,
        offset: float | None = None,
        window: list[float] | tuple[float, float] | None = None,
    ) -> EventTrigger:
        return cls(
            _native.PyEventTrigger.apoapsis(
                occurrence=occurrence,
                offset=offset,
                window=window,
            )
        )

    @classmethod
    def ascending_node(
        cls,
        *,
        occurrence: int | None = None,
        offset: float | None = None,
        window: list[float] | tuple[float, float] | None = None,
    ) -> EventTrigger:
        return cls(
            _native.PyEventTrigger.ascending_node(
                occurrence=occurrence,
                offset=offset,
                window=window,
            )
        )

    @classmethod
    def descending_node(
        cls,
        *,
        occurrence: int | None = None,
        offset: float | None = None,
        window: list[float] | tuple[float, float] | None = None,
    ) -> EventTrigger:
        return cls(
            _native.PyEventTrigger.descending_node(
                occurrence=occurrence,
                offset=offset,
                window=window,
            )
        )

    @classmethod
    def true_anomaly(
        cls,
        angle_deg: float,
        *,
        occurrence: int | None = None,
        offset: float | None = None,
        window: list[float] | tuple[float, float] | None = None,
    ) -> EventTrigger:
        return cls(
            _native.PyEventTrigger.true_anomaly(
                angle_deg,
                occurrence=occurrence,
                offset=offset,
                window=window,
            )
        )

    @classmethod
    def radius(
        cls,
        radius_km: float,
        *,
        direction: str = "either",
        occurrence: int | None = None,
        offset: float | None = None,
        window: list[float] | tuple[float, float] | None = None,
    ) -> EventTrigger:
        return cls(
            _native.PyEventTrigger.radius(
                radius_km,
                direction=direction,
                occurrence=occurrence,
                offset=offset,
                window=window,
            )
        )

    @classmethod
    def closest_approach(
        cls,
        body: str,
        *,
        occurrence: int | None = None,
        offset: float | None = None,
        window: list[float] | tuple[float, float] | None = None,
    ) -> EventTrigger:
        return cls(
            _native.PyEventTrigger.closest_approach(
                body,
                occurrence=occurrence,
                offset=offset,
                window=window,
            )
        )

    @classmethod
    def soi_entry(
        cls,
        body: str,
        *,
        occurrence: int | None = None,
        offset: float | None = None,
        window: list[float] | tuple[float, float] | None = None,
    ) -> EventTrigger:
        return cls(
            _native.PyEventTrigger.soi_entry(
                body,
                occurrence=occurrence,
                offset=offset,
                window=window,
            )
        )

    @classmethod
    def soi_exit(
        cls,
        body: str,
        *,
        occurrence: int | None = None,
        offset: float | None = None,
        window: list[float] | tuple[float, float] | None = None,
    ) -> EventTrigger:
        return cls(
            _native.PyEventTrigger.soi_exit(
                body,
                occurrence=occurrence,
                offset=offset,
                window=window,
            )
        )

    @classmethod
    def eclipse_entry(
        cls,
        body: str,
        sun: str,
        *,
        occurrence: int | None = None,
        offset: float | None = None,
        window: list[float] | tuple[float, float] | None = None,
    ) -> EventTrigger:
        return cls(
            _native.PyEventTrigger.eclipse_entry(
                body,
                sun,
                occurrence=occurrence,
                offset=offset,
                window=window,
            )
        )

    @classmethod
    def eclipse_exit(
        cls,
        body: str,
        sun: str,
        *,
        occurrence: int | None = None,
        offset: float | None = None,
        window: list[float] | tuple[float, float] | None = None,
    ) -> EventTrigger:
        return cls(
            _native.PyEventTrigger.eclipse_exit(
                body,
                sun,
                occurrence=occurrence,
                offset=offset,
                window=window,
            )
        )

    def __repr__(self) -> str:
        return repr(self._native_trigger)


class BurnTrigger:
    """Public burn-trigger wrapper around the native DTO."""

    def __init__(self, native_trigger: _native.PyBurnTrigger) -> None:
        self._native_trigger = native_trigger

    @property
    def native(self) -> _native.PyBurnTrigger:
        return self._native_trigger

    @property
    def kind(self) -> str:
        return str(self._native_trigger.kind)

    @classmethod
    def epoch(cls, epoch: float) -> BurnTrigger:
        return cls(_native.PyBurnTrigger.epoch(epoch))

    @classmethod
    def event(
        cls,
        trigger: EventTrigger | _native.PyEventTrigger,
    ) -> BurnTrigger:
        return cls(_native.PyBurnTrigger.event(_unwrap_event_trigger(trigger)))

    def __repr__(self) -> str:
        return repr(self._native_trigger)


class ImpulsiveBurn:
    """Public impulsive-burn wrapper around the native DTO."""

    def __init__(
        self,
        dv: list[float] | tuple[float, float, float],
        *,
        frame: str,
        trigger: BurnTrigger | _native.PyBurnTrigger,
        body: str | None = None,
        frame_origin: str | None = None,
    ) -> None:
        self._native_burn = _native.PyImpulsiveBurn(
            dv=list(dv),
            frame=frame,
            trigger=_unwrap_burn_trigger(trigger),
            body=body,
            frame_origin=frame_origin,
        )

    @property
    def native(self) -> _native.PyImpulsiveBurn:
        return self._native_burn

    @property
    def delta_v(self) -> list[float]:
        return list(self._native_burn.delta_v)

    @property
    def frame(self):
        return self._native_burn.frame

    def __repr__(self) -> str:
        return repr(self._native_burn)


class ManeuverCommand:
    """Public maneuver-command wrapper around the native DTO."""

    def __init__(self, native_command: _native.PyManeuverCommand) -> None:
        self._native_command = native_command

    @property
    def native(self) -> _native.PyManeuverCommand:
        return self._native_command

    @property
    def kind(self) -> str:
        return str(self._native_command.kind)

    @classmethod
    def impulsive(
        cls,
        burn: ImpulsiveBurn | _native.PyImpulsiveBurn,
    ) -> ManeuverCommand:
        return cls(_native.PyManeuverCommand.impulsive(burn=_unwrap_impulsive_burn(burn)))

    @classmethod
    def finite(
        cls,
        *,
        thruster_throttles: list[tuple[str, float]],
        trigger: BurnTrigger | _native.PyBurnTrigger,
        frame: str = "vnb",
        body: str | None = None,
        frame_origin: str | None = None,
        guidance: str = "fixed",
        direction: list[float] | tuple[float, float, float] | None = None,
        throttle: float = 1.0,
        duration_seconds: float | None = None,
        stop_trigger: EventTrigger | _native.PyEventTrigger | None = None,
        until_depletion: bool = False,
    ) -> ManeuverCommand:
        return cls(
            _native.PyManeuverCommand.finite(
                thruster_throttles=list(thruster_throttles),
                trigger=_unwrap_burn_trigger(trigger),
                frame=frame,
                guidance=guidance,
                direction=None if direction is None else list(direction),
                throttle=throttle,
                duration_seconds=duration_seconds,
                stop_trigger=(
                    None if stop_trigger is None else _unwrap_event_trigger(stop_trigger)
                ),
                until_depletion=until_depletion,
                body=body,
                frame_origin=frame_origin,
            )
        )

    def __repr__(self) -> str:
        return repr(self._native_command)


@dataclass
class StepResult:
    label: str
    delta_v: float
    command_count: int


@dataclass
class RecipeInfo:
    name: str
    description: str
    score: float


class ManeuverPlan:
    """Executable maneuver plan that can be handed directly to propagation."""

    def __init__(self, native_plan: _native.PyManeuverPlan) -> None:
        self._native_plan = native_plan

    @property
    def native(self) -> _native.PyManeuverPlan:
        return self._native_plan

    @property
    def command_count(self) -> int:
        return int(self._native_plan.command_count)

    @property
    def commands(self) -> list[ManeuverCommand]:
        return [ManeuverCommand(command) for command in self._native_plan.commands]

    @property
    def is_empty(self) -> bool:
        return self.command_count == 0

    def __bool__(self) -> bool:
        return not self.is_empty

    def __repr__(self) -> str:
        return f"ManeuverPlan({self.command_count} commands)"


@dataclass
class PlanningReport:
    converged: bool
    recipe_used: str
    steps: list[StepResult]
    primer_refined: bool = False
    diagnostics: Any | None = None
    element_targets: list[Any] | None = None
    capture_body: str | None = None


@dataclass
class PlanningResult:
    plan: ManeuverPlan
    report: PlanningReport

    @property
    def converged(self) -> bool:
        return self.report.converged

    @property
    def recipe_used(self) -> str:
        return self.report.recipe_used

    @property
    def steps(self) -> list[StepResult]:
        return self.report.steps

    @property
    def primer_refined(self) -> bool:
        return self.report.primer_refined

    @property
    def diagnostics(self) -> Any | None:
        return self.report.diagnostics

    @property
    def element_targets(self) -> list[Any] | None:
        return self.report.element_targets

    @property
    def capture_body(self) -> str | None:
        return self.report.capture_body


class Planner:
    """Maneuver planner for a spacecraft using explicit context and typed state."""

    def __init__(self) -> None:
        self._commands: list[_native.PyManeuverCommand] = []
        self._objectives: list[_native.PyManeuverObjective] = []
        self._constraints: _native.PyObjectiveConstraints | None = None

    @property
    def commands(self) -> list[ManeuverCommand]:
        return [ManeuverCommand(command) for command in self._commands]

    @property
    def maneuver_plan(self) -> ManeuverPlan:
        return ManeuverPlan(_native.PyManeuverPlan(commands=list(self._commands)))

    @property
    def objectives(self) -> list[ManeuverObjective]:
        return [ManeuverObjective(objective) for objective in self._objectives]

    @property
    def has_burns(self) -> bool:
        return len(self._commands) > 0

    @property
    def has_objectives(self) -> bool:
        return len(self._objectives) > 0

    def add_impulsive_burn(
        self,
        dvx: float,
        dvy: float,
        dvz: float,
        *,
        frame: str = "vnb",
        epoch: float | None = None,
        at_periapsis: bool = False,
        at_apoapsis: bool = False,
        trigger: EventTrigger | _native.PyEventTrigger | None = None,
    ) -> Planner:
        resolved_trigger = trigger
        if resolved_trigger is None:
            if at_periapsis:
                resolved_trigger = EventTrigger.periapsis()
            elif at_apoapsis:
                resolved_trigger = EventTrigger.apoapsis()

        if epoch is None and resolved_trigger is None:
            epoch = 0.0

        burn_trigger = (
            BurnTrigger.event(resolved_trigger)
            if resolved_trigger is not None
            else BurnTrigger.epoch(epoch)
        )
        burn = ImpulsiveBurn(
            [dvx, dvy, dvz],
            frame=frame,
            trigger=burn_trigger,
        )
        self._commands.append(ManeuverCommand.impulsive(burn).native)
        return self

    def add_finite_burn(
        self,
        *,
        thruster_throttles: list[tuple[str, float]],
        frame: str = "vnb",
        body: str | None = None,
        frame_origin: str | None = None,
        epoch: float | None = None,
        trigger: EventTrigger | _native.PyEventTrigger | None = None,
        guidance: str = "fixed",
        direction: list[float] | None = None,
        throttle: float = 1.0,
        duration_seconds: float | None = None,
        stop_trigger: EventTrigger | _native.PyEventTrigger | None = None,
        until_depletion: bool = False,
    ) -> Planner:
        if trigger is None and epoch is None:
            epoch = 0.0

        burn_trigger = (
            BurnTrigger.event(trigger)
            if trigger is not None
            else BurnTrigger.epoch(epoch)
        )
        self._commands.append(
            ManeuverCommand.finite(
                thruster_throttles=list(thruster_throttles),
                trigger=burn_trigger,
                frame=frame,
                body=body,
                frame_origin=frame_origin,
                guidance=guidance,
                direction=direction,
                throttle=throttle,
                duration_seconds=duration_seconds,
                stop_trigger=stop_trigger,
                until_depletion=until_depletion,
            ).native
        )
        return self

    def add_command(
        self,
        command: ManeuverCommand | _native.PyManeuverCommand,
    ) -> Planner:
        self._commands.append(_unwrap_command(command))
        return self

    def clear_burns(self) -> Planner:
        self._commands.clear()
        return self

    def add_objective(
        self,
        objective: ManeuverObjective | _native.PyManeuverObjective,
    ) -> Planner:
        self._objectives.append(_unwrap_objective(objective))
        return self

    def set_constraints(
        self,
        constraints: ObjectiveConstraints | _native.PyObjectiveConstraints | None,
    ) -> Planner:
        self._constraints = _unwrap_constraints(constraints)
        return self

    def clear_objectives(self) -> Planner:
        self._objectives.clear()
        self._constraints = None
        return self

    def _build_objective(self) -> _native.PyManeuverObjective:
        if len(self._objectives) == 1:
            return self._objectives[0]
        return _native.PyManeuverObjective.sequence(list(self._objectives))

    def _build_strategy(self, strategy: str) -> _native.PySolverStrategy | None:
        normalized = strategy.lower()
        if normalized == "auto":
            return None
        if normalized == "analytical":
            return _native.PySolverStrategy.Analytical
        if normalized == "local":
            return _native.PySolverStrategy.Local
        if normalized == "global":
            return _native.PySolverStrategy.Global
        if normalized == "hybrid":
            return _native.PySolverStrategy.Hybrid
        raise ValidationError(f"Unknown solver strategy '{strategy}'")

    def solve(
        self,
        scenario: Scenario,
        spacecraft: Spacecraft,
        state: SpacecraftState,
        *,
        ctx: Context,
        strategy: str = "auto",
    ) -> PlanningResult:
        if not self._objectives:
            raise ValidationError("No objectives to solve. Call add_objective() first.")
        if scenario.dynamics is None:
            raise ValidationError("Scenario has no dynamics set.")

        scenario_spec, spacecraft_spec, state_spec, prior_plan = self._transport_inputs(
            scenario, spacecraft, state
        )
        result = _native.plan_objective(
            scenario_spec,
            spacecraft_spec,
            state_spec,
            prior_plan,
            self._build_objective(),
            self._constraints,
            self._build_strategy(strategy),
            ctx.native,
        )

        plan = ManeuverPlan(result.plan)
        native_report = result.report
        report = PlanningReport(
            converged=native_report.converged,
            recipe_used=native_report.recipe_used,
            steps=[
                StepResult(
                    label=step.label,
                    delta_v=step.delta_v,
                    command_count=step.command_count,
                )
                for step in native_report.steps
            ],
            primer_refined=native_report.primer_refined,
            diagnostics=native_report.diagnostics,
            element_targets=native_report.element_targets,
            capture_body=native_report.capture_body,
        )
        return PlanningResult(plan=plan, report=report)

    def list_recipes(
        self,
        scenario: Scenario,
        spacecraft: Spacecraft,
        state: SpacecraftState,
        *,
        ctx: Context,
    ) -> list[RecipeInfo]:
        if not self._objectives:
            raise ValidationError("No objectives set. Call add_objective() first.")

        scenario_spec, spacecraft_spec, state_spec, prior_plan = self._transport_inputs(
            scenario, spacecraft, state
        )
        result = _native.list_available_recipes(
            scenario_spec,
            spacecraft_spec,
            state_spec,
            prior_plan,
            self._build_objective(),
            ctx.native,
        )
        return [
            RecipeInfo(
                name=item["name"] if isinstance(item, dict) else item.name,
                description=item["description"] if isinstance(item, dict) else item.description,
                score=item["score"] if isinstance(item, dict) else item.score,
            )
            for item in result
        ]

    def _transport_inputs(
        self,
        scenario: Scenario,
        spacecraft: Spacecraft,
        state: SpacecraftState,
    ) -> tuple[
        _native.PyScenarioSpec,
        _native.PySpacecraftSpec,
        _native.PySpacecraftState,
        _native.PyManeuverPlan | None,
    ]:
        prior_plan = self.maneuver_plan.native if self._commands else None
        return (
            scenario.to_native_spec(),
            spacecraft.to_native_spec(),
            state.to_native_state(),
            prior_plan,
        )

    def __repr__(self) -> str:
        return f"Planner({len(self._commands)} burns, {len(self._objectives)} objectives)"


__all__ = [
    "BurnTrigger",
    "EventTrigger",
    "ImpulsiveBurn",
    "ManeuverCommand",
    "ManeuverPlan",
    "Planner",
    "PlanningReport",
    "PlanningResult",
    "RecipeInfo",
    "StepResult",
]
