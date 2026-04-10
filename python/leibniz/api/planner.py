from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

import leibniz._native as _native

from ..core.errors import ValidationError
from .context import Context
from .scenario import Scenario
from .spacecraft import Spacecraft, SpacecraftState

BurnTrigger = _native.PyBurnTrigger
EventTrigger = _native.PyEventTrigger
ImpulsiveBurn = _native.PyImpulsiveBurn
ManeuverCommand = _native.PyManeuverCommand


@dataclass
class DeltaV:
    """Impulsive velocity change [dvx, dvy, dvz] km/s in a reference frame."""

    dvx: float
    dvy: float
    dvz: float
    frame: str = "vnb"

    def to_list(self) -> list[float]:
        return [self.dvx, self.dvy, self.dvz]


@dataclass
class PlannedBurn:
    epoch: Optional[float]
    delta_v: DeltaV
    magnitude: float


@dataclass
class StepResult:
    label: str
    delta_v: DeltaV
    n_burns: int


@dataclass
class RecipeInfo:
    name: str
    description: str
    score: float


class ManeuverPlan:
    """Executable maneuver plan that can be handed directly to propagation."""

    def __init__(
        self,
        native_plan: _native.PyManeuverPlan,
        *,
        burns: Optional[list[PlannedBurn]] = None,
    ) -> None:
        self._native_plan = native_plan
        self._burns = burns or []

    @property
    def native(self) -> _native.PyManeuverPlan:
        return self._native_plan

    @property
    def burns(self) -> list[PlannedBurn]:
        return list(self._burns)

    @property
    def burn_count(self) -> int:
        return int(self._native_plan.burn_count)

    @property
    def command_count(self) -> int:
        return self.burn_count

    @property
    def is_empty(self) -> bool:
        return self.burn_count == 0

    def __bool__(self) -> bool:
        return not self.is_empty

    def __repr__(self) -> str:
        return f"ManeuverPlan({self.command_count} commands)"


@dataclass
class PlanningReport:
    burns: list[PlannedBurn]
    total_delta_v: float
    converged: bool
    recipe_used: str
    steps: list[StepResult]
    primer_refined: bool = False


@dataclass
class PlanningResult:
    plan: ManeuverPlan
    report: PlanningReport

    @property
    def burns(self) -> list[PlannedBurn]:
        return self.report.burns

    @property
    def total_delta_v(self) -> float:
        return self.report.total_delta_v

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


class Planner:
    """Maneuver planner for a spacecraft using explicit context and typed state."""

    def __init__(self) -> None:
        self._commands: list[_native.PyManeuverCommand] = []
        self._manual_plan_burns: list[PlannedBurn] = []
        self._objectives: list[_native.PyManeuverObjective] = []
        self._constraints: _native.PyObjectiveConstraints | None = None

    @property
    def commands(self) -> list[_native.PyManeuverCommand]:
        return list(self._commands)

    @property
    def maneuver_plan(self) -> ManeuverPlan:
        return ManeuverPlan(
            _native.PyManeuverPlan(commands=list(self._commands)),
            burns=list(self._manual_plan_burns),
        )

    @property
    def objectives(self) -> list[_native.PyManeuverObjective]:
        return list(self._objectives)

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
        epoch: Optional[float] = None,
        at_periapsis: bool = False,
        at_apoapsis: bool = False,
        trigger: Optional[_native.PyEventTrigger] = None,
    ) -> Planner:
        if trigger is None:
            if at_periapsis:
                trigger = _native.PyEventTrigger.periapsis()
            elif at_apoapsis:
                trigger = _native.PyEventTrigger.apoapsis()

        if epoch is None and trigger is None:
            epoch = 0.0

        burn_trigger = (
            _native.PyBurnTrigger.event(trigger)
            if trigger is not None
            else _native.PyBurnTrigger.epoch(epoch)
        )
        burn = _native.PyImpulsiveBurn(
            dv=[dvx, dvy, dvz],
            frame=frame,
            trigger=burn_trigger,
        )
        self._commands.append(
            _native.PyManeuverCommand.impulsive(burn=burn)
        )
        self._manual_plan_burns.append(
            PlannedBurn(
                epoch=epoch,
                delta_v=DeltaV(dvx=dvx, dvy=dvy, dvz=dvz, frame=frame),
                magnitude=(dvx * dvx + dvy * dvy + dvz * dvz) ** 0.5,
            )
        )
        return self

    def add_finite_burn(
        self,
        *,
        thruster_throttles: list[tuple[str, float]],
        frame: str = "vnb",
        epoch: Optional[float] = None,
        trigger: Optional[_native.PyEventTrigger] = None,
        guidance: str = "fixed",
        direction: Optional[list[float]] = None,
        throttle: float = 1.0,
        duration_seconds: Optional[float] = None,
        stop_trigger: Optional[_native.PyEventTrigger] = None,
        until_depletion: bool = False,
    ) -> Planner:
        if trigger is None and epoch is None:
            epoch = 0.0

        burn_trigger = (
            _native.PyBurnTrigger.event(trigger)
            if trigger is not None
            else _native.PyBurnTrigger.epoch(epoch)
        )
        self._commands.append(
            _native.PyManeuverCommand.finite(
                thruster_throttles=list(thruster_throttles),
                trigger=burn_trigger,
                frame=frame,
                guidance=guidance,
                direction=direction,
                throttle=throttle,
                duration_seconds=duration_seconds,
                stop_trigger=stop_trigger,
                until_depletion=until_depletion,
            )
        )
        return self

    def add_command(self, command: _native.PyManeuverCommand) -> Planner:
        if not isinstance(command, _native.PyManeuverCommand):
            raise TypeError("command must be a _native.PyManeuverCommand")
        self._commands.append(command)
        return self

    def clear_burns(self) -> Planner:
        self._commands.clear()
        self._manual_plan_burns.clear()
        return self

    def add_objective(self, objective: _native.PyManeuverObjective) -> Planner:
        if not isinstance(objective, _native.PyManeuverObjective):
            raise TypeError("objective must be a _native.PyManeuverObjective")
        self._objectives.append(objective)
        return self

    def set_constraints(self, constraints: _native.PyObjectiveConstraints | None) -> Planner:
        if constraints is not None and not isinstance(constraints, _native.PyObjectiveConstraints):
            raise TypeError("constraints must be a _native.PyObjectiveConstraints or None")
        self._constraints = constraints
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

        burns = [
            PlannedBurn(
                epoch=burn.epoch,
                delta_v=DeltaV(
                    dvx=burn.delta_v[0],
                    dvy=burn.delta_v[1],
                    dvz=burn.delta_v[2],
                ),
                magnitude=burn.magnitude,
            )
            for burn in result.burns
        ]
        plan = ManeuverPlan(result.plan, burns=burns)
        report = PlanningReport(
            burns=burns,
            total_delta_v=result.total_delta_v,
            converged=result.converged,
            recipe_used=result.recipe_used,
            steps=[
                StepResult(
                    label=step.label,
                    delta_v=DeltaV(dvx=0.0, dvy=0.0, dvz=step.delta_v),
                    n_burns=step.n_burns,
                )
                for step in result.steps
            ],
            primer_refined=getattr(result, "primer_refined", False),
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
