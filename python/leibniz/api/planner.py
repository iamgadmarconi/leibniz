from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Optional

import leibniz._native as _native

from ..core.errors import ValidationError
from .scenario import Scenario
from .spacecraft import Spacecraft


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
    def is_empty(self) -> bool:
        return self.burn_count == 0

    def __bool__(self) -> bool:
        return not self.is_empty

    def __repr__(self) -> str:
        return f"ManeuverPlan({self.burn_count} burns)"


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
    """Maneuver planner for a spacecraft.

    The Planner is the control layer - it manages burns (scheduled or
    event-triggered) and objectives (high-level goals the native solver
    resolves into burn sequences).

    A Planner is associated with a specific spacecraft but is not owned
    by it. The Simulation wires planners to spacecraft.

    Objectives are plain dicts matching the native schema, e.g.::

        planner.add_objective({"type": "set_apoapsis", "target_km": 500, "is_altitude": True})
        planner.add_objective({"type": "circularize"})

    Usage::

        planner = Planner()

        # Manual burns
        planner.add_impulsive_burn(0.0, 0.1, 0.0)
        planner.add_impulsive_burn(0.0, -0.05, 0.0, at_periapsis=True)

        # Or objective-based planning
        planner.add_objective({"type": "set_apoapsis", "target_km": 500, "is_altitude": True})
        plan = planner.solve(scenario, spacecraft)
    """

    def __init__(self) -> None:
        self._burns: list[_native.ImpulsiveBurn] = []
        self._manual_plan_burns: list[PlannedBurn] = []
        self._objectives: list[dict] = []
        self._constraints: Optional[dict] = None

    # -- Properties ----------------------------------------------------------

    @property
    def burns(self) -> list[_native.ImpulsiveBurn]:
        return list(self._burns)

    @property
    def maneuver_plan(self) -> ManeuverPlan:
        return ManeuverPlan(
            _native.PyManeuverPlan(burns=list(self._burns)),
            burns=list(self._manual_plan_burns),
        )

    @property
    def objectives(self) -> list[dict]:
        return list(self._objectives)

    @property
    def has_burns(self) -> bool:
        return len(self._burns) > 0

    @property
    def has_objectives(self) -> bool:
        return len(self._objectives) > 0

    # -- Burns ---------------------------------------------------------------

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
        trigger: Optional[_native.EventCondition] = None,
    ) -> Planner:
        if trigger is None:
            if at_periapsis:
                trigger = _native.EventCondition.periapsis()
            elif at_apoapsis:
                trigger = _native.EventCondition.apoapsis()

        # Default to epoch=0.0 if neither epoch nor trigger specified.
        if epoch is None and trigger is None:
            epoch = 0.0

        self._burns.append(
            _native.ImpulsiveBurn(
                dv=[dvx, dvy, dvz],
                frame=frame,
                epoch=epoch,
                trigger=trigger,
            )
        )
        self._manual_plan_burns.append(
            PlannedBurn(
                epoch=epoch,
                delta_v=DeltaV(dvx=dvx, dvy=dvy, dvz=dvz, frame=frame),
                magnitude=(dvx * dvx + dvy * dvy + dvz * dvz) ** 0.5,
            )
        )
        return self

    def clear_burns(self) -> Planner:
        self._burns.clear()
        self._manual_plan_burns.clear()
        return self

    # -- Objectives ----------------------------------------------------------

    def add_objective(self, objective: dict) -> Planner:
        self._objectives.append(objective)
        return self

    def set_constraints(self, constraints: dict) -> Planner:
        self._constraints = constraints
        return self

    def clear_objectives(self) -> Planner:
        self._objectives.clear()
        self._constraints = None
        return self

    # -- Internal helpers ----------------------------------------------------

    def _build_objective_dict(self) -> dict:
        """Collapse objectives into a single dict (or sequence wrapper)."""
        if len(self._objectives) == 1:
            return self._objectives[0]
        return {"type": "sequence", "objectives": list(self._objectives)}

    # -- Solve ---------------------------------------------------------------

    def solve(
        self,
        scenario: Scenario,
        spacecraft: Spacecraft,
        strategy: str = "auto",
    ) -> PlanningResult:
        """Solve objectives into a burn plan using the native planner.

        Requires at least one objective. Uses the spacecraft's current state
        and the scenario's dynamics as context for the solver.
        """
        if not self._objectives:
            raise ValidationError("No objectives to solve. Call add_objective() first.")
        if spacecraft.state is None:
            raise ValidationError(f"Spacecraft '{spacecraft.name}' has no state.")
        if scenario.dynamics is None:
            raise ValidationError("Scenario has no dynamics set.")

        context = self._build_context(scenario, spacecraft)
        objective_dict = self._build_objective_dict()
        constraints_dict = self._constraints or {}

        result = _native.plan_objective(
            objective_dict, context, constraints_dict, strategy,
        )

        burns = [
            PlannedBurn(
                epoch=b.epoch,
                delta_v=DeltaV(dvx=b.delta_v[0], dvy=b.delta_v[1], dvz=b.delta_v[2]),
                magnitude=b.magnitude,
            )
            for b in result.burns
        ]
        plan = ManeuverPlan(result.plan, burns=burns)
        report = PlanningReport(
            burns=burns,
            total_delta_v=result.total_delta_v,
            converged=result.converged,
            recipe_used=result.recipe_used,
            steps=[
                StepResult(
                    label=s.label,
                    delta_v=DeltaV(dvx=0.0, dvy=0.0, dvz=s.delta_v),
                    n_burns=s.n_burns,
                )
                for s in result.steps
            ],
            primer_refined=getattr(result, "primer_refined", False),
        )
        return PlanningResult(plan=plan, report=report)

    def list_recipes(
        self,
        scenario: Scenario,
        spacecraft: Spacecraft,
    ) -> list[RecipeInfo]:
        """List available solver recipes for the current objectives and context."""
        if not self._objectives:
            raise ValidationError("No objectives set. Call add_objective() first.")

        context = self._build_context(scenario, spacecraft)
        result = _native.list_available_recipes(self._build_objective_dict(), context)
        return [RecipeInfo(**r) for r in result]

    # -- Context builder -----------------------------------------------------

    def _build_context(self, scenario: Scenario, spacecraft: Spacecraft) -> dict[str, Any]:
        dynamics = scenario.dynamics
        state = spacecraft.state

        context: dict[str, Any] = {
            "initial_state": state.state_vector,
            "state_type": "cartesian",
            "dynamics_mode": dynamics.type,
        }

        if scenario.epoch is not None:
            context["epoch"] = scenario.epoch

        # Resolve mu from dynamics
        if hasattr(dynamics, "mu") and dynamics.mu is not None:
            context["mu"] = dynamics.mu

        # Central body info
        cb = scenario.central_body
        if cb:
            context["central_body"] = cb
            body = scenario.bodies.get(cb)
            if body and body.radius_km:
                context["central_body_radius"] = body.radius_km

        # Body names for SOI resolution
        if scenario.body_names:
            context["body_names"] = scenario.body_names

        return context

    # -- Introspection -------------------------------------------------------

    def __repr__(self) -> str:
        return (
            f"Planner({len(self._burns)} burns, "
            f"{len(self._objectives)} objectives)"
        )
