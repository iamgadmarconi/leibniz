from typing import Any, Optional

import leibniz._native as _native

from ..core.errors import ValidationError
from ..types.models.epoch import Epoch, EpochWithFrame
from ..types.models.frames import ReferenceFrame
from ..types.models.maneuvers import (
    ManeuverObjective,
    ObjectiveConstraints,
    PlannedBurn,
    RecipeInfo,
    StepResult,
)
from ..types.models.state import DeltaV
from ..types.specs.burns import BaseBurnSpec, ImpulsiveBurnSpec, ContinuousBurnSpec
from ..types.specs.events import EventCondition, EventTriggerSpec
from .scenario import Scenario
from .spacecraft import Spacecraft


class ManeuverPlan:
    """Result of an objective planning operation."""

    def __init__(
        self,
        burns: list[PlannedBurn],
        total_delta_v: float,
        converged: bool,
        recipe_used: str,
        steps: list[StepResult],
    ) -> None:
        self._burns = burns
        self._total_delta_v = total_delta_v
        self._converged = converged
        self._recipe_used = recipe_used
        self._steps = steps

    @property
    def burns(self) -> list[PlannedBurn]:
        return list(self._burns)

    @property
    def total_delta_v(self) -> float:
        return self._total_delta_v

    @property
    def converged(self) -> bool:
        return self._converged

    @property
    def recipe_used(self) -> str:
        return self._recipe_used

    @property
    def steps(self) -> list[StepResult]:
        return list(self._steps)

    def to_burn_specs(self) -> list[BaseBurnSpec]:
        """Convert planned burns back to BaseBurnSpec list for re-propagation."""
        return [
            ImpulsiveBurnSpec(
                delta_v=burn.delta_v,
                epoch_with_frame=EpochWithFrame(
                    epoch=burn.epoch,
                    frame=ReferenceFrame.ECLIPJ2000,
                ),
            )
            for burn in self._burns
        ]

    def __repr__(self) -> str:
        status = "converged" if self._converged else "not converged"
        return (
            f"ManeuverPlan({status}, dv={self._total_delta_v:.4f} km/s, "
            f"{len(self._burns)} burns, recipe={self._recipe_used!r})"
        )


class Planner:
    """Maneuver planner for a spacecraft.

    The Planner is the control layer - it manages burns (scheduled or
    event-triggered) and objectives (high-level goals the native solver
    resolves into burn sequences).

    A Planner is associated with a specific spacecraft but is not owned
    by it. The Simulation wires planners to spacecraft.

    Usage::

        planner = Planner()

        # Manual burns
        planner.add_impulsive_burn(0.0, 0.1, 0.0)
        planner.add_impulsive_burn(0.0, -0.05, 0.0, at_periapsis=True)

        # Or objective-based planning
        planner.add_objective(
            ElementTargetingObjective(target_km=500, is_altitude=True)
        )
        plan = planner.solve(scenario, spacecraft)
    """

    def __init__(self) -> None:
        self._burns: list[BaseBurnSpec] = []
        self._objectives: list[ManeuverObjective] = []
        self._constraints: Optional[ObjectiveConstraints] = None

    # -- Properties ----------------------------------------------------------

    @property
    def burns(self) -> list[BaseBurnSpec]:
        return list(self._burns)

    @property
    def objectives(self) -> list[ManeuverObjective]:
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
        frame: ReferenceFrame = ReferenceFrame.VNB,
        epoch: Optional[Epoch] = None,
        at_periapsis: bool = False,
        at_apoapsis: bool = False,
        trigger: Optional[EventTriggerSpec] = None,
    ) -> Planner:
        epoch_with_frame = None
        if epoch is not None:
            epoch_with_frame = EpochWithFrame(epoch=epoch, frame=frame)

        if trigger is None:
            if at_periapsis:
                trigger = EventTriggerSpec(condition=EventCondition.PERIAPSIS)
            elif at_apoapsis:
                trigger = EventTriggerSpec(condition=EventCondition.APOAPSIS)

        self._burns.append(
            ImpulsiveBurnSpec(
                delta_v=DeltaV(dvx=dvx, dvy=dvy, dvz=dvz, frame=frame),
                epoch_with_frame=epoch_with_frame,
                trigger=trigger,
            )
        )
        return self

    def add_continuous_burn(
        self,
        dvx: float,
        dvy: float,
        dvz: float,
        duration: float,
        *,
        frame: ReferenceFrame = ReferenceFrame.VNB,
        epoch: Optional[Epoch] = None,
        trigger: Optional[EventTriggerSpec] = None,
    ) -> Planner:
        epoch_with_frame = None
        if epoch is not None:
            epoch_with_frame = EpochWithFrame(epoch=epoch, frame=frame)

        self._burns.append(
            ContinuousBurnSpec(
                delta_v=DeltaV(dvx=dvx, dvy=dvy, dvz=dvz, frame=frame),
                duration=duration,
                epoch_with_frame=epoch_with_frame,
                trigger=trigger,
            )
        )
        return self

    def clear_burns(self) -> Planner:
        self._burns.clear()
        return self

    # -- Objectives ----------------------------------------------------------

    def add_objective(self, objective: ManeuverObjective) -> Planner:
        self._objectives.append(objective)
        return self

    def set_constraints(self, constraints: ObjectiveConstraints) -> Planner:
        self._constraints = constraints
        return self

    def clear_objectives(self) -> Planner:
        self._objectives.clear()
        self._constraints = None
        return self

    # -- Solve ---------------------------------------------------------------

    def solve(
        self,
        scenario: Scenario,
        spacecraft: Spacecraft,
        strategy: str = "auto",
    ) -> ManeuverPlan:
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

        # Build context from scenario + spacecraft
        context = self._build_context(scenario, spacecraft)

        # Build objective - single or sequence
        if len(self._objectives) == 1:
            objective_dict = self._objectives[0].model_dump()
        else:
            objective_dict = {
                "type": "sequence",
                "objectives": [o.model_dump() for o in self._objectives],
            }

        # Build constraints
        constraints_dict = self._constraints.model_dump() if self._constraints else {}

        result = _native.plan_objective(
            objective_dict, context, constraints_dict, strategy,
        )

        return ManeuverPlan(
            burns=[
                PlannedBurn(
                    epoch=b.epoch,
                    delta_v=DeltaV(dvx=b.delta_v[0], dvy=b.delta_v[1], dvz=b.delta_v[2]),
                    magnitude=b.magnitude,
                )
                for b in result.burns
            ],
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
        )

    def list_recipes(
        self,
        scenario: Scenario,
        spacecraft: Spacecraft,
    ) -> list[RecipeInfo]:
        """List available solver recipes for the current objectives and context."""
        if not self._objectives:
            raise ValidationError("No objectives set. Call add_objective() first.")

        context = self._build_context(scenario, spacecraft)

        objective_dict = self._objectives[0].model_dump() if len(self._objectives) == 1 else {
            "type": "sequence",
            "objectives": [o.model_dump() for o in self._objectives],
        }

        result = _native.list_available_recipes(objective_dict, context)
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
            context["epoch"] = scenario.epoch.value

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
