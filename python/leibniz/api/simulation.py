from typing import Optional

from ..core.errors import NativeError, ValidationError
from .context import Context
from .planner import Planner
from .propagator import PropagationResponse, Propagator
from .scenario import Scenario
from .spacecraft import Spacecraft, SpacecraftState


class Simulation:
    """Top-level simulation orchestrator.

    Composes a Scenario, one or more Spacecraft objects, and a Propagator.

    Usage::

        scenario = (
            Scenario(epoch=0.0)
            .add_body("earth")
            .set_two_body(body="earth")
        )

        simulation = Simulation(scenario, ctx=Context())
        simulation.add_spacecraft(Spacecraft("sat-1"), state)
        responses = simulation.run(time_span=(0, 86400))

        trajectory = responses["sat-1"].trajectory
    """

    def __init__(
        self,
        scenario: Scenario,
        *,
        ctx: Context,
        propagator: Optional[Propagator] = None,
    ) -> None:
        self._scenario = scenario
        self._ctx = ctx
        self._propagator = propagator or Propagator()
        self._spacecraft: dict[str, Spacecraft] = {}
        self._states: dict[str, SpacecraftState] = {}
        self._planners: dict[str, Planner] = {}

    @property
    def scenario(self) -> Scenario:
        return self._scenario

    @property
    def propagator(self) -> Propagator:
        return self._propagator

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
    ) -> "Simulation":
        if sc.name in self._spacecraft:
            raise ValidationError(f"Spacecraft '{sc.name}' already in simulation.")
        self._spacecraft[sc.name] = sc
        self._states[sc.name] = state
        if planner is not None:
            self._planners[sc.name] = planner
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
            raise ValidationError(f"Spacecraft '{spacecraft_name}' not in simulation.")
        self._planners[spacecraft_name] = planner
        return self

    def get_spacecraft(self, name: str) -> Spacecraft:
        spacecraft = self._spacecraft.get(name)
        if spacecraft is None:
            raise ValidationError(f"Spacecraft '{name}' not in simulation.")
        return spacecraft

    def get_planner(self, spacecraft_name: str) -> Optional[Planner]:
        return self._planners.get(spacecraft_name)

    def run(
        self,
        time_span: tuple[float, float],
        num_points: int = 1000,
        *,
        max_threads: int | None = None,
    ) -> dict[str, PropagationResponse]:
        """Propagate all spacecraft and return canonical responses keyed by name."""
        if not self._spacecraft:
            raise ValidationError("No spacecraft in simulation. Call add_spacecraft() first.")

        names = list(self._spacecraft.keys())
        spacecraft_list = list(self._spacecraft.values())
        states = [self._states[name] for name in names]
        maneuver_plans = [
            planner.maneuver_plan if (planner := self._planners.get(name)) and planner.has_burns else None
            for name in names
        ]

        batch_response = self._propagator.propagate_batch(
            self._scenario,
            spacecraft_list,
            states,
            time_span,
            num_points,
            ctx=self._ctx,
            maneuver_plans_per_spacecraft=maneuver_plans,
            max_threads=max_threads,
        )

        failures = [
            (name, item.error)
            for name, item in zip(names, batch_response.results)
            if getattr(item, "error", None) is not None
        ]
        if failures:
            failure_text = ", ".join(f"{name}: {error}" for name, error in failures)
            raise NativeError(f"Simulation propagation failed for {failure_text}")

        return {
            name: item.response
            for name, item in zip(names, batch_response.results)
            if getattr(item, "response", None) is not None
        }

    def __repr__(self) -> str:
        sc_names = ", ".join(self._spacecraft.keys()) or "none"
        dynamics = self._scenario.dynamics
        dyn_str = dynamics.type if dynamics else "none"
        return f"Simulation(dynamics={dyn_str}, spacecraft=[{sc_names}])"
