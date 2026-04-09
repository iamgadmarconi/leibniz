from typing import Optional

import leibniz._native as _native

from ..core.errors import ValidationError
from .context import Context
from .scenario import Scenario
from .elements import CartesianElements, KeplerianElements, to_keplerian_series
from .frames import Frames, GroundTrack
from .planner import Planner
from .propagator import Propagator
from .results import TrajectoryResult
from .spacecraft import Spacecraft, SpacecraftState


class SimulationResult:
    """Result of a simulation run, keyed by spacecraft name.

    Provides rich trajectory wrappers with numpy-backed analysis helpers,
    plus bound element conversion and frame transformations using context
    from the scenario that produced this result.
    """

    def __init__(
        self,
        trajectories: dict[str, _native.Trajectory],
        scenario: Scenario,
        ctx: Context,
        acceleration_diagnostics: Optional[dict[str, _native.AccelerationDiagnostics]] = None,
        resolved_maneuver_epochs: Optional[dict[str, list[float]]] = None,
    ) -> None:
        self._trajectories = trajectories
        self._results: dict[str, TrajectoryResult] = {
            name: TrajectoryResult(traj) for name, traj in trajectories.items()
        }
        self._scenario = scenario
        self._ctx = ctx
        self._accel_diagnostics = acceleration_diagnostics or {}
        self._resolved_maneuver_epochs = resolved_maneuver_epochs or {}

    @property
    def trajectories(self) -> dict[str, TrajectoryResult]:
        return dict(self._results)

    def trajectory(self, name: Optional[str] = None) -> TrajectoryResult:
        """Get a rich trajectory result by spacecraft name.

        If only one spacecraft, name is optional.
        """
        if name is not None:
            if name not in self._results:
                raise KeyError(f"No trajectory for spacecraft '{name}'.")
            return self._results[name]
        if len(self._results) == 1:
            return next(iter(self._results.values()))
        raise ValueError(
            f"Multiple spacecraft in result ({list(self._results.keys())}). "
            f"Specify a name."
        )

    @property
    def spacecraft_names(self) -> list[str]:
        return list(self._results.keys())

    # -- Acceleration diagnostics --------------------------------------------

    def acceleration_diagnostics(self, name: Optional[str] = None) -> Optional[_native.AccelerationDiagnostics]:
        """Get acceleration diagnostics for a spacecraft, if available."""
        if name is not None:
            return self._accel_diagnostics.get(name)
        if len(self._accel_diagnostics) == 1:
            return next(iter(self._accel_diagnostics.values()))
        if not self._accel_diagnostics:
            return None
        raise ValueError(
            f"Multiple spacecraft have diagnostics ({list(self._accel_diagnostics.keys())}). "
            f"Specify a name."
        )

    # -- Resolved maneuver epochs --------------------------------------------

    def resolved_maneuver_epochs(self, name: Optional[str] = None) -> Optional[list[float]]:
        """Get resolved burn epochs for a spacecraft (actual ET seconds when burns fired)."""
        if name is not None:
            return self._resolved_maneuver_epochs.get(name)
        if len(self._resolved_maneuver_epochs) == 1:
            return next(iter(self._resolved_maneuver_epochs.values()))
        if not self._resolved_maneuver_epochs:
            return None
        raise ValueError(
            f"Multiple spacecraft have maneuver epochs ({list(self._resolved_maneuver_epochs.keys())}). "
            f"Specify a name."
        )

    # -- Bound element conversion --------------------------------------------

    def keplerian(self, name: Optional[str] = None) -> list[KeplerianElements]:
        """Convert a spacecraft trajectory to Keplerian elements.

        Resolves mu from the scenario dynamics automatically.
        """
        traj = self.trajectory(name)
        mu = self._resolve_mu()
        cartesian = [CartesianElements.from_list(list(s)) for s in traj.native.states]
        return to_keplerian_series(cartesian, mu)

    # -- Bound frame transformation ------------------------------------------

    def in_frame(
        self,
        frame_type: str,
        name: Optional[str] = None,
    ) -> TrajectoryResult:
        """Transform a spacecraft trajectory into a different reference frame.

        Resolves the reference body from the scenario environment automatically.
        """
        traj = self.trajectory(name)
        ref_body = self._resolve_reference_body()
        transformed = Frames(ref_body).transform(traj.native, frame_type, ctx=self._ctx)
        return TrajectoryResult(transformed)

    # -- Bound ground track --------------------------------------------------

    def ground_track(self, name: Optional[str] = None) -> GroundTrack:
        """Compute ground track for a spacecraft trajectory.

        Resolves the reference body from the scenario environment automatically.
        """
        traj = self.trajectory(name)
        ref_body = self._resolve_reference_body()
        return Frames(ref_body).ground_track(traj.native, ctx=self._ctx)

    def ground_tracks(self) -> dict[str, GroundTrack]:
        """Compute ground tracks for all spacecraft."""
        ref_body = self._resolve_reference_body()
        frames = Frames(ref_body)
        return {
            name: frames.ground_track(traj_result.native, ctx=self._ctx)
            for name, traj_result in self._results.items()
        }

    # -- Internal context resolution -----------------------------------------

    def _resolve_mu(self) -> float:
        dynamics = self._scenario.dynamics
        if hasattr(dynamics, "mu") and dynamics.mu is not None:
            return float(dynamics.mu)
        cb = self._scenario.central_body
        if cb:
            body = self._ctx.native.bodies().get(cb)
            if body and body.mu:
                return float(body.mu)
        raise ValueError("Cannot resolve mu from scenario. Use elements.to_keplerian() directly.")

    def _resolve_reference_body(self) -> str:
        cb = self._scenario.central_body
        if cb:
            return cb
        raise ValueError("Cannot resolve reference body from scenario. Use Frames() directly.")

    def __repr__(self) -> str:
        names = ", ".join(self._trajectories.keys())
        return f"SimulationResult([{names}])"


class Simulation:
    """Top-level simulation orchestrator.

    Composes a Scenario (the physical world), one or more Spacecraft
    (entities to propagate), and a Propagator (integration engine).

    Usage::

        scenario = (
            Scenario(epoch=0.0)
            .add_body("earth")
            .set_two_body(body="earth")
            .add_gravity("earth", degree=4)
        )

        sc = Spacecraft("sat-1", mass_kg=500)
        sc.set_state([6678, 0, 0, 0, 7.73, 0])

        sim = Simulation(scenario)
        sim.add_spacecraft(sc)
        result = sim.run(time_span=(0, 86400))

        traj = result.trajectory("sat-1")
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

    # -- Properties ----------------------------------------------------------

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

    # -- Spacecraft management -----------------------------------------------

    def add_spacecraft(
        self,
        sc: Spacecraft,
        state: SpacecraftState,
        planner: Optional[Planner] = None,
    ) -> Simulation:
        if sc.name in self._spacecraft:
            raise ValidationError(f"Spacecraft '{sc.name}' already in simulation.")
        self._spacecraft[sc.name] = sc
        self._states[sc.name] = state
        if planner is not None:
            self._planners[sc.name] = planner
        return self

    def add_spacecraft_many(self, spacecraft: list[tuple[Spacecraft, SpacecraftState]]) -> Simulation:
        for sc, state in spacecraft:
            self.add_spacecraft(sc, state)
        return self

    def set_planner(self, spacecraft_name: str, planner: Planner) -> Simulation:
        if spacecraft_name not in self._spacecraft:
            raise ValidationError(f"Spacecraft '{spacecraft_name}' not in simulation.")
        self._planners[spacecraft_name] = planner
        return self

    def get_spacecraft(self, name: str) -> Spacecraft:
        sc = self._spacecraft.get(name)
        if sc is None:
            raise ValidationError(f"Spacecraft '{name}' not in simulation.")
        return sc

    def get_planner(self, spacecraft_name: str) -> Optional[Planner]:
        return self._planners.get(spacecraft_name)

    # -- Run -----------------------------------------------------------------

    def run(
        self,
        time_span: tuple[float, float],
        num_points: int = 1000,
    ) -> SimulationResult:
        """Propagate all spacecraft through the scenario.

        Returns a SimulationResult with one Trajectory per spacecraft.
        """
        if not self._spacecraft:
            raise ValidationError("No spacecraft in simulation. Call add_spacecraft() first.")

        names = list(self._spacecraft.keys())
        spacecraft_list = list(self._spacecraft.values())
        states = [self._states[name] for name in names]
        maneuver_plans = [
            planner.maneuver_plan if (planner := self._planners.get(n)) and planner.has_burns else None
            for n in names
        ]

        prop_results = self._propagator.propagate_batch(
            self._scenario,
            spacecraft_list,
            states,
            time_span,
            num_points,
            ctx=self._ctx,
            maneuver_plans_per_spacecraft=maneuver_plans,
        )

        trajectories: dict[str, _native.Trajectory] = {}
        accel_diagnostics: dict[str, _native.AccelerationDiagnostics] = {}
        resolved_epochs: dict[str, list[float]] = {}
        for name, prop_result in zip(names, prop_results):
            trajectories[name] = prop_result.trajectory
            if prop_result.acceleration_diagnostics is not None:
                accel_diagnostics[name] = prop_result.acceleration_diagnostics
            if prop_result.resolved_maneuver_epochs is not None:
                resolved_epochs[name] = prop_result.resolved_maneuver_epochs

        return SimulationResult(
            trajectories, self._scenario, self._ctx, accel_diagnostics,
            resolved_epochs or None,
        )

    # -- Introspection -------------------------------------------------------

    def __repr__(self) -> str:
        sc_names = ", ".join(self._spacecraft.keys()) or "none"
        dynamics = self._scenario.dynamics
        dyn_str = dynamics.type if dynamics else "none"
        return f"Simulation(dynamics={dyn_str}, spacecraft=[{sc_names}])"
