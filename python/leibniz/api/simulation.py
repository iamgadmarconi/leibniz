from typing import Any, Optional

import numpy as np

import leibniz._native as _native

from ..core.ephemeris import EphemerisService
from ..core.errors import ValidationError
from ..types.models.diagnostics import AccelerationDiagnostics
from ..types.models.dynamics import CR3BPDynamics, NBodyDynamics
from ..types.models.frames import ReframeType
from ..types.models.groundtrack import GroundTrack
from ..types.configs.perturbations import GravityGradientConfig
from ..types.models.trajectory import Trajectory
from .elements import CartesianElements, KeplerianElements, to_keplerian_series
from .frames import Frames
from .planner import Planner
from .propagator import Propagator
from .results import TrajectoryResult
from .scenario import Scenario
from .spacecraft import Spacecraft


def resample_cr3bp_for_display(
    trajectory: Trajectory,
    system: str,
    time_span: tuple[float, float],
    num_points: int,
) -> Trajectory:
    """Resample CR3BP trajectory to Earth-Moon dimensionalized time for display.

    Maps non-dimensional CR3BP time to real seconds using the Earth-Moon
    system as reference, so ephemeris requests cover a consistent duration
    regardless of which CR3BP system is being simulated.
    """
    em_scale = _native.cr3bp_system_info("earth_moon")["time_scale_s"]
    sys_scale = _native.cr3bp_system_info(system)["time_scale_s"]

    display_times = np.linspace(0.0, time_span[1] * em_scale, num_points)
    system_times = display_times * (sys_scale / em_scale)

    traj_t = np.asarray(trajectory.times, dtype=np.float64)
    traj_s = np.asarray(trajectory.states, dtype=np.float64)
    resampled = np.column_stack([
        np.interp(system_times, traj_t, traj_s[:, k])
        for k in range(6)
    ])

    return Trajectory(
        times=display_times.tolist(),
        states=resampled.tolist(),
        frame=trajectory.frame,
        epoch_offset=trajectory.epoch_offset,
        central_body=trajectory.central_body,
    )


class SimulationResult:
    """Result of a simulation run, keyed by spacecraft name.

    Provides rich trajectory wrappers with numpy-backed analysis helpers,
    plus bound element conversion and frame transformations using context
    from the scenario that produced this result.
    """

    def __init__(
        self,
        trajectories: dict[str, Trajectory],
        scenario: Scenario,
        acceleration_diagnostics: Optional[dict[str, AccelerationDiagnostics]] = None,
        body_ephemeris: Optional[dict[str, Trajectory]] = None,
        resolved_maneuver_epochs: Optional[dict[str, list[float]]] = None,
    ) -> None:
        self._trajectories = trajectories
        self._results: dict[str, TrajectoryResult] = {
            name: TrajectoryResult(traj) for name, traj in trajectories.items()
        }
        self._scenario = scenario
        self._accel_diagnostics = acceleration_diagnostics or {}
        self._body_ephemeris = body_ephemeris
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

    # -- Body ephemeris ------------------------------------------------------

    @property
    def body_ephemeris(self) -> Optional[dict[str, Trajectory]]:
        """Body position trajectories over the simulation timespan (n-body only)."""
        return self._body_ephemeris

    # -- Acceleration diagnostics --------------------------------------------

    def acceleration_diagnostics(self, name: Optional[str] = None) -> Optional[AccelerationDiagnostics]:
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
        cartesian = [CartesianElements.from_list(s) for s in traj.model.states]
        return to_keplerian_series(cartesian, mu)

    # -- Bound frame transformation ------------------------------------------

    def in_frame(
        self,
        frame_type: ReframeType,
        name: Optional[str] = None,
    ) -> TrajectoryResult:
        """Transform a spacecraft trajectory into a different reference frame.

        Resolves the reference body from the scenario environment automatically.
        """
        traj = self.trajectory(name)
        ref_body = self._resolve_reference_body()
        transformed = Frames(ref_body).transform(traj.model, frame_type)
        return TrajectoryResult(transformed)

    # -- Bound ground track --------------------------------------------------

    def ground_track(self, name: Optional[str] = None) -> GroundTrack:
        """Compute ground track for a spacecraft trajectory.

        Resolves the reference body from the scenario environment automatically.
        """
        traj = self.trajectory(name)
        ref_body = self._resolve_reference_body()
        return Frames(ref_body).ground_track(traj.model)

    def ground_tracks(self) -> dict[str, GroundTrack]:
        """Compute ground tracks for all spacecraft."""
        ref_body = self._resolve_reference_body()
        frames = Frames(ref_body)
        return {
            name: frames.ground_track(traj_result.model)
            for name, traj_result in self._results.items()
        }

    # -- Internal context resolution -----------------------------------------

    def _resolve_mu(self) -> float:
        dynamics = self._scenario.dynamics
        if hasattr(dynamics, "mu") and dynamics.mu is not None:
            return float(dynamics.mu)
        cb = self._scenario.central_body
        if cb:
            body = self._scenario.bodies.get(cb)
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
            Scenario(epoch=Epoch(value=0.0))
            .add_body("earth")
            .set_two_body(body="earth")
            .add_perturbation("earth", gravity=GravityGradientConfig(enabled=True, degree=4))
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
        propagator: Optional[Propagator] = None,
    ) -> None:
        self._scenario = scenario
        self._propagator = propagator or Propagator()
        self._spacecraft: dict[str, Spacecraft] = {}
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
        planner: Optional[Planner] = None,
    ) -> Simulation:
        if sc.name in self._spacecraft:
            raise ValidationError(f"Spacecraft '{sc.name}' already in simulation.")
        self._spacecraft[sc.name] = sc
        if planner is not None:
            self._planners[sc.name] = planner
        return self

    def add_spacecraft_many(self, spacecraft: list[Spacecraft]) -> Simulation:
        for sc in spacecraft:
            self.add_spacecraft(sc)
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
        For n-body scenarios, body ephemeris is computed and included.
        """
        if not self._spacecraft:
            raise ValidationError("No spacecraft in simulation. Call add_spacecraft() first.")

        names = list(self._spacecraft.keys())
        spacecraft_list = list(self._spacecraft.values())
        burns_per_sc = [
            planner.burns if (planner := self._planners.get(n)) and planner.has_burns else None
            for n in names
        ]

        prop_results = self._propagator.propagate_batch(
            self._scenario, spacecraft_list, time_span, num_points,
            burns_per_spacecraft=burns_per_sc,
        )

        trajectories: dict[str, Trajectory] = {}
        accel_diagnostics: dict[str, AccelerationDiagnostics] = {}
        resolved_epochs: dict[str, list[float]] = {}
        for name, prop_result in zip(names, prop_results):
            trajectories[name] = prop_result.trajectory
            if prop_result.acceleration_diagnostics is not None:
                accel_diagnostics[name] = prop_result.acceleration_diagnostics
            if prop_result.resolved_maneuver_epochs is not None:
                resolved_epochs[name] = prop_result.resolved_maneuver_epochs

        body_ephemeris = self._compute_body_ephemeris(time_span, num_points)

        return SimulationResult(
            trajectories, self._scenario, accel_diagnostics, body_ephemeris,
            resolved_epochs or None,
        )

    # -- Body ephemeris (n-body) ---------------------------------------------

    def _compute_body_ephemeris(
        self,
        time_span: tuple[float, float],
        num_points: int,
    ) -> Optional[dict[str, Trajectory]]:
        """Compute body position trajectories for n-body scenarios."""
        dynamics = self._scenario.dynamics
        if not isinstance(dynamics, NBodyDynamics):
            return None

        ephemeris = EphemerisService.get()
        epoch = dynamics.epoch.value

        sample_times = ephemeris.compute_sample_times(
            epoch + time_span[0],
            epoch + time_span[1],
            min_samples=num_points,
            max_samples=num_points,
        )
        time_offsets = [t - epoch for t in sample_times]

        tables = ephemeris.build_ephemeris_tables(
            dynamics.bodies, sample_times, include_velocities=True,
        )

        result: dict[str, Trajectory] = {}
        for table in tables:
            name = table["name"]
            positions = table["positions"]
            velocities = table.get("velocities")
            states = []
            for i, pos in enumerate(positions):
                if velocities and i < len(velocities):
                    states.append(list(pos) + list(velocities[i]))
                else:
                    states.append(list(pos) + [0.0, 0.0, 0.0])
            result[name] = Trajectory(
                times=time_offsets,
                states=states,
                frame=self._scenario.frame,
                epoch_offset=dynamics.epoch,
            )

        return result

    # -- Introspection -------------------------------------------------------

    def __repr__(self) -> str:
        sc_names = ", ".join(self._spacecraft.keys()) or "none"
        dynamics = self._scenario.dynamics
        dyn_str = dynamics.type if dynamics else "none"
        return f"Simulation(dynamics={dyn_str}, spacecraft=[{sc_names}])"
