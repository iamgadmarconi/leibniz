"""Simulation builders for the Leibniz composable API.

Provides fluent builder patterns for configuring and running propagations::

    import leibniz
    from leibniz import j2, burn, at_periapsis

    traj = (leibniz.simulation("earth")
        .set_state([7000, 0, 0, 0, 7.5, 0])
        .add_perturbation(j2())
        .add_maneuver(burn(trigger=at_periapsis(), dv=[0.05, 0, 0], frame="vnb"))
        .propagate((0, 86400)))
"""

from __future__ import annotations

from typing import Any, Callable, Sequence

from .maneuver import Burn
from .perturbation import Perturbation, _merge_perturbation_configs
from .results import Trajectory


class Simulation:
    """Builder for two-body propagation. Created via ``lz.simulation("earth")``."""

    def __init__(
        self,
        body: str,
        *,
        _resolve_mu: Callable[[str], float],
    ) -> None:
        self._body = body
        self._resolve_mu = _resolve_mu
        self._state: list[float] | None = None
        self._state_type: str = "cartesian"
        self._epoch: str | None = None
        self._num_points: int = 1000
        self._integrator: dict[str, Any] = {}
        self._perturbations: list[Perturbation] = []
        self._maneuvers: list[Burn] = []

    def set_state(self, state: Sequence[float], *, state_type: str = "cartesian") -> Simulation:
        """Set the initial state vector ``[x, y, z, vx, vy, vz]`` (km, km/s)."""
        self._state = list(state)
        self._state_type = state_type
        return self

    def set_epoch(self, epoch: str) -> Simulation:
        """Set the epoch as an ISO 8601 UTC string."""
        self._epoch = epoch
        return self

    def set_integrator(self, **kwargs: Any) -> Simulation:
        """Set integrator options (method, rtol, atol, etc.)."""
        self._integrator = kwargs
        return self

    def set_num_points(self, n: int) -> Simulation:
        """Set the number of output points."""
        self._num_points = n
        return self

    def add_perturbation(self, pert: Perturbation) -> Simulation:
        """Add a perturbation (``j2()``, ``drag()``, ``srp()``, ``egm2008()``)."""
        self._perturbations.append(pert)
        return self

    def add_maneuver(self, maneuver: Burn) -> Simulation:
        """Add an impulsive maneuver."""
        self._maneuvers.append(maneuver)
        return self

    def propagate(self, tspan: tuple[float, float]) -> Trajectory:
        """Run the propagation and return a :class:`Trajectory`."""
        from .types import (
            BuiltinDynamics,
            IntegratorConfig,
            SimulationRequest,
        )
        from .dynamics.service import simulate_request

        if self._state is None:
            raise ValueError("initial state not set — call .set_state() before .propagate()")

        cfg = IntegratorConfig(**self._integrator)
        dynamics = BuiltinDynamics(
            type="builtin",
            model_id="two_body",
            params={"mu": self._resolve_mu(self._body)},
        )
        pert_config = _merge_perturbation_configs(self._perturbations)
        burn_specs = [m._to_spec() for m in self._maneuvers] or None

        req = SimulationRequest(
            dynamics=dynamics,
            initial_state=self._state,
            time_span=list(tspan),
            num_points=self._num_points,
            central_body=self._body,
            integrator=cfg,
            perturbations=pert_config,
            maneuvers=burn_specs,
            epoch=self._epoch,
            state_type=self._state_type,
        )

        sim = simulate_request(req)
        return Trajectory._from_sim_result(sim)


class NBodySimulation:
    """Builder for n-body propagation. Created via ``lz.nbody(bodies, epoch)``."""

    def __init__(
        self,
        bodies: list[str],
        epoch: str,
        *,
        central_body: str = "earth",
    ) -> None:
        self._bodies = bodies
        self._epoch = epoch
        self._central_body = central_body
        self._state: list[float] | None = None
        self._num_points: int = 1000
        self._integrator: dict[str, Any] = {}
        self._perturbations: list[Perturbation] = []
        self._maneuvers: list[Burn] = []

    def set_state(self, state: Sequence[float]) -> NBodySimulation:
        """Set the initial state vector relative to the central body (km, km/s)."""
        self._state = list(state)
        return self

    def set_integrator(self, **kwargs: Any) -> NBodySimulation:
        """Set integrator options (method, rtol, atol, etc.)."""
        self._integrator = kwargs
        return self

    def set_num_points(self, n: int) -> NBodySimulation:
        """Set the number of output points."""
        self._num_points = n
        return self

    def add_perturbation(self, pert: Perturbation) -> NBodySimulation:
        """Add a perturbation."""
        self._perturbations.append(pert)
        return self

    def add_maneuver(self, maneuver: Burn) -> NBodySimulation:
        """Add an impulsive maneuver."""
        self._maneuvers.append(maneuver)
        return self

    def propagate(self, tspan: tuple[float, float] = (0, 86400)) -> Trajectory:
        """Run the propagation and return a :class:`Trajectory`."""
        from .types import (
            IntegratorConfig,
            NBodyDynamics,
            SimulationRequest,
        )
        from .dynamics.service import simulate_request

        cfg = IntegratorConfig(**self._integrator)
        dynamics = NBodyDynamics(
            type="nbody",
            bodies=self._bodies,
            epoch=self._epoch,
        )
        pert_config = _merge_perturbation_configs(self._perturbations)
        burn_specs = [m._to_spec() for m in self._maneuvers] or None

        req = SimulationRequest(
            dynamics=dynamics,
            initial_state=self._state if self._state is not None else [0.0] * 6,
            time_span=list(tspan),
            num_points=self._num_points,
            central_body=self._central_body,
            integrator=cfg,
            perturbations=pert_config,
            maneuvers=burn_specs,
        )

        sim = simulate_request(req)
        return Trajectory._from_sim_result(sim)
