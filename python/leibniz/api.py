"""Public API for Leibniz — the ``Leibniz`` class and ``Cr3bpSystem``.

Usage::

    import leibniz
    lz = leibniz.Leibniz()

    # Builder API (preferred)
    traj = (lz.simulation("earth")
        .set_state([7000, 0, 0, 0, 7.5, 0])
        .propagate((0, 86400)))

    # Sub-objects
    result = lz.transfers.lambert("earth", "mars", "2026-01-01", "2026-09-01")
    seqs = lz.mga.enumerate("earth", "jupiter")
"""

from __future__ import annotations

from pathlib import Path
from typing import Any, Sequence

import numpy as np

from .errors import ValidationError
from .native import NativeBackend
from .ephemeris import EphemerisService
from .results import (
    CenterManifold,
    Cr3bpOrbit,
    HeteroclinicResult,
    LibrationPointSet,
    ManeuverPlan,
    ManifoldSet,
    OrbitFamily,
    PoincareMap,
    Trajectory,
)


class Leibniz:
    """Composition root for the Leibniz astrodynamics toolkit.

    Owns all dependencies and exposes discoverable methods for propagation,
    transfer design, CR3BP analysis, maneuver planning, and ephemeris queries.
    """

    def __init__(
        self,
        *,
        kernels_dir: str | Path | None = None,
        load_kernels: bool = True,
    ) -> None:
        self._native = NativeBackend.get()
        self._ephemeris = EphemerisService.get()
        if kernels_dir is not None:
            self._ephemeris._kernels_dir = Path(kernels_dir)
        if load_kernels:
            try:
                self._ephemeris.load_kernels()
            except FileNotFoundError:
                pass  # kernels not downloaded yet — non-fatal
        self._transfers_api = None
        self._mga_api = None

    # ------------------------------------------------------------------
    # Sub-object accessors
    # ------------------------------------------------------------------

    @property
    def transfers(self):
        """Transfer design sub-object (lambert, porkchop, flyby, tisserand)."""
        if self._transfers_api is None:
            from .transfer_api import TransferAPI
            self._transfers_api = TransferAPI()
        return self._transfers_api

    @property
    def mga(self):
        """MGA sub-object (enumerate, optimize, propagate)."""
        if self._mga_api is None:
            from .mga_api import MGAAPI
            self._mga_api = MGAAPI()
        return self._mga_api

    # ------------------------------------------------------------------
    # Builder factories
    # ------------------------------------------------------------------

    def simulation(self, body: str):
        """Return a :class:`Simulation` builder for two-body propagation."""
        from .simulation import Simulation
        return Simulation(body, _resolve_mu=self._resolve_mu)

    def nbody(self, bodies: list[str], epoch: str, *, central_body: str = "earth"):
        """Return an :class:`NBodySimulation` builder for n-body propagation."""
        from .simulation import NBodySimulation
        return NBodySimulation(bodies, epoch, central_body=central_body)

    def cr3bp(self, system: str = "earth_moon") -> Cr3bpSystem:
        """Return a ``Cr3bpSystem`` helper for the given system."""
        return Cr3bpSystem(system, self._native)

    # ------------------------------------------------------------------
    # Direct methods (kept on Leibniz)
    # ------------------------------------------------------------------

    def propagate_custom(
        self,
        equations: list[str],
        state: Sequence[float],
        tspan: tuple[float, float],
        *,
        constants: dict[str, float] | None = None,
        num_points: int = 1000,
        integrator: dict[str, Any] | None = None,
    ) -> Trajectory:
        """Propagate a user-defined ODE system."""
        from .types import CustomDynamics, IntegratorConfig, SimulationRequest
        from .dynamics.service import simulate_request

        cfg = IntegratorConfig(**(integrator or {}))
        dynamics = CustomDynamics(
            type="custom", equations=equations, constants=constants or {},
        )
        req = SimulationRequest(
            dynamics=dynamics,
            initial_state=list(state),
            time_span=list(tspan),
            num_points=num_points,
            integrator=cfg,
        )
        sim = simulate_request(req)
        return Trajectory._from_sim_result(sim)

    def plan_maneuver(
        self,
        objective: dict[str, Any],
        *,
        state: Sequence[float],
        mu: float = 398600.4418,
        epoch: float = 0.0,
        state_type: str = "cartesian",
        dynamics_mode: str = "two_body",
        **kwargs: Any,
    ) -> ManeuverPlan:
        """Plan a maneuver to achieve the given objective."""
        from .objectives.service import plan_objective
        from .types import ObjectivePlanRequest, ManeuverObjectiveSchema

        obj_schema = ManeuverObjectiveSchema(**objective)
        req = ObjectivePlanRequest(
            objective=obj_schema,
            initial_state=list(state),
            state_type=state_type,
            mu=mu,
            epoch=epoch,
            dynamics_mode=dynamics_mode,
            **kwargs,
        )
        raw = plan_objective(req)
        return ManeuverPlan._from_raw(raw)

    def body_state(
        self,
        body: str,
        epoch: str | float,
        *,
        observer: str = "sun",
    ) -> list[float]:
        """Return ``[x, y, z, vx, vy, vz]`` (km, km/s) for a body at *epoch*."""
        if isinstance(epoch, str):
            et = self._ephemeris.epoch_to_et(epoch)
        else:
            et = float(epoch)
        return self._ephemeris.get_body_state(body, et, observer=observer)

    def body(self, name: str) -> Any:
        """Look up a body catalog entry by name."""
        return self._ephemeris.resolve_body(name)

    def bodies(self) -> dict[str, Any]:
        """Return the full body catalog."""
        from .astro.catalog import BODY_CATALOG
        return dict(BODY_CATALOG)

    # ------------------------------------------------------------------
    # Internal
    # ------------------------------------------------------------------

    def _resolve_mu(self, body: str) -> float:
        from .astro.catalog import BODY_CATALOG
        key = body.strip().lower()
        entry = BODY_CATALOG.get(key)
        if entry is not None:
            return entry.mu
        try:
            entry = self._ephemeris.resolve_body(key)
            return entry.mu
        except KeyError:
            raise ValidationError(f"Unknown body: {body}")


class Cr3bpSystem:
    """Helper for CR3BP operations within a specific system (e.g. ``earth_moon``)."""

    def __init__(self, system: str, native: NativeBackend) -> None:
        self.system = system.strip().lower()
        self._native = native

    @property
    def mu(self) -> float:
        """Mass ratio for this system."""
        return float(self._native.cr3bp_mu_for_system(self.system))

    def libration_points(self) -> LibrationPointSet:
        """Compute L1-L5 positions."""
        from .dynamics.cr3bp import generate_cr3bp_libration_points
        from .types import Cr3bpLibrationPointsRequest
        req = Cr3bpLibrationPointsRequest(system=self.system)
        raw = generate_cr3bp_libration_points(req)
        return LibrationPointSet._from_raw(raw)

    def initial_condition(
        self,
        family: str = "halo",
        L: int = 1,
        *,
        amplitude_x: float | None = None,
        amplitude_y: float | None = None,
        amplitude_z: float | None = None,
        zenith: str = "northern",
        target_jacobi: float | None = None,
        phi: float = 0.0,
        psi: float = 0.0,
    ) -> Cr3bpOrbit:
        """Generate a single periodic orbit initial condition."""
        from .dynamics.cr3bp import generate_cr3bp_initial_condition
        from .types import Cr3bpInitialConditionRequest
        req = Cr3bpInitialConditionRequest(
            system=self.system,
            family=family,
            libration_point=L,
            amplitude_x=amplitude_x,
            amplitude_y=amplitude_y,
            amplitude_z=amplitude_z,
            zenith=zenith,
            target_jacobi=target_jacobi,
            phi=phi,
            psi=psi,
        )
        raw = generate_cr3bp_initial_condition(req)
        raw["system"] = self.system
        raw["family"] = family
        raw["libration_point"] = L
        return Cr3bpOrbit._from_raw(raw)

    def orbit_family(
        self,
        seed: dict[str, Any] | None = None,
        *,
        family: str = "halo",
        L: int = 1,
        max_members: int = 30,
        step_size: float = 0.01,
        **kwargs: Any,
    ) -> OrbitFamily:
        """Continue a family of periodic orbits."""
        from .dynamics.cr3bp import generate_cr3bp_orbit_family
        from .types import Cr3bpOrbitFamilyRequest
        params = {
            "system": self.system,
            "family": family,
            "libration_point": L,
            "max_members": max_members,
            "step_size": step_size,
        }
        if seed:
            params.update(seed)
        params.update(kwargs)
        req = Cr3bpOrbitFamilyRequest(**params)
        raw = generate_cr3bp_orbit_family(req)
        raw["system"] = self.system
        return OrbitFamily._from_raw(raw)

    def manifold(
        self,
        seed: dict[str, Any] | None = None,
        *,
        family: str = "halo",
        L: int = 1,
        stable: bool = True,
        direction: str = "positive",
        **kwargs: Any,
    ) -> ManifoldSet:
        """Compute stable/unstable manifold trajectories."""
        from .dynamics.cr3bp import generate_cr3bp_manifold
        from .types import Cr3bpManifoldRequest
        params = {
            "system": self.system,
            "family": family,
            "libration_point": L,
            "stable": stable,
            "direction": direction,
        }
        if seed:
            params.update(seed)
        params.update(kwargs)
        req = Cr3bpManifoldRequest(**params)
        raw = generate_cr3bp_manifold(req)
        raw["stable"] = stable
        raw["direction"] = direction
        return ManifoldSet._from_raw(raw)

    def center_manifold(
        self,
        L: int = 1,
        *,
        degree: int = 6,
        energy: float = 0.7,
        section_coord: str = "q3",
    ) -> CenterManifold:
        """Compute center manifold normal form."""
        from .dynamics.cr3bp import generate_cr3bp_center_manifold
        from .types import Cr3bpCenterManifoldRequest
        req = Cr3bpCenterManifoldRequest(
            system=self.system,
            libration_point=L,
            degree=degree,
            energy=energy,
            section_coord=section_coord,
        )
        raw = generate_cr3bp_center_manifold(req)
        raw["system"] = self.system
        raw["libration_point"] = L
        raw["degree"] = degree
        raw["energy"] = energy
        return CenterManifold._from_raw(raw)

    def poincare_map(
        self,
        L: int = 1,
        *,
        degree: int = 6,
        energy: float = 0.7,
        section_coord: str = "q3",
        axis_x: str | None = None,
        axis_y: str | None = None,
        **kwargs: Any,
    ) -> PoincareMap:
        """Compute a Poincare section map from the center manifold."""
        from .dynamics.cr3bp import generate_cr3bp_center_manifold_map
        from .types import Cr3bpCenterManifoldMapRequest
        params: dict[str, Any] = {
            "system": self.system,
            "libration_point": L,
            "degree": degree,
            "energy": energy,
            "section_coord": section_coord,
        }
        if axis_x is not None:
            params["axis_x"] = axis_x
        if axis_y is not None:
            params["axis_y"] = axis_y
        params.update(kwargs)
        req = Cr3bpCenterManifoldMapRequest(**params)
        raw = generate_cr3bp_center_manifold_map(req)
        return PoincareMap._from_raw(raw)

    def heteroclinic_connections(
        self,
        source: dict[str, Any],
        target: dict[str, Any],
        *,
        source_manifold: dict[str, Any] | None = None,
        target_manifold: dict[str, Any] | None = None,
        section: dict[str, Any] | None = None,
        search: dict[str, Any] | None = None,
    ) -> HeteroclinicResult:
        """Search for heteroclinic connections between manifolds."""
        from .dynamics.cr3bp import generate_cr3bp_heteroclinic_connections
        from .types import (
            Cr3bpConnectionSeed,
            Cr3bpConnectionManifoldParams,
            Cr3bpConnectionSectionParams,
            Cr3bpConnectionSearchParams,
            Cr3bpHeteroclinicConnectionsRequest,
        )
        req = Cr3bpHeteroclinicConnectionsRequest(
            system=self.system,
            source_seed=Cr3bpConnectionSeed(**source),
            target_seed=Cr3bpConnectionSeed(**target),
            source_manifold=Cr3bpConnectionManifoldParams(**(source_manifold or {})),
            target_manifold=Cr3bpConnectionManifoldParams(**(target_manifold or {})),
            section=Cr3bpConnectionSectionParams(**(section or {})),
            search=Cr3bpConnectionSearchParams(**(search or {})),
        )
        raw = generate_cr3bp_heteroclinic_connections(req)
        return HeteroclinicResult._from_raw(raw)
