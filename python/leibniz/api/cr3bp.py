from typing import Any, Optional

import numpy as np

from ..core.native import NativeBackend
from ..types.configs.cr3bp import (
    CR3BPConnectionSeed,
    CR3BPManifoldConfig,
    CR3BPSearchConfig,
    CR3BPSectionConfig,
)
from ..types.models.cr3bp import (
    CR3BPCenterManifold,
    CR3BPCenterManifoldMap,
    CR3BPCoefficientTerm,
    CR3BPConnectionResult,
    CR3BPHeteroclinicConnectionSet,
    CR3BPInitialCondition,
    CR3BPLibrationPoint,
    CR3BPLiftPoint,
    CR3BPManifold,
    CR3BPManifoldDirection,
    CR3BPOrbitAxis,
    CR3BPOrbitFamily,
    CR3BPOrbitType,
    CR3BPOrbitZenith,
    CR3BPTrajectoryOverlay,
)

from leibniz._native import (
    OrbitSeed,
    OrbitFamily,
    Zenith,
    ManifoldConfig,
    HeteroclinicSectionConfig,
)


_ORBIT_FAMILY_MAP = {
    CR3BPOrbitType.HALO: OrbitFamily.Halo,
    CR3BPOrbitType.LYAPUNOV: OrbitFamily.Lyapunov,
    CR3BPOrbitType.VERTICAL: OrbitFamily.Vertical,
}

_ZENITH_MAP = {
    CR3BPOrbitZenith.NORTHERN: Zenith.Northern,
    CR3BPOrbitZenith.SOUTHERN: Zenith.Southern,
}


def _make_orbit_seed(
    family: CR3BPOrbitType,
    libration_point: int,
    amplitude_x: Optional[float] = None,
    amplitude_y: Optional[float] = None,
    amplitude_z: Optional[float] = None,
    zenith: CR3BPOrbitZenith = CR3BPOrbitZenith.NORTHERN,
    target_jacobi: Optional[float] = None,
) -> OrbitSeed:
    """Build a native OrbitSeed from Python-side enum values."""
    return OrbitSeed(
        family=_ORBIT_FAMILY_MAP[family],
        libration_point=libration_point,
        amplitude_x=amplitude_x,
        amplitude_y=amplitude_y,
        amplitude_z=amplitude_z,
        zenith=_ZENITH_MAP[zenith],
        target_jacobi=target_jacobi,
    )


def _make_manifold_config(cfg: CR3BPManifoldConfig) -> ManifoldConfig:
    """Build a native ManifoldConfig from a Python-side config."""
    return ManifoldConfig(
        stable=cfg.stable,
        direction=cfg.direction.value,
        step=cfg.step,
        integration_fraction=cfg.integration_fraction,
        eigenvector_index=cfg.eigenvector_index,
        displacement=cfg.displacement,
        dt=cfg.dt,
        method=cfg.method.value,
        order=cfg.order,
        propagation_steps=cfg.propagation_steps,
    )


def _make_section_config(
    sec: CR3BPSectionConfig,
    srch: CR3BPSearchConfig,
) -> HeteroclinicSectionConfig:
    """Build a native HeteroclinicSectionConfig from Python-side configs."""
    return HeteroclinicSectionConfig(
        section_axis=sec.section_axis.value,
        plane_coord0=sec.plane_coords[0].value,
        plane_coord1=sec.plane_coords[1].value,
        delta_v_tol=srch.delta_v_tol,
        ballistic_tol=srch.ballistic_tol,
        eps2d=srch.eps2d,
        section_offset=sec.section_offset,
        section_direction=sec.direction,
    )


class CR3BP:
    """Circular Restricted Three-Body Problem analysis for a named system.

    A CR3BP object owns the system context and exposes methods for
    libration points, periodic orbits, orbit families, manifolds,
    center manifold expansions, and heteroclinic connections.

    Usage::

        cr3bp = CR3BP("earth_moon")

        points = cr3bp.libration_points()
        ic = cr3bp.initial_condition(family="halo", libration_point="L2")
        family = cr3bp.orbit_family(family="halo", libration_point="L1")
        manifold = cr3bp.manifold(family="halo", libration_point="L2")
    """

    def __init__(self, system: str = "earth_moon") -> None:
        self._system = system.strip().lower()
        self._native = NativeBackend.get()

    # -- Properties ----------------------------------------------------------

    @property
    def system(self) -> str:
        return self._system

    @property
    def mu(self) -> float:
        return self._native.cr3bp_mu_for_system(self._system)

    @property
    def system_info(self) -> dict[str, Any]:
        return dict(self._native.cr3bp_system_info(self._system))

    # -- Libration points ----------------------------------------------------

    def libration_points(self) -> list[CR3BPLibrationPoint]:
        """Compute all five libration points for this system."""
        raw = self._native.generate_cr3bp_libration_points(self._system)
        return [CR3BPLibrationPoint(**pt) for pt in raw.get("points", [])]

    # -- Initial condition ---------------------------------------------------

    def initial_condition(
        self,
        *,
        family: CR3BPOrbitType | str = CR3BPOrbitType.HALO,
        libration_point: int = 1,
        amplitude_x: Optional[float] = None,
        amplitude_y: Optional[float] = None,
        amplitude_z: Optional[float] = None,
        zenith: CR3BPOrbitZenith | str = CR3BPOrbitZenith.NORTHERN,
        target_jacobi: Optional[float] = None,
        phi: float = 0.0,
        psi: float = 0.0,
    ) -> CR3BPInitialCondition:
        """Generate an initial condition for a periodic orbit."""

        if not isinstance(family, CR3BPOrbitType):
            family = CR3BPOrbitType(family)
        if not isinstance(zenith, CR3BPOrbitZenith):
            zenith = CR3BPOrbitZenith(zenith)
        raw = self._native.generate_cr3bp_initial_condition(
            self._system,
            family.value,
            libration_point,
            amplitude_x, amplitude_y, amplitude_z,
            zenith.value,
            target_jacobi,
            phi, psi,
        )
        return CR3BPInitialCondition(
            family=family,
            libration_point=libration_point,
            initial_state=raw.get("initial_state", []),
            period_nd=raw.get("period_nd"),
            jacobi=raw.get("jacobi"),
        )

    # -- Orbit family --------------------------------------------------------

    def orbit_family(
        self,
        *,
        family: CR3BPOrbitType = CR3BPOrbitType.HALO,
        libration_point: int = 1,
        amplitude_x: Optional[float] = None,
        amplitude_y: Optional[float] = None,
        amplitude_z: Optional[float] = None,
        zenith: CR3BPOrbitZenith = CR3BPOrbitZenith.NORTHERN,
        target_jacobi: Optional[float] = None,
        target_axis: CR3BPOrbitAxis = CR3BPOrbitAxis.AUTO,
        target_parameter: Optional[float] = None,
        step_size: float = 0.01,
        max_members: int = 30,
        propagation_steps: int = 1000,
    ) -> CR3BPOrbitFamily:
        """Compute a family of periodic orbits via numerical continuation."""

        seed = _make_orbit_seed(
            family, libration_point,
            amplitude_x, amplitude_y, amplitude_z,
            zenith, target_jacobi,
        )
        raw = self._native.generate_cr3bp_orbit_family(
            self._system,
            seed,
            target_axis.value, target_parameter,
            step_size, max_members, propagation_steps,
        )
        return CR3BPOrbitFamily(
            family=family,
            libration_point=libration_point,
            trajectories=[CR3BPTrajectoryOverlay(**t) for t in raw.get("trajectories", [])],
            accepted_count=raw.get("accepted_count", 0),
            rejected_count=raw.get("rejected_count", 0),
            success_rate=raw.get("success_rate", 0.0),
            iterations=raw.get("iterations", 0),
        )

    # -- Manifold ------------------------------------------------------------

    def manifold(
        self,
        *,
        family: CR3BPOrbitType = CR3BPOrbitType.HALO,
        libration_point: int = 1,
        amplitude_x: Optional[float] = None,
        amplitude_y: Optional[float] = None,
        amplitude_z: Optional[float] = None,
        zenith: CR3BPOrbitZenith = CR3BPOrbitZenith.NORTHERN,
        target_jacobi: Optional[float] = None,
        config: Optional[CR3BPManifoldConfig] = None,
    ) -> CR3BPManifold:
        """Compute stable or unstable invariant manifold of a periodic orbit."""

        cfg = config or CR3BPManifoldConfig()
        seed = _make_orbit_seed(
            family, libration_point,
            amplitude_x, amplitude_y, amplitude_z,
            zenith, target_jacobi,
        )
        manifold_cfg = _make_manifold_config(cfg)
        raw = self._native.generate_cr3bp_manifold(
            self._system,
            seed,
            manifold_cfg,
        )
        return CR3BPManifold(
            family=family,
            libration_point=libration_point,
            stable=cfg.stable,
            direction=cfg.direction,
            success_rate=raw.get("success_rate", 0.0),
            trajectories=[CR3BPTrajectoryOverlay(**t) for t in raw.get("trajectories", [])],
        )

    # -- Center manifold -----------------------------------------------------

    def center_manifold(
        self,
        *,
        libration_point: int = 1,
        degree: int = 6,
        energy: float = 0.7,
        section_coord: str = "q3",
    ) -> CR3BPCenterManifold:
        """Compute center manifold expansion at a libration point."""

        raw = self._native.generate_cr3bp_center_manifold(
            self._system,
            libration_point,
            degree, energy, section_coord,
        )
        return CR3BPCenterManifold(
            libration_point=libration_point,
            degree=degree,
            energy=energy,
            section_coord=section_coord,
            seed_state=raw.get("seed_state", []),
            coefficients=[CR3BPCoefficientTerm(**c) for c in raw.get("coefficients", [])],
        )

    # -- Center manifold map -------------------------------------------------

    def center_manifold_map(
        self,
        *,
        libration_point: int = 1,
        degree: int = 6,
        energy: float = 0.7,
        section_coord: str = "q3",
        axis_x: str = "p2",
        axis_y: str = "q3",
        seeding_strategy: str = "axis_aligned",
        n_seeds: Optional[int] = None,
        iterations: Optional[int] = None,
    ) -> CR3BPCenterManifoldMap:
        """Compute Poincare section map of the center manifold."""

        kwargs: dict[str, Any] = {
            "system_id": self._system,
            "libration_point": libration_point,
            "degree": degree,
            "energy": energy,
            "section_coord": section_coord,
            "axis_x": axis_x,
            "axis_y": axis_y,
            "seeding_strategy": seeding_strategy,
        }
        if n_seeds is not None:
            kwargs["n_seeds"] = n_seeds
        if iterations is not None:
            kwargs["iterations"] = iterations

        raw = self._native.generate_cr3bp_center_manifold_map(**kwargs)
        return CR3BPCenterManifoldMap(
            libration_point=libration_point,
            degree=degree,
            energy=energy,
            section_coord=section_coord,
            axis_x=axis_x,
            axis_y=axis_y,
            valid_axes=raw.get("valid_axes", []),
            points=raw.get("points", []),
            coefficients=[CR3BPCoefficientTerm(**c) for c in raw.get("coefficients", [])],
        )

    # -- Lift point from center manifold map ---------------------------------

    def lift_point(
        self,
        point: list[float],
        *,
        libration_point: int = 1,
        degree: int = 6,
        energy: float = 0.7,
        section_coord: str = "q3",
    ) -> CR3BPLiftPoint:
        """Lift a point from a center manifold map to full state space."""

        raw = self._native.lift_cr3bp_center_manifold_map_point(
            self._system,
            libration_point,
            degree, energy, section_coord,
            np.asarray(point, dtype=np.float64).reshape(-1),
        )
        return CR3BPLiftPoint(
            libration_point=libration_point,
            degree=degree,
            energy=energy,
            section_coord=section_coord,
            point=point,
            seed_state=raw.get("seed_state", []),
        )

    # -- Heteroclinic connections --------------------------------------------

    def heteroclinic_connections(
        self,
        *,
        source_seed: Optional[CR3BPConnectionSeed] = None,
        target_seed: Optional[CR3BPConnectionSeed] = None,
        source_manifold: Optional[CR3BPManifoldConfig] = None,
        target_manifold: Optional[CR3BPManifoldConfig] = None,
        section: Optional[CR3BPSectionConfig] = None,
        search: Optional[CR3BPSearchConfig] = None,
    ) -> CR3BPHeteroclinicConnectionSet:
        """Search for heteroclinic connections between invariant manifolds."""
        src_seed = source_seed or CR3BPConnectionSeed()
        tgt_seed = target_seed or CR3BPConnectionSeed()
        src_mfld = source_manifold or CR3BPManifoldConfig(
            stable=False, direction=CR3BPManifoldDirection.NEGATIVE,
        )
        tgt_mfld = target_manifold or CR3BPManifoldConfig(
            stable=True, direction=CR3BPManifoldDirection.POSITIVE,
        )
        sec = section or CR3BPSectionConfig()
        srch = search or CR3BPSearchConfig()

        raw = self._native.generate_cr3bp_heteroclinic_connections(
            self._system,
            # Source seed
            src_seed.family.value,
            src_seed.libration_point,
            src_seed.amplitude_x, src_seed.amplitude_z,
            src_seed.zenith.value, src_seed.target_jacobi,
            # Target seed
            tgt_seed.family.value,
            tgt_seed.libration_point,
            tgt_seed.amplitude_x, tgt_seed.amplitude_z,
            tgt_seed.zenith.value, tgt_seed.target_jacobi,
            # Manifold directions
            src_mfld.stable, src_mfld.direction.value,
            tgt_mfld.stable, tgt_mfld.direction.value,
            # Section
            sec.section_axis.value, sec.section_offset,
            sec.plane_coords[0].value, sec.plane_coords[1].value,
            sec.direction,
            # Integration params (from source manifold)
            src_mfld.step, src_mfld.integration_fraction,
            src_mfld.eigenvector_index, src_mfld.displacement,
            src_mfld.dt, src_mfld.method.value,
            src_mfld.order, src_mfld.propagation_steps,
            # Search
            srch.delta_v_tol, srch.ballistic_tol, srch.eps2d,
        )

        return CR3BPHeteroclinicConnectionSet(
            section_axis=sec.section_axis,
            section_offset=raw.get("section_offset", 0.0),
            plane_coords=[sec.plane_coords[0], sec.plane_coords[1]],
            direction=sec.direction,
            points_src=raw.get("points_src", []),
            points_tgt=raw.get("points_tgt", []),
            labels=raw.get("labels", []),
            connections=[CR3BPConnectionResult(**c) for c in raw.get("connections", [])],
            connection_count=raw.get("connection_count", 0),
            ballistic_count=raw.get("ballistic_count", 0),
            impulsive_count=raw.get("impulsive_count", 0),
            best_delta_v=raw.get("best_delta_v"),
        )

    # -- State geometry ------------------------------------------------------

    def state_geometry(self, state: list[float]) -> dict[str, Any]:
        """Compute geometric properties of a state in the rotating frame."""
        return dict(self._native.cr3bp_state_geometry(
            self._system,
            np.asarray(state, dtype=np.float64).reshape(-1),
        ))

    # -- Introspection -------------------------------------------------------

    def __repr__(self) -> str:
        return f"CR3BP({self._system!r})"
