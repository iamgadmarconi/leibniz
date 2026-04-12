from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Optional

import numpy as np

import leibniz._native as _native

from ..runtime.context import Context

from leibniz._native import (
    Cr3bpSystem,
    OrbitSeed,
    OrbitFamily,
    Zenith,
    ManifoldConfig,
    HeteroclinicSectionConfig,
)


_ORBIT_FAMILY_MAP = {
    "halo": OrbitFamily.Halo,
    "lyapunov": OrbitFamily.Lyapunov,
    "vertical": OrbitFamily.Vertical,
}

_ZENITH_MAP = {
    "northern": Zenith.Northern,
    "southern": Zenith.Southern,
}


def _make_orbit_seed(
    family: str,
    libration_point: int,
    amplitude_x: Optional[float] = None,
    amplitude_y: Optional[float] = None,
    amplitude_z: Optional[float] = None,
    zenith: str = "northern",
    target_jacobi: Optional[float] = None,
) -> OrbitSeed:
    """Build a native OrbitSeed from string values."""
    return OrbitSeed(
        family=_ORBIT_FAMILY_MAP[family],
        libration_point=libration_point,
        amplitude_x=amplitude_x,
        amplitude_y=amplitude_y,
        amplitude_z=amplitude_z,
        zenith=_ZENITH_MAP[zenith],
        target_jacobi=target_jacobi,
    )


@dataclass
class CR3BPManifoldConfig:
    """Manifold integration parameters."""
    stable: bool = True
    direction: str = "positive"
    step: float = 0.02
    integration_fraction: float = 0.75
    eigenvector_index: int = 1
    displacement: float = 1e-6
    dt: float = 1e-3
    method: str = "adaptive"
    order: int = 8
    propagation_steps: int = 1000


@dataclass
class CR3BPConnectionSeed:
    """Seed orbit configuration for heteroclinic connection searches."""
    family: str = "halo"
    libration_point: int = 1
    amplitude_x: Optional[float] = None
    amplitude_z: Optional[float] = None
    zenith: str = "northern"
    target_jacobi: Optional[float] = None


@dataclass
class CR3BPSectionConfig:
    """Poincare section parameters."""
    section_axis: str = "x"
    section_offset: Optional[float] = None
    plane_coords: tuple[str, str] = ("y", "z")
    direction: Optional[int] = None


@dataclass
class CR3BPSearchConfig:
    """Connection search parameters."""
    delta_v_tol: float = 1.0
    ballistic_tol: float = 1e-8
    eps2d: float = 0.1
    n_workers: Optional[int] = 1


def _make_manifold_config(cfg: CR3BPManifoldConfig) -> ManifoldConfig:
    """Build a native ManifoldConfig from a Python-side config."""
    return ManifoldConfig(
        stable=cfg.stable,
        direction=cfg.direction,
        step=cfg.step,
        integration_fraction=cfg.integration_fraction,
        eigenvector_index=cfg.eigenvector_index,
        displacement=cfg.displacement,
        dt=cfg.dt,
        method=cfg.method,
        order=cfg.order,
        propagation_steps=cfg.propagation_steps,
    )


def _make_section_config(
    sec: CR3BPSectionConfig,
    srch: CR3BPSearchConfig,
) -> HeteroclinicSectionConfig:
    """Build a native HeteroclinicSectionConfig from Python-side configs."""
    return HeteroclinicSectionConfig(
        section_axis=sec.section_axis,
        plane_coord0=sec.plane_coords[0],
        plane_coord1=sec.plane_coords[1],
        delta_v_tol=srch.delta_v_tol,
        ballistic_tol=srch.ballistic_tol,
        eps2d=srch.eps2d,
        section_offset=sec.section_offset,
        section_direction=sec.direction,
    )


class CR3BP:
    """Circular Restricted Three-Body Problem analysis for a named system.

    A CR3BP object owns the system identifier and exposes methods for
    libration points, periodic orbits, orbit families, manifolds,
    center manifold expansions, and heteroclinic connections.

    Usage::

        cr3bp = CR3BP("earth_moon")

        points = cr3bp.libration_points()
        ic = cr3bp.initial_condition(family="halo", libration_point="L2")
        family = cr3bp.orbit_family(family="halo", libration_point="L1")
        manifold = cr3bp.manifold(family="halo", libration_point="L2")
    """

    def __init__(self, system: str | Cr3bpSystem = "earth_moon") -> None:
        self._system = system.strip().lower() if isinstance(system, str) else system

    # -- Properties ----------------------------------------------------------

    @property
    def system(self) -> str:
        return self._system if isinstance(self._system, str) else self._system.key

    @property
    def mu(self) -> float:
        return (
            _native.cr3bp_mu_for_system(self._system)
            if isinstance(self._system, str)
            else self._system.mu
        )

    @property
    def system_info(self):
        return _native.cr3bp_system_info(self._system)

    # -- Libration points ----------------------------------------------------

    def libration_points(self) -> list:
        """Compute all five libration points for this system."""
        raw = _native.generate_cr3bp_libration_points(self._system)
        return raw.points

    # -- Initial condition ---------------------------------------------------

    def initial_condition(
        self,
        *,
        family: str = "halo",
        libration_point: int = 1,
        amplitude_x: Optional[float] = None,
        amplitude_y: Optional[float] = None,
        amplitude_z: Optional[float] = None,
        zenith: str = "northern",
        target_jacobi: Optional[float] = None,
        phi: float = 0.0,
        psi: float = 0.0,
    ):
        """Generate an initial condition for a periodic orbit."""
        return _native.generate_cr3bp_initial_condition(
            self._system,
            family,
            libration_point,
            amplitude_x, amplitude_y, amplitude_z,
            zenith,
            target_jacobi,
            phi, psi,
        )

    # -- Orbit family --------------------------------------------------------

    def orbit_family(
        self,
        *,
        family: str = "halo",
        libration_point: int = 1,
        amplitude_x: Optional[float] = None,
        amplitude_y: Optional[float] = None,
        amplitude_z: Optional[float] = None,
        zenith: str = "northern",
        target_jacobi: Optional[float] = None,
        target_axis: str = "auto",
        target_parameter: Optional[float] = None,
        step_size: float = 0.01,
        max_members: int = 30,
        propagation_steps: int = 1000,
        ctx: Context,
    ):
        """Compute a family of periodic orbits via numerical continuation."""

        seed = _make_orbit_seed(
            family, libration_point,
            amplitude_x, amplitude_y, amplitude_z,
            zenith, target_jacobi,
        )
        return _native.generate_cr3bp_orbit_family(
            self._system,
            seed,
            ctx.native,
            target_axis, target_parameter,
            step_size, max_members, propagation_steps,
        )

    # -- Manifold ------------------------------------------------------------

    def manifold(
        self,
        *,
        family: str = "halo",
        libration_point: int = 1,
        amplitude_x: Optional[float] = None,
        amplitude_y: Optional[float] = None,
        amplitude_z: Optional[float] = None,
        zenith: str = "northern",
        target_jacobi: Optional[float] = None,
        config: Optional[CR3BPManifoldConfig] = None,
    ):
        """Compute stable or unstable invariant manifold of a periodic orbit."""

        cfg = config or CR3BPManifoldConfig()
        seed = _make_orbit_seed(
            family, libration_point,
            amplitude_x, amplitude_y, amplitude_z,
            zenith, target_jacobi,
        )
        manifold_cfg = _make_manifold_config(cfg)
        return _native.generate_cr3bp_manifold(
            self._system,
            seed,
            manifold_cfg,
        )

    # -- Center manifold -----------------------------------------------------

    def center_manifold(
        self,
        *,
        libration_point: int = 1,
        degree: int = 6,
        energy: float = 0.7,
        section_coord: str = "q3",
    ):
        """Compute center manifold expansion at a libration point."""

        return _native.generate_cr3bp_center_manifold(
            self._system,
            libration_point,
            degree, energy, section_coord,
        )

    # -- Center manifold map -------------------------------------------------

    def center_manifold_map(
        self,
        *,
        libration_point: int = 1,
        degree: int = 6,
        energy: float = 0.7,
        section_coord: str = "q3",
        axis_x: Optional[str] = None,
        axis_y: Optional[str] = None,
        seeding_strategy: str = "axis_aligned",
        n_seeds: Optional[int] = None,
        iterations: Optional[int] = None,
    ):
        """Compute Poincare section map of the center manifold."""

        section_defaults = {
            "q2": ("q3", "p3"),
            "p2": ("q3", "p3"),
            "q3": ("q2", "p2"),
            "p3": ("q2", "p2"),
        }
        default_axis_x, default_axis_y = section_defaults.get(
            section_coord.lower(),
            ("q2", "p2"),
        )

        kwargs: dict[str, Any] = {
            "system": self._system,
            "libration_point": libration_point,
            "degree": degree,
            "energy": energy,
            "section_coord": section_coord,
            "axis_x": axis_x or default_axis_x,
            "axis_y": axis_y or default_axis_y,
            "seeding_strategy": seeding_strategy,
        }
        if n_seeds is not None:
            kwargs["n_seeds"] = n_seeds
        if iterations is not None:
            kwargs["iterations"] = iterations

        return _native.generate_cr3bp_center_manifold_map(**kwargs)

    # -- Lift point from center manifold map ---------------------------------

    def lift_point(
        self,
        point: list[float],
        *,
        libration_point: int = 1,
        degree: int = 6,
        energy: float = 0.7,
        section_coord: str = "q3",
    ):
        """Lift a point from a center manifold map to full state space."""

        return _native.lift_cr3bp_center_manifold_map_point(
            self._system,
            libration_point,
            degree, energy, section_coord,
            np.asarray(point, dtype=np.float64).reshape(-1),
        )

    # -- Heteroclinic connections --------------------------------------------

    def heteroclinic_connections(
        self,
        *,
        ctx: Context,
        source_seed: Optional[CR3BPConnectionSeed] = None,
        target_seed: Optional[CR3BPConnectionSeed] = None,
        source_manifold: Optional[CR3BPManifoldConfig] = None,
        target_manifold: Optional[CR3BPManifoldConfig] = None,
        section: Optional[CR3BPSectionConfig] = None,
        search: Optional[CR3BPSearchConfig] = None,
    ):
        """Search for heteroclinic connections between invariant manifolds."""
        src_seed = source_seed or CR3BPConnectionSeed()
        tgt_seed = target_seed or CR3BPConnectionSeed()
        src_mfld = source_manifold or CR3BPManifoldConfig(
            stable=False, direction="negative",
        )
        tgt_mfld = target_manifold or CR3BPManifoldConfig(
            stable=True, direction="positive",
        )
        sec = section or CR3BPSectionConfig()
        srch = search or CR3BPSearchConfig()

        native_source_seed = _make_orbit_seed(
            src_seed.family, src_seed.libration_point,
            src_seed.amplitude_x, None, src_seed.amplitude_z,
            src_seed.zenith, src_seed.target_jacobi,
        )
        native_target_seed = _make_orbit_seed(
            tgt_seed.family, tgt_seed.libration_point,
            tgt_seed.amplitude_x, None, tgt_seed.amplitude_z,
            tgt_seed.zenith, tgt_seed.target_jacobi,
        )
        native_source_config = _make_manifold_config(src_mfld)
        native_target_config = _make_manifold_config(tgt_mfld)
        native_section = _make_section_config(sec, srch)

        return _native.generate_cr3bp_heteroclinic_connections(
            self._system,
            native_source_seed,
            native_target_seed,
            native_source_config,
            native_target_config,
            native_section,
            ctx.native,
        )

    # -- State geometry ------------------------------------------------------

    def state_geometry(self, state: list[float], *, ctx: Context):
        """Compute geometric properties of a state in the rotating frame."""
        return _native.cr3bp_state_geometry(
            self._system,
            np.asarray(state, dtype=np.float64).reshape(-1),
            ctx.native,
        )

    # -- Introspection -------------------------------------------------------

    def __repr__(self) -> str:
        return f"CR3BP({self._system!r})"
