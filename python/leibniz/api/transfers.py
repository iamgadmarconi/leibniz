"""Transfer — unified interface for interplanetary transfer analysis."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Optional

import numpy as np

import leibniz._native as _native

from .results import (
    MGAPropagation,
    FlybyResultWrapper,
    LambertPorkchopResult,
    LambertTransferResult,
    MgaSolutionResult,
)


@dataclass
class MgaOptimizeConfig:
    """Consolidated configuration for MGA optimization.

    Replaces the separate ``MGADSMDecisionBoundsConfig``,
    ``MGADSMConstraintConfig``, and ``MGADSMAlgorithmConfig`` with a
    single flat configuration that knows how to produce the kwargs dict
    for ``_native.solve_mga()``.

    Usage::

        config = MgaOptimizeConfig(
            launch_vinf_bounds=[0.0, 10.0],
            tof_bounds_per_leg_days=[[30, 200], [200, 400]],
            max_c3=50.0,
            algorithm="jde_sqp",
            generations=1000,
        )
        solutions = transfer.optimize_mga(sequence, config=config)
    """

    # -- Bounds ---------------------------------------------------------------
    launch_vinf_bounds: list[float] = field(
        default_factory=lambda: [0.0, 20.0],
    )
    launch_dir_u_bounds: list[float] = field(
        default_factory=lambda: [0.0, 1.0],
    )
    launch_dir_v_bounds: list[float] = field(
        default_factory=lambda: [0.0, 1.0],
    )
    tof_bounds_days: Optional[list[float]] = None
    tof_bounds_per_leg_days: Optional[list[list[float]]] = None
    alpha_bounds_per_leg: Optional[list[list[float]]] = None
    rp_bounds_per_flyby: Optional[list[list[float]]] = None
    gamma_bounds_per_flyby: Optional[list[list[float]]] = None

    # -- Constraints ----------------------------------------------------------
    max_c3: Optional[float] = None
    max_arrival_vinf: Optional[float] = None
    total_tof_bounds_days: Optional[list[float]] = None

    # -- Algorithm ------------------------------------------------------------
    algorithm: str = "jde_sqp"
    population_size: int = 0
    generations: int = 500
    enable_sqp_refinement: bool = False
    sqp_refinement_count: int = 5
    sqp_max_iterations: int = 150
    sqp_finite_diff_step: float = 1e-5
    mbh_stop: int = 5
    mbh_perturb: float = 0.01
    seed: int = 42

    # -- Conversion -----------------------------------------------------------

    def tof_upper_seconds(self, sequence_len: int) -> float:
        """Maximum TOF in seconds, used for ephemeris table construction."""
        if self.total_tof_bounds_days:
            return self.total_tof_bounds_days[1] * 86_400.0
        if self.tof_bounds_per_leg_days:
            return sum(b[1] for b in self.tof_bounds_per_leg_days) * 86_400.0
        return 365.25 * 86_400.0 * (sequence_len - 1)

    def to_native_kwargs(self, sequence_len: int) -> dict:
        """Build bounds, constraint, and algorithm kwargs for ``_native.solve_mga()``."""
        kw: dict = {}

        # Bounds
        kw["launch_vinf_bounds"] = self.launch_vinf_bounds
        kw["launch_dir_u_bounds"] = list(self.launch_dir_u_bounds)
        kw["launch_dir_v_bounds"] = list(self.launch_dir_v_bounds)

        if self.tof_bounds_per_leg_days:
            kw["tof_bounds_per_leg_days"] = self.tof_bounds_per_leg_days
            kw["tof_bounds_days"] = [
                min(b[0] for b in self.tof_bounds_per_leg_days),
                max(b[1] for b in self.tof_bounds_per_leg_days),
            ]
        elif self.tof_bounds_days:
            kw["tof_bounds_days"] = self.tof_bounds_days
        else:
            kw["tof_bounds_days"] = [30.0, 365.25 * (sequence_len - 1)]

        if self.alpha_bounds_per_leg:
            kw["alpha_bounds_per_leg"] = self.alpha_bounds_per_leg
        if self.rp_bounds_per_flyby:
            kw["rp_bounds_per_flyby"] = self.rp_bounds_per_flyby
        if self.gamma_bounds_per_flyby:
            kw["gamma_bounds_per_flyby"] = self.gamma_bounds_per_flyby

        # Constraints
        if self.max_c3 is not None:
            kw["max_c3"] = self.max_c3
        if self.max_arrival_vinf is not None:
            kw["max_arrival_vinf"] = self.max_arrival_vinf
        if self.total_tof_bounds_days:
            kw["total_tof_bounds_days"] = list(self.total_tof_bounds_days)

        # Algorithm
        kw["algorithm"] = self.algorithm
        kw["population_size"] = self.population_size
        kw["generations"] = self.generations
        kw["enable_sqp_refinement"] = self.enable_sqp_refinement
        kw["sqp_refinement_count"] = self.sqp_refinement_count
        kw["sqp_max_iterations"] = self.sqp_max_iterations
        kw["sqp_finite_diff_step"] = self.sqp_finite_diff_step
        kw["mbh_stop"] = self.mbh_stop
        kw["mbh_perturb"] = self.mbh_perturb
        kw["seed"] = self.seed

        return kw



@dataclass
class MGASequenceEnumeration:
    """Enumeration of valid MGA flyby sequences."""
    departure_body: str = ""
    arrival_body: str = ""
    flyby_candidates: list[str] = field(default_factory=list)
    max_flybys: int = 0
    allow_resonant: bool = False
    sequences: list[list[str]] = field(default_factory=list)
    count: int = 0


class Transfer:
    """Unified transfer analysis: Lambert, porkchop, flyby, Tisserand.

    A Transfer owns the problem setup (bodies, epochs, central body) and
    exposes methods for each analysis type. Shared configuration is set
    once; individual methods accept analysis-specific parameters.

    Usage::

        t = (
            Transfer("earth", "mars")
            .depart_at(0.0)
            .arrive_at(2.5e7)
        )

        result = t.lambert()
        result.c3_departure
        result.trajectory

        pc = t.porkchop(departure_window_days=120, departure_grid_size=41, arrival_grid_size=41)
        pc.best_c3_departure

        fb = t.flyby("earth", v_inf_in=[5.0, 0.0, 0.0])
        fb.turning_angle_deg

        grids = t.tisserand(["venus", "earth", "mars", "jupiter"])
    """

    def __init__(
        self,
        from_body: str,
        to_body: str,
        *,
        central_body: Optional[str] = None,
    ) -> None:
        self._dep_key = from_body.strip().lower()
        self._arr_key = to_body.strip().lower()
        self._cb_key = (
            central_body.strip().lower()
            if central_body is not None and str(central_body).strip()
            else _native.BodyRegistry().infer_central_body(self._dep_key, self._arr_key)
        )
        self._departure_epoch: Optional[float] = None
        self._arrival_epoch: Optional[float] = None
        self._direction = "prograde"
        self._path = "short"
        self._branch = "right"
        self._revolutions = 0
        self._cached_lambert: Optional[LambertTransferResult] = None
        self._ctx = _native.Context()

    def _invalidate_cache(self) -> None:
        self._cached_lambert = None

    # -- Configuration -------------------------------------------------------

    def depart_at(self, epoch: float) -> Transfer:
        self._departure_epoch = epoch
        self._invalidate_cache()
        return self

    def arrive_at(self, epoch: float) -> Transfer:
        self._arrival_epoch = epoch
        self._invalidate_cache()
        return self

    def set_direction(self, direction: str) -> Transfer:
        self._direction = direction
        self._invalidate_cache()
        return self

    def set_path(self, path: str) -> Transfer:
        self._path = path
        self._invalidate_cache()
        return self

    def set_branch(self, branch: str) -> Transfer:
        self._branch = branch
        self._invalidate_cache()
        return self

    def set_revolutions(self, revolutions: int) -> Transfer:
        self._revolutions = revolutions
        self._invalidate_cache()
        return self

    # -- Lambert -------------------------------------------------------------

    def lambert(self, *, n_samples: int = 400) -> LambertTransferResult:
        """Solve a single Lambert transfer with the current configuration."""
        if self._cached_lambert is not None:
            return self._cached_lambert

        raw = _native.solve_lambert_transfer(
            self._dep_key,
            self._arr_key,
            self._departure_epoch,
            self._arrival_epoch,
            self._ctx,
            central_body=self._cb_key,
            revolutions=self._revolutions,
            prograde=(self._direction == "prograde"),
            path=self._path,
            branch=self._branch,
        )

        result = LambertTransferResult(
            raw,
            dep_key=self._dep_key,
            arr_key=self._arr_key,
            cb_key=self._cb_key,
            dep_epoch=self._departure_epoch,
            arr_epoch=self._arrival_epoch,
            direction=self._direction,
            path=self._path,
            branch=self._branch,
            revolutions=self._revolutions,
            n_samples=n_samples,
            ctx=self._ctx,
        )
        self._cached_lambert = result
        return result

    # -- Porkchop ------------------------------------------------------------

    def porkchop(
        self,
        *,
        departure_window_days: float = 120.0,
        arrival_window_days: float = 120.0,
        departure_grid_size: int = 31,
        arrival_grid_size: int = 31,
    ) -> LambertPorkchopResult:
        """Compute a porkchop plot over departure/arrival windows."""
        dep = self._departure_epoch
        arr = self._arrival_epoch

        dep_offsets = (
            np.linspace(-departure_window_days, departure_window_days, departure_grid_size)
            * 86400.0
        )
        arr_offsets = (
            np.linspace(-arrival_window_days, arrival_window_days, arrival_grid_size) * 86400.0
        )
        deps = dep + dep_offsets
        arrs = arr + arr_offsets

        raw = _native.solve_porkchop_transfer(
            self._dep_key,
            self._arr_key,
            deps,
            arrs,
            self._ctx,
            central_body=self._cb_key,
            revolutions=self._revolutions,
            prograde=(self._direction == "prograde"),
            path=self._path,
            branch=self._branch,
        )

        return LambertPorkchopResult(
            raw,
            dep_key=self._dep_key,
            arr_key=self._arr_key,
            cb_key=self._cb_key,
            dep_epoch=self._departure_epoch,
            arr_epoch=self._arrival_epoch,
            direction=self._direction,
            path=self._path,
            branch=self._branch,
            revolutions=self._revolutions,
            departure_window_days=departure_window_days,
            arrival_window_days=arrival_window_days,
            departure_grid_size=departure_grid_size,
            arrival_grid_size=arrival_grid_size,
            dep_epochs_et=deps,
            arr_epochs_et=arrs,
        )

    # -- Flyby ---------------------------------------------------------------

    def flyby(
        self,
        body: str,
        v_inf_in: list[float],
        *,
        periapsis_radius_km: Optional[float] = None,
        beta: float = 0.0,
    ) -> FlybyResultWrapper:
        """Compute a gravity-assist flyby around a body."""
        body_key = body.strip().lower()

        raw = _native.compute_flyby_transfer(
            np.array(v_inf_in, dtype=np.float64),
            body_key,
            self._ctx,
            periapsis_radius_km=periapsis_radius_km,
            beta=beta,
        )

        # Get radius for periapsis altitude calculation
        body_data = _native.BodyRegistry().get(body_key)
        periapsis_alt = raw.periapsis_radius_km - body_data.radius_km if body_data else 0.0

        return FlybyResultWrapper(
            raw,
            body=body_key,
            v_inf_in=v_inf_in,
            beta_rad=beta,
            periapsis_altitude_km=periapsis_alt,
        )

    # -- Tisserand -----------------------------------------------------------

    def tisserand(
        self,
        bodies: list[str],
        *,
        v_inf_min: float = 1.0,
        v_inf_max: float = 15.0,
        n_contours: int = 10,
        n_points: int = 100,
    ) -> list:
        """Compute Tisserand contour grids for one or more bodies."""
        from ..catalog.bodies import BODY_CATALOG

        body_names = [b.strip().lower() for b in bodies]
        # Colors are a presentation concern — kept in Python catalog
        colors = []
        for name in body_names:
            entry = BODY_CATALOG.get(name)
            colors.append(entry.color if entry and hasattr(entry, 'color') else "#888888")

        return _native.compute_tisserand_grids_transfer(
            body_names, [v_inf_min, v_inf_max], n_contours, n_points,
            self._ctx,
            colors=colors,
        )

    # -- MGA: Enumerate sequences --------------------------------------------

    def enumerate_sequences(
        self,
        *,
        flyby_candidates: Optional[list[str]] = None,
        max_flybys: int = 2,
        allow_resonant: bool = False,
    ) -> MGASequenceEnumeration:
        """Enumerate valid MGA flyby sequences between departure and arrival bodies."""
        candidates = flyby_candidates or ["venus", "earth", "mars", "jupiter"]
        reg = _native.BodyRegistry()
        for c in candidates:
            if reg.get(c.strip().lower()) is None:
                from ..core.errors import ValidationError
                raise ValidationError(f"Unknown body '{c}'.")

        raw = _native.enumerate_mga_sequences_native(
            departure_body=self._dep_key,
            arrival_body=self._arr_key,
            flyby_candidates=[c.strip().lower() for c in candidates],
            max_flybys=max_flybys,
            allow_resonant=allow_resonant,
        )

        return MGASequenceEnumeration(
            departure_body=self._dep_key,
            arrival_body=self._arr_key,
            flyby_candidates=candidates,
            max_flybys=max_flybys,
            allow_resonant=allow_resonant,
            sequences=raw.sequences,
            count=raw.count,
        )

    # -- MGA: Optimize -------------------------------------------------------

    def optimize_mga(
        self,
        sequence: list[str],
        *,
        config: Optional[MgaOptimizeConfig] = None,
        launch_window: Optional[tuple[float, float]] = None,
        trajectory_model: str = "mgadsm",
        mission_mode: str = "total_dv_orbit_insertion",
        departure_altitude_km: float = 200.0,
        arrival_altitude_km: float = 300.0,
        arrival_eccentricity: float = 0.0,
        max_revolutions: int = 0,
        allow_short_way: bool = True,
        allow_long_way: bool = False,
        allow_right_branch: bool = True,
        allow_left_branch: bool = True,
        max_family_combinations: int = 256,
        custom_target: Optional[dict] = None,
    ) -> list[MgaSolutionResult]:
        """Optimize an MGA/MGA-DSM trajectory for a given flyby sequence."""
        normalized = [s.strip().lower() for s in sequence]

        # Launch window
        if launch_window is not None:
            t0_lo, t0_hi = launch_window[0], launch_window[1]
        else:
            t0_lo = self._departure_epoch
            t0_hi = self._departure_epoch

        # Build or adopt config
        if config is None:
            config = MgaOptimizeConfig()

        tof_upper = config.tof_upper_seconds(len(normalized))
        native_kwargs = config.to_native_kwargs(len(normalized))

        raw = _native.solve_mga_transfer(
            sequence=normalized,
            t0_bounds=[t0_lo, t0_hi],
            total_tof_upper_seconds=tof_upper,
            ctx=self._ctx,
            central_body=self._cb_key,
            trajectory_model=trajectory_model,
            mission_mode=mission_mode,
            departure_altitude_km=departure_altitude_km,
            arrival_altitude_km=arrival_altitude_km,
            arrival_eccentricity=arrival_eccentricity,
            max_revolutions=max_revolutions,
            allow_short_way=allow_short_way,
            allow_long_way=allow_long_way,
            allow_right_branch=allow_right_branch,
            allow_left_branch=allow_left_branch,
            max_family_combinations=max_family_combinations,
            custom_target=custom_target,
            **native_kwargs,
        )

        return [MgaSolutionResult(s) for s in raw.solutions]

    # -- MGA: Propagate ------------------------------------------------------

    def propagate_mga(
        self,
        solution: MgaSolutionResult,
        *,
        samples_per_leg: int = 300,
    ) -> MGAPropagation:
        """Propagate an optimized MGA solution as heliocentric two-body arcs."""
        sequence = [self._dep_key] + [
            leg.arrival_body for leg in solution.legs
        ]

        reg = _native.BodyRegistry()
        mu_central = reg.get(self._cb_key).mu

        launch = solution.launch_epoch_et
        legs_raw = [leg.to_native_dict() for leg in solution.legs]

        raw = _native.propagate_mga(
            sequence=sequence,
            launch_epoch=launch,
            departure_state=solution.departure_state,
            legs=legs_raw,
            samples_per_leg=max(samples_per_leg, 20),
            mu_central=mu_central,
        )

        raw_times = np.asarray(raw.times, dtype=np.float64)
        raw_states = np.asarray(raw.states, dtype=np.float64)
        trajectory = _native.Trajectory(raw_times, raw_states)

        # Build body ephemeris using registry
        render_bodies = list(dict.fromkeys(
            ["sun"] + [b for b in sequence if b != "custom_target"]
        ))
        body_ephem = reg.states_for_bodies(
            render_bodies, raw_times.tolist(), "sun", self._ctx, "ECLIPJ2000",
        )
        body_ephemeris = {}
        for name in render_bodies:
            try:
                states_2d = body_ephem.body_states(name)
                body_ephemeris[name] = _native.Trajectory(
                    raw_times,
                    np.asarray(states_2d).reshape(-1, 6),
                    epoch_et=launch,
                )
            except KeyError:
                pass

        return MGAPropagation(
            trajectory=trajectory,
            body_ephemeris=body_ephemeris,
            sequence=sequence,
            launch_epoch=solution.launch_epoch,
            total_tof_days=solution.total_tof_days,
        )

    # -- Delta-V helpers -----------------------------------------------------

    def departure_dv(self, altitude_km: float = 200.0) -> dict[str, float]:
        """Departure delta-V from a circular parking orbit at the departure body."""
        body = _native.BodyRegistry().get(self._dep_key)
        transfer = self.lambert()
        orbit_radius = body.radius_km + altitude_km
        return _native.compute_departure_delta_v(
            transfer.v_inf_departure_mag, orbit_radius, body.mu,
        )

    def arrival_dv(self, altitude_km: float = 300.0) -> dict[str, float]:
        """Arrival delta-V for capture into a circular orbit at the arrival body."""
        body = _native.BodyRegistry().get(self._arr_key)
        transfer = self.lambert()
        orbit_radius = body.radius_km + altitude_km
        return _native.compute_arrival_delta_v(
            transfer.v_inf_arrival_mag, orbit_radius, body.mu,
        )

    # -- Introspection -------------------------------------------------------

    def __repr__(self) -> str:
        return f"Transfer({self._dep_key} -> {self._arr_key}, central={self._cb_key})"
