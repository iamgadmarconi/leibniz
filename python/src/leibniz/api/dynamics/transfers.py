"""Transfer — unified interface for interplanetary transfer analysis."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Optional

import numpy as np

import leibniz._native as _native

from ..runtime.context import Context
from ..analysis.results import MGAPropagation


@dataclass
class MgaOptimizeConfig:
    """Consolidated configuration for MGA optimization.

    Replaces the separate ``MGADSMDecisionBoundsConfig``,
    ``MGADSMConstraintConfig``, and ``MGADSMAlgorithmConfig`` with a
    single flat configuration that knows how to produce the kwargs dict
    for the native named-body MGA transfer binding.

    Usage::

        ctx = Context()
        config = MgaOptimizeConfig(
            launch_vinf_bounds=[0.0, 10.0],
            tof_bounds_per_leg_days=[[30, 200], [200, 400]],
            max_c3=50.0,
            algorithm="jde_sqp",
            generations=1000,
        )
        opt_result = transfer.optimize_mga(sequence, ctx=ctx, config=config)
        solutions = opt_result.solutions

    ``solutions`` contains physically feasible best-known candidates even when
    the bounded optimizer stops before convergence. Inspect
    ``has_feasible_solution``, ``termination``, and ``converged`` separately.
    MBH results additionally expose ``mbh_outer_termination`` and
    ``mbh_incumbent_termination`` so the basin-search stop cannot conceal the
    inner solve that produced the retained candidate.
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
    mbh_max_hops: int = 1000
    mbh_perturb: float = 0.01
    seed: int = 42

    # -- Conversion -----------------------------------------------------------

    def tof_upper_seconds(self, sequence_len: int) -> float:
        """Maximum TOF in seconds, used for ephemeris table construction."""
        default_upper = 365.25 * 86_400.0 * (sequence_len - 1)
        if (
            self.total_tof_bounds_days is not None
            and len(self.total_tof_bounds_days) == 2
        ):
            return self.total_tof_bounds_days[1] * 86_400.0
        if self.tof_bounds_per_leg_days and all(
            len(bounds) == 2 for bounds in self.tof_bounds_per_leg_days
        ):
            return sum(b[1] for b in self.tof_bounds_per_leg_days) * 86_400.0
        # Malformed-but-present bounds must reach native validation instead of
        # failing here while deriving the independent ephemeris coverage span.
        return default_upper

    def to_native_kwargs(self, sequence_len: int) -> dict:
        """Build bounds, constraint, and algorithm kwargs for native MGA transfer solving."""
        kw: dict = {}

        # Bounds
        kw["launch_vinf_bounds"] = self.launch_vinf_bounds
        kw["launch_dir_u_bounds"] = list(self.launch_dir_u_bounds)
        kw["launch_dir_v_bounds"] = list(self.launch_dir_v_bounds)

        if self.tof_bounds_per_leg_days is not None:
            kw["tof_bounds_per_leg_days"] = self.tof_bounds_per_leg_days
            if self.tof_bounds_per_leg_days:
                kw["tof_bounds_days"] = [
                    min(b[0] for b in self.tof_bounds_per_leg_days),
                    max(b[1] for b in self.tof_bounds_per_leg_days),
                ]
            elif self.tof_bounds_days is not None:
                kw["tof_bounds_days"] = self.tof_bounds_days
            else:
                kw["tof_bounds_days"] = [30.0, 365.25 * (sequence_len - 1)]
        elif self.tof_bounds_days is not None:
            kw["tof_bounds_days"] = self.tof_bounds_days
        else:
            kw["tof_bounds_days"] = [30.0, 365.25 * (sequence_len - 1)]

        if self.alpha_bounds_per_leg is not None:
            kw["alpha_bounds_per_leg"] = self.alpha_bounds_per_leg
        if self.rp_bounds_per_flyby is not None:
            kw["rp_bounds_per_flyby"] = self.rp_bounds_per_flyby
        if self.gamma_bounds_per_flyby is not None:
            kw["gamma_bounds_per_flyby"] = self.gamma_bounds_per_flyby

        # Constraints
        if self.max_c3 is not None:
            kw["max_c3"] = self.max_c3
        if self.max_arrival_vinf is not None:
            kw["max_arrival_vinf"] = self.max_arrival_vinf
        if self.total_tof_bounds_days is not None:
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
        kw["mbh_max_hops"] = self.mbh_max_hops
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


def lambert_from_trajectories(
    departure_trajectory,
    arrival_trajectory,
    departure_epoch_et: float,
    arrival_epoch_et: float,
    mu: float,
    *,
    ctx: Context,
    revolutions: int = 0,
    prograde: bool = True,
    path: str = "short",
    branch: str = "right",
):
    """Solve a trajectory-backed Lambert transfer through the native transfer service."""

    return _native.solve_lambert_trajectory_transfer(
        departure_trajectory,
        arrival_trajectory,
        departure_epoch_et,
        arrival_epoch_et,
        mu,
        ctx=ctx.native,
        revolutions=revolutions,
        prograde=prograde,
        path=path,
        branch=branch,
    )


class Transfer:
    """Unified transfer analysis: Lambert, porkchop, flyby, Tisserand.

    A Transfer owns the problem setup (bodies, epochs, central body) and
    exposes methods for each analysis type. Shared configuration is set
    once; individual methods accept analysis-specific parameters.

    Usage::

        t = (
            Transfer("earth", "mars", central_body="sun")
            .depart_at(0.0)
            .arrive_at(2.5e7)
        )

        ctx = Context()

        result = t.lambert(ctx=ctx)
        result.c3_departure

        pc = t.porkchop(
            ctx=ctx,
            departure_window_days=120,
            departure_grid_size=41,
            arrival_grid_size=41,
        )
        pc.best_c3_departure

        fb = t.flyby("earth", v_inf_in=[5.0, 0.0, 0.0], ctx=ctx)
        fb.turning_angle_deg

        grids = t.tisserand(["venus", "earth", "mars", "jupiter"], ctx=ctx)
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
        self._central_body = (
            central_body.strip().lower()
            if central_body is not None and str(central_body).strip()
            else None
        )
        self._departure_epoch: Optional[float] = None
        self._arrival_epoch: Optional[float] = None
        self._direction = "prograde"
        self._path = "short"
        self._branch = "right"
        self._revolutions = 0

    # -- Configuration -------------------------------------------------------

    def depart_at(self, epoch: float) -> Transfer:
        self._departure_epoch = epoch
        return self

    def arrive_at(self, epoch: float) -> Transfer:
        self._arrival_epoch = epoch
        return self

    def set_direction(self, direction: str) -> Transfer:
        self._direction = direction
        return self

    def set_path(self, path: str) -> Transfer:
        self._path = path
        return self

    def set_branch(self, branch: str) -> Transfer:
        self._branch = branch
        return self

    def set_revolutions(self, revolutions: int) -> Transfer:
        self._revolutions = revolutions
        return self

    # -- Lambert -------------------------------------------------------------

    def lambert(self, *, ctx: Context):
        """Solve a single Lambert transfer with the current configuration."""
        return _native.solve_lambert_transfer(
            self._dep_key,
            self._arr_key,
            self._departure_epoch,
            self._arrival_epoch,
            central_body=self._central_body,
            revolutions=self._revolutions,
            prograde=(self._direction == "prograde"),
            path=self._path,
            branch=self._branch,
            ctx=ctx.native,
        )

    # -- Lambert with rendered arc -------------------------------------------

    def propagate_lambert(
        self,
        *,
        ctx: Context,
        samples_per_arc: int = 400,
    ):
        """Solve the Lambert transfer and render the two-body arc + body ephemeris.

        Mirrors :meth:`propagate_mga` for the single-leg case. Returns the
        native ``LambertTransferPropagationResult`` which exposes
        ``trajectory``, ``body_ephemeris``, plus the underlying solver
        scalars (``v1``, ``v2``, ``c3_departure``, etc.).
        """
        return _native.solve_lambert_propagation_transfer(
            self._dep_key,
            self._arr_key,
            self._departure_epoch,
            self._arrival_epoch,
            central_body=self._central_body,
            revolutions=self._revolutions,
            prograde=(self._direction == "prograde"),
            path=self._path,
            branch=self._branch,
            samples_per_arc=samples_per_arc,
            ctx=ctx.native,
        )

    # -- Porkchop ------------------------------------------------------------

    def porkchop(
        self,
        *,
        ctx: Context,
        departure_window_days: float = 120.0,
        arrival_window_days: float = 120.0,
        departure_grid_size: int = 31,
        arrival_grid_size: int = 31,
    ):
        """Compute a porkchop plot over departure/arrival windows."""
        _native._validate_transfer_porkchop_grid(
            departure_grid_size,
            arrival_grid_size,
        )
        dep = self._departure_epoch
        arr = self._arrival_epoch

        dep_offsets = (
            np.linspace(
                -departure_window_days, departure_window_days, departure_grid_size
            )
            * 86400.0
        )
        arr_offsets = (
            np.linspace(-arrival_window_days, arrival_window_days, arrival_grid_size)
            * 86400.0
        )
        deps = dep + dep_offsets
        arrs = arr + arr_offsets

        raw = _native.solve_porkchop_transfer(
            self._dep_key,
            self._arr_key,
            deps,
            arrs,
            central_body=self._central_body,
            revolutions=self._revolutions,
            prograde=(self._direction == "prograde"),
            path=self._path,
            branch=self._branch,
            ctx=ctx.native,
        )

        return raw

    # -- Flyby ---------------------------------------------------------------

    def flyby(
        self,
        body: str,
        v_inf_in: list[float],
        *,
        ctx: Context,
        periapsis_radius_km: Optional[float] = None,
        beta: float = 0.0,
    ):
        """Compute a gravity-assist flyby around a body."""
        body_key = body.strip().lower()

        raw = _native.compute_flyby_transfer(
            np.array(v_inf_in, dtype=np.float64),
            body_key,
            periapsis_radius_km=periapsis_radius_km,
            beta=beta,
            ctx=ctx.native,
        )

        return raw

    # -- Tisserand -----------------------------------------------------------

    def tisserand(
        self,
        bodies: list[str],
        *,
        ctx: Context,
        v_inf_min: float = 1.0,
        v_inf_max: float = 15.0,
        n_contours: int = 10,
        n_points: int = 100,
    ) -> list:
        """Compute Tisserand contour grids for one or more bodies."""
        _native._validate_transfer_tisserand_grid(len(bodies), n_contours, n_points)
        body_names = [b.strip().lower() for b in bodies]
        # Colors are a presentation concern handled by leibniz-server
        colors = ["#888888"] * len(body_names)

        return _native.compute_tisserand_grids_transfer(
            body_names,
            [v_inf_min, v_inf_max],
            n_contours,
            n_points,
            ctx=ctx.native,
            colors=colors,
        )

    # -- MGA: Enumerate sequences --------------------------------------------

    def enumerate_sequences(
        self,
        *,
        ctx: Context,
        flyby_candidates: Optional[list[str]] = None,
        max_flybys: int = 2,
        allow_resonant: bool = False,
    ) -> MGASequenceEnumeration:
        """Enumerate valid MGA flyby sequences between departure and arrival bodies."""
        candidates = (
            ["venus", "earth", "mars", "jupiter"]
            if flyby_candidates is None
            else flyby_candidates
        )
        _native._validate_mga_sequence_enumeration(
            self._dep_key,
            self._arr_key,
            [candidate.strip().lower() for candidate in candidates],
            max_flybys,
            allow_resonant,
        )

        raw = _native.enumerate_mga_sequences_native(
            departure_body=self._dep_key,
            arrival_body=self._arr_key,
            flyby_candidates=[c.strip().lower() for c in candidates],
            max_flybys=max_flybys,
            allow_resonant=allow_resonant,
            ctx=ctx.native,
        )

        return MGASequenceEnumeration(
            departure_body=raw.departure_body,
            arrival_body=raw.arrival_body,
            flyby_candidates=raw.flyby_candidates,
            max_flybys=raw.max_flybys,
            allow_resonant=raw.allow_resonant,
            sequences=raw.sequences,
            count=raw.count,
        )

    # -- MGA: Optimize -------------------------------------------------------

    def optimize_mga(
        self,
        sequence: list[str],
        *,
        ctx: Context,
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
    ):
        """Optimize an MGA/MGA-DSM trajectory for a given flyby sequence.

        The returned ``best_dv`` is ``None`` when no feasible solution exists;
        otherwise it is the finite total delta-v of the first ranked solution.
        """
        _native._validate_mga_sequence_length(len(sequence))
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
        kw = config.to_native_kwargs(len(normalized))

        sequence_config = _native.MgaSequenceConfig(
            normalized,
            [t0_lo, t0_hi],
            tof_upper,
            central_body=self._central_body,
        )
        bounds = _native.MgaBoundsConfig(
            launch_vinf_bounds=kw["launch_vinf_bounds"],
            tof_bounds_days=kw["tof_bounds_days"],
            launch_dir_u_bounds=kw["launch_dir_u_bounds"],
            launch_dir_v_bounds=kw["launch_dir_v_bounds"],
            tof_bounds_per_leg_days=kw.get("tof_bounds_per_leg_days"),
            alpha_bounds_per_leg=kw.get("alpha_bounds_per_leg"),
            rp_bounds_per_flyby=kw.get("rp_bounds_per_flyby"),
            gamma_bounds_per_flyby=kw.get("gamma_bounds_per_flyby"),
            total_tof_bounds_days=kw.get("total_tof_bounds_days"),
        )
        mission = _native.MgaMissionConfig(
            trajectory_model=trajectory_model,
            mission_mode=mission_mode,
            departure_altitude_km=departure_altitude_km,
            arrival_altitude_km=arrival_altitude_km,
            arrival_eccentricity=arrival_eccentricity,
            max_c3=kw.get("max_c3"),
            max_arrival_vinf=kw.get("max_arrival_vinf"),
        )
        optimizer = _native.MgaOptimizerOptions(
            algorithm=kw["algorithm"],
            max_revolutions=max_revolutions,
            allow_short_way=allow_short_way,
            allow_long_way=allow_long_way,
            allow_right_branch=allow_right_branch,
            allow_left_branch=allow_left_branch,
            max_family_combinations=max_family_combinations,
            population_size=kw["population_size"],
            generations=kw["generations"],
            enable_sqp_refinement=kw["enable_sqp_refinement"],
            sqp_refinement_count=kw["sqp_refinement_count"],
            sqp_max_iterations=kw["sqp_max_iterations"],
            sqp_finite_diff_step=kw["sqp_finite_diff_step"],
            mbh_stop=kw["mbh_stop"],
            mbh_max_hops=kw["mbh_max_hops"],
            mbh_perturb=kw["mbh_perturb"],
            seed=kw["seed"],
        )

        raw = _native.solve_mga_transfer(
            sequence=sequence_config,
            bounds=bounds,
            mission=mission,
            optimizer=optimizer,
            ctx=ctx.native,
        )

        return raw

    # -- MGA: Propagate ------------------------------------------------------

    def propagate_mga(
        self,
        solution,
        *,
        ctx: Context,
        samples_per_leg: int = 300,
    ) -> MGAPropagation:
        """Propagate an optimized MGA solution through the native transfer boundary."""
        raw = _native.propagate_mga_transfer_solution(
            solution,
            ctx.native,
            samples_per_leg=samples_per_leg,
        )
        return MGAPropagation(raw)

    # -- Delta-V helpers -----------------------------------------------------

    def departure_dv(
        self, altitude_km: float = 200.0, *, ctx: Context
    ) -> dict[str, float]:
        """Departure delta-V from a circular parking orbit at the departure body."""
        body = ctx.native.bodies().get(self._dep_key)
        transfer = self.lambert(ctx=ctx)
        orbit_radius = body.radius_km + altitude_km
        return _native.compute_departure_delta_v(
            transfer.v_inf_departure_mag,
            orbit_radius,
            body.mu,
        )

    def arrival_dv(
        self, altitude_km: float = 300.0, *, ctx: Context
    ) -> dict[str, float]:
        """Arrival delta-V for capture into a circular orbit at the arrival body."""
        body = ctx.native.bodies().get(self._arr_key)
        transfer = self.lambert(ctx=ctx)
        orbit_radius = body.radius_km + altitude_km
        return _native.compute_arrival_delta_v(
            transfer.v_inf_arrival_mag,
            orbit_radius,
            body.mu,
        )

    # -- Introspection -------------------------------------------------------

    def __repr__(self) -> str:
        central_body = self._central_body if self._central_body is not None else "auto"
        return f"Transfer({self._dep_key} -> {self._arr_key}, central={central_body})"
