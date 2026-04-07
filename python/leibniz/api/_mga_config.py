"""MGA optimization configuration — consolidates bounds, constraints, and algorithm."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Optional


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

    @classmethod
    def from_legacy(
        cls,
        decision_bounds=None,
        constraints=None,
        algorithm=None,
    ) -> MgaOptimizeConfig:
        """Build from legacy ``MGADSMDecisionBoundsConfig`` / ``MGADSMConstraintConfig`` / ``MGADSMAlgorithmConfig``."""
        config = cls()

        if decision_bounds:
            db = decision_bounds
            if db.launch_vinf_bounds_kms:
                config.launch_vinf_bounds = db.launch_vinf_bounds_kms
            config.launch_dir_u_bounds = list(db.launch_dir_u_bounds)
            config.launch_dir_v_bounds = list(db.launch_dir_v_bounds)
            if db.tof_bounds_days_per_leg:
                config.tof_bounds_per_leg_days = db.tof_bounds_days_per_leg
            if db.alpha_bounds_per_leg:
                config.alpha_bounds_per_leg = db.alpha_bounds_per_leg
            if db.periapsis_radius_bounds_km_per_flyby:
                config.rp_bounds_per_flyby = db.periapsis_radius_bounds_km_per_flyby
            if db.gamma_bounds_rad_per_flyby:
                config.gamma_bounds_per_flyby = db.gamma_bounds_rad_per_flyby

        if constraints:
            c = constraints
            if c.max_c3 is not None:
                config.max_c3 = c.max_c3
            if c.max_arrival_vinf is not None:
                config.max_arrival_vinf = c.max_arrival_vinf
            if c.total_tof_days:
                config.total_tof_bounds_days = list(c.total_tof_days)

        if algorithm:
            algo = algorithm
            config.algorithm = algo.name.value
            config.population_size = algo.population_size
            config.generations = algo.generations
            config.enable_sqp_refinement = algo.enable_sqp_refinement
            config.sqp_refinement_count = algo.sqp_refinement_count
            config.sqp_max_iterations = algo.sqp_max_iterations
            config.sqp_finite_diff_step = algo.sqp_finite_diff_step
            config.mbh_stop = algo.mbh_stop
            config.mbh_perturb = algo.mbh_perturb
            config.seed = algo.seed

        return config
