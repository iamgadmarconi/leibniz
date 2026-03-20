from __future__ import annotations

from typing import Optional

from pydantic import Field

from ..base import LeibnizBaseModel
from ..models.epoch import Epoch
from ..models.mga import MGAAlgorithm


class MGADSMDecisionBoundsConfig(LeibnizBaseModel):
    """Bounds on the MGA-DSM decision vector."""
    launch_vinf_bounds_kms: Optional[list[float]] = Field(default=None, min_length=2, max_length=2)
    launch_dir_u_bounds: list[float] = Field(default_factory=lambda: [0.0, 1.0], min_length=2, max_length=2)
    launch_dir_v_bounds: list[float] = Field(default_factory=lambda: [0.0, 1.0], min_length=2, max_length=2)
    tof_bounds_days_per_leg: Optional[list[list[float]]] = None
    alpha_bounds_per_leg: Optional[list[list[float]]] = None
    periapsis_radius_bounds_km_per_flyby: Optional[list[list[float]]] = None
    gamma_bounds_rad_per_flyby: Optional[list[list[float]]] = None


class MGADSMConstraintConfig(LeibnizBaseModel):
    """Constraints on the MGA-DSM solution."""
    total_tof_days: Optional[list[float]] = Field(default=None, min_length=2, max_length=2)
    max_c3: Optional[float] = None
    max_arrival_vinf: Optional[float] = None


class MGADSMAlgorithmConfig(LeibnizBaseModel):
    """Optimizer algorithm configuration."""
    name: MGAAlgorithm = MGAAlgorithm.JDE_SQP
    population_size: int = 0
    generations: int = 500
    enable_sqp_refinement: bool = False
    sqp_refinement_count: int = 5
    sqp_max_iterations: int = 150
    sqp_finite_diff_step: float = 1.0e-5
    mbh_stop: int = 5
    mbh_perturb: float = 0.01
    seed: int = 42


class MGADSMCustomTargetConfig(LeibnizBaseModel):
    """Custom target body definition for MGA missions."""
    body: str = "custom_target"
    epoch: Epoch
    keplerian: list[float] = Field(min_length=6, max_length=6)
    mu: float = 0.0
    radius_km: float = 0.0
    min_flyby_altitude_km: float = 0.0
