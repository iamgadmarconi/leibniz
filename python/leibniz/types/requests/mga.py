from __future__ import annotations

from typing import Optional

from pydantic import Field, field_validator

from ..base import LeibnizBaseModel
from ...core.errors import ValidationError
from ..configs.mga import (
    MGADSMAlgorithmConfig,
    MGADSMConstraintConfig,
    MGADSMCustomTargetConfig,
    MGADSMDecisionBoundsConfig,
)
from ..models.epoch import Epoch
from ..models.mga import MGADSMLeg, MGADSMSolution, MGAMissionMode, MGATrajectoryModel


class MGAEnumerateRequest(LeibnizBaseModel):
    departure_body: str = "earth"
    arrival_body: str = "jupiter"
    flyby_candidates: list[str] = Field(default_factory=lambda: ["venus", "earth", "mars"])
    max_flybys: int = 2
    allow_resonant: bool = False


class MGADSMOptimizeRequest(LeibnizBaseModel):
    sequence: list[str]
    launch_window: list[Epoch] = Field(min_length=2, max_length=2)
    trajectory_model: MGATrajectoryModel = MGATrajectoryModel.MGADSM
    launch_vinf_bounds_kms: Optional[list[float]] = Field(default=None, min_length=2, max_length=2)
    tof_bounds_days: Optional[list[float]] = Field(default=None, min_length=2, max_length=2)
    max_total_tof_days: Optional[float] = None
    mission_mode: MGAMissionMode = MGAMissionMode.TOTAL_DV_ORBIT_INSERTION
    departure_altitude_km: float = 200.0
    arrival_altitude_km: float = 300.0
    arrival_eccentricity: float = 0.0
    max_c3: Optional[float] = None
    max_arrival_vinf: Optional[float] = None
    max_revolutions: int = 0
    allow_short_way: bool = True
    allow_long_way: bool = False
    allow_right_branch: bool = True
    allow_left_branch: bool = True
    max_family_combinations: int = 256
    decision_bounds: Optional[MGADSMDecisionBoundsConfig] = None
    constraints: Optional[MGADSMConstraintConfig] = None
    algorithm: Optional[MGADSMAlgorithmConfig] = None
    custom_target: Optional[MGADSMCustomTargetConfig] = None
    population_size: int = 0
    generations: int = 500

    @field_validator("sequence")
    @classmethod
    def _min_sequence(cls, v: list[str]) -> list[str]:
        normalized = [s.strip().lower() for s in v]
        if len(normalized) < 2:
            raise ValidationError("sequence must have at least 2 bodies")
        return normalized


class MGAPropagateRequest(LeibnizBaseModel):
    sequence: list[str]
    solution: MGADSMSolution
    samples_per_leg: int = 300
