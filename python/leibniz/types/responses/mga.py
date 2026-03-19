from __future__ import annotations

from ..base import LeibnizBaseModel
from ..models.mga import (
    MGAAlgorithm,
    MGADSMSolution,
    MGAMissionMode,
    MGAPropagation,
    MGASequenceEnumeration,
    MGATrajectoryModel,
)


class MGAEnumerateResponse(LeibnizBaseModel):
    enumeration: MGASequenceEnumeration


class MGADSMOptimizeResponse(LeibnizBaseModel):
    sequence: list[str]
    trajectory_model: MGATrajectoryModel
    mission_mode: MGAMissionMode
    algorithm_used: MGAAlgorithm
    solutions: list[MGADSMSolution]
    best_dv: float
    f_evals: int
    family_assignments_considered: int
    converged: bool


class MGAPropagateResponse(LeibnizBaseModel):
    propagation: MGAPropagation
