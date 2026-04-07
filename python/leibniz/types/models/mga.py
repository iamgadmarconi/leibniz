from __future__ import annotations

from enum import Enum

from ..base import LeibnizBaseModel


class MGATrajectoryModel(str, Enum):
    MGADSM = "mgadsm"
    MGA = "mga"


class MGAMissionMode(str, Enum):
    ORBIT_INSERTION = "orbit_insertion"
    TOTAL_DV_ORBIT_INSERTION = "total_dv_orbit_insertion"
    RENDEZVOUS = "rendezvous"
    TOTAL_DV_RENDEZVOUS = "total_dv_rendezvous"
    ASTEROID_TARGET = "asteroid_target"
    TIME2AUS = "time2aus"


class MGAAlgorithm(str, Enum):
    JDE_SQP = "jde_sqp"
    MBH_SQP = "mbh_sqp"
    SQP = "sqp"


class MGASequenceEnumeration(LeibnizBaseModel):
    """Enumeration of valid MGA flyby sequences."""
    departure_body: str
    arrival_body: str
    flyby_candidates: list[str]
    max_flybys: int
    allow_resonant: bool
    sequences: list[list[str]]
    count: int


# Response DTO classes (MGADSMLeg, MGADSMFlyby, MGADSMDecisionVector,
# MGADSMSolution) have been collapsed into native types in leibniz._native
# (MgaLeg, MgaSolutionFlyby, MgaDecisionVector, MgaSolution).
#
# The Pydantic request versions are in types/requests/mga.py for server
# request parsing compatibility.
