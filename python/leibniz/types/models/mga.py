from __future__ import annotations

from enum import Enum
from typing import Any, Optional

from ..base import LeibnizBaseModel
from .epoch import Epoch
from .lambert import LambertArc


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


class MGADSMLeg(LambertArc):
    """A single MGA-DSM leg: Lambert arc + optional deep-space maneuver."""
    dsm_epoch: Optional[Epoch] = None
    alpha: Optional[float] = None
    dsm_state_pre: Optional[list[float]] = None
    dsm_state_post: Optional[list[float]] = None
    dsm_delta_v: Optional[list[float]] = None  # 3-element
    dsm_dv: float


class MGADSMFlyby(LeibnizBaseModel):
    body: str
    epoch: Epoch
    body_state: list[float]  # 6-element, native boundary
    v_inf_in: list[float]    # 3-element
    v_inf_out: list[float]   # 3-element
    v_inf_in_mag: float
    v_inf_out_mag: float
    periapsis_radius_km: float
    periapsis_altitude_km: float
    gamma_rad: Optional[float] = None
    delta_v: float = 0.0
    turning_angle_rad: float
    turning_angle_deg: float
    eccentricity: float
    semi_major_axis_km: float
    impact_parameter_km: float


class MGADSMDecisionVector(LeibnizBaseModel):
    launch_vinf: Optional[float] = None
    launch_dir_u: Optional[float] = None
    launch_dir_v: Optional[float] = None
    tof_days: list[float]
    alpha: Optional[list[float]] = None
    periapsis_radius_km: Optional[list[float]] = None
    gamma_rad: Optional[list[float]] = None


class MGADSMSolution(LeibnizBaseModel):
    trajectory_model: MGATrajectoryModel
    mission_mode: MGAMissionMode
    total_dv: float
    onboard_dv: float
    departure_dv: float
    arrival_dv: float
    total_dsm_dv: float
    launch_vinf: float
    c3_departure: float
    v_inf_arrival: float
    launch_epoch: Epoch
    tof_days: list[float]
    total_tof_days: float
    decision: MGADSMDecisionVector
    legs: list[MGADSMLeg]
    flybys: list[MGADSMFlyby]
    departure_state: list[float]  # 6-element, native boundary
    arrival_state: list[float]    # 6-element, native boundary


class MGASequenceEnumeration(LeibnizBaseModel):
    """Enumeration of valid MGA flyby sequences."""
    departure_body: str
    arrival_body: str
    flyby_candidates: list[str]
    max_flybys: int
    allow_resonant: bool
    sequences: list[list[str]]
    count: int


class MGAPropagation(LeibnizBaseModel):
    """A propagated MGA trajectory (server-facing DTO).

    For the internal API, use ``leibniz.api.results.MGAPropagation``
    (plain class with native Trajectory objects).
    """
    trajectory: dict[str, Any]
    body_ephemeris: dict[str, dict[str, Any]]
    sequence: list[str]
    launch_epoch: Epoch
    total_tof_days: float
