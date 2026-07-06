"""Closed-loop ADCS component spec facade.

The facade emits EXACTLY the frozen JSON schema owned by
``native/config/src/dto/adcs.rs`` (single source of truth) for the
unified ``Simulation.add_component(..., "adcs", spec)`` execution path.

FROZEN conventions: scalar-first Hamilton quaternion ``[qw, qx, qy, qz]``,
body-to-inertial; SI rotational units.
"""

from __future__ import annotations

from .fsw import (
    Allocator,
    Bdot,
    CmgSteering,
    Detumble,
    GroundTargetTrack,
    InertialHold,
    Lqr,
    LvlhHold,
    Mekf,
    MomentumManager,
    Pd,
    PerfectNav,
    Pid,
    QuaternionProfile,
    Scripted,
    Slew,
    SunPointing,
    TimelineEntry,
    VelocityAligned,
)
from .hardware import (
    AttitudeSubsystem,
    Cmg,
    FuelTank,
    Gyro,
    Magnetometer,
    Magnetorquer,
    MassProperties,
    OrbitKnowledge,
    Rcs,
    RcsThruster,
    ReactionWheel,
    StarTracker,
    SunSensor,
)
from .results import AdcsResult
from .simulation import AdcsComponentSpec

__all__ = [
    "AdcsResult",
    "AdcsComponentSpec",
    "Allocator",
    "AttitudeSubsystem",
    "Bdot",
    "Cmg",
    "CmgSteering",
    "Detumble",
    "FuelTank",
    "GroundTargetTrack",
    "Gyro",
    "InertialHold",
    "Lqr",
    "LvlhHold",
    "Magnetometer",
    "Magnetorquer",
    "MassProperties",
    "Mekf",
    "MomentumManager",
    "OrbitKnowledge",
    "Pd",
    "PerfectNav",
    "Pid",
    "QuaternionProfile",
    "Rcs",
    "RcsThruster",
    "ReactionWheel",
    "Scripted",
    "Slew",
    "StarTracker",
    "SunPointing",
    "SunSensor",
    "TimelineEntry",
    "VelocityAligned",
]
