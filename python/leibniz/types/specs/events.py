from typing import Optional
from pydantic import Field
from enum import Enum

from ..base import LeibnizBaseModel


class EventCondition(str, Enum):
    PERIAPSIS = "periapsis"
    APOAPSIS = "apoapsis"
    ASCENDING_NODE = "ascending_node"
    DESCENDING_NODE = "descending_node"
    TRUE_ANOMALY = "true_anomaly"
    RADIUS = "radius"
    CLOSEST_APPROACH = "closest_approach"
    SOI_ENTRY = "soi_entry"
    SOI_EXIT = "soi_exit"
    ECLIPSE_ENTRY = "eclipse_entry"
    ECLIPSE_EXIT = "eclipse_exit"

    @property
    def requires_nbody(self) -> bool:
        """Whether this condition requires n-body dynamics (multi-body proximity events)."""
        return self in _NBODY_CONDITIONS

    @property
    def requires_body(self) -> bool:
        """Whether this condition needs a body reference to resolve."""
        return self in _NBODY_CONDITIONS


# Conditions that require n-body dynamics and a body reference
_NBODY_CONDITIONS = frozenset({
    EventCondition.CLOSEST_APPROACH,
    EventCondition.SOI_ENTRY,
    EventCondition.SOI_EXIT,
    EventCondition.ECLIPSE_ENTRY,
    EventCondition.ECLIPSE_EXIT,
})

class EventDirection(str, Enum):
    ASCENDING = "ascending"
    DESCENDING = "descending"
    EITHER = "either"

class EventTriggerSpec(LeibnizBaseModel):
    """Event-based trigger for a burn."""

    condition: EventCondition
    occurrence: int = 1
    window: Optional[list[float]] = Field(default=None, min_length=2, max_length=2)
    offset: float = 0.0
    threshold: Optional[float] = None  # angle (deg) for true_anomaly, radius (km) for radius
    direction: EventDirection = EventDirection.EITHER
    body: Optional[str] = None  # for multi-body events (closest_approach, soi_*, eclipse_*)
