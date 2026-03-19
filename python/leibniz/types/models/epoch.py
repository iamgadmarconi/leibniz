from datetime import datetime, timezone
from enum import Enum

from pydantic import model_validator

from ..base import LeibnizBaseModel
from .frames import ReferenceFrame

# J2000.0 epoch: 2000-01-01T12:00:00 UTC
_J2000_DT = datetime(2000, 1, 1, 12, 0, 0, tzinfo=timezone.utc)


class EpochUnit(str, Enum):
    """Unit/representation of the epoch value."""
    ET_SECONDS = "et_seconds"   # SPICE ephemeris time (seconds past J2000)
    JD = "jd"                   # Julian Date
    MJD = "mjd"                 # Modified Julian Date
    UNIX_SECONDS = "unix_seconds"


class Epoch(LeibnizBaseModel):
    """A moment in time with explicit unit."""
    value: float
    unit: EpochUnit = EpochUnit.ET_SECONDS

    @model_validator(mode="before")
    @classmethod
    def _coerce_from_string(cls, data):
        if isinstance(data, str):
            dt = datetime.fromisoformat(data)
            if dt.tzinfo is None:
                dt = dt.replace(tzinfo=timezone.utc)
            et = (dt - _J2000_DT).total_seconds()
            return {"value": et, "unit": "et_seconds"}
        if isinstance(data, (int, float)):
            return {"value": float(data), "unit": "et_seconds"}
        return data


class EpochWithFrame(LeibnizBaseModel):
    """Time and reference frame for a state vector."""
    epoch: Epoch
    frame: ReferenceFrame = ReferenceFrame.ECLIPJ2000

class TimeWindow(LeibnizBaseModel):
    earliest: Epoch
    latest: Epoch

