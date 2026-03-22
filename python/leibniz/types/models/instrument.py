from enum import Enum
from typing import Optional

from pydantic import Field

from ..base import LeibnizBaseModel


class FovType(str, Enum):
    CIRCULAR = "circular"
    RECTANGULAR = "rectangular"


class PointingType(str, Enum):
    NADIR = "nadir"
    OFF_NADIR = "off_nadir"


class IlluminationType(str, Enum):
    ANY = "any"
    SUNLIT = "sunlit"
    DARK = "dark"


class InstrumentModel(LeibnizBaseModel):
    name: str = "instrument"
    fov_type: FovType = FovType.CIRCULAR
    half_angle_deg: float = Field(default=30.0, gt=0, lt=90)
    cross_track_deg: Optional[float] = Field(default=None, gt=0, lt=90)
    along_track_deg: Optional[float] = Field(default=None, gt=0, lt=90)
    pointing: PointingType = PointingType.NADIR
    roll_deg: float = 0.0
    pitch_deg: float = 0.0
    illumination: IlluminationType = IlluminationType.ANY
    max_range_km: Optional[float] = Field(default=None, gt=0)
    min_solar_exclusion_deg: Optional[float] = Field(default=None, gt=0)
    mass_kg: float = Field(default=0.0, ge=0)
