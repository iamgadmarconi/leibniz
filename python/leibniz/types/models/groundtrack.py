from typing import Optional

from ..base import LeibnizBaseModel


class GroundTrack(LeibnizBaseModel):
    """Ground track projection of a trajectory onto a body's surface."""
    latitudes: list[float]   # geodetic latitude [deg]
    longitudes: list[float]  # geodetic longitude [deg east]
    altitudes: Optional[list[float]] = None  # altitude above surface [km]
    terminator: Optional[list[list[float]]] = None  # day/night boundary [[lat, lon], ...]
