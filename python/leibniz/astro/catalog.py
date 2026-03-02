"""Body catalog metadata for SPICE-backed ephemerides."""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class BodyEntry:
    """Metadata for a supported body in the built-in ephemeris catalog."""

    spice_id: int
    mu: float  # km^3/s^2
    radius_km: float
    color: str


BODY_CATALOG: dict[str, BodyEntry] = {
    "sun": BodyEntry(spice_id=10, mu=132712440041.94, radius_km=695700.0, color="#FDB813"),
    "mercury": BodyEntry(spice_id=1, mu=22031.868551, radius_km=2439.7, color="#8C7E6C"),
    "venus": BodyEntry(spice_id=2, mu=324858.592, radius_km=6051.8, color="#E8CDA0"),
    "earth": BodyEntry(spice_id=399, mu=398600.435507, radius_km=6371.0, color="#2B65EC"),
    "moon": BodyEntry(spice_id=301, mu=4902.800066, radius_km=1737.4, color="#C0C0C0"),
    "mars": BodyEntry(spice_id=4, mu=42828.375816, radius_km=3389.5, color="#C1440E"),
}


_CR3BP_SYSTEMS: dict[str, tuple[str, str]] = {
    "earth_moon": ("earth", "moon"),
    "sun_earth": ("sun", "earth"),
    "sun_mars": ("sun", "mars"),
    "sun_venus": ("sun", "venus"),
    "sun_mercury": ("sun", "mercury"),
}

_CR3BP_DISTANCE_SCALE_KM: dict[str, float] = {
    "earth_moon": 384400.0,
    "sun_earth": 149597870.7,
    "sun_mars": 227939200.0,
    "sun_venus": 108208000.0,
    "sun_mercury": 57909050.0,
}


__all__ = [
    "BodyEntry",
    "BODY_CATALOG",
    "_CR3BP_SYSTEMS",
    "_CR3BP_DISTANCE_SCALE_KM",
]
