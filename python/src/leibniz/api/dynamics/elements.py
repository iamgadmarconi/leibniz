"""Orbital element conversion — standalone and composable."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

import leibniz._native as _native


@dataclass(frozen=True)
class CartesianElements:
    """Cartesian state vector."""

    x: float  # position x [km]
    y: float  # position y [km]
    z: float  # position z [km]
    vx: float  # velocity x [km/s]
    vy: float  # velocity y [km/s]
    vz: float  # velocity z [km/s]

    def to_list(self) -> list[float]:
        return [self.x, self.y, self.z, self.vx, self.vy, self.vz]

    @property
    def position(self) -> list[float]:
        return [self.x, self.y, self.z]

    @property
    def velocity(self) -> list[float]:
        return [self.vx, self.vy, self.vz]

    @classmethod
    def from_list(cls, state: list[float]) -> CartesianElements:
        return cls(*state[:6])


@dataclass(frozen=True)
class KeplerianElements:
    """Classical orbital elements."""

    a: float  # semi-major axis [km]
    e: float  # eccentricity
    i_deg: float  # inclination [deg]
    raan_deg: float  # right ascension of ascending node [deg]
    aop_deg: float  # argument of periapsis [deg]
    ta_deg: float  # true anomaly [deg]

    def to_list(self) -> list[float]:
        return [self.a, self.e, self.i_deg, self.raan_deg, self.aop_deg, self.ta_deg]

    @property
    def semi_major_axis(self) -> float:
        return self.a

    @property
    def eccentricity(self) -> float:
        return self.e

    @property
    def inclination(self) -> float:
        return self.i_deg

    @property
    def right_ascension_of_ascending_node(self) -> float:
        return self.raan_deg

    @property
    def argument_of_periapsis(self) -> float:
        return self.aop_deg

    @property
    def true_anomaly(self) -> float:
        return self.ta_deg

    @classmethod
    def from_list(cls, state: list[float]) -> KeplerianElements:
        return cls(*state[:6])


def to_keplerian(
    elements: CartesianElements,
    mu: float,
) -> KeplerianElements:
    """Convert a Cartesian state [x,y,z,vx,vy,vz] to Keplerian elements.

    Args:
        elements: CartesianElements with position and velocity [km, km/s]
        mu: gravitational parameter [km^3/s^2]

    Returns:
        KeplerianElements with angles in degrees.
    """
    r = np.asarray(elements.position, dtype=np.float64).reshape(3)
    v = np.asarray(elements.velocity, dtype=np.float64).reshape(3)
    raw = _native.cartesian_to_coe(r, v, mu)
    return KeplerianElements(
        a=raw[0],
        e=raw[1],
        i_deg=np.degrees(raw[2]),
        raan_deg=np.degrees(raw[3]),
        aop_deg=np.degrees(raw[4]),
        ta_deg=np.degrees(raw[5]),
    )


def to_cartesian(
    elements: KeplerianElements,
    mu: float,
) -> CartesianElements:
    """Convert Keplerian elements to a Cartesian state [x,y,z,vx,vy,vz].

    Args:
        elements: KeplerianElements with angles in degrees.
        mu: gravitational parameter [km^3/s^2]

    Returns:
        CartesianElements with position and velocity [km, km/s].
    """
    raw = _native.coe_to_cartesian_ta_deg(
        elements.a,
        elements.e,
        elements.i_deg,
        elements.raan_deg,
        elements.aop_deg,
        elements.ta_deg,
        mu,
    )
    return CartesianElements(
        x=raw[0],
        y=raw[1],
        z=raw[2],
        vx=raw[3],
        vy=raw[4],
        vz=raw[5],
    )


def to_keplerian_series(
    elements: list[CartesianElements],
    mu: float,
) -> list[KeplerianElements]:
    """Convert a trajectory (list of Cartesian states) to Keplerian elements."""
    if not elements:
        return []
    states = np.array([e.to_list() for e in elements], dtype=np.float64)
    raw = _native.batch_cartesian_to_coe(states, mu)  # (N, 6), angles in radians
    return [
        KeplerianElements(
            a=float(row[0]),
            e=float(row[1]),
            i_deg=float(np.degrees(row[2])),
            raan_deg=float(np.degrees(row[3])),
            aop_deg=float(np.degrees(row[4])),
            ta_deg=float(np.degrees(row[5])),
        )
        for row in raw
    ]


def to_cartesian_series(
    elements: list[KeplerianElements],
    mu: float,
) -> list[CartesianElements]:
    """Convert a list of Keplerian elements to a list of Cartesian states."""
    if not elements:
        return []
    coes = np.array([e.to_list() for e in elements], dtype=np.float64)
    raw = _native.batch_coe_to_cartesian(coes, mu)  # (N, 6)
    return [CartesianElements.from_list(row.tolist()) for row in raw]
