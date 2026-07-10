"""ADCS hardware spec dataclasses (owned by the adcs-python-facade
package). Field names mirror the frozen JSON schema in
``native/config/src/dto/adcs.rs`` (single source of truth) — every
``to_dict()`` emits exactly the corresponding DTO block, so a facade-built
spec validates through ``leibniz validate``.

FROZEN conventions: scalar-first Hamilton quaternion ``[qw, qx, qy, qz]``,
body-to-inertial; SI rotational units (rad, rad/s, N*m, N*m*s, kg*m^2,
A*m^2, tesla). The only translational escape hatch is
:class:`OrbitKnowledge` sigmas in km and km/s.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Sequence

from .._time import validated_integer


def _vec3(values: Sequence[float]) -> list[float]:
    """Copy a 3-vector into a plain JSON-ready list."""
    return [float(values[0]), float(values[1]), float(values[2])]


def _quat(values: Sequence[float]) -> list[float]:
    """Copy a scalar-first Hamilton quaternion into a JSON-ready list."""
    return [float(values[0]), float(values[1]), float(values[2]), float(values[3])]


def _mat3(values: Sequence[Sequence[float]]) -> list[list[float]]:
    """Copy a 3x3 matrix into nested JSON-ready lists."""
    return [_vec3(row) for row in values]


@dataclass
class MassProperties:
    """Rigid-body mass properties (``mass_properties`` DTO block)."""

    inertia_b_kg_m2: Sequence[Sequence[float]]
    """Body-frame inertia tensor, kg*m^2 (symmetric positive definite)."""
    com_offset_b_m: Sequence[float] = (0.0, 0.0, 0.0)
    """Center-of-mass offset from the body origin, m."""

    def to_dict(self) -> dict:
        return {
            "inertia_b_kg_m2": _mat3(self.inertia_b_kg_m2),
            "com_offset_b_m": _vec3(self.com_offset_b_m),
        }


@dataclass
class ReactionWheel:
    """Reaction-wheel hardware spec (``reaction_wheels`` DTO entry)."""

    name: str
    """Unique wheel name (RNG substreams derive from names)."""
    spin_axis_b: Sequence[float]
    """Body-frame spin axis (unit)."""
    max_torque_nm: float
    """Maximum motor torque, N*m."""
    max_momentum_nms: float
    """Maximum stored momentum, N*m*s."""
    rotor_inertia_kg_m2: float
    """Rotor axial inertia, kg*m^2."""

    def to_dict(self) -> dict:
        return {
            "name": self.name,
            "spin_axis_b": _vec3(self.spin_axis_b),
            "max_torque_nm": float(self.max_torque_nm),
            "max_momentum_nms": float(self.max_momentum_nms),
            "rotor_inertia_kg_m2": float(self.rotor_inertia_kg_m2),
        }


@dataclass
class Cmg:
    """Single-gimbal control-moment-gyro spec (``cmgs`` DTO entry)."""

    name: str
    """Unique CMG name."""
    gimbal_axis_b: Sequence[float]
    """Body-frame gimbal axis (unit)."""
    wheel_axis_b_at_zero: Sequence[float]
    """Body-frame wheel axis at zero gimbal angle (unit, orthogonal to
    the gimbal axis)."""
    rotor_momentum_nms: float
    """Rotor angular momentum, N*m*s."""
    max_gimbal_rate_rad_s: float
    """Maximum gimbal rate, rad/s."""
    gimbal_limits_rad: tuple[float, float] | None = None
    """Optional gimbal angle limits ``(min, max)``, rad."""

    def to_dict(self) -> dict:
        out = {
            "name": self.name,
            "gimbal_axis_b": _vec3(self.gimbal_axis_b),
            "wheel_axis_b_at_zero": _vec3(self.wheel_axis_b_at_zero),
            "rotor_momentum_nms": float(self.rotor_momentum_nms),
            "max_gimbal_rate_rad_s": float(self.max_gimbal_rate_rad_s),
        }
        if self.gimbal_limits_rad is not None:
            out["gimbal_limits_rad"] = [
                float(self.gimbal_limits_rad[0]),
                float(self.gimbal_limits_rad[1]),
            ]
        return out


@dataclass
class Magnetorquer:
    """Magnetorquer hardware spec (``magnetorquers`` DTO entry)."""

    name: str
    """Unique magnetorquer name."""
    axis_b: Sequence[float]
    """Body-frame dipole axis (unit)."""
    max_dipole_a_m2: float
    """Maximum dipole moment, A*m^2."""

    def to_dict(self) -> dict:
        return {
            "name": self.name,
            "axis_b": _vec3(self.axis_b),
            "max_dipole_a_m2": float(self.max_dipole_a_m2),
        }


@dataclass
class Gyro:
    """Rate-gyro hardware spec (``gyros`` DTO entry)."""

    name: str
    """Unique gyro name."""
    sample_rate_hz: float
    """Sample rate, Hz."""
    arw_rad_per_sqrt_s: float
    """Angle random walk density, rad/sqrt(s)."""
    rrw_rad_per_s_per_sqrt_s: float
    """Rate random walk (bias instability) density, (rad/s)/sqrt(s)."""
    initial_bias_sigma_rad_s: float
    """Initial bias 1-sigma, rad/s."""
    misalignment: Sequence[Sequence[float]] | None = None
    """Optional misalignment matrix."""

    def to_dict(self) -> dict:
        out = {
            "name": self.name,
            "sample_rate_hz": float(self.sample_rate_hz),
            "arw_rad_per_sqrt_s": float(self.arw_rad_per_sqrt_s),
            "rrw_rad_per_s_per_sqrt_s": float(self.rrw_rad_per_s_per_sqrt_s),
            "initial_bias_sigma_rad_s": float(self.initial_bias_sigma_rad_s),
        }
        if self.misalignment is not None:
            out["misalignment"] = _mat3(self.misalignment)
        return out


@dataclass
class StarTracker:
    """Star-tracker hardware spec (``star_trackers`` DTO entry)."""

    name: str
    """Unique star-tracker name."""
    sample_rate_hz: float
    """Sample rate, Hz."""
    q_bs: Sequence[float]
    """Sensor-to-body mounting quaternion, scalar-first Hamilton."""
    sigma_cross_rad: float
    """Cross-boresight noise 1-sigma, rad."""
    sigma_roll_rad: float
    """About-boresight (roll) noise 1-sigma, rad."""
    sun_exclusion_rad: float
    """Sun exclusion half-angle, rad."""
    earth_exclusion_rad: float
    """Earth exclusion half-angle, rad."""
    max_rate_rad_s: float
    """Maximum tracked body rate, rad/s."""

    def to_dict(self) -> dict:
        return {
            "name": self.name,
            "sample_rate_hz": float(self.sample_rate_hz),
            "q_bs": _quat(self.q_bs),
            "sigma_cross_rad": float(self.sigma_cross_rad),
            "sigma_roll_rad": float(self.sigma_roll_rad),
            "sun_exclusion_rad": float(self.sun_exclusion_rad),
            "earth_exclusion_rad": float(self.earth_exclusion_rad),
            "max_rate_rad_s": float(self.max_rate_rad_s),
        }


@dataclass
class Magnetometer:
    """Magnetometer hardware spec (``magnetometers`` DTO entry)."""

    name: str
    """Unique magnetometer name."""
    sample_rate_hz: float
    """Sample rate, Hz."""
    sigma_t: float
    """Per-axis noise 1-sigma, tesla."""
    bias_b_t: Sequence[float] = (0.0, 0.0, 0.0)
    """Body-frame bias, tesla."""
    misalignment: Sequence[Sequence[float]] | None = None
    """Optional misalignment matrix."""

    def to_dict(self) -> dict:
        out = {
            "name": self.name,
            "sample_rate_hz": float(self.sample_rate_hz),
            "sigma_t": float(self.sigma_t),
            "bias_b_t": _vec3(self.bias_b_t),
        }
        if self.misalignment is not None:
            out["misalignment"] = _mat3(self.misalignment)
        return out


@dataclass
class SunSensor:
    """Sun-sensor hardware spec (``sun_sensors`` DTO entry)."""

    name: str
    """Unique sun-sensor name."""
    sample_rate_hz: float
    """Sample rate, Hz."""
    boresight_b: Sequence[float]
    """Body-frame boresight direction (unit)."""
    fov_half_angle_rad: float
    """Field-of-view half angle, rad (in (0, pi])."""
    sigma_rad: float
    """Angular noise 1-sigma, rad."""

    def to_dict(self) -> dict:
        return {
            "name": self.name,
            "sample_rate_hz": float(self.sample_rate_hz),
            "boresight_b": _vec3(self.boresight_b),
            "fov_half_angle_rad": float(self.fov_half_angle_rad),
            "sigma_rad": float(self.sigma_rad),
        }


@dataclass
class OrbitKnowledge:
    """Onboard orbit-knowledge channel (``orbit_knowledge`` DTO block).

    Either perfect truth knowledge (the default) or GPS-like noisy
    knowledge when both sigmas are given (the only spec using km / km/s
    units — the frozen translational escape hatch).
    """

    position_sigma_km: float | None = None
    """Per-axis position noise 1-sigma, km (``gps_noise`` variant)."""
    velocity_sigma_km_s: float | None = None
    """Per-axis velocity noise 1-sigma, km/s (``gps_noise`` variant)."""

    def to_dict(self) -> dict:
        if (self.position_sigma_km is None) != (self.velocity_sigma_km_s is None):
            raise ValueError(
                "OrbitKnowledge: position_sigma_km and velocity_sigma_km_s "
                "must be given together (gps_noise) or both omitted (truth)"
            )
        if self.position_sigma_km is None:
            return {"type": "truth"}
        return {
            "type": "gps_noise",
            "position_sigma_km": float(self.position_sigma_km),
            "velocity_sigma_km_s": float(self.velocity_sigma_km_s),
        }


@dataclass
class FuelTank:
    """RCS fuel tank (``rcs.tanks`` DTO entry)."""

    name: str
    """Unique tank name."""
    fuel_mass_kg: float
    """Fuel mass, kg."""

    def to_dict(self) -> dict:
        return {"name": self.name, "fuel_mass_kg": float(self.fuel_mass_kg)}


@dataclass
class RcsThruster:
    """RCS thruster spec (``rcs.thrusters`` DTO entry)."""

    name: str
    """Unique thruster name."""
    position_b_m: Sequence[float]
    """Body-frame mounting position, m."""
    direction_b: Sequence[float]
    """Body-frame thrust direction (unit)."""
    max_thrust_n: float
    """Maximum thrust, N."""
    isp_s: float
    """Specific impulse, s."""

    def to_dict(self) -> dict:
        return {
            "name": self.name,
            "position_b_m": _vec3(self.position_b_m),
            "direction_b": _vec3(self.direction_b),
            "max_thrust_n": float(self.max_thrust_n),
            "isp_s": float(self.isp_s),
        }


@dataclass
class Rcs:
    """RCS propulsion system (``rcs`` DTO block)."""

    tanks: list[FuelTank]
    """Fuel tanks."""
    thrusters: list[RcsThruster]
    """RCS thrusters."""
    thruster_tank_map: list[int]
    """Tank index feeding each thruster (parallel to ``thrusters``)."""

    def to_dict(self) -> dict:
        return {
            "tanks": [tank.to_dict() for tank in self.tanks],
            "thrusters": [thruster.to_dict() for thruster in self.thrusters],
            "thruster_tank_map": [
                validated_integer(
                    index,
                    label=f"thruster_tank_map[{position}]",
                    minimum=0,
                )
                for position, index in enumerate(self.thruster_tank_map)
            ],
        }


@dataclass
class AttitudeSubsystem:
    """Attitude subsystem aggregate: mass properties plus actuator and
    sensor hardware specs. ``to_dict()`` emits the ``attitude`` block of
    the ``SpacecraftDto`` in the frozen JSON schema.
    """

    mass_properties: MassProperties
    """Rigid-body mass properties."""
    reaction_wheels: list[ReactionWheel] = field(default_factory=list)
    """Reaction-wheel hardware specs."""
    cmgs: list[Cmg] = field(default_factory=list)
    """Control-moment-gyro hardware specs."""
    magnetorquers: list[Magnetorquer] = field(default_factory=list)
    """Magnetorquer hardware specs."""
    gyros: list[Gyro] = field(default_factory=list)
    """Rate-gyro hardware specs."""
    star_trackers: list[StarTracker] = field(default_factory=list)
    """Star-tracker hardware specs."""
    magnetometers: list[Magnetometer] = field(default_factory=list)
    """Magnetometer hardware specs."""
    sun_sensors: list[SunSensor] = field(default_factory=list)
    """Sun-sensor hardware specs."""
    orbit_knowledge: OrbitKnowledge | None = None
    """Onboard orbit-knowledge channel."""
    rcs: Rcs | None = None
    """RCS propulsion system."""

    def to_dict(self) -> dict:
        out: dict = {"mass_properties": self.mass_properties.to_dict()}
        if self.reaction_wheels:
            out["reaction_wheels"] = [wheel.to_dict() for wheel in self.reaction_wheels]
        if self.cmgs:
            out["cmgs"] = [cmg.to_dict() for cmg in self.cmgs]
        if self.magnetorquers:
            out["magnetorquers"] = [mtq.to_dict() for mtq in self.magnetorquers]
        if self.gyros:
            out["gyros"] = [gyro.to_dict() for gyro in self.gyros]
        if self.star_trackers:
            out["star_trackers"] = [tracker.to_dict() for tracker in self.star_trackers]
        if self.magnetometers:
            out["magnetometers"] = [mag.to_dict() for mag in self.magnetometers]
        if self.sun_sensors:
            out["sun_sensors"] = [sensor.to_dict() for sensor in self.sun_sensors]
        if self.orbit_knowledge is not None:
            out["orbit_knowledge"] = self.orbit_knowledge.to_dict()
        if self.rcs is not None:
            out["rcs"] = self.rcs.to_dict()
        return out
