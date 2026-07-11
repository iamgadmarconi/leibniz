from __future__ import annotations

import json
from collections.abc import Mapping
from dataclasses import dataclass
from typing import Any, Optional

import leibniz._native as _native

from ...core.errors import ValidationError
from .instruments.instrument import Instrument


@dataclass(frozen=True)
class ThrusterSpec:
    name: str
    position_b: list[float]
    direction_b: list[float]
    max_thrust_n: float
    isp_s: float

    def to_dict(self) -> dict[str, object]:
        return {
            "name": self.name,
            "position_b": list(self.position_b),
            "direction_b": list(self.direction_b),
            "max_thrust_n": self.max_thrust_n,
            "isp_s": self.isp_s,
        }


@dataclass(frozen=True)
class FuelTank:
    name: str
    fuel_mass_kg: float

    def to_dict(self) -> dict[str, object]:
        return {"name": self.name, "fuel_mass_kg": self.fuel_mass_kg}


@dataclass(frozen=True)
class PropulsionSpec:
    thrusters: list[ThrusterSpec]
    tanks: list[FuelTank]
    thruster_tank_map: list[int]

    def to_dict(self) -> dict[str, object]:
        """Canonical v1 config/Python propulsion transport."""
        return {
            "thrusters": [thruster.to_dict() for thruster in self.thrusters],
            "tanks": [tank.to_dict() for tank in self.tanks],
            "thruster_tank_map": list(self.thruster_tank_map),
        }

    def to_native(self):
        return _native.PropulsionSpec(
            thrusters=[
                _native.ThrusterSpec(
                    name=thruster.name,
                    position_b=list(thruster.position_b),
                    direction_b=list(thruster.direction_b),
                    max_thrust_n=thruster.max_thrust_n,
                    isp_s=thruster.isp_s,
                )
                for thruster in self.thrusters
            ],
            tanks=[
                _native.FuelTank(
                    name=tank.name,
                    fuel_mass_kg=tank.fuel_mass_kg,
                )
                for tank in self.tanks
            ],
            thruster_tank_map=list(self.thruster_tank_map),
        )


class SpacecraftState:
    """Public typed state wrapper around the native spacecraft state DTO."""

    def __init__(self, native_state: _native.PySpacecraftState) -> None:
        self._native_state = native_state

    @classmethod
    def translational(
        cls,
        state_vector: list[float],
        *,
        frame: str = "J2000",
        epoch: float,
    ) -> SpacecraftState:
        return cls(
            _native.PySpacecraftState(
                state_vector=list(state_vector),
                frame=frame,
                epoch=epoch,
                state_layout="translational6",
                frame_semantics="physical_cartesian",
                time_tag="ephemeris_time",
            )
        )

    @classmethod
    def translational_mass(
        cls,
        state_vector: list[float],
        *,
        frame: str = "J2000",
        epoch: float,
    ) -> SpacecraftState:
        return cls(
            _native.PySpacecraftState(
                state_vector=list(state_vector),
                frame=frame,
                epoch=epoch,
                state_layout="translational_mass7",
                frame_semantics="physical_cartesian",
                time_tag="ephemeris_time",
            )
        )

    @classmethod
    def rigid_body(
        cls,
        *,
        q_bi: list[float],
        omega_b_rad_s: list[float],
        frame: str = "J2000",
        epoch: float,
        position_km: list[float] | None = None,
        velocity_km_s: list[float] | None = None,
        mass_kg: float | None = None,
        wheel_momenta_nms: list[float] | None = None,
        gimbal_angles_rad: list[float] | None = None,
        coupled: bool | None = None,
    ) -> SpacecraftState:
        has_translational = position_km is not None or velocity_km_s is not None
        if coupled is None:
            coupled = has_translational
        return cls(
            _native.PySpacecraftState.rigid_body(
                list(q_bi),
                list(omega_b_rad_s),
                epoch=epoch,
                frame=frame,
                coupled=bool(coupled),
                position_km=None if position_km is None else list(position_km),
                velocity_km_s=None if velocity_km_s is None else list(velocity_km_s),
                mass_kg=mass_kg,
                wheel_momenta_nms=(
                    None if wheel_momenta_nms is None else list(wheel_momenta_nms)
                ),
                gimbal_angles_rad=(
                    None if gimbal_angles_rad is None else list(gimbal_angles_rad)
                ),
            )
        )

    @classmethod
    def from_state_vector(
        cls,
        state_vector: list[float],
        *,
        frame: str,
        time_value: float | None,
        state_layout: str,
        frame_semantics: str,
        time_tag: str,
    ) -> SpacecraftState:
        return cls(
            _native.PySpacecraftState(
                state_vector=list(state_vector),
                frame=frame,
                epoch=time_value,
                state_layout=state_layout,
                frame_semantics=frame_semantics,
                time_tag=time_tag,
            )
        )

    @classmethod
    def hamiltonian(
        cls,
        state_vector: list[float],
        *,
        frame: str = "CANONICAL",
        time_value: float,
        time_tag: str = "relative_seconds",
    ) -> SpacecraftState:
        return cls(
            _native.PySpacecraftState(
                state_vector=list(state_vector),
                frame=frame,
                epoch=time_value,
                state_layout="hamiltonian6",
                frame_semantics="hamiltonian_canonical",
                time_tag=time_tag,
            )
        )

    @classmethod
    def cr3bp(
        cls,
        state_vector: list[float],
        *,
        frame: str = "EM_ROT",
        tau: float,
    ) -> SpacecraftState:
        return cls(
            _native.PySpacecraftState(
                state_vector=list(state_vector),
                frame=frame,
                epoch=tau,
                state_layout="translational6",
                frame_semantics="rotating_nondimensional",
                time_tag="nondimensional",
            )
        )

    @classmethod
    def from_native(cls, native_state: _native.PySpacecraftState) -> SpacecraftState:
        return cls(native_state)

    @property
    def native(self) -> _native.PySpacecraftState:
        return self._native_state

    @property
    def position(self) -> list[float]:
        return list(self._native_state.position)

    @property
    def velocity(self) -> list[float]:
        return list(self._native_state.velocity)

    @property
    def q(self) -> list[float]:
        return list(self._native_state.q)

    @property
    def p(self) -> list[float]:
        return list(self._native_state.p)

    @property
    def mass_kg(self) -> float | None:
        return self._native_state.mass_kg

    @property
    def attitude(self) -> list[float] | None:
        attitude = self._native_state.attitude
        return None if attitude is None else list(attitude)

    @property
    def angular_rate(self) -> list[float] | None:
        angular_rate = self._native_state.angular_rate
        return None if angular_rate is None else list(angular_rate)

    @property
    def additional_state(self) -> list[float]:
        return list(self._native_state.additional_state)

    @property
    def frame(self) -> str:
        return self._native_state.frame

    @property
    def epoch(self) -> float | None:
        return self._native_state.epoch

    @property
    def state_layout(self) -> str:
        return self._native_state.state_layout

    @property
    def frame_semantics(self) -> str:
        return self._native_state.frame_semantics

    @property
    def time_tag(self) -> str:
        return self._native_state.time_tag

    @property
    def state_vector(self) -> list[float]:
        return list(self._native_state.state_vector)

    def to_native_state(self) -> _native.PySpacecraftState:
        return self._native_state

    def __repr__(self) -> str:
        return (
            "SpacecraftState("
            f"frame={self.frame!r}, "
            f"state_layout={self.state_layout!r}, "
            f"time_tag={self.time_tag!r})"
        )


class Spacecraft:
    """A physical spacecraft configuration with optional subsystem specs."""

    def __init__(
        self,
        name: str = "spacecraft",
        *,
        mass_kg: float = 1000.0,
        area_m2: float = 10.0,
        cd: float = 2.2,
        cr: float = 1.2,
        color: Optional[str] = None,
        propulsion: Optional[PropulsionSpec] = None,
        attitude: Optional[Any] = None,
    ) -> None:
        self._name = name
        self._mass_kg = mass_kg
        self._area_m2 = area_m2
        self._cd = cd
        self._cr = cr
        self._color = color
        self._instruments: dict[str, Instrument] = {}
        if propulsion is not None and self._attitude_contains_rcs(attitude):
            raise ValueError(
                "spacecraft cannot define both propulsion= and attitude.rcs"
            )
        self._propulsion = propulsion
        self._attitude = attitude

    @property
    def name(self) -> str:
        return self._name

    @property
    def mass_kg(self) -> float:
        return self._mass_kg

    @property
    def area_m2(self) -> float:
        return self._area_m2

    @property
    def cd(self) -> float:
        return self._cd

    @property
    def cr(self) -> float:
        return self._cr

    @property
    def color(self) -> Optional[str]:
        return self._color

    @property
    def instruments(self) -> dict[str, Instrument]:
        return dict(self._instruments)

    @property
    def attitude(self) -> object | None:
        return self._attitude

    def to_native_spec(self) -> _native.PySpacecraftSpec:
        try:
            kwargs = dict(
                name=self.name,
                mass_kg=self.mass_kg,
                area_m2=self.area_m2,
                cd=self.cd,
                cr=self.cr,
                propulsion=(
                    None if self._propulsion is None else self._propulsion.to_native()
                ),
                attitude_json=self._attitude_json(),
            )
            payload_names = list(self._instruments.keys())
            if payload_names:
                kwargs["payloads"] = payload_names
            return _native.PySpacecraftSpec(**kwargs)
        except ValueError as exc:
            raise ValidationError(str(exc)) from exc

    def to_spec_dict(self) -> dict[str, object]:
        """Canonical v1 spacecraft block shared with JSON/config execution."""
        attitude_json = self._attitude_json()
        return {
            "mass_kg": self.mass_kg,
            "area_m2": self.area_m2,
            "cd": self.cd,
            "cr": self.cr,
            "attitude": None if attitude_json is None else json.loads(attitude_json),
            "propulsion": (
                None if self._propulsion is None else self._propulsion.to_dict()
            ),
            "payloads": list(self._instruments.keys()),
        }

    def _attitude_json(self) -> str | None:
        if self._attitude is None:
            return None
        to_dict = getattr(self._attitude, "to_dict", None)
        if callable(to_dict):
            payload = to_dict()
        elif isinstance(self._attitude, Mapping):
            payload = dict(self._attitude)
        else:
            raise TypeError(
                "spacecraft attitude must be a mapping or object with to_dict()"
            )
        if self._propulsion is not None and payload.get("rcs") is not None:
            raise ValueError(
                "spacecraft cannot define both propulsion= and attitude.rcs"
            )
        return json.dumps(payload)

    @staticmethod
    def _attitude_contains_rcs(attitude: object | None) -> bool:
        if attitude is None:
            return False
        to_dict = getattr(attitude, "to_dict", None)
        if callable(to_dict):
            payload = to_dict()
        elif isinstance(attitude, Mapping):
            payload = attitude
        else:
            return False
        return payload.get("rcs") is not None

    def with_attitude(self, attitude: object) -> Spacecraft:
        if self._propulsion is not None and self._attitude_contains_rcs(attitude):
            raise ValueError(
                "spacecraft cannot define both propulsion= and attitude.rcs"
            )
        self._attitude = attitude
        return self

    def add_instrument(self, instrument: Instrument) -> Spacecraft:
        self._instruments[instrument.name] = instrument
        return self

    def remove_instrument(self, name: str) -> Spacecraft:
        self._instruments.pop(name, None)
        return self

    def instrument(self, name: str | None = None) -> Instrument:
        if name is None:
            if len(self._instruments) == 1:
                return next(iter(self._instruments.values()))
            raise ValueError(
                f"spacecraft has {len(self._instruments)} instruments; specify name"
            )
        if name not in self._instruments:
            raise KeyError(f"no instrument '{name}' on spacecraft '{self.name}'")
        return self._instruments[name]

    def __repr__(self) -> str:
        n_inst = len(self._instruments)
        inst_str = (
            f", {n_inst} instrument{'s' if n_inst != 1 else ''}" if n_inst else ""
        )
        return f"Spacecraft({self.name!r}{inst_str})"
