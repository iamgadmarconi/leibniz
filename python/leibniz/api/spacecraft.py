from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

import leibniz._native as _native

from ..core.errors import ValidationError
from .instruments.instrument import Instrument


@dataclass(frozen=True)
class ThrusterSpec:
    name: str
    position_b: list[float]
    direction_b: list[float]
    max_thrust_n: float
    isp_s: float


@dataclass(frozen=True)
class FuelTank:
    name: str
    fuel_mass_kg: float


@dataclass(frozen=True)
class PropulsionSpec:
    thrusters: list[ThrusterSpec]
    tanks: list[FuelTank]
    thruster_tank_map: list[int]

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


@dataclass
class Satellite:
    """Spacecraft/satellite configuration for propagation simulations."""

    name: str = "spacecraft"
    mass_kg: float = 1000.0
    area_m2: float = 10.0
    cd: float = 2.2
    cr: float = 1.2
    color: Optional[str] = None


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
        state_layout = self.state_layout
        if state_layout == "variational42":
            return [
                *self.additional_state,
                *self.position,
                *self.velocity,
            ]
        if state_layout == "hamiltonian6":
            return [*self.q, *self.p]
        values = [*self.position, *self.velocity]
        if self.mass_kg is not None:
            values.append(self.mass_kg)
        values.extend(self.additional_state)
        return values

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
    ) -> None:
        self._satellite = Satellite(
            name=name,
            mass_kg=mass_kg,
            area_m2=area_m2,
            cd=cd,
            cr=cr,
            color=color,
        )
        self._instruments: dict[str, Instrument] = {}
        self._propulsion = propulsion

    @property
    def name(self) -> str:
        return self._satellite.name

    @property
    def satellite(self) -> Satellite:
        return self._satellite

    @property
    def instruments(self) -> dict[str, Instrument]:
        return dict(self._instruments)

    def to_native_spec(self) -> _native.PySpacecraftSpec:
        sat = self.satellite
        try:
            kwargs = dict(
                name=self.name,
                mass_kg=sat.mass_kg,
                area_m2=sat.area_m2,
                cd=sat.cd,
                cr=sat.cr,
                propulsion=(
                    None
                    if self._propulsion is None
                    else self._propulsion.to_native()
                ),
            )
            payload_names = list(self._instruments.keys())
            if payload_names:
                kwargs["payloads"] = payload_names
            return _native.PySpacecraftSpec(**kwargs)
        except ValueError as exc:
            raise ValidationError(str(exc)) from exc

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
        inst_str = f", {n_inst} instrument{'s' if n_inst != 1 else ''}" if n_inst else ""
        return f"Spacecraft({self.name!r}{inst_str})"
