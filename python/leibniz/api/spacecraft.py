from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Optional

import leibniz._native as _native

from ..core.errors import ValidationError
from .instruments.instrument import Instrument


@dataclass
class Satellite:
    """Spacecraft/satellite configuration for propagation simulations."""
    name: str = "spacecraft"
    mass_kg: float = 1000.0
    area_m2: float = 10.0
    cd: float = 2.2
    cr: float = 1.2
    color: Optional[str] = None


@dataclass
class StateVector:
    """Six-element Cartesian state [position, velocity] in a reference frame."""
    state_vector: list[float] = field(default_factory=list)
    frame: str = "J2000"
    epoch: Optional[float] = None
    native_state: _native.PySpacecraftState | None = field(
        default=None, repr=False, compare=False,
    )

    @property
    def position(self) -> list[float]:
        return self.state_vector[:3]

    @property
    def velocity(self) -> list[float]:
        return self.state_vector[3:]

    def to_native_state(self) -> _native.PySpacecraftState:
        if self.native_state is None:
            raise ValidationError("Spacecraft state must have exactly 6 elements for typed propagation.")
        return self.native_state


class Spacecraft:
    """A physical spacecraft with state, properties, and instruments.

    The spacecraft is a passive object — it describes *what* is being
    simulated, not *where* (Scenario) or *how it maneuvers* (Planner).
    Instruments are composable layers that can be added and removed at will.

    Usage::

        sc = Spacecraft("hubble", mass_kg=11110, area_m2=60)
        sc.set_state([6678, 0, 0, 0, 7.73, 0], epoch=0.0)
        sc.add_instrument(Instrument.circular("wfpc2", half_angle_deg=2.5))
    """

    def __init__(
        self,
        name: str = "spacecraft",
        *,
        mass_kg: float = 1000.0,
        area_m2: float = 10.0,
        cd: float = 2.2,
        cr: float = 1.2,
        color: Optional[str] = None,
        propulsion: Optional[dict[str, Any]] = None,
    ) -> None:
        self._satellite = Satellite(
            name=name, mass_kg=mass_kg, area_m2=area_m2, cd=cd, cr=cr, color=color,
        )
        self._state: Optional[StateVector] = None
        self._instruments: dict[str, Instrument] = {}
        self._propulsion = propulsion

    # -- Properties ----------------------------------------------------------

    @property
    def name(self) -> str:
        return self._satellite.name

    @property
    def satellite(self) -> Satellite:
        return self._satellite

    @property
    def state(self) -> Optional[StateVector]:
        return self._state

    @property
    def instruments(self) -> dict[str, Instrument]:
        return dict(self._instruments)

    # -- State ---------------------------------------------------------------

    def set_state(
        self,
        state: list[float],
        *,
        frame: str = "J2000",
        epoch: Optional[float] = None,
    ) -> Spacecraft:
        state_vector = list(state)
        native_state = None
        if len(state_vector) == 6:
            native_state = _native.PySpacecraftState(
                state_vector=state_vector,
                frame=frame,
                epoch=epoch,
            )
        self._state = StateVector(
            state_vector=state_vector,
            frame=frame,
            epoch=epoch,
            native_state=native_state,
        )
        return self

    def to_native_spec(
        self,
        *,
        y0: list[float] | None = None,
    ) -> _native.PySpacecraftSpec:
        sat = self.satellite
        try:
            return _native.PySpacecraftSpec(
                name=self.name,
                mass_kg=sat.mass_kg,
                area_m2=sat.area_m2,
                cd=sat.cd,
                cr=sat.cr,
                y0=y0,
                propulsion=self._propulsion,
            )
        except ValueError as exc:
            raise ValidationError(str(exc)) from exc

    def to_native_state(self) -> _native.PySpacecraftState:
        if self._state is None:
            raise ValidationError(f"Spacecraft '{self.name}' has no state. Call set_state() first.")
        return self._state.to_native_state()

    # -- Instruments ---------------------------------------------------------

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
            raise KeyError(
                f"no instrument '{name}' on spacecraft '{self.name}'"
            )
        return self._instruments[name]

    # -- Introspection -------------------------------------------------------

    def __repr__(self) -> str:
        state_str = "no state" if self._state is None else "state set"
        n_inst = len(self._instruments)
        inst_str = f", {n_inst} instrument{'s' if n_inst != 1 else ''}" if n_inst else ""
        return f"Spacecraft({self.name!r}, {state_str}{inst_str})"
