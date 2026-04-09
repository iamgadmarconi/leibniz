from __future__ import annotations

from dataclasses import dataclass, field
from typing import Optional

import leibniz._native as _native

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
    ) -> None:
        self._satellite = Satellite(
            name=name, mass_kg=mass_kg, area_m2=area_m2, cd=cd, cr=cr, color=color,
        )
        self._state: Optional[StateVector] = None
        self._instruments: dict[str, Instrument] = {}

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
