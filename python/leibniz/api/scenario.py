from __future__ import annotations

from dataclasses import dataclass, field
from typing import Optional, Union

import leibniz._native as _native
from ..core.errors import ValidationError


# -- Dynamics dataclasses ---------------------------------------------------

@dataclass
class TwoBodyDynamics:
    """Keplerian two-body dynamics around a central body."""
    type: str = "two_body"
    mu: float = 0.0

@dataclass
class CR3BPDynamics:
    """Circular Restricted Three-Body Problem dynamics."""
    type: str = "cr3bp"
    system: str = "earth_moon"
    mu: Optional[float] = None

@dataclass
class NBodyDynamics:
    """Full N-body gravitational dynamics."""
    type: str = "nbody"
    bodies: list[str] = field(default_factory=list)
    epoch: float = 0.0
    frame: str = "ECLIPJ2000"

@dataclass
class CustomDynamics:
    """User-defined dynamics via symbolic equations."""
    type: str = "custom"
    equations: list[str] = field(default_factory=list)
    constants: dict[str, float] = field(default_factory=dict)

Dynamics = Union[TwoBodyDynamics, CR3BPDynamics, NBodyDynamics, CustomDynamics]


class Scenario:
    """The physical universe for a simulation.

    A Scenario defines *where* and *when* a simulation takes place: which
    celestial bodies exist, the reference epoch and frame, the dynamics
    model, the central body, and per-body perturbations.

    Usage::

        scenario = (
            Scenario(epoch=0.0)
            .add_body("earth", central=True)
            .add_body("moon")
            .set_two_body(body="earth")
            .add_gravity("earth", degree=4)
            .add_gravity("moon", degree=2)
        )
    """

    def __init__(
        self,
        *,
        epoch: Optional[float] = None,
        frame: str = "J2000",
        ctx: Optional[_native.Context] = None,
    ) -> None:
        self._ctx = ctx if ctx is not None else _native.Context()
        self._epoch = epoch
        self._frame = frame
        self._bodies: dict[str, _native.CelestialBody] = {}
        self._dynamics: Optional[Dynamics] = None
        self._central_body: Optional[str] = None
        self._perturbations: dict[str, dict] = {}

    # -- Properties ----------------------------------------------------------

    @property
    def epoch(self) -> Optional[float]:
        return self._epoch

    @epoch.setter
    def epoch(self, value: Optional[float]) -> None:
        self._epoch = value
        if isinstance(self._dynamics, NBodyDynamics) and value is not None:
            self._dynamics.epoch = value

    @property
    def frame(self) -> str:
        return self._frame

    @property
    def bodies(self) -> dict[str, _native.CelestialBody]:
        return dict(self._bodies)

    @property
    def body_names(self) -> list[str]:
        return list(self._bodies.keys())

    @property
    def dynamics(self) -> Optional[Dynamics]:
        return self._dynamics

    @property
    def central_body(self) -> Optional[str]:
        return self._central_body

    @property
    def perturbations(self) -> dict[str, dict]:
        return dict(self._perturbations)

    # -- Bodies --------------------------------------------------------------

    def add_body(self, name: str, *, central: bool = False) -> Scenario:
        """Add a celestial body by catalog name. Fails fast if unknown.

        Pass central=True to designate this body as the central body
        (the reference body for frame offsets and state resolution).
        """
        key = name.strip().lower()
        entry = self._ctx.bodies().get(key)
        if entry is None:
            raise ValidationError(
                f"Unknown body '{name}'. "
                f"Check registry or use add_custom_body() for non-catalog bodies."
            )
        self._bodies[key] = entry
        if central:
            self._central_body = key

        if isinstance(self._dynamics, NBodyDynamics) and key not in self._dynamics.bodies:
            self._dynamics.bodies.append(key)

        return self

    def add_bodies(self, names: list[str]) -> Scenario:
        for name in names:
            self.add_body(name)
        return self

    def get_body(self, name: str) -> _native.CelestialBody:
        key = name.strip().lower()
        entry = self._bodies.get(key)
        if entry is None:
            raise ValidationError(
                f"Body '{name}' not in scenario. Add it with add_body() first."
            )
        return entry

    def set_central_body(self, name: str) -> Scenario:
        """Designate a body already in the scenario as the central body."""
        key = name.strip().lower()
        if key not in self._bodies:
            raise ValidationError(
                f"Body '{name}' not in scenario. Add it with add_body() first."
            )
        self._central_body = key
        return self

    # -- Dynamics ------------------------------------------------------------

    def set_two_body(self, *, mu: Optional[float] = None, body: Optional[str] = None) -> Scenario:
        """Two-body dynamics. Provide mu directly or resolve from a body name."""
        if mu is None and body is not None:
            resolved = self.get_body(body)
            if resolved.mu is None:
                raise ValidationError(f"Body '{body}' has no mu in catalog.")
            mu = resolved.mu
            if self._central_body is None:
                self._central_body = body.strip().lower()
        if mu is None:
            raise ValidationError("Provide either mu or a body name to resolve mu from.")
        self._dynamics = TwoBodyDynamics(mu=mu)
        return self

    def set_nbody(self, *, frame: Optional[str] = None) -> Scenario:
        """N-body dynamics using all bodies in the scenario."""
        if not self._bodies:
            raise ValidationError("Add at least one body before setting n-body dynamics.")
        if self._epoch is None:
            raise ValidationError("N-body dynamics requires an epoch on the scenario.")
        self._dynamics = NBodyDynamics(
            bodies=self.body_names,
            epoch=self._epoch,
            frame=frame or self._frame,
        )
        return self

    def set_cr3bp(self, system: str, *, mu: Optional[float] = None) -> Scenario:
        """CR3BP dynamics for a named system (e.g. 'earth_moon')."""
        self._dynamics = CR3BPDynamics(system=system, mu=mu)
        return self

    def set_custom(self, equations: list[str], constants: Optional[dict[str, float]] = None) -> Scenario:
        """User-defined dynamics via symbolic equations."""
        self._dynamics = CustomDynamics(
            equations=equations, constants=constants or {},
        )
        return self

    # -- Perturbations -------------------------------------------------------

    def add_gravity(
        self, body_name: str, *, degree: int = 2, model: str = "zonal",
        order: int | None = None, coeff_path: str | None = None,
    ) -> Scenario:
        """Add gravity perturbation for a specific body.

        ``model`` is ``"zonal"`` (J2/J3/J4) or ``"egm2008"`` (spherical harmonics).
        ``order`` and ``coeff_path`` apply to EGM2008 only; ``coeff_path``
        overrides automatic file resolution from ``$LEIBNIZ_DATA/gravity/``.
        """
        key = body_name.strip().lower()
        if key not in self._bodies:
            raise ValidationError(f"Body '{body_name}' not in scenario. Add it with add_body() first.")
        config = self._perturbations.setdefault(key, {})
        config["gravity"] = {"degree": degree, "model": model, "order": order, "coeff_path": coeff_path}
        return self

    def add_drag(
        self,
        body_name: str,
        *,
        atmosphere: str = "exponential",
        f107: float | None = None,
        f107a: float | None = None,
        ap: float | None = None,
        ap_history: list[float] | None = None,
        weather_sample_times: list[float] | None = None,
        f107_series: list[float] | None = None,
        f107a_series: list[float] | None = None,
        ap_series_flat: list[float] | None = None,
    ) -> Scenario:
        """Add drag perturbation for a specific body.

        ``atmosphere`` is ``"exponential"`` or ``"nrlmsis21"``.
        """
        key = body_name.strip().lower()
        if key not in self._bodies:
            raise ValidationError(f"Body '{body_name}' not in scenario. Add it with add_body() first.")
        config = self._perturbations.setdefault(key, {})
        config["drag"] = {
            "atmosphere": atmosphere,
            "f107": f107, "f107a": f107a, "ap": ap,
            "ap_history": ap_history,
            "weather_sample_times": weather_sample_times,
            "f107_series": f107_series, "f107a_series": f107a_series,
            "ap_series_flat": ap_series_flat,
        }
        return self

    def add_srp(self, body_name: str, *, eclipse: str = "cylindrical") -> Scenario:
        """Add SRP perturbation for a specific body.

        ``eclipse`` is ``"cylindrical"`` or ``"conical"``.
        """
        key = body_name.strip().lower()
        if key not in self._bodies:
            raise ValidationError(f"Body '{body_name}' not in scenario. Add it with add_body() first.")
        config = self._perturbations.setdefault(key, {})
        config["srp"] = {"eclipse": eclipse}
        return self

    # -- Introspection -------------------------------------------------------

    def __repr__(self) -> str:
        parts = [f"frame={self._frame}"]
        if self._epoch is not None:
            parts.append(f"epoch={self._epoch}")
        parts.append(f"{len(self._bodies)} bodies")
        if self._dynamics is not None:
            parts.append(f"dynamics={self._dynamics.type}")
        if self._central_body is not None:
            parts.append(f"central_body={self._central_body}")
        if self._perturbations:
            parts.append(f"perturbations={list(self._perturbations.keys())}")
        return f"Scenario({', '.join(parts)})"
