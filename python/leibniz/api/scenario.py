from __future__ import annotations

from dataclasses import dataclass, field
from typing import Optional, Union

import leibniz._native as _native

from ..core.errors import ValidationError


def _catalog_context() -> _native.Context:
    return _native.Context()


@dataclass
class TwoBodyDynamics:
    """Keplerian two-body dynamics around a central body."""

    type: str = "two_body"
    mu: Optional[float] = None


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
class HamiltonianDynamics:
    """Polynomial Hamiltonian dynamics in canonical [q, p] coordinates."""

    type: str = "hamiltonian"
    jac_h: list[list[list[float]]] = field(default_factory=list)
    clmo: list[list[int]] = field(default_factory=list)


@dataclass
class CustomDynamics:
    """User-defined dynamics via symbolic equations."""

    type: str = "custom"
    equations: list[str] = field(default_factory=list)
    constants: dict[str, float] = field(default_factory=dict)


Dynamics = Union[TwoBodyDynamics, CR3BPDynamics, NBodyDynamics, HamiltonianDynamics, CustomDynamics]


class Scenario:
    """Declarative world model for propagation and planning."""

    def __init__(
        self,
        *,
        epoch: Optional[float] = None,
        frame: str = "J2000",
    ) -> None:
        self._epoch = epoch
        self._frame = frame
        self._body_names: list[str] = []
        self._dynamics: Optional[Dynamics] = None
        self._central_body: Optional[str] = None
        self._typed_perturbations: dict[tuple[str, str], object] = {}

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
        registry = _catalog_context().bodies()
        return {name: registry.get(name) for name in self._body_names}

    @property
    def body_names(self) -> list[str]:
        return list(self._body_names)

    @property
    def dynamics(self) -> Optional[Dynamics]:
        return self._dynamics

    @property
    def central_body(self) -> Optional[str]:
        return self._central_body

    @property
    def perturbations(self) -> list[object]:
        return self._native_perturbations()

    def to_native_spec(self) -> _native.PyScenarioSpec:
        if self._dynamics is None:
            raise ValidationError("Scenario has no dynamics set.")

        body_names = self.body_names
        if isinstance(self._dynamics, TwoBodyDynamics):
            native_dynamics = _native.PyDynamicsSpec.two_body()
        elif isinstance(self._dynamics, CR3BPDynamics):
            native_dynamics = _native.PyDynamicsSpec.cr3bp(self._dynamics.system, self._dynamics.mu)
        elif isinstance(self._dynamics, NBodyDynamics):
            body_names = list(self._dynamics.bodies)
            if self._epoch != self._dynamics.epoch:
                raise ValidationError(
                    "scenario epoch must match n-body dynamics epoch before native conversion."
                )
            native_dynamics = _native.PyDynamicsSpec.nbody()
        elif isinstance(self._dynamics, HamiltonianDynamics):
            native_dynamics = _native.PyDynamicsSpec.hamiltonian(
                self._dynamics.jac_h,
                self._dynamics.clmo,
            )
        else:
            native_dynamics = _native.PyDynamicsSpec.custom(
                list(self._dynamics.equations),
                dict(self._dynamics.constants),
            )

        perturbations = self._native_perturbations()
        return _native.PyScenarioSpec(
            dynamics=native_dynamics,
            body_names=body_names,
            epoch_et=self.epoch,
            central_body=self.central_body,
            frame=self.frame,
            perturbations=perturbations or None,
        )

    def add_body(self, name: str, *, central: bool = False) -> Scenario:
        key = name.strip().lower()
        entry = _catalog_context().bodies().get(key)
        if entry is None:
            raise ValidationError(
                f"Unknown body '{name}'. Check registry or use add_custom_body() for non-catalog bodies."
            )
        if key not in self._body_names:
            self._body_names.append(key)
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
        if key not in self._body_names:
            raise ValidationError(
                f"Body '{name}' not in scenario. Add it with add_body() first."
            )
        entry = _catalog_context().bodies().get(key)
        if entry is None:
            raise ValidationError(
                f"Body '{name}' not in body registry. Check registry contents."
            )
        return entry

    def set_central_body(self, name: str) -> Scenario:
        key = name.strip().lower()
        if key not in self._body_names:
            raise ValidationError(
                f"Body '{name}' not in scenario. Add it with add_body() first."
            )
        self._central_body = key
        return self

    def set_two_body(self, *, body: Optional[str] = None) -> Scenario:
        resolved_body = body.strip().lower() if body is not None else self._central_body
        if resolved_body is None:
            raise ValidationError(
                "Provide a body name for declarative two-body dynamics or set central_body first."
            )
        self.get_body(resolved_body)
        if self._central_body is None:
            self._central_body = resolved_body
        self._dynamics = TwoBodyDynamics()
        return self

    def set_nbody(self, *, frame: Optional[str] = None) -> Scenario:
        if not self._body_names:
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
        parts = [part.strip().lower() for part in system.split("_") if part.strip()]
        if len(parts) == 2:
            for body in parts:
                if body not in self._body_names:
                    self._body_names.append(body)
        self._dynamics = CR3BPDynamics(system=system, mu=mu)
        return self

    def set_custom(
        self,
        equations: list[str],
        constants: Optional[dict[str, float]] = None,
    ) -> Scenario:
        self._dynamics = CustomDynamics(equations=equations, constants=constants or {})
        return self

    def set_hamiltonian(
        self,
        jac_h: list[list[list[float]]],
        clmo: list[list[int]],
    ) -> Scenario:
        self._dynamics = HamiltonianDynamics(jac_h=jac_h, clmo=clmo)
        return self

    def add_gravity(
        self,
        body_name: str,
        *,
        degree: int = 2,
        model: str = "zonal",
        order: int | None = None,
    ) -> Scenario:
        key = body_name.strip().lower()
        if key not in self._body_names:
            raise ValidationError(f"Body '{body_name}' not in scenario. Add it with add_body() first.")
        payload: object
        if model == "egm2008":
            payload = _native.ScenarioEgm2008.declarative(key, degree, order=order)
        else:
            payload = _native.ScenarioZonalHarmonics.declarative(key, degree)
        self._set_perturbation(key, "gravity", payload)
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
        key = body_name.strip().lower()
        if key not in self._body_names:
            raise ValidationError(f"Body '{body_name}' not in scenario. Add it with add_body() first.")
        self._set_perturbation(
            key,
            "drag",
            _native.ScenarioAtmosphericDrag.declarative(
                key,
                atmosphere=atmosphere,
                rho0=1.225,
                h0=0.0,
                scale_height=8.5,
                f107=f107 if f107 is not None else 150.0,
                f107a=f107a,
                ap=ap if ap is not None else 4.0,
                ap_history=ap_history,
                epoch_day=1.0,
                epoch_utsec=0.0,
                weather_sample_times=weather_sample_times,
                f107_series=f107_series,
                f107a_series=f107a_series,
                ap_series_flat=ap_series_flat,
                allow_fallback=False,
            ),
        )
        return self

    def add_srp(self, body_name: str, *, eclipse: str = "cylindrical") -> Scenario:
        key = body_name.strip().lower()
        if key not in self._body_names:
            raise ValidationError(f"Body '{body_name}' not in scenario. Add it with add_body() first.")
        self._set_perturbation(
            key,
            "srp",
            _native.ScenarioSolarRadiationPressure.declarative(key, eclipse_model=eclipse),
        )
        return self

    def _set_perturbation(self, body_name: str, kind: str, payload: object) -> None:
        self._typed_perturbations[(body_name, kind)] = payload

    def _native_perturbations(self) -> list[object]:
        payloads: list[object] = []
        for body_name in self.body_names:
            for kind in ("gravity", "drag", "srp"):
                payload = self._typed_perturbations.get((body_name, kind))
                if payload is not None:
                    payloads.append(payload)
        return payloads

    def __repr__(self) -> str:
        parts = [f"frame={self._frame}"]
        if self._epoch is not None:
            parts.append(f"epoch={self._epoch}")
        parts.append(f"{len(self._body_names)} bodies")
        if self._dynamics is not None:
            parts.append(f"dynamics={self._dynamics.type}")
        if self._central_body is not None:
            parts.append(f"central_body={self._central_body}")
        if self._typed_perturbations:
            parts.append(
                f"perturbations={sorted({body_name for body_name, _ in self._typed_perturbations})}"
            )
        return f"Scenario({', '.join(parts)})"
