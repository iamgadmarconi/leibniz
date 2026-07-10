from __future__ import annotations

from copy import copy
from dataclasses import dataclass, field
from typing import Optional, Union

import leibniz._native as _native

from ..runtime.context import Context
from ...core.errors import ValidationError


@dataclass
class TwoBodyDynamics:
    """Keplerian two-body dynamics around a central body."""

    type: str = "two_body"


@dataclass
class CR3BPDynamics:
    """Circular Restricted Three-Body Problem dynamics."""

    type: str = "cr3bp"
    system: str | _native.Cr3bpSystem = "earth_moon"


@dataclass
class NBodyDynamics:
    """Full N-body gravitational dynamics."""

    type: str = "n_body"


@dataclass
class HamiltonianDynamics:
    """Polynomial Hamiltonian dynamics in canonical [q, p] coordinates."""

    type: str = "hamiltonian"
    jac_h: list[list[list[float]]] = field(default_factory=list)
    clmo: list[list[int]] = field(default_factory=list)


Dynamics = Union[TwoBodyDynamics, CR3BPDynamics, NBodyDynamics, HamiltonianDynamics]


class Scenario:
    """Declarative world model for propagation and planning."""

    def __init__(
        self,
        *,
        epoch: Optional[float] = None,
        frame: str = "J2000",
        ctx: Optional[Context] = None,
    ) -> None:
        self._epoch = epoch
        self._frame = frame
        self._ctx = ctx or Context.analytic()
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

    @property
    def frame(self) -> str:
        return self._frame

    @property
    def bodies(self) -> dict[str, _native.CelestialBody]:
        registry = self._ctx.bodies()
        return {name: registry.get(name) for name in self._body_names}

    @property
    def context(self) -> Context:
        """Runtime context used by body lookup conveniences."""
        return self._ctx

    def with_context(self, ctx: Context) -> Scenario:
        """Return an isolated scenario view bound to one explicit context.

        Rebinding never mutates the caller's scenario. This lets independent
        simulations share one declarative source scenario without changing
        each other's body-registry lookup context.
        """
        bound = copy(self)
        bound._ctx = ctx
        bound._body_names = list(self._body_names)
        bound._typed_perturbations = dict(self._typed_perturbations)
        return bound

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
            native_dynamics = _native.PyDynamicsSpec.cr3bp(self._dynamics.system)
        elif isinstance(self._dynamics, NBodyDynamics):
            native_dynamics = _native.PyDynamicsSpec.n_body()
        elif isinstance(self._dynamics, HamiltonianDynamics):
            native_dynamics = _native.PyDynamicsSpec.hamiltonian(
                self._dynamics.jac_h,
                self._dynamics.clmo,
            )
        else:
            raise ValidationError(
                f"Unsupported dynamics type: {type(self._dynamics).__name__}"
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

    @staticmethod
    def _canonicalize(name: str) -> str:
        """Return the native-owned canonical body registry key."""
        return _native.canonical_body_registry_key(name)

    def add_body(self, name: str, *, central: bool = False) -> Scenario:
        key = self._canonicalize(name)
        if key not in self._body_names:
            self._body_names.append(key)
        if central:
            self._central_body = key
        return self

    def add_bodies(self, names: list[str]) -> Scenario:
        for name in names:
            self.add_body(name)
        return self

    def get_body(self, name: str) -> _native.CelestialBody:
        key = self._canonicalize(name)
        if key not in self._body_names:
            raise ValidationError(
                f"Body '{name}' not in scenario. Add it with add_body() first."
            )
        entry = self._ctx.bodies().get(key)
        if entry is None:
            raise ValidationError(
                f"Body '{name}' not in body registry. Check registry contents."
            )
        return entry

    def set_central_body(self, name: str) -> Scenario:
        self._central_body = self._canonicalize(name)
        return self

    def set_two_body(self, *, body: Optional[str] = None) -> Scenario:
        if body is not None:
            self._central_body = self._canonicalize(body)
        self._dynamics = TwoBodyDynamics()
        return self

    def set_nbody(self) -> Scenario:
        self._dynamics = NBodyDynamics()
        return self

    def set_cr3bp(self, system: str | _native.Cr3bpSystem) -> Scenario:
        self._dynamics = CR3BPDynamics(system=system)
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
        key = self._canonicalize(body_name)
        payload: object
        if model == "egm2008":
            payload = _native.ScenarioSphericalHarmonics.declarative(
                key, degree, order=order
            )
        else:
            payload = _native.ScenarioZonalHarmonics.declarative(key, degree)
        self._set_perturbation(key, "gravity", payload)
        return self

    def add_drag(
        self,
        body_name: str,
        *,
        atmosphere: str = "exponential",
    ) -> Scenario:
        key = self._canonicalize(body_name)
        self._set_perturbation(
            key,
            "drag",
            _native.ScenarioAtmosphericDrag.declarative(key, atmosphere=atmosphere),
        )
        return self

    def add_srp(self, body_name: str, *, eclipse: str = "conical") -> Scenario:
        key = self._canonicalize(body_name)
        self._set_perturbation(
            key,
            "srp",
            _native.ScenarioSolarRadiationPressure.declarative(
                key, eclipse_model=eclipse
            ),
        )
        return self

    def _set_perturbation(self, body_name: str, kind: str, payload: object) -> None:
        self._typed_perturbations[(body_name, kind)] = payload

    def _native_perturbations(self) -> list[object]:
        payloads: list[object] = []
        seen: set[tuple[str, str]] = set()
        for body_name in self.body_names:
            for kind in ("gravity", "drag", "srp"):
                key = (body_name, kind)
                payload = self._typed_perturbations.get(key)
                if payload is not None:
                    payloads.append(payload)
                    seen.add(key)
        for key, payload in self._typed_perturbations.items():
            if key not in seen:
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
