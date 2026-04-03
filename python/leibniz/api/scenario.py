from typing import Optional

from ..catalog.bodies import BODY_CATALOG, LeibnizBody
from ..core.ephemeris import EphemerisService
from ..core.errors import ValidationError
from ..types.configs.perturbations import (
    AtmosphericDragConfig,
    GravityGradientConfig,
    PerturbationConfig,
    SolarRadiationPressureConfig,
)
from ..types.models.perturbations import GravityModel, AtmosphericModel, EclipseModel
from ..types.models.dynamics import (
    CR3BPDynamics,
    CustomDynamics,
    Dynamics,
    NBodyDynamics,
    TwoBodyDynamics,
)
from ..types.models.epoch import Epoch
from ..types.models.frames import ReferenceFrame


class Scenario:
    """The physical universe for a simulation.

    A Scenario defines *where* and *when* a simulation takes place: which
    celestial bodies exist, the reference epoch and frame, the dynamics
    model, the central body, and per-body perturbations.

    Usage::

        scenario = (
            Scenario(epoch=Epoch(value=0.0))
            .add_body("earth", central=True)
            .add_body("moon")
            .set_two_body(body="earth")
            .add_perturbation("earth", gravity=GravityGradientConfig(enabled=True, degree=4))
            .add_perturbation("moon", gravity=GravityGradientConfig(enabled=True, degree=2))
        )
    """

    def __init__(
        self,
        *,
        epoch: Optional[Epoch] = None,
        frame: ReferenceFrame = ReferenceFrame.J2000,
    ) -> None:
        self._epoch = epoch
        self._frame = frame
        self._bodies: dict[str, LeibnizBody] = {}
        self._dynamics: Optional[Dynamics] = None
        self._central_body: Optional[str] = None
        self._perturbations: dict[str, PerturbationConfig] = {}

    # -- Properties ----------------------------------------------------------

    @property
    def epoch(self) -> Optional[Epoch]:
        return self._epoch

    @epoch.setter
    def epoch(self, value: Optional[Epoch]) -> None:
        self._epoch = value
        if isinstance(self._dynamics, NBodyDynamics) and value is not None:
            self._dynamics.epoch = value

    @property
    def frame(self) -> ReferenceFrame:
        return self._frame

    @property
    def bodies(self) -> dict[str, LeibnizBody]:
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
    def perturbations(self) -> dict[str, PerturbationConfig]:
        return dict(self._perturbations)

    # -- Bodies --------------------------------------------------------------

    def add_body(self, name: str, *, central: bool = False) -> Scenario:
        """Add a celestial body by catalog name. Fails fast if unknown.

        Pass central=True to designate this body as the central body
        (the reference body for frame offsets and state resolution).
        """
        key = name.strip().lower()
        entry = BODY_CATALOG.get(key)
        if entry is None:
            raise ValidationError(
                f"Unknown body '{name}'. "
                f"Check catalog or use add_custom_body() for non-catalog bodies."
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

    def get_body(self, name: str) -> LeibnizBody:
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

    def set_nbody(self, *, frame: Optional[ReferenceFrame] = None) -> Scenario:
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

    def add_perturbation(
        self,
        body_name: str,
        *,
        gravity: Optional[GravityGradientConfig] = None,
        drag: Optional[AtmosphericDragConfig] = None,
        srp: Optional[SolarRadiationPressureConfig] = None,
    ) -> Scenario:
        """Add or merge perturbation config for a specific body.

        Can be called multiple times for the same body — each call merges
        the provided configs into the existing PerturbationConfig.
        """
        key = body_name.strip().lower()
        if key not in self._bodies:
            raise ValidationError(
                f"Body '{body_name}' not in scenario. Add it with add_body() first."
            )
        config = self._perturbations.get(key, PerturbationConfig())
        if gravity is not None:
            config.gravity = gravity
        if drag is not None:
            config.drag = drag
        if srp is not None:
            config.srp = srp
        self._perturbations[key] = config
        return self


    def add_gravity(self, body_name: str, *, degree: int = 2, order: Optional[int] = None, model: GravityModel = GravityModel.ZONAL, coeff_file: Optional[str] = None) -> Scenario:
        """Add or merge gravity perturbation config for a specific body."""
        key = body_name.strip().lower()
        if key not in self._bodies:
            raise ValidationError(
                f"Body '{body_name}' not in scenario. Add it with add_body() first."
            )
        config = self._perturbations.get(key, PerturbationConfig())
        config.gravity = GravityGradientConfig(enabled=True, degree=degree, order=order, model=model, coeff_file=coeff_file)
        self._perturbations[key] = config
        return self

    def add_drag(
        self,
        body_name: str,
        *,
        model: AtmosphericModel = AtmosphericModel.EXPONENTIAL,
        f107: Optional[float] = None,
        f107a: Optional[float] = None,
        ap: Optional[float] = None,
        ap_history: Optional[list[float]] = None,
        weather_sample_times: Optional[list[float]] = None,
        f107_series: Optional[list[float]] = None,
        f107a_series: Optional[list[float]] = None,
        ap_series_flat: Optional[list[float]] = None,
    ) -> Scenario:
        """Add or merge drag perturbation config for a specific body."""
        key = body_name.strip().lower()
        if key not in self._bodies:
            raise ValidationError(
                f"Body '{body_name}' not in scenario. Add it with add_body() first."
            )
        config = self._perturbations.get(key, PerturbationConfig())
        config.drag = AtmosphericDragConfig(
            enabled=True,
            atmosphere=model,
            f107=f107,
            f107a=f107a,
            ap=ap,
            ap_history=ap_history,
            weather_sample_times=weather_sample_times,
            f107_series=f107_series,
            f107a_series=f107a_series,
            ap_series_flat=ap_series_flat,
        )
        self._perturbations[key] = config
        return self

    def add_srp(
        self,
        body_name: str,
        *,
        model: EclipseModel = EclipseModel.CYLINDRICAL,
        sun_radius_km: Optional[float] = None,
        occulting_body_radius_km: Optional[float] = None,
    ) -> Scenario:
        """Add or merge SRP perturbation config for a specific body.

        Eclipse geometry radii are inferred when omitted via EphemerisService
        and body models:
        - sun_radius_km: Sun's radius from resolved body model
        - occulting_body_radius_km: the configured body's radius (e.g. Earth
          when adding SRP for Earth orbit)
        """
        key = body_name.strip().lower()
        if key not in self._bodies:
            raise ValidationError(
                f"Body '{body_name}' not in scenario. Add it with add_body() first."
            )
        ephemeris = EphemerisService.get()
        sun_entry = ephemeris.resolve_body("sun")
        occulting_entry = ephemeris.resolve_body(body_name)
        inferred_sun = sun_radius_km if sun_radius_km is not None else (sun_entry.radius_km or 695700.0)
        inferred_occulting = occulting_body_radius_km if occulting_body_radius_km is not None else occulting_entry.radius_km
        config = self._perturbations.get(key, PerturbationConfig())
        config.srp = SolarRadiationPressureConfig(
            enabled=True,
            eclipse=model,
            sun_radius_km=inferred_sun,
            occulting_body_radius_km=inferred_occulting,
        )
        self._perturbations[key] = config
        return self

    # -- Introspection -------------------------------------------------------

    def __repr__(self) -> str:
        parts = [f"frame={self._frame.value}"]
        if self._epoch is not None:
            parts.append(f"epoch={self._epoch.value}")
        parts.append(f"{len(self._bodies)} bodies")
        if self._dynamics is not None:
            parts.append(f"dynamics={self._dynamics.type}")
        if self._central_body is not None:
            parts.append(f"central_body={self._central_body}")
        if self._perturbations:
            parts.append(f"perturbations={list(self._perturbations.keys())}")
        return f"Scenario({', '.join(parts)})"
