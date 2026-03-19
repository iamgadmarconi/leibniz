import math
from collections.abc import Mapping
from typing import Any, Optional

import numpy as np

from ..core.errors import ValidationError
from ..core.native import NativeBackend
from ..core.ephemeris import EphemerisService
from ..types.configs.diagnostics import AccelerationDiagnosticsConfig
from ..types.configs.integrator import IntegratorConfig
from ..types.models.diagnostics import AccelerationDiagnostics
from ..types.models.frames import ReferenceFrame, INERTIAL_FRAMES
from ..types.models.dynamics import (
    CR3BPDynamics,
    CustomDynamics,
    NBodyDynamics,
    TwoBodyDynamics,
)
from ..types.models.trajectory import Trajectory
from ..types.specs.burns import BaseBurnSpec
from ..types.specs.events import EventCondition
from ..catalog.bodies import resolve_radius_km, resolve_soi_km
from .scenario import Scenario
from .spacecraft import Spacecraft

try:
    from leibniz._native import (
        Integrator as NativeIntegrator,
        ZonalHarmonics,
        AtmosphericDrag,
        SolarRadiationPressure,
    )
except ImportError:
    try:
        from leibniz._native_dev import (
            Integrator as NativeIntegrator,
            ZonalHarmonics,
            AtmosphericDrag,
            SolarRadiationPressure,
        )
    except ImportError:
        NativeIntegrator = None  # type: ignore[assignment,misc]
        ZonalHarmonics = None  # type: ignore[assignment,misc]
        AtmosphericDrag = None  # type: ignore[assignment,misc]
        SolarRadiationPressure = None  # type: ignore[assignment,misc]



class PropagationResult:
    """Result of a single propagation: trajectory + optional diagnostics."""

    def __init__(
        self,
        trajectory: Trajectory,
        acceleration_diagnostics: Optional[AccelerationDiagnostics] = None,
        resolved_maneuver_epochs: Optional[list[float]] = None,
    ) -> None:
        self.trajectory = trajectory
        self.acceleration_diagnostics = acceleration_diagnostics
        self.resolved_maneuver_epochs = resolved_maneuver_epochs

    def __repr__(self) -> str:
        diag = "with diagnostics" if self.acceleration_diagnostics else "no diagnostics"
        burns = f", {len(self.resolved_maneuver_epochs)} burns" if self.resolved_maneuver_epochs else ""
        return f"PropagationResult({len(self.trajectory.times)} points, {diag}{burns})"


class Propagator:
    """Stateless propagation engine.

    The Propagator is the sole bridge between the Python API and the Rust
    native backend. It takes a Scenario, Spacecraft, and time span, then
    produces a Trajectory. It holds no mutable state between calls — only
    an IntegratorConfig that controls numerical integration.

    Usage::

        prop = Propagator()  # or Propagator(config=IntegratorConfig(method="rk45"))

        trajectory = prop.propagate(
            scenario=scenario,
            spacecraft=sc,
            time_span=(0, 86400),
            num_points=1000,
        )
    """

    def __init__(
        self,
        config: Optional[IntegratorConfig] = None,
        diagnostics: Optional[AccelerationDiagnosticsConfig] = None,
    ) -> None:
        self._config = config or IntegratorConfig()
        self._diagnostics = diagnostics

    @property
    def config(self) -> IntegratorConfig:
        return self._config

    @property
    def diagnostics_config(self) -> Optional[AccelerationDiagnosticsConfig]:
        return self._diagnostics

    # -- Model introspection -------------------------------------------------

    @staticmethod
    def list_models() -> list[dict[str, Any]]:
        """List all dynamics models available in the native backend."""
        return NativeBackend.get().list_models()

    @staticmethod
    def validate_equations(
        equations: list[str],
        constants: Optional[dict[str, float]] = None,
    ) -> None:
        """Validate custom ODE equations against the native backend.

        Raises NativeError if the equations are invalid.
        """
        NativeBackend.get().validate_equations(equations, constants)

    # -- Propagation ---------------------------------------------------------

    def propagate(
        self,
        scenario: Scenario,
        spacecraft: Spacecraft,
        time_span: tuple[float, float],
        num_points: int = 1000,
        *,
        burns: Optional[list[BaseBurnSpec]] = None,
        diagnostics: Optional[AccelerationDiagnosticsConfig] = None,
    ) -> PropagationResult:
        """Propagate a spacecraft through a scenario over the given time span.

        Returns a PropagationResult with trajectory and optional acceleration diagnostics.
        Pass burns to propagate with mid-flight maneuvers applied at specified epochs or events.
        Pass diagnostics config here to override the propagator-level setting.
        """
        dynamics = scenario.dynamics

        if burns:
            if isinstance(dynamics, (TwoBodyDynamics, CR3BPDynamics)):
                return self._propagate_builtin_with_maneuvers(
                    scenario, spacecraft, time_span, num_points, burns, diagnostics,
                )
            elif isinstance(dynamics, NBodyDynamics):
                return self._propagate_nbody_with_maneuvers(
                    scenario, spacecraft, time_span, num_points, burns, diagnostics,
                )
            else:
                raise ValidationError("Maneuvers not supported for custom dynamics")

        if isinstance(dynamics, TwoBodyDynamics):
            return self._propagate_two_body(scenario, spacecraft, time_span, num_points, diagnostics)
        elif isinstance(dynamics, NBodyDynamics):
            return self._propagate_nbody(scenario, spacecraft, time_span, num_points, diagnostics)
        elif isinstance(dynamics, CR3BPDynamics):
            return self._propagate_cr3bp(scenario, spacecraft, time_span, num_points, diagnostics)
        elif isinstance(dynamics, CustomDynamics):
            return self._propagate_custom(scenario, spacecraft, time_span, num_points, diagnostics)
        else:
            raise ValidationError(f"Unsupported dynamics type: {type(dynamics).__name__}")

    # -- Common setup --------------------------------------------------------

    def _prepare(
        self,
        scenario: Scenario,
        spacecraft: Spacecraft,
        time_span: tuple[float, float],
        num_points: int,
        diagnostics_override: Optional[AccelerationDiagnosticsConfig] = None,
    ) -> tuple[NativeBackend, np.ndarray, np.ndarray, dict[str, Any]]:
        """Validate inputs and return (native, y0, t_eval, kwargs)."""
        if scenario.dynamics is None:
            raise ValidationError("Scenario has no dynamics set. Call set_two_body(), set_nbody(), etc.")
        if spacecraft.state is None:
            raise ValidationError(f"Spacecraft '{spacecraft.name}' has no state. Call set_state() first.")

        native = NativeBackend.get()
        y0 = self._resolve_initial_state(scenario, spacecraft)
        t_eval = np.linspace(time_span[0], time_span[1], num_points)

        # Build typed integrator and pass as part of kwargs
        diag_cfg = diagnostics_override or self._diagnostics
        max_steps = self._config.max_steps
        if diag_cfg and diag_cfg.enabled:
            max_steps = min(max_steps, diag_cfg.max_points)

        integrator = self._build_integrator(max_steps_override=max_steps)
        kwargs: dict[str, Any] = {"integrator": integrator}

        if diag_cfg and diag_cfg.enabled:
            kwargs["return_accel_diagnostics"] = True
            kwargs["diag_max_points"] = diag_cfg.max_points

        return native, y0, t_eval, kwargs

    # -- Two-body ------------------------------------------------------------

    def _propagate_two_body(
        self,
        scenario: Scenario,
        spacecraft: Spacecraft,
        time_span: tuple[float, float],
        num_points: int,
        diagnostics: Optional[AccelerationDiagnosticsConfig] = None,
    ) -> PropagationResult:
        dynamics: TwoBodyDynamics = scenario.dynamics  # type: ignore[assignment]
        native, y0, t_eval, kwargs = self._prepare(
            scenario, spacecraft, time_span, num_points, diagnostics,
        )
        perturbations = self._build_perturbations(scenario, spacecraft)
        if perturbations:
            kwargs["perturbations"] = perturbations
        # Pass SPICE body ID so Rust builds perturbation providers internally
        cb = scenario.central_body
        if cb and scenario.epoch:
            ephemeris = EphemerisService.get()
            entry = ephemeris.resolve_body(cb)
            kwargs["central_body_spice_id"] = str(entry.spice_id)
            kwargs["epoch"] = scenario.epoch.value

        result = native.integrate_native(
            "two_body", {"mu": dynamics.mu}, y0, t_eval, **kwargs,
        )
        prop_result = self._to_result(result, scenario)

        # Offset body-centered trajectory to heliocentric
        cb = scenario.central_body
        if cb and cb != "sun" and scenario.epoch:
            prop_result.trajectory.states = self._offset_to_heliocentric(
                prop_result.trajectory.states,
                prop_result.trajectory.times,
                scenario.epoch.value,
                cb,
            )
        return prop_result

    # -- N-body --------------------------------------------------------------

    def _propagate_nbody(
        self,
        scenario: Scenario,
        spacecraft: Spacecraft,
        time_span: tuple[float, float],
        num_points: int,
        diagnostics: Optional[AccelerationDiagnosticsConfig] = None,
    ) -> PropagationResult:
        dynamics: NBodyDynamics = scenario.dynamics  # type: ignore[assignment]
        native, y0, t_eval, kwargs = self._prepare(
            scenario, spacecraft, time_span, num_points, diagnostics,
        )
        perturbations = self._build_perturbations(scenario, spacecraft)
        if perturbations:
            kwargs["perturbations"] = perturbations

        ephemeris = EphemerisService.get()

        epoch = dynamics.epoch.value
        sample_times = ephemeris.compute_sample_times(
            epoch + time_span[0], epoch + time_span[1],
        )
        tables = ephemeris.build_ephemeris_tables(dynamics.bodies, sample_times)

        body_mus = np.asarray([t["mu"] for t in tables], dtype=np.float64)
        positions_flat = np.asarray(
            [p for t in tables for p in t["positions"]], dtype=np.float64
        )
        sample_times_rel = np.asarray(
            [s - epoch for s in sample_times], dtype=np.float64
        )

        result = native.integrate_nbody(
            body_mus, positions_flat, sample_times_rel,
            len(tables), y0, t_eval, **kwargs,
        )
        return self._to_result(result, scenario)

    # -- CR3BP ---------------------------------------------------------------

    def _propagate_cr3bp(
        self,
        scenario: Scenario,
        spacecraft: Spacecraft,
        time_span: tuple[float, float],
        num_points: int,
        diagnostics: Optional[AccelerationDiagnosticsConfig] = None,
    ) -> PropagationResult:
        dynamics: CR3BPDynamics = scenario.dynamics  # type: ignore[assignment]
        native, y0, t_eval, kwargs = self._prepare(
            scenario, spacecraft, time_span, num_points, diagnostics,
        )

        mu = dynamics.mu
        if mu is None:
            mu = native.cr3bp_mu_for_system(dynamics.system)

        result = native.integrate_native(
            "cr3bp", {"mu": mu}, y0, t_eval, **kwargs,
        )
        raw = self._to_result(result, scenario)

        # Dimensionalize: nondimensional rotating → dimensional barycentric
        # inertial (km, km/s, seconds) using the native convert function.
        converted = native.convert_cr3bp_output(
            dynamics.system,
            raw.trajectory.times,
            raw.trajectory.states,
        )

        # Offset from barycentric to heliocentric using the system barycenter's
        # SPICE state, so the trajectory is in the same frame as body ephemeris.
        dim_times = converted["times"]
        dim_states = converted["states"]
        if scenario.epoch is not None:
            system_info = native.cr3bp_system_info(dynamics.system)
            primary = system_info["primary"]
            secondary = system_info["secondary"]
            dim_states = self._offset_cr3bp_to_heliocentric(
                dim_states, dim_times, scenario.epoch.value,
                primary, secondary, system_info["mu"],
            )

        trajectory = Trajectory(
            times=dim_times,
            states=dim_states,
            frame=raw.trajectory.frame,
            epoch_offset=raw.trajectory.epoch_offset,
            central_body=raw.trajectory.central_body,
        )
        return PropagationResult(
            trajectory=trajectory,
            acceleration_diagnostics=raw.acceleration_diagnostics,
        )

    # -- Custom ODE ----------------------------------------------------------

    def _propagate_custom(
        self,
        scenario: Scenario,
        spacecraft: Spacecraft,
        time_span: tuple[float, float],
        num_points: int,
        diagnostics: Optional[AccelerationDiagnosticsConfig] = None,
    ) -> PropagationResult:
        dynamics: CustomDynamics = scenario.dynamics  # type: ignore[assignment]
        native, y0, t_eval, kwargs = self._prepare(
            scenario, spacecraft, time_span, num_points, diagnostics,
        )

        result = native.integrate_jit(
            dynamics.equations, dynamics.constants, y0, t_eval, **kwargs,
        )
        prop_result = self._to_result(result, scenario)

        # Offset body-centered trajectory to heliocentric
        cb = scenario.central_body
        if cb and cb != "sun" and scenario.epoch:
            prop_result.trajectory.states = self._offset_to_heliocentric(
                prop_result.trajectory.states,
                prop_result.trajectory.times,
                scenario.epoch.value,
                cb,
            )
        return prop_result

    # -- Builtin with maneuvers ----------------------------------------------

    def _propagate_builtin_with_maneuvers(
        self,
        scenario: Scenario,
        spacecraft: Spacecraft,
        time_span: tuple[float, float],
        num_points: int,
        burns: list[BaseBurnSpec],
        diagnostics: Optional[AccelerationDiagnosticsConfig] = None,
    ) -> PropagationResult:
        """Propagate two-body or CR3BP dynamics with mid-flight burns."""
        dynamics = scenario.dynamics
        native, y0, t_eval, kwargs = self._prepare(
            scenario, spacecraft, time_span, num_points, diagnostics,
        )

        if isinstance(dynamics, TwoBodyDynamics):
            model_id = "two_body"
            params: dict[str, Any] = {"mu": dynamics.mu}
        else:
            dynamics_cr3bp: CR3BPDynamics = dynamics  # type: ignore[assignment]
            model_id = "cr3bp"
            mu = dynamics_cr3bp.mu
            if mu is None:
                mu = native.cr3bp_mu_for_system(dynamics_cr3bp.system)
            params = {"mu": mu}

        for burn in burns:
            if burn.trigger and burn.trigger.condition.requires_nbody:
                raise ValidationError(
                    f"Event condition '{burn.trigger.condition.value}' requires n-body dynamics"
                )

        serialized = [self._serialize_burn(b) for b in burns]
        kwargs["steps_per_segment"] = max(2, num_points // max(1, len(burns) + 1))

        raw = native.integrate_native_with_maneuvers(
            model_id, params, y0, t_eval, serialized, **kwargs,
        )
        prop_result = self._maneuver_raw_to_result(native, raw, num_points, scenario)

        # Offset body-centered trajectory to heliocentric (matches _propagate_two_body)
        cb = scenario.central_body
        if isinstance(dynamics, TwoBodyDynamics) and cb and cb != "sun" and scenario.epoch:
            prop_result.trajectory.states = self._offset_to_heliocentric(
                prop_result.trajectory.states,
                prop_result.trajectory.times,
                scenario.epoch.value,
                cb,
            )
        return prop_result

    # -- N-body with maneuvers -----------------------------------------------

    def _propagate_nbody_with_maneuvers(
        self,
        scenario: Scenario,
        spacecraft: Spacecraft,
        time_span: tuple[float, float],
        num_points: int,
        burns: list[BaseBurnSpec],
        diagnostics: Optional[AccelerationDiagnosticsConfig] = None,
    ) -> PropagationResult:
        """Propagate n-body dynamics with mid-flight burns."""
        dynamics: NBodyDynamics = scenario.dynamics  # type: ignore[assignment]
        native, y0, t_eval, kwargs = self._prepare(
            scenario, spacecraft, time_span, num_points, diagnostics,
        )

        ephemeris = EphemerisService.get()

        epoch = dynamics.epoch.value
        sample_times = ephemeris.compute_sample_times(
            epoch + time_span[0], epoch + time_span[1],
        )
        tables = ephemeris.build_ephemeris_tables(dynamics.bodies, sample_times)
        body_names = dynamics.bodies

        body_mus = np.asarray([t["mu"] for t in tables], dtype=np.float64)
        positions_flat = np.asarray(
            [p for t in tables for p in t["positions"]], dtype=np.float64
        )
        sample_times_rel = np.asarray(
            [s - epoch for s in sample_times], dtype=np.float64
        )

        # Central body positions for frame origin interpolation
        central = scenario.central_body
        central_idx: Optional[int] = None
        central_positions: Optional[np.ndarray] = None
        if central:
            central_idx = next(
                (i for i, b in enumerate(body_names) if b.strip().lower() == central),
                None,
            )
            if central_idx is not None:
                central_positions = np.array(
                    tables[central_idx]["positions"], dtype=np.float64,
                )

        serialized = []
        for burn in burns:
            b = self._serialize_burn(burn, body_names)
            b_epoch = b.get("epoch")
            b_frame = b.get("frame", "inertial")
            if b_epoch is not None and b_frame != "inertial" and central_positions is not None:
                b["frame_origin"] = self._interpolate_frame_origin(
                    b_epoch, sample_times_rel, central_positions,
                )
            serialized.append(b)

        kwargs["steps_per_segment"] = max(2, num_points // max(1, len(burns) + 1))
        if central_idx is not None:
            kwargs["central_body_index"] = central_idx
        kwargs["soi_radii"] = [resolve_soi_km(b) for b in body_names]
        kwargs["body_radii"] = [resolve_radius_km(b) for b in body_names]

        raw = native.integrate_nbody_with_maneuvers(
            body_mus, positions_flat, sample_times_rel,
            len(body_names), y0, t_eval, serialized, **kwargs,
        )
        return self._maneuver_raw_to_result(native, raw, num_points, scenario)

    # -- Initial state resolution --------------------------------------------

    def _resolve_initial_state(
        self,
        scenario: Scenario,
        spacecraft: Spacecraft,
    ) -> np.ndarray:
        """Resolve initial state, applying coordinate offsets when needed.

        For N-body dynamics: if the spacecraft state is relative to a
        non-sun central body, offset to sun-centered by adding the body's
        position at the epoch. CR3BP states are used as-is (nondimensional).
        """
        y0 = np.array(spacecraft.state.state_vector, dtype=np.float64)
        dynamics = scenario.dynamics

        # CR3BP uses nondimensional coordinates — no offset
        if isinstance(dynamics, CR3BPDynamics):
            return y0

        # N-body: offset body-relative state to sun-centered
        if isinstance(dynamics, NBodyDynamics):
            cb = scenario.central_body
            if cb and cb != "sun":
                ephemeris = EphemerisService.get()
                epoch = dynamics.epoch.value
                body_state = ephemeris.get_body_state(cb, epoch)
                for i in range(min(len(y0), 6)):
                    y0[i] += body_state[i]

        return y0

    # -- Heliocentric offset helpers -----------------------------------------

    @staticmethod
    def _offset_to_heliocentric(
        states: list[list[float]],
        times: list[float],
        epoch: float,
        central_body: str,
    ) -> list[list[float]]:
        """Offset body-centered trajectory states to heliocentric.

        Delegates to the native Rust layer which holds the SPICE lock once
        and computes the central body's state at each time efficiently.
        """
        ephemeris = EphemerisService.get()
        entry = ephemeris.resolve_body(central_body)
        spice_id = str(entry.spice_id) if entry else central_body
        times = [epoch + t for t in times]
        native = NativeBackend.get()
        result = native.spice_offset_to_heliocentric(states, times, spice_id)
        return result.tolist()

    @staticmethod
    def _offset_cr3bp_to_heliocentric(
        states: list[list[float]],
        times_s: list[float],
        epoch: float,
        primary: str,
        secondary: str,
        mu_ratio: float,
    ) -> list[list[float]]:
        """Offset CR3BP barycentric-inertial states to heliocentric.

        Delegates to the native Rust layer which computes both bodies'
        SPICE states, derives the barycenter, and offsets in one pass.
        """
        ephemeris = EphemerisService.get()
        p_entry = ephemeris.resolve_body(primary)
        s_entry = ephemeris.resolve_body(secondary)
        p_id = str(p_entry.spice_id) if p_entry else primary
        s_id = str(s_entry.spice_id) if s_entry else secondary
        times = [epoch + t for t in times_s]
        native = NativeBackend.get()
        result = native.spice_offset_cr3bp_to_heliocentric(
            states, times, p_id, s_id, mu_ratio,
        )
        return result.tolist()

    # -- Integrator builder ---------------------------------------------------

    def _build_integrator(
        self,
        max_steps_override: Optional[int] = None,
    ) -> "NativeIntegrator":
        """Build a native Integrator object from the Python config."""
        cfg = self._config
        max_steps = max_steps_override if max_steps_override is not None else cfg.max_steps
        return NativeIntegrator(
            method=cfg.method.value,
            rtol=cfg.rtol,
            atol=cfg.atol,
            max_step=cfg.max_step,
            min_step=cfg.min_step,
            max_steps=max_steps,
            order=cfg.order,
        )

    # -- Perturbation builder ------------------------------------------------

    def _build_perturbations(
        self,
        scenario: Scenario,
        spacecraft: Spacecraft,
    ) -> list[Any]:
        """Build a list of typed perturbation objects for the native backend."""
        if not scenario.perturbations:
            return []

        sat = spacecraft.satellite
        perturbations: list[Any] = []

        for body_name, config in scenario.perturbations.items():
            body = scenario.bodies.get(body_name)
            if body is None:
                continue

            # Gravity
            gravity = config.gravity
            if gravity.enabled and body.mu:
                j_coeffs = [body.j2, body.j3, body.j4]
                degree = max(2, gravity.degree)
                j_coeffs = j_coeffs[: degree - 1]
                perturbations.append(ZonalHarmonics(
                    body_mu=body.mu,
                    body_radius=body.radius_km,
                    j_coeffs=j_coeffs,
                    pole_ra=body.pole_ra,
                    pole_dec=body.pole_dec,
                ))

            # Atmospheric drag
            drag = config.drag
            if drag.enabled and body.radius_km:
                omega_mag = body.rotation_rate
                pole_ra_rad = math.radians(body.pole_ra)
                pole_dec_rad = math.radians(body.pole_dec)
                omega_vec = [
                    omega_mag * math.cos(pole_dec_rad) * math.cos(pole_ra_rad),
                    omega_mag * math.cos(pole_dec_rad) * math.sin(pole_ra_rad),
                    omega_mag * math.sin(pole_dec_rad),
                ]
                perturbations.append(AtmosphericDrag(
                    cd=sat.cd,
                    area_m2=sat.area_m2,
                    mass_kg=sat.mass_kg,
                    body_radius_km=body.radius_km,
                    omega=omega_vec,
                    atmosphere=drag.atmosphere.value,
                    rho0=body.atmo_rho0 if body.atmo_rho0 > 0 else 1.225,
                    h0=body.atmo_h0,
                    scale_height=body.atmo_scale_h if body.atmo_scale_h > 0 else 8.5,
                ))

            # Solar radiation pressure
            srp = config.srp
            if srp.enabled:
                perturbations.append(SolarRadiationPressure(
                    cr=sat.cr,
                    area_m2=sat.area_m2,
                    mass_kg=sat.mass_kg,
                    occulting_body_radius_km=srp.occulting_body_radius_km or (body.radius_km or 0.0),
                    eclipse_model=srp.eclipse.value,
                    sun_radius_km=srp.sun_radius_km or 695700.0,
                ))

        return perturbations

    # -- Maneuver serialization ----------------------------------------------

    @staticmethod
    def _serialize_burn(
        burn: BaseBurnSpec,
        body_names: Optional[list[str]] = None,
    ) -> dict[str, Any]:
        """Convert a burn spec into the dict format expected by the native backend."""
        dv = burn.delta_v.to_list() if hasattr(burn, "delta_v") else [0.0, 0.0, 0.0]
        frame = burn.delta_v.frame if hasattr(burn, "delta_v") else None
        frame_str = (
            "inertial"
            if frame in INERTIAL_FRAMES
            else (frame.value if frame else "inertial")
        )

        out: dict[str, Any] = {"delta_v": dv, "frame": frame_str}

        if burn.trigger is not None:
            trig = burn.trigger
            trigger_dict: dict[str, Any] = {
                "condition": trig.condition.value,
                "occurrence": trig.occurrence,
                "offset": trig.offset,
            }
            if trig.threshold is not None:
                trigger_dict["threshold"] = trig.threshold
            if trig.direction.value != "either":
                trigger_dict["direction"] = trig.direction.value
            if trig.window is not None:
                trigger_dict["window"] = [float(x) for x in trig.window]

            # Resolve body name to index for multi-body events
            if trig.body and body_names:
                body_name = trig.body.strip().lower()
                idx = next(
                    (i for i, b in enumerate(body_names) if b.strip().lower() == body_name),
                    None,
                )
                if idx is not None:
                    trigger_dict["body_index"] = idx
            elif trig.condition.requires_body and body_names:
                # Default to first non-sun body
                idx = next(
                    (i for i, b in enumerate(body_names) if b.strip().lower() != "sun"),
                    0,
                )
                trigger_dict["body_index"] = idx

            # SOI radius for soi_entry/soi_exit
            if trig.condition in (EventCondition.SOI_ENTRY, EventCondition.SOI_EXIT):
                body_idx = trigger_dict.get("body_index")
                if body_idx is not None and body_names:
                    soi = resolve_soi_km(body_names[body_idx])
                    if soi > 0:
                        trigger_dict["soi_radius_km"] = soi

            out["trigger"] = trigger_dict
        elif burn.epoch_with_frame is not None:
            out["epoch"] = burn.epoch_with_frame.epoch.value
        else:
            out["epoch"] = 0.0

        return out

    @staticmethod
    def _interpolate_frame_origin(
        epoch: float,
        sample_times: np.ndarray,
        positions: np.ndarray,
    ) -> list[float]:
        """Interpolate central body state at a burn epoch for frame origin."""
        pos = [float(np.interp(epoch, sample_times, positions[:, k])) for k in range(3)]
        dt = 1.0
        pos_fwd = [float(np.interp(epoch + dt, sample_times, positions[:, k])) for k in range(3)]
        pos_bwd = [float(np.interp(epoch - dt, sample_times, positions[:, k])) for k in range(3)]
        vel = [(pos_fwd[k] - pos_bwd[k]) / (2.0 * dt) for k in range(3)]
        return pos + vel

    def _maneuver_raw_to_result(
        self,
        native: NativeBackend,
        raw: Any,
        num_points: int,
        scenario: Scenario,
    ) -> PropagationResult:
        """Convert native ManeuverResult to PropagationResult.

        The native maneuver integrators now return a ManeuverResult object
        with .times, .states, .resolved_maneuver_epochs attributes.
        We resample the adaptive results to a uniform grid.
        """
        raw_times = raw.times
        raw_states = raw.states
        resolved_epochs_arr = raw.resolved_maneuver_epochs

        # Resample adaptive results to uniform grid
        times_arr = np.asarray(raw_times, dtype=np.float64)
        states_arr = np.asarray(raw_states, dtype=np.float64)
        target_times = np.linspace(times_arr[0], times_arr[-1], num_points)
        resampled = native.resample_trajectory(times_arr, states_arr, target_times)

        times = target_times.tolist()
        states = resampled.tolist()

        trajectory = Trajectory(
            times=times,
            states=states,
            frame=scenario.frame,
            epoch_offset=scenario.epoch,
            central_body=scenario.central_body,
        )

        resolved_epochs = None
        if resolved_epochs_arr is not None:
            resolved_epochs = [float(e) for e in resolved_epochs_arr]

        return PropagationResult(
            trajectory=trajectory,
            resolved_maneuver_epochs=resolved_epochs,
        )

    # -- Result conversion ---------------------------------------------------

    def _to_result(self, result: Any, scenario: Scenario) -> PropagationResult:
        """Convert native backend PropagationResult to a Python PropagationResult.

        The native module now returns a PropagationResult object with
        .times, .states, .accel_diagnostics attributes.
        """
        times = result.times
        states = result.states

        if hasattr(times, "tolist"):
            times = times.tolist()
        if hasattr(states, "tolist"):
            states = states.tolist()

        trajectory = Trajectory(
            times=times,
            states=states,
            frame=scenario.frame,
            epoch_offset=scenario.epoch,
            central_body=scenario.central_body,
        )

        # Extract acceleration diagnostics from the native result object
        accel_diag_raw = result.accel_diagnostics
        accel_diag = self._parse_acceleration_diagnostics(accel_diag_raw)
        return PropagationResult(trajectory=trajectory, acceleration_diagnostics=accel_diag)

    # -- Diagnostics parsing -------------------------------------------------

    @staticmethod
    def _parse_acceleration_diagnostics(raw: Any) -> Optional[AccelerationDiagnostics]:
        """Parse raw acceleration diagnostics from native result into a typed model.

        Accepts either a native AccelerationDiagnostics object (with .term_ids,
        .sample_times, .values_flat attributes) or a dict/Mapping.
        """
        if raw is None:
            return None

        # Handle native AccelerationDiagnostics object (attribute access)
        if hasattr(raw, "term_ids") and hasattr(raw, "sample_times") and hasattr(raw, "values_flat"):
            term_ids_raw = raw.term_ids
            sample_times_raw = raw.sample_times
            values_flat_raw = raw.values_flat
        elif isinstance(raw, Mapping):
            sample_times_raw = raw.get("sample_times")
            term_ids_raw = raw.get("term_ids")
            values_flat_raw = raw.get("values_flat")
        else:
            return None

        if sample_times_raw is None or term_ids_raw is None or values_flat_raw is None:
            return None

        sample_times = [float(v) for v in sample_times_raw]
        term_ids = [str(v) for v in term_ids_raw]
        values_flat = [float(v) for v in values_flat_raw]

        n_samples = len(sample_times)
        n_terms = len(term_ids)
        if n_samples == 0 or n_terms == 0:
            return None

        expected_len = n_samples * n_terms * 3
        if len(values_flat) < expected_len:
            return None
        values_flat = values_flat[:expected_len]

        values_by_term: dict[str, list[list[float]]] = {tid: [] for tid in term_ids}
        k = 0
        for _ in range(n_samples):
            for term_id in term_ids:
                values_by_term[term_id].append(
                    [values_flat[k], values_flat[k + 1], values_flat[k + 2]]
                )
                k += 3

        return AccelerationDiagnostics(
            frame=ReferenceFrame("J2000"),
            units="model_acceleration_units",
            sample_source="internal_accepted_steps",
            sample_times=sample_times,
            term_ids=term_ids,
            values_by_term=values_by_term,
        )

    # -- Introspection -------------------------------------------------------

    def __repr__(self) -> str:
        return f"Propagator(method={self._config.method.value})"
