import math
from collections.abc import Mapping
from typing import Any, Optional

import numpy as np

import leibniz._native as _native

from ..core.errors import ValidationError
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
from ..catalog.bodies import resolve_soi_km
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
    an IntegratorConfig that controls numerical integration when an ODE is
    actually run.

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
        return _native.list_models()

    @staticmethod
    def validate_equations(
        equations: list[str],
        constants: Optional[dict[str, float]] = None,
    ) -> None:
        """Validate custom ODE equations against the native backend.

        Raises NativeError if the equations are invalid.
        """
        _native.validate_equations(list(equations), dict(constants or {}))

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
        """Propagate a single spacecraft. Equivalent to propagate_batch with one item."""
        results = self.propagate_batch(
            scenario, [spacecraft], time_span, num_points,
            burns_per_spacecraft=[burns] if burns else None,
            diagnostics=diagnostics,
        )
        return results[0]

    def propagate_batch(
        self,
        scenario: Scenario,
        spacecraft_list: list[Spacecraft],
        time_span: tuple[float, float],
        num_points: int = 1000,
        *,
        burns_per_spacecraft: Optional[list[Optional[list[BaseBurnSpec]]]] = None,
        diagnostics: Optional[AccelerationDiagnosticsConfig] = None,
    ) -> list[PropagationResult]:
        """Propagate multiple spacecraft through the same scenario in parallel.

        ``burns_per_spacecraft`` is a list aligned with ``spacecraft_list``;
        each entry is the burn list for that spacecraft (or None for no burns).
        """
        if not spacecraft_list:
            return []

        burns_list = burns_per_spacecraft or [None] * len(spacecraft_list)
        if len(burns_list) != len(spacecraft_list):
            raise ValidationError(
                f"burns_per_spacecraft length ({len(burns_list)}) "
                f"!= spacecraft_list length ({len(spacecraft_list)})"
            )

        # Custom ODE dynamics cannot use the batch path (uses integrate_jit)
        if isinstance(scenario.dynamics, CustomDynamics):
            return [
                self._propagate_custom(scenario, sc, time_span, num_points, diagnostics)
                for sc in spacecraft_list
            ]

        # Build shared ephemeris tables for n-body (computed once, shared across all requests)
        shared_nbody = self._build_shared_nbody(scenario, time_span) if isinstance(scenario.dynamics, NBodyDynamics) else None

        request_dicts: list[dict[str, Any]] = []
        batch_row_to_sc_index: list[int] = []
        results: list[Optional[PropagationResult]] = [None] * len(spacecraft_list)

        for idx, (sc, sc_burns) in enumerate(zip(spacecraft_list, burns_list)):
            req = self._build_request(
                scenario, sc, time_span, num_points, sc_burns, diagnostics, shared_nbody,
            )
            request_dicts.append(req)
            batch_row_to_sc_index.append(idx)

        if request_dicts:
            batch_result = _native.integrate_batch_heterogeneous(request_dicts)
            for row, sc_idx in enumerate(batch_row_to_sc_index):
                sc = spacecraft_list[sc_idx]
                native_result = batch_result["results"][row]
                if native_result is None:
                    error_msg = batch_result["errors"][row]
                    raise ValidationError(f"Propagation failed for '{sc.name}': {error_msg}")
                results[sc_idx] = self._postprocess(native_result, scenario, num_points)

        return [r for r in results if r is not None]

    # -- Request building (common for single and batch) ----------------------

    def _build_request(
        self,
        scenario: Scenario,
        spacecraft: Spacecraft,
        time_span: tuple[float, float],
        num_points: int,
        burns: Optional[list[BaseBurnSpec]],
        diagnostics_override: Optional[AccelerationDiagnosticsConfig],
        shared_nbody: Optional[dict[str, Any]],
    ) -> dict[str, Any]:
        """Build a request dict for integrate_batch_heterogeneous."""
        dynamics = scenario.dynamics
        if dynamics is None:
            raise ValidationError("Scenario has no dynamics set.")
        if spacecraft.state is None:
            raise ValidationError(f"Spacecraft '{spacecraft.name}' has no state. Call set_state() first.")

        y0 = self._resolve_initial_state(scenario, spacecraft)
        t_eval = np.linspace(time_span[0], time_span[1], num_points)

        diag_cfg = diagnostics_override or self._diagnostics
        max_steps = self._config.max_steps
        if diag_cfg and diag_cfg.enabled:
            max_steps = min(max_steps, diag_cfg.max_points)

        req: dict[str, Any] = {
            "y0": y0,
            "t_eval": t_eval,
            "method": self._config.method.value,
            "rtol": self._config.rtol,
            "atol": self._config.atol,
            "max_step": self._config.max_step,
            "min_step": self._config.min_step,
            "max_steps": max_steps,
            "order": self._config.order,
        }

        # Diagnostics
        if diag_cfg and diag_cfg.enabled:
            req["return_accel_diagnostics"] = True
            req["diag_max_points"] = diag_cfg.max_points

        # Perturbations
        perturbations = self._build_perturbations(scenario, spacecraft)
        if perturbations:
            req["perturbations"] = perturbations

        # Burns
        if burns:
            body_names = dynamics.bodies if isinstance(dynamics, NBodyDynamics) else None
            serialized = [self._serialize_burn(b, body_names) for b in burns]

            is_nbody = isinstance(dynamics, NBodyDynamics)

            # N-body propagation operates in ECLIPJ2000.  Burns from the
            # objective planner are in J2000 (the spacecraft/form frame).
            # Rotate burn delta-v vectors via the Rust SPICE backend.
            if is_nbody:
                epoch_et = dynamics.epoch.value
                for sb in serialized:
                    dv = sb.get("delta_v")
                    if dv is None or len(dv) < 3:
                        continue
                    frame = sb.get("frame", "inertial")
                    ep = sb.get("epoch", "event")
                    if frame in ("J2000", "inertial"):
                        rotated = _native.spice_rotate_state(
                            [0.0, 0.0, 0.0, dv[0], dv[1], dv[2]],
                            "J2000", "ECLIPJ2000", 0.0,
                        )
                        sb["delta_v"] = [rotated[3], rotated[4], rotated[5]]
                    elif frame.lower() == "vnb":
                        # VNB burns carry a body reference for lazy frame_origin
                        # resolution.  Look up the body's Sun-centered ECLIPJ2000
                        # state via SPICE so the integrator can compute the
                        # correct relative velocity at burn time.
                        origin_body = sb.pop("frame_origin_body", None)
                        if origin_body and isinstance(ep, (int, float)):
                            try:
                                body_state = EphemerisService.get().get_body_state(
                                    origin_body, epoch_et + ep,
                                )
                                sb["frame_origin"] = list(body_state[:6])
                            except Exception:
                                pass

            req["burns"] = serialized

        # Model-specific fields
        if isinstance(dynamics, TwoBodyDynamics):
            req["model_id"] = "two_body"
            req["params"] = {"mu": dynamics.mu}
            cb = scenario.central_body
            if cb and scenario.epoch:
                ephemeris = EphemerisService.get()
                entry = ephemeris.resolve_body(cb)
                req["central_body_spice_id"] = str(entry.spice_id)
                req["epoch"] = scenario.epoch.value

        elif isinstance(dynamics, NBodyDynamics):
            if shared_nbody is None:
                raise ValidationError("N-body shared data not built")
            req["nbody_mus"] = shared_nbody["body_mus"]
            req["nbody_positions_flat"] = shared_nbody["positions_flat"]
            req["nbody_sample_times"] = shared_nbody["sample_times_rel"]
            req["nbody_n_bodies"] = shared_nbody["n_bodies"]
            if shared_nbody.get("sun_body_index") is not None:
                req["sun_body_index"] = shared_nbody["sun_body_index"]
            if shared_nbody.get("central_body_index") is not None:
                req["central_body_index"] = shared_nbody["central_body_index"]

        elif isinstance(dynamics, CR3BPDynamics):
            mu = dynamics.mu if dynamics.mu is not None else _native.cr3bp_mu_for_system(dynamics.system)
            req["model_id"] = "cr3bp"
            req["params"] = {"mu": mu}

        else:
            raise ValidationError(f"Unsupported dynamics type: {type(dynamics).__name__}")

        return req

    def _build_shared_nbody(
        self,
        scenario: Scenario,
        time_span: tuple[float, float],
    ) -> dict[str, Any]:
        """Pre-compute n-body ephemeris tables shared across all spacecraft."""
        dynamics: NBodyDynamics = scenario.dynamics  # type: ignore[assignment]
        ephemeris = EphemerisService.get()
        epoch = dynamics.epoch.value
        sample_times = ephemeris.compute_sample_times(
            epoch + time_span[0], epoch + time_span[1],
        )
        tables = ephemeris.build_ephemeris_tables(dynamics.bodies, sample_times)
        body_names = dynamics.bodies

        sun_idx = next((i for i, b in enumerate(body_names) if b.strip().lower() == "sun"), None)
        central = scenario.central_body
        central_idx = next(
            (i for i, b in enumerate(body_names) if b.strip().lower() == central),
            None,
        ) if central else None

        return {
            "body_mus": np.asarray([t["mu"] for t in tables], dtype=np.float64),
            "positions_flat": np.asarray(
                [p for t in tables for p in t["positions"]], dtype=np.float64,
            ),
            "sample_times_rel": np.asarray([s - epoch for s in sample_times], dtype=np.float64),
            "n_bodies": len(tables),
            "sun_body_index": sun_idx,
            "central_body_index": central_idx,
        }

    # -- Postprocessing (common for single and batch) ------------------------

    def _postprocess(
        self,
        native_result: Any,
        scenario: Scenario,
        num_points: int,
    ) -> PropagationResult:
        """Convert a native PropagationResult into a Python PropagationResult.

        Handles heliocentric offset, CR3BP dimensionalization, diagnostics parsing,
        and maneuver result resampling uniformly.
        """
        dynamics = scenario.dynamics
        times = native_result.times
        states = native_result.states

        if hasattr(times, "tolist"):
            times = times.tolist()
        if hasattr(states, "tolist"):
            states = states.tolist()

        # Extract resolved maneuver epochs
        resolved_epochs = None
        raw_epochs = native_result.resolved_maneuver_epochs
        if hasattr(raw_epochs, "tolist"):
            raw_epochs = raw_epochs.tolist()
        if raw_epochs and len(raw_epochs) > 0:
            resolved_epochs = [float(e) for e in raw_epochs]

        # Resample if maneuver path produced adaptive output
        if resolved_epochs and len(times) != num_points:
            times_arr = np.asarray(times, dtype=np.float64)
            states_arr = np.asarray(states, dtype=np.float64)
            target_times = np.linspace(times_arr[0], times_arr[-1], num_points)
            resampled = _native.resample_trajectory(times_arr, states_arr, target_times)
            times = target_times.tolist()
            states = resampled.tolist()

        # Parse acceleration diagnostics and transform to ECLIPJ2000
        accel_diag = self._parse_acceleration_diagnostics(native_result.accel_diagnostics)
        if accel_diag is not None:
            accel_diag = self._transform_accel_diagnostics(accel_diag, scenario)

        # CR3BP: dimensionalize and offset to heliocentric
        if isinstance(dynamics, CR3BPDynamics):
            converted = _native.convert_cr3bp_output(dynamics.system, times, states)
            times = converted["times"]
            states = converted["states"]
            if scenario.epoch is not None:
                system_info = _native.cr3bp_system_info(dynamics.system)
                states = self._offset_cr3bp_to_heliocentric(
                    states, times, scenario.epoch.value,
                    system_info["primary"], system_info["secondary"], system_info["mu"],
                )
        # Two-body / Custom: rotate to ECLIPJ2000 and offset to heliocentric.
        # Propagation is body-centered equatorial; rendering expects ecliptic.
        elif isinstance(dynamics, (TwoBodyDynamics, CustomDynamics)):
            cb = scenario.central_body
            if cb and cb != "sun" and scenario.epoch:
                input_frame = scenario.frame.value if scenario.frame else "ECLIPJ2000"
                states = self._offset_to_heliocentric(
                    states, times, scenario.epoch.value, cb, input_frame,
                )

        # N-body states are already heliocentric ECLIPJ2000 (sun-centered)

        trajectory = Trajectory(
            times=times,
            states=states,
            frame=ReferenceFrame.ECLIPJ2000,
            epoch_offset=scenario.epoch,
            central_body=scenario.central_body,
        )
        return PropagationResult(
            trajectory=trajectory,
            acceleration_diagnostics=accel_diag,
            resolved_maneuver_epochs=resolved_epochs,
        )

    # -- Custom ODE (cannot batch — uses integrate_jit) ----------------------

    def _propagate_custom(
        self,
        scenario: Scenario,
        spacecraft: Spacecraft,
        time_span: tuple[float, float],
        num_points: int,
        diagnostics: Optional[AccelerationDiagnosticsConfig] = None,
    ) -> PropagationResult:
        dynamics: CustomDynamics = scenario.dynamics  # type: ignore[assignment]
        if spacecraft.state is None:
            raise ValidationError(f"Spacecraft '{spacecraft.name}' has no state.")

        y0 = self._resolve_initial_state(scenario, spacecraft)
        t_eval = np.linspace(time_span[0], time_span[1], num_points)

        diag_cfg = diagnostics or self._diagnostics
        max_steps = self._config.max_steps
        if diag_cfg and diag_cfg.enabled:
            max_steps = min(max_steps, diag_cfg.max_points)

        integrator = self._build_integrator(max_steps_override=max_steps)
        kwargs: dict[str, Any] = {"integrator": integrator}
        if diag_cfg and diag_cfg.enabled:
            kwargs["return_accel_diagnostics"] = True
            kwargs["diag_max_points"] = diag_cfg.max_points

        result = _native.integrate_jit(
            dynamics.equations, dynamics.constants, y0, t_eval, **kwargs,
        )
        return self._postprocess(result, scenario, num_points)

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

        # N-body: rotate J2000→ECLIPJ2000 then offset to sun-centered.
        # N-body dynamics operates in ECLIPJ2000; spacecraft state is equatorial.
        if isinstance(dynamics, NBodyDynamics):
            epoch = dynamics.epoch.value
            if scenario.frame == ReferenceFrame.J2000:
                ecl = _native.spice_rotate_state(y0.tolist(), "J2000", "ECLIPJ2000", epoch)
                y0 = np.array(ecl, dtype=np.float64)
            cb = scenario.central_body
            if cb and cb != "sun":
                ephemeris = EphemerisService.get()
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
        input_frame: str = "ECLIPJ2000",
    ) -> list[list[float]]:
        """Rotate and offset body-centered trajectory states to heliocentric.

        Delegates to the native Rust layer which rotates states from
        ``input_frame`` to ECLIPJ2000 (if needed) and adds the central
        body's SPICE position, all in a single pass.
        """
        ephemeris = EphemerisService.get()
        entry = ephemeris.resolve_body(central_body)
        spice_id = str(entry.spice_id) if entry else central_body
        times = [epoch + t for t in times]
        result = _native.spice_offset_to_heliocentric(
            states, times, spice_id, input_frame, "ECLIPJ2000",
        )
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
        result = _native.spice_offset_cr3bp_to_heliocentric(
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

        if burn.frame_origin_body:
            out["frame_origin_body"] = burn.frame_origin_body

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
            units="model_acceleration_units",
            sample_source="internal_accepted_steps",
            sample_times=sample_times,
            term_ids=term_ids,
            values_by_term=values_by_term,
        )

    # -- Diagnostics frame transform -----------------------------------------

    @staticmethod
    def _transform_accel_diagnostics(
        diag: AccelerationDiagnostics,
        scenario: Scenario,
    ) -> AccelerationDiagnostics:
        """Transform acceleration diagnostics to ECLIPJ2000 to match trajectory frame.

        - N-Body: already in ECLIPJ2000 — label only.
        - CR3BP: nondimensional rotating frame — no standard SPICE frame applies.
        - Two-Body/Custom: rotate vectors from scenario frame to ECLIPJ2000.
        """
        dynamics = scenario.dynamics

        if isinstance(dynamics, NBodyDynamics):
            return diag.model_copy(update={"frame": ReferenceFrame.ECLIPJ2000})

        if isinstance(dynamics, CR3BPDynamics):
            return diag  # frame stays None — nondimensional rotating

        # Two-Body / Custom: propagation frame is the scenario frame
        input_frame = scenario.frame.value if scenario.frame else "J2000"
        if input_frame == "ECLIPJ2000":
            return diag.model_copy(update={"frame": ReferenceFrame.ECLIPJ2000})

        # Build 3x3 rotation matrix from SPICE by rotating basis vectors
        epoch = scenario.epoch.value if scenario.epoch else 0.0
        cols = []
        for basis in ([1, 0, 0, 0, 0, 0], [0, 1, 0, 0, 0, 0], [0, 0, 1, 0, 0, 0]):
            rotated = _native.spice_rotate_state(basis, input_frame, "ECLIPJ2000", epoch)
            cols.append(rotated[:3])
        rot = np.column_stack(cols)  # 3x3

        rotated_values: dict[str, list[list[float]]] = {}
        for term_id, vecs in diag.values_by_term.items():
            arr = np.asarray(vecs, dtype=np.float64)  # (n_samples, 3)
            rotated_values[term_id] = (arr @ rot.T).tolist()

        return diag.model_copy(update={
            "frame": ReferenceFrame.ECLIPJ2000,
            "values_by_term": rotated_values,
        })

    # -- Introspection -------------------------------------------------------

    def __repr__(self) -> str:
        return f"Propagator(method={self._config.method.value})"
