from collections.abc import Mapping
from typing import Any, Optional

import numpy as np

import leibniz._native as _native

from ..core.errors import ValidationError
from ..core.ephemeris import EphemerisService
from ..types.configs.diagnostics import (
    AccelerationDiagnosticsConfig,
    _MAX_DIAGNOSTIC_POINTS,
)
from ..types.configs.integrator import IntegratorConfig
from ..types.models.diagnostics import AccelerationDiagnostics
from ..types.models.frames import ReferenceFrame, INERTIAL_FRAMES
from ..types.models.dynamics import (
    CR3BPDynamics,
    CustomDynamics,
    NBodyDynamics,
    TwoBodyDynamics,
)
from ..types.specs.burns import BaseBurnSpec
from ..types.specs.events import EventCondition
from ..catalog.bodies import resolve_soi_km
from .scenario import Scenario
from .spacecraft import Spacecraft
from leibniz._native import (
    Integrator as NativeIntegrator,
    ZonalHarmonics,
    AtmosphericDrag,
    SolarRadiationPressure,
    TwoBodyModel,
    Cr3bpModel,
    NBodyModel,
    DiagnosticsConfig as NativeDiagnosticsConfig,
    PyPropagationRequest,
    ImpulsiveBurn as NativeImpulsiveBurn,
    EventTrigger as NativeEventTrigger,
    BurnFrame as NativeBurnFrame,
)


class PropagationResult:
    """Result of a single propagation: trajectory + optional diagnostics."""

    def __init__(
        self,
        trajectory: _native.Trajectory,
        acceleration_diagnostics: Optional[AccelerationDiagnostics] = None,
        resolved_maneuver_epochs: Optional[list[float]] = None,
    ) -> None:
        self.trajectory = trajectory
        self.acceleration_diagnostics = acceleration_diagnostics
        self.resolved_maneuver_epochs = resolved_maneuver_epochs

    def __repr__(self) -> str:
        diag = "with diagnostics" if self.acceleration_diagnostics else "no diagnostics"
        burns = f", {len(self.resolved_maneuver_epochs)} burns" if self.resolved_maneuver_epochs else ""
        return f"PropagationResult({self.trajectory.n_points} points, {diag}{burns})"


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

        typed_requests: list[PyPropagationRequest] = []
        batch_row_to_sc_index: list[int] = []
        results: list[Optional[PropagationResult]] = [None] * len(spacecraft_list)

        for idx, (sc, sc_burns) in enumerate(zip(spacecraft_list, burns_list)):
            req = self._build_typed_request(
                scenario, sc, time_span, num_points, sc_burns, diagnostics, shared_nbody,
            )
            typed_requests.append(req)
            batch_row_to_sc_index.append(idx)

        if typed_requests:
            batch_result = _native.propagate_batch_typed(typed_requests)
            for row, sc_idx in enumerate(batch_row_to_sc_index):
                sc = spacecraft_list[sc_idx]
                native_result = batch_result.results[row]
                if native_result is None:
                    error_msg = batch_result.errors[row]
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
        """Build a request dict for integrate_batch_heterogeneous.

        .. deprecated::
            Use :meth:`_build_typed_request` instead, which constructs typed
            ``PyPropagationRequest`` objects for ``propagate_batch_typed``.
        """
        import warnings
        warnings.warn(
            "_build_request is deprecated; use _build_typed_request instead",
            DeprecationWarning,
            stacklevel=2,
        )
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
            max_steps = min(max_steps, _MAX_DIAGNOSTIC_POINTS)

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

        # Epoch & central body (threaded to Rust PropagationRequest)
        if scenario.epoch is not None:
            req["epoch_et"] = scenario.epoch.value
        if scenario.central_body:
            req["central_body"] = scenario.central_body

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
            # N-body model data (third bodies only).
            req["nbody_central_mu"] = shared_nbody["central_mu"]
            req["nbody_mus"] = shared_nbody["third_body_mus"]
            req["nbody_positions_flat"] = shared_nbody["third_body_positions_flat"]
            req["nbody_sample_times"] = shared_nbody["sample_times_rel"]
            req["nbody_n_bodies"] = shared_nbody["n_third_bodies"]
            # Provider bundle uses the full body list (including central
            # body) so that Sun/central-body position providers can be
            # extracted by index from the complete ephemeris array.
            req["nbody_provider_positions_flat"] = shared_nbody["all_positions_flat"]
            req["nbody_provider_n_bodies"] = shared_nbody["all_n_bodies"]
            if shared_nbody.get("all_sun_idx") is not None:
                req["sun_body_index"] = shared_nbody["all_sun_idx"]
            if shared_nbody.get("all_central_idx") is not None:
                req["central_body_index"] = shared_nbody["all_central_idx"]

        elif isinstance(dynamics, CR3BPDynamics):
            mu = dynamics.mu if dynamics.mu is not None else _native.cr3bp_mu_for_system(dynamics.system)
            req["model_id"] = "cr3bp"
            req["params"] = {"mu": mu}

        else:
            raise ValidationError(f"Unsupported dynamics type: {type(dynamics).__name__}")

        return req

    # -- Typed request building ------------------------------------------------

    def _build_typed_request(
        self,
        scenario: Scenario,
        spacecraft: Spacecraft,
        time_span: tuple[float, float],
        num_points: int,
        burns: Optional[list[BaseBurnSpec]],
        diagnostics_override: Optional[AccelerationDiagnosticsConfig],
        shared_nbody: Optional[dict[str, Any]],
    ) -> PyPropagationRequest:
        """Build a typed PyPropagationRequest for propagate_batch_typed."""
        dynamics = scenario.dynamics
        if dynamics is None:
            raise ValidationError("Scenario has no dynamics set.")
        if spacecraft.state is None:
            raise ValidationError(f"Spacecraft '{spacecraft.name}' has no state. Call set_state() first.")

        y0 = self._resolve_initial_state(scenario, spacecraft)
        t_eval = np.linspace(time_span[0], time_span[1], num_points).tolist()

        # Integrator
        diag_cfg = diagnostics_override or self._diagnostics
        max_steps = self._config.max_steps
        if diag_cfg and diag_cfg.enabled:
            max_steps = min(max_steps, _MAX_DIAGNOSTIC_POINTS)
        integrator = NativeIntegrator(
            method=self._config.method.value,
            rtol=self._config.rtol,
            atol=self._config.atol,
            max_step=self._config.max_step,
            min_step=self._config.min_step,
            max_steps=max_steps,
            order=self._config.order,
        )

        # Diagnostics
        if diag_cfg and diag_cfg.enabled:
            native_diag = NativeDiagnosticsConfig(enabled=True, max_points=diag_cfg.max_points)
        else:
            native_diag = NativeDiagnosticsConfig(enabled=False)

        # Perturbations (already returns typed native objects)
        perturbations = self._build_perturbations(scenario, spacecraft)

        # Burns
        typed_burns: list[NativeImpulsiveBurn] = []
        if burns:
            is_nbody = isinstance(dynamics, NBodyDynamics)
            body_names = dynamics.bodies if is_nbody else None
            epoch_et = dynamics.epoch.value if is_nbody else None
            for b in burns:
                typed_burn = self._build_typed_burn(b, body_names, is_nbody, epoch_et)
                typed_burns.append(typed_burn)

        # Model
        if isinstance(dynamics, TwoBodyDynamics):
            model = TwoBodyModel(mu=dynamics.mu)
        elif isinstance(dynamics, NBodyDynamics):
            if shared_nbody is None:
                raise ValidationError("N-body shared data not built")
            model = NBodyModel(
                central_mu=shared_nbody["central_mu"],
                third_body_mus=list(shared_nbody["third_body_mus"]),
                third_body_positions_flat=list(shared_nbody["third_body_positions_flat"]),
                sample_times=list(shared_nbody["sample_times_rel"]),
                n_third_bodies=shared_nbody["n_third_bodies"],
                all_positions_flat=list(shared_nbody["all_positions_flat"]) if shared_nbody.get("all_positions_flat") is not None else None,
                all_n_bodies=shared_nbody.get("all_n_bodies"),
                sun_body_index=shared_nbody.get("all_sun_idx"),
                central_body_index=shared_nbody.get("all_central_idx"),
            )
        elif isinstance(dynamics, CR3BPDynamics):
            mu = dynamics.mu if dynamics.mu is not None else _native.cr3bp_mu_for_system(dynamics.system)
            model = Cr3bpModel(mu=mu)
        else:
            raise ValidationError(f"Unsupported dynamics type: {type(dynamics).__name__}")

        # Epoch and central body
        epoch_et = scenario.epoch.value if scenario.epoch is not None else None
        central_body = scenario.central_body or None
        central_body_spice_id = None
        if isinstance(dynamics, TwoBodyDynamics) and central_body and scenario.epoch:
            ephemeris = EphemerisService.get()
            entry = ephemeris.resolve_body(central_body)
            central_body_spice_id = str(entry.spice_id)

        return PyPropagationRequest(
            model=model,
            y0=y0.tolist() if hasattr(y0, "tolist") else list(y0),
            t_eval=t_eval,
            integrator=integrator,
            perturbations=perturbations if perturbations else None,
            burns=typed_burns if typed_burns else None,
            diagnostics=native_diag,
            epoch_et=epoch_et,
            central_body=central_body,
            central_body_spice_id=central_body_spice_id,
        )

    @staticmethod
    def _build_typed_burn(
        burn: BaseBurnSpec,
        body_names: Optional[list[str]],
        is_nbody: bool,
        epoch_et: Optional[float],
    ) -> NativeImpulsiveBurn:
        """Convert a Python BaseBurnSpec to a typed NativeImpulsiveBurn."""
        dv = burn.delta_v.to_list() if hasattr(burn, "delta_v") else [0.0, 0.0, 0.0]
        frame_ref = burn.delta_v.frame if hasattr(burn, "delta_v") else None

        # Map Python frame enum to native BurnFrame
        if frame_ref in INERTIAL_FRAMES:
            native_frame = NativeBurnFrame.Inertial
        elif frame_ref == ReferenceFrame.LVLH:
            native_frame = NativeBurnFrame.LVLH
        elif frame_ref == ReferenceFrame.VNB:
            native_frame = NativeBurnFrame.VNB
        else:
            native_frame = NativeBurnFrame.Inertial

        frame_origin: Optional[list[float]] = None
        frame_body: Optional[str] = burn.frame_origin_body

        # N-body inertial burns: rotate dv from J2000 to ECLIPJ2000
        if is_nbody and native_frame == NativeBurnFrame.Inertial:
            rotated = _native.spice_rotate_state(
                [0.0, 0.0, 0.0, dv[0], dv[1], dv[2]],
                "J2000", "ECLIPJ2000", 0.0,
            )
            dv = [rotated[3], rotated[4], rotated[5]]

        # Event-triggered burn
        if burn.trigger is not None:
            trig = burn.trigger

            # Resolve body index
            body_index = None
            if trig.body and body_names:
                body_name = trig.body.strip().lower()
                body_index = next(
                    (i for i, b in enumerate(body_names) if b.strip().lower() == body_name),
                    None,
                )
            elif trig.condition.requires_body and body_names:
                body_index = next(
                    (i for i, b in enumerate(body_names) if b.strip().lower() != "sun"),
                    0,
                )

            # SOI radius for soi_entry/soi_exit
            soi_radius_km = None
            if trig.condition in (EventCondition.SOI_ENTRY, EventCondition.SOI_EXIT):
                if body_index is not None and body_names:
                    soi = resolve_soi_km(body_names[body_index])
                    if soi > 0:
                        soi_radius_km = soi

            window = [float(x) for x in trig.window] if trig.window is not None else None

            native_trigger = NativeEventTrigger(
                condition=trig.condition.value,
                occurrence=trig.occurrence,
                offset=trig.offset,
                threshold=trig.threshold,
                direction=trig.direction.value,
                window=window,
                body_index=body_index,
                soi_radius_km=soi_radius_km,
            )

            # VNB burns in N-body: resolve frame_origin from body state
            if is_nbody and native_frame == NativeBurnFrame.VNB and frame_body:
                # Cannot resolve epoch for event-triggered burns at build time;
                # frame_body will be used by Rust at burn time.
                pass

            return NativeImpulsiveBurn.on_event(
                trigger=native_trigger,
                dv=dv,
                frame=native_frame,
                frame_origin=frame_origin,
                frame_body=frame_body,
            )

        # Epoch-triggered burn
        if burn.epoch_with_frame is not None:
            burn_epoch = burn.epoch_with_frame.epoch.value
        else:
            burn_epoch = 0.0

        # VNB burns in N-body with frame_origin_body: resolve body state
        if is_nbody and native_frame == NativeBurnFrame.VNB and frame_body and epoch_et is not None:
            try:
                body_state = EphemerisService.get().get_body_state(
                    frame_body, epoch_et + burn_epoch,
                )
                frame_origin = list(body_state[:6])
            except Exception:
                pass

        return NativeImpulsiveBurn.at_epoch(
            epoch=burn_epoch,
            dv=dv,
            frame=native_frame,
            frame_origin=frame_origin,
            frame_body=frame_body,
        )

    def _build_shared_nbody(
        self,
        scenario: Scenario,
        time_span: tuple[float, float],
    ) -> dict[str, Any]:
        """Pre-compute n-body ephemeris tables shared across all spacecraft.

        Uses the indirect (relative) formulation: the central body provides
        the Keplerian term, and all other bodies contribute third-body
        perturbation accelerations.  SPICE is queried with the central body
        as observer so that all positions are central-body-relative.
        """
        dynamics: NBodyDynamics = scenario.dynamics  # type: ignore[assignment]
        ephemeris = EphemerisService.get()
        epoch = dynamics.epoch.value
        central = scenario.central_body
        if not central:
            raise ValidationError("N-body dynamics requires a central body")

        sample_times = ephemeris.compute_sample_times(
            epoch + time_span[0], epoch + time_span[1],
        )

        # All selected bodies (the central body's gravity is handled by
        # central_mu, so it is excluded from the third-body arrays).
        body_names = list(dynamics.bodies)
        body_names_lower = [b.strip().lower() for b in body_names]

        # Query SPICE with the central body as observer — positions are
        # now relative to the central body instead of the Sun.
        tables = ephemeris.build_ephemeris_tables(
            body_names, sample_times, observer=central,
        )

        # Separate the central body from the third bodies.
        central_lower = central.strip().lower()
        central_table_idx = next(
            (i for i, b in enumerate(body_names_lower) if b == central_lower),
            None,
        )
        central_mu = (
            tables[central_table_idx]["mu"]
            if central_table_idx is not None
            else ephemeris.resolve_body(central).mu
        )

        # Third-body mus and positions (exclude central body).
        third_body_mus = []
        third_body_positions = []
        for i, table in enumerate(tables):
            if i == central_table_idx:
                continue
            third_body_mus.append(table["mu"])
            third_body_positions.extend(table["positions"])

        sample_times_rel = np.asarray(
            [s - epoch for s in sample_times], dtype=np.float64,
        )

        return {
            "central_mu": float(central_mu),
            "third_body_mus": np.asarray(third_body_mus, dtype=np.float64),
            "third_body_positions_flat": np.asarray(
                third_body_positions, dtype=np.float64,
            ),
            "sample_times_rel": sample_times_rel,
            "n_third_bodies": len(third_body_mus),
            # Keep full provider bundle for N-body perturbation providers.
            "all_positions_flat": np.asarray(
                [p for t in tables for p in t["positions"]], dtype=np.float64,
            ),
            "all_n_bodies": len(tables),
            "all_sun_idx": next(
                (i for i, b in enumerate(body_names_lower) if b == "sun"),
                None,
            ),
            "all_central_idx": central_table_idx,
        }

    # -- Postprocessing (common for single and batch) ------------------------

    def _postprocess(
        self,
        native_result: Any,
        scenario: Scenario,
        num_points: int,
    ) -> PropagationResult:
        """Convert a native PropagationResult into a Python PropagationResult.

        Delegates frame conversion (CR3BP dimensionalisation, SPICE frame
        rotation, heliocentric origin shift) to the Rust TrajectoryTransform
        via ``trajectory.to_frame()``.
        """
        dynamics = scenario.dynamics

        # Get native Trajectory object (populated by Rust propagation service).
        # The custom ODE path (integrate_jit) does not produce a trajectory;
        # fall back to the legacy times/states path in that case.
        traj = native_result.trajectory

        if traj is None:
            # Fallback for integrate_jit / custom dynamics: no native Trajectory.
            return self._postprocess_legacy(native_result, scenario, num_points)

        # epoch_et and central_body are now threaded through the request dict
        # and set on the PropagationRequest, so they flow into the Trajectory
        # automatically.  CR3BP still needs the system bodies set explicitly
        # because the secondary body name is not in the request dict.
        if isinstance(dynamics, CR3BPDynamics):
            system_info = _native.cr3bp_system_info(dynamics.system)
            traj = traj.with_cr3bp_bodies(system_info.primary, system_info.secondary)

        # Resample if maneuver path produced adaptive output
        resolved_epochs = None
        raw_epochs = native_result.resolved_maneuver_epochs
        if hasattr(raw_epochs, "tolist"):
            raw_epochs = raw_epochs.tolist()
        if raw_epochs and len(raw_epochs) > 0:
            resolved_epochs = [float(e) for e in raw_epochs]

        if resolved_epochs and traj.n_points != num_points:
            traj = traj.resample(num_points)

        # Do frame conversion in Rust
        if isinstance(dynamics, CR3BPDynamics):
            system_info = _native.cr3bp_system_info(dynamics.system)
            if scenario.epoch is not None:
                traj = traj.to_frame(
                    "eclipj2000_heliocentric",
                    l_star=system_info.distance_scale_km,
                    t_star=system_info.time_scale_s,
                )
            else:
                traj = traj.to_frame(
                    "eclipj2000",
                    l_star=system_info.distance_scale_km,
                    t_star=system_info.time_scale_s,
                )
        elif scenario.central_body and scenario.central_body != "sun" and scenario.epoch:
            traj = traj.to_frame("eclipj2000_heliocentric")
        # If central body is sun or no epoch, no conversion needed

        # Rotate diagnostics in Rust BEFORE parsing to Python model
        raw_diag = native_result.accel_diagnostics
        if raw_diag is not None and not isinstance(dynamics, CR3BPDynamics):
            if isinstance(dynamics, NBodyDynamics):
                pass  # already in ECLIPJ2000 — no rotation needed
            else:
                input_frame = scenario.frame.value if scenario.frame else "J2000"
                if input_frame != "ECLIPJ2000":
                    epoch = scenario.epoch.value if scenario.epoch else 0.0
                    raw_diag = raw_diag.to_frame(input_frame, "ECLIPJ2000", epoch)

        accel_diag = self._parse_acceleration_diagnostics(raw_diag)
        if accel_diag is not None and not isinstance(dynamics, CR3BPDynamics):
            accel_diag = accel_diag.model_copy(update={"frame": ReferenceFrame.ECLIPJ2000})

        # Pass the native Trajectory directly — no unwrapping
        return PropagationResult(
            trajectory=traj,
            acceleration_diagnostics=accel_diag,
            resolved_maneuver_epochs=resolved_epochs,
        )

    def _postprocess_legacy(
        self,
        native_result: Any,
        scenario: Scenario,
        num_points: int,
    ) -> PropagationResult:
        """Fallback postprocessing for paths that don't produce a native Trajectory.

        Used by the custom ODE (integrate_jit) path, which returns raw
        times/states arrays instead of a Trajectory object.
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

        # Rotate diagnostics in Rust BEFORE parsing to Python model
        raw_diag = native_result.accel_diagnostics
        if raw_diag is not None and not isinstance(dynamics, CR3BPDynamics):
            if isinstance(dynamics, NBodyDynamics):
                pass  # already in ECLIPJ2000 — no rotation needed
            else:
                input_frame = scenario.frame.value if scenario.frame else "J2000"
                if input_frame != "ECLIPJ2000":
                    epoch = scenario.epoch.value if scenario.epoch else 0.0
                    raw_diag = raw_diag.to_frame(input_frame, "ECLIPJ2000", epoch)

        accel_diag = self._parse_acceleration_diagnostics(raw_diag)
        if accel_diag is not None and not isinstance(dynamics, CR3BPDynamics):
            accel_diag = accel_diag.model_copy(update={"frame": ReferenceFrame.ECLIPJ2000})

        # Custom dynamics: rotate to ECLIPJ2000 and offset to heliocentric
        if isinstance(dynamics, (TwoBodyDynamics, CustomDynamics)):
            cb = scenario.central_body
            if cb and cb != "sun" and scenario.epoch:
                input_frame = scenario.frame.value if scenario.frame else "ECLIPJ2000"
                states = self._offset_to_heliocentric(
                    states, times, scenario.epoch.value, cb, input_frame,
                )

        # Construct a native Trajectory from the raw arrays
        times_arr = np.asarray(times, dtype=np.float64)
        states_arr = np.asarray(states, dtype=np.float64)
        if states_arr.ndim == 1:
            states_arr = states_arr.reshape(-1, 6)

        trajectory = _native.Trajectory(
            times_arr,
            states_arr,
            epoch_et=scenario.epoch.value if scenario.epoch else None,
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
            max_steps = min(max_steps, _MAX_DIAGNOSTIC_POINTS)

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

        For N-body dynamics the state is central-body-relative ECLIPJ2000.
        Only a frame rotation (J2000 → ECLIPJ2000) is applied; no
        heliocentric offset is needed.  CR3BP states are used as-is.
        """
        y0 = np.array(spacecraft.state.state_vector, dtype=np.float64)
        dynamics = scenario.dynamics

        # CR3BP uses nondimensional coordinates — no offset
        if isinstance(dynamics, CR3BPDynamics):
            return y0

        # N-body: rotate J2000→ECLIPJ2000.  The state stays central-body-
        # relative (no heliocentric offset) because the indirect formulation
        # propagates in the central body's frame.
        if isinstance(dynamics, NBodyDynamics):
            epoch = dynamics.epoch.value
            if scenario.frame == ReferenceFrame.J2000:
                ecl = _native.spice_rotate_state(y0.tolist(), "J2000", "ECLIPJ2000", epoch)
                y0 = np.array(ecl, dtype=np.float64)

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
                perturbations.append(AtmosphericDrag.from_pole(
                    cd=sat.cd,
                    area_m2=sat.area_m2,
                    mass_kg=sat.mass_kg,
                    body_radius_km=body.radius_km,
                    pole_ra_deg=body.pole_ra,
                    pole_dec_deg=body.pole_dec,
                    rotation_rate=body.rotation_rate,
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
        """Convert a burn spec into the dict format expected by the native backend.

        .. deprecated::
            Use :meth:`_build_typed_burn` instead, which constructs typed
            ``NativeImpulsiveBurn`` objects directly.
        """
        import warnings
        warnings.warn(
            "_serialize_burn is deprecated; use _build_typed_burn instead",
            DeprecationWarning,
            stacklevel=2,
        )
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

        arr = np.array(values_flat, dtype=np.float64).reshape(n_samples, n_terms, 3)
        values_by_term: dict[str, list[list[float]]] = {
            term_ids[j]: arr[:, j, :].tolist() for j in range(n_terms)
        }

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

        # Rotate via native constant-SPICE-rotation (single pxform call)
        epoch = scenario.epoch.value if scenario.epoch else 0.0
        n_terms = len(diag.term_ids)
        n_samples = len(diag.sample_times)

        # Convert values_by_term (term-major) to flat (sample-major)
        arr = np.stack(
            [np.asarray(diag.values_by_term[tid], dtype=np.float64) for tid in diag.term_ids],
            axis=1,
        )  # (n_samples, n_terms, 3)
        values_flat = arr.ravel().tolist()

        raw_dict = {
            "sample_times": diag.sample_times,
            "term_ids": diag.term_ids,
            "values_flat": values_flat,
        }
        result = _native.reframe_accel_spice_constant(raw_dict, input_frame, "ECLIPJ2000", epoch)

        # Unpack flat result back to values_by_term
        result_flat = list(list(result.values_flat))
        result_arr = np.array(result_flat, dtype=np.float64).reshape(n_samples, n_terms, 3)
        rotated_values: dict[str, list[list[float]]] = {
            diag.term_ids[j]: result_arr[:, j, :].tolist() for j in range(n_terms)
        }

        return diag.model_copy(update={
            "frame": ReferenceFrame.ECLIPJ2000,
            "values_by_term": rotated_values,
        })

    # -- Introspection -------------------------------------------------------

    def __repr__(self) -> str:
        return f"Propagator(method={self._config.method.value})"
