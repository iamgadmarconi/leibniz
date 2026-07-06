"""Closed-loop ADCS component spec builder.

The unified :class:`leibniz.api.Simulation` facade owns execution. This
module only builds the frozen ADCS component JSON spec
(``native/config/src/dto/adcs.rs`` -- single source of truth) consumed by
``Simulation.add_component(..., "adcs", spec)`` or a component list passed to
``run_simulation()``.

FROZEN conventions: scalar-first Hamilton quaternion ``[qw, qx, qy, qz]``,
body-to-inertial; translational km, km/s; rotational SI units.
"""

from __future__ import annotations

import copy
from typing import Sequence

from .._time import tick_count_from_span
from .hardware import AttitudeSubsystem, _quat, _vec3


class AdcsComponentSpec:
    """Closed-loop AOCS component spec builder.

    Fluent builder over the frozen ADCS component JSON schema: every
    setter fills one block of the spec and returns ``self``. Call
    :meth:`to_spec_dict` for the raw spec dict consumed by
    :class:`leibniz.api.Simulation`; execution happens only through
    ``Simulation.run()`` / ``run_simulation()``.

    Usage::

        sim = (
            AdcsComponentSpec()
            .spacecraft(mass_kg=500.0, area_m2=10.0, cd=2.2, cr=1.2,
                        attitude=attitude)
            .initial_state(q0_bi=[1, 0, 0, 0], omega0_b_rad_s=[0.01, -0.005, 0.02])
            .truth_attitude_only(mu_km3_s2=398600.4418,
                                 r0_km=[7000, 0, 0], v0_km_s=[0, 7.546053, 0])
            .torques([{"type": "gravity_gradient", "mu_km3_s2": 398600.4418}])
            .fsw(control_dt_s=1.0, estimator=PerfectNav(),
                 guidance=[TimelineEntry(0.0, LvlhHold())], controller=pd)
            .run_options(tick_count=600, seed=42)
        )
        simulation.add_component("sat-1", "adcs", sim)
        result = simulation.run(time_span=(0.0, 600.0))
    """

    def __init__(self) -> None:
        self._spacecraft: dict | None = None
        self._initial_state: dict | None = None
        self._truth: dict | None = None
        self._torques: list[dict] = []
        self._truth_magnetic_field: dict | None = None
        self._environment: dict = {}
        self._fsw: dict | None = None
        self._run: dict | None = None

    # ── Builder setters ───────────────────────────────────────────────────

    def spacecraft(
        self,
        mass_kg: float,
        area_m2: float,
        cd: float,
        cr: float,
        attitude: AttitudeSubsystem,
    ) -> AdcsComponentSpec:
        """Set the spacecraft block; the ADCS component spec requires the
        attitude subsystem."""
        self._spacecraft = {
            "mass_kg": float(mass_kg),
            "area_m2": float(area_m2),
            "cd": float(cd),
            "cr": float(cr),
            "attitude": attitude.to_dict(),
        }
        return self

    def initial_state(
        self,
        q0_bi: Sequence[float],
        omega0_b_rad_s: Sequence[float],
        wheel_momenta0_nms: Sequence[float] | None = None,
    ) -> AdcsComponentSpec:
        """Set the initial truth attitude state (scalar-first Hamilton
        quaternion; rad/s; wheel momenta N*m*s default to zeros)."""
        state: dict = {
            "q0_bi": _quat(q0_bi),
            "omega0_b_rad_s": _vec3(omega0_b_rad_s),
        }
        if wheel_momenta0_nms is not None:
            state["wheel_momenta0_nms"] = [float(h) for h in wheel_momenta0_nms]
        self._initial_state = state
        return self

    def truth_attitude_only(
        self,
        mu_km3_s2: float,
        r0_km: Sequence[float],
        v0_km_s: Sequence[float],
    ) -> AdcsComponentSpec:
        """Attitude-only truth: position/velocity sampled from an analytic
        Kepler reference orbit (mu km^3/s^2, r km, v km/s)."""
        self._truth = {
            "type": "attitude_only",
            "reference_orbit": {
                "type": "kepler",
                "mu_km3_s2": float(mu_km3_s2),
                "r0_km": _vec3(r0_km),
                "v0_km_s": _vec3(v0_km_s),
            },
        }
        return self

    def truth_coupled(
        self,
        mu_km3_s2: float,
        r0_km: Sequence[float],
        v0_km_s: Sequence[float],
        carry_mass: bool = False,
    ) -> AdcsComponentSpec:
        """Coupled orbit+attitude truth: a two-body translational base
        wrapped by the rigid-body decorator. ``carry_mass`` adds a live
        mass state seeded from ``spacecraft.mass_kg`` (required for a
        coupled RCS suite)."""
        self._truth = {
            "type": "coupled",
            "mu_km3_s2": float(mu_km3_s2),
            "r0_km": _vec3(r0_km),
            "v0_km_s": _vec3(v0_km_s),
            "carry_mass": bool(carry_mass),
        }
        return self

    def torques(self, torques: list[dict]) -> AdcsComponentSpec:
        """Set the environmental disturbance torque configurations (raw
        frozen-schema dicts, e.g.
        ``{"type": "gravity_gradient", "mu_km3_s2": 398600.4418}``)."""
        self._torques = [dict(torque) for torque in torques]
        return self

    def truth_magnetic_field(
        self,
        epoch_decimal_year: float,
        gmst0_rad: float,
        *,
        model: str = "dipole",
        n_max: int = 13,
    ) -> AdcsComponentSpec:
        """Set the TRUTH-side magnetic field the magnetorquers physically
        actuate against; required exactly when magnetorquers are declared.

        ``model`` selects the field model: ``"dipole"`` (default; the
        tilted-dipole IGRF-14 epoch-2025 field, sanctioned epoch window
        [2020, 2035]) or ``"igrf"`` (the full IGRF-14 spherical-harmonic
        field, sanctioned epoch window [1900, 2030]). ``n_max`` is the
        IGRF truncation degree, 1..=13 (ignored for ``"dipole"``). Fields
        are tesla on J2000 inertial axes; ``gmst0_rad`` anchors Greenwich
        mean sidereal time at ``t = 0``."""
        if model == "dipole":
            self._truth_magnetic_field = {
                "type": "dipole",
                "epoch_decimal_year": float(epoch_decimal_year),
                "gmst0_rad": float(gmst0_rad),
            }
        elif model == "igrf":
            self._truth_magnetic_field = {
                "type": "igrf",
                "epoch_decimal_year": float(epoch_decimal_year),
                "gmst0_rad": float(gmst0_rad),
                "n_max": int(n_max),
            }
        else:
            raise ValueError(
                "truth_magnetic_field: unknown model "
                f"{model!r} (supported models: 'dipole', 'igrf')"
            )
        return self

    def environment(
        self,
        sun: dict | None = None,
        magnetic_field: dict | None = None,
        eclipse: dict | None = None,
    ) -> AdcsComponentSpec:
        """Set the FSW-side AOCS environment (what the flight software
        believes): ``sun`` is ``{"direction_i", "distance_km"}``,
        ``magnetic_field`` a raw field dict passed through untouched —
        either the tilted-dipole shape
        ``{"type": "dipole", "epoch_decimal_year", "gmst0_rad"}`` or the
        full IGRF-14 shape
        ``{"type": "igrf", "epoch_decimal_year", "gmst0_rad", "n_max"}``
        (see :meth:`truth_magnetic_field` for the parameter semantics),
        ``eclipse`` is
        ``{"model", "occulting_body_radius_km", "sun_radius_km"}``."""
        env: dict = {}
        if sun is not None:
            env["sun"] = dict(sun)
        if magnetic_field is not None:
            env["magnetic_field"] = dict(magnetic_field)
        if eclipse is not None:
            env["eclipse"] = dict(eclipse)
        self._environment = env
        return self

    def fsw(
        self,
        control_dt_s: float,
        estimator,
        guidance: list,
        controller,
        slew=None,
        allocator=None,
        cmg_steering=None,
        momentum_manager=None,
    ) -> AdcsComponentSpec:
        """Set the flight-software block. ``estimator``, ``controller``,
        ``slew``, ``allocator``, ``cmg_steering`` and ``momentum_manager``
        are the ``fsw`` dataclasses; ``guidance`` is a chronological list
        of ``TimelineEntry``."""
        fsw: dict = {
            "control_dt_s": float(control_dt_s),
            "estimator": estimator.to_dict(),
            "guidance": [entry.to_dict() for entry in guidance],
            "controller": controller.to_dict(),
        }
        if slew is not None:
            fsw["slew"] = slew.to_dict()
        if allocator is not None:
            fsw["allocator"] = allocator.to_dict()
        if cmg_steering is not None:
            fsw["cmg_steering"] = cmg_steering.to_dict()
        if momentum_manager is not None:
            fsw["momentum_manager"] = momentum_manager.to_dict()
        self._fsw = fsw
        return self

    def run_options(
        self,
        tick_count: int,
        seed: int,
        t_start_s: float = 0.0,
        integrator: dict | None = None,
    ) -> AdcsComponentSpec:
        """Set the run controls. ``integrator`` is an optional raw
        integrator-config dict (method/rtol/atol/...); the default is the
        plan-frozen DOP853 configuration."""
        run: dict = {
            "t_start_s": float(t_start_s),
            "tick_count": int(tick_count),
            "seed": int(seed),
        }
        if integrator is not None:
            run["integrator"] = dict(integrator)
        self._run = run
        return self

    # ── Spec assembly ────────────────────────────────────────────────────

    def to_spec_dict(
        self,
        *,
        time_span: tuple[float, float] | None = None,
        tick_count: int | None = None,
        t_start_s: float | None = None,
        seed: int | None = None,
        integrator: dict | None = None,
    ) -> dict:
        """Assemble the frozen ADCS component spec dict consumed by
        ``Simulation.run()`` / ``run_simulation()``."""
        run = self._runtime_run_block(
            time_span=time_span,
            tick_count=tick_count,
            t_start_s=t_start_s,
            seed=seed,
            integrator=integrator,
        )
        missing = [
            name
            for name, value in (
                ("spacecraft", self._spacecraft),
                ("initial_state", self._initial_state),
                ("truth", self._truth),
                ("fsw", self._fsw),
                ("run", run),
            )
            if value is None
        ]
        if missing:
            raise ValueError(
                "AdcsComponentSpec is missing required blocks: " + ", ".join(missing)
            )
        spec: dict = {
            "spacecraft": self._spacecraft,
            "initial_state": self._initial_state,
            "truth": self._truth,
            "torques": self._torques,
            "environment": self._environment,
            "fsw": self._fsw,
            "run": run,
        }
        if self._truth_magnetic_field is not None:
            spec["truth_magnetic_field"] = self._truth_magnetic_field
        return copy.deepcopy(spec)

    def to_component_spec_dict(
        self,
        *,
        time_span: tuple[float, float] | None = None,
        tick_count: int | None = None,
        t_start_s: float | None = None,
        seed: int | None = None,
        integrator: dict | None = None,
    ) -> dict:
        """Assemble the embedded ADCS component spec consumed by
        ``Simulation.add_component(..., "adcs", spec)``.

        The parent simulation spacecraft owns hardware and initial state, and
        the parent simulation clock owns start time. This projection therefore
        omits ``spacecraft``/``initial_state`` and removes ``t_start_s`` from
        the component run block.
        """
        spec = self.to_spec_dict(
            time_span=time_span,
            tick_count=tick_count,
            t_start_s=t_start_s,
            seed=seed,
            integrator=integrator,
        )
        truth = copy.deepcopy(spec["truth"])
        if truth.get("type") == "coupled":
            truth = {
                "type": "coupled",
                "mu_km3_s2": truth["mu_km3_s2"],
            }
        run = copy.deepcopy(spec["run"])
        run.pop("t_start_s", None)
        component_spec: dict = {
            "truth": truth,
            "torques": spec["torques"],
            "environment": spec["environment"],
            "fsw": spec["fsw"],
            "run": run,
        }
        if "truth_magnetic_field" in spec:
            component_spec["truth_magnetic_field"] = spec["truth_magnetic_field"]
        return copy.deepcopy(component_spec)

    def _runtime_run_block(
        self,
        *,
        time_span: tuple[float, float] | None,
        tick_count: int | None,
        t_start_s: float | None,
        seed: int | None,
        integrator: dict | None,
    ) -> dict | None:
        run = copy.deepcopy(self._run)
        if time_span is None and tick_count is None:
            return run
        if self._fsw is None:
            return None
        control_dt_s = float(self._fsw["control_dt_s"])
        if time_span is not None:
            if len(time_span) != 2:
                raise ValueError("ADCS time_span must be a two-item tuple")
            start_s = float(time_span[0])
            end_s = float(time_span[1])
            derived_ticks = tick_count_from_span(
                start_s=start_s,
                end_s=end_s,
                control_dt_s=control_dt_s,
                label="ADCS",
            )
            if tick_count is not None and int(tick_count) != derived_ticks:
                raise ValueError(
                    "ADCS tick_count does not match time_span and control_dt_s"
                )
            tick_count = derived_ticks
            if t_start_s is None:
                t_start_s = start_s
        if tick_count is None:
            return run

        if run is None:
            run = {}
        run["t_start_s"] = float(0.0 if t_start_s is None else t_start_s)
        run["tick_count"] = int(tick_count)
        run["seed"] = int(run.get("seed", 0) if seed is None else seed)
        selected_integrator = run.get("integrator") if integrator is None else integrator
        if selected_integrator is not None:
            run["integrator"] = dict(selected_integrator)
        return run
