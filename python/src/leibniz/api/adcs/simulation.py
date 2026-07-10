"""Closed-loop ADCS component (FSW) spec builder.

The unified :class:`leibniz.api.Simulation` facade owns execution and truth.
This module only builds the frozen, FSW-only ADCS component JSON spec
(``native/config/src/dto/adcs.rs`` -- single source of truth) consumed by
``Simulation.add_component(..., "adcs", spec)`` or a component list passed to
``run_simulation()``.

K3 conventions: an ADCS component carries FLIGHT SOFTWARE ONLY. Everything
that was truth (spacecraft hardware, the initial rigid-body state, the coupled
two-body / attitude-only reference orbit, disturbance torques, and the
truth-side magnetic field) is now a LANE property:

* Attitude HARDWARE lives on the parent :class:`~leibniz.api.mission.spacecraft.Spacecraft`
  via ``Spacecraft(..., attitude=AttitudeSubsystem(...))``.
* The initial rigid-body TRUTH STATE lives on
  :meth:`~leibniz.api.mission.spacecraft.SpacecraftState.rigid_body`.
* The truth DYNAMICS (reference orbit / coupled two-body base, disturbance
  torques, truth magnetic field) live on
  ``Simulation.add_spacecraft(..., dynamics=...)``.

The frozen embedded ADCS component spec is therefore exactly
``{"environment", "fsw", "run"}``.

FROZEN conventions: scalar-first Hamilton quaternion ``[qw, qx, qy, qz]``,
body-to-inertial; translational km, km/s; rotational SI units.

Usage::

    from leibniz.api import Context, Scenario, Simulation, Spacecraft, SpacecraftState
    from leibniz.api.adcs import (
        AdcsComponentSpec, AttitudeSubsystem, InertialHold, MassProperties, Pd,
        PerfectNav, ReactionWheel, TimelineEntry,
    )

    attitude = AttitudeSubsystem(
        mass_properties=MassProperties(
            inertia_b_kg_m2=[[10, 0, 0], [0, 10, 0], [0, 0, 8]],
        ),
        reaction_wheels=[
            ReactionWheel("rw-x", [1, 0, 0], 0.2, 50.0, 0.05),
            ReactionWheel("rw-y", [0, 1, 0], 0.2, 50.0, 0.05),
            ReactionWheel("rw-z", [0, 0, 1], 0.2, 50.0, 0.05),
        ],
    )

    fsw = (
        AdcsComponentSpec()
        .fsw(control_dt_s=1.0, estimator=PerfectNav(),
             guidance=[TimelineEntry(0.0, InertialHold([1, 0, 0, 0]))],
             controller=Pd([0.02, 0.02, 0.016], [0.4, 0.4, 0.32]))
        .run_options(tick_count=600, seed=42)
    )

    scenario = Scenario(epoch=0.0).add_body("earth", central=True).set_two_body(body="earth")
    simulation = Simulation(scenario, ctx=Context())
    simulation.add_spacecraft(
        Spacecraft("sat-1", mass_kg=500.0, attitude=attitude),
        SpacecraftState.rigid_body(
            q_bi=[1, 0, 0, 0], omega_b_rad_s=[0.01, -0.005, 0.02],
            frame="J2000", epoch=0.0,
            position_km=[7000, 0, 0], velocity_km_s=[0, 7.546053, 0],
            wheel_momenta_nms=[0.0, 0.0, 0.0],
        ),
        components=[{"type": "adcs", "id": "body-loop", "spec": fsw}],
        dynamics={"type": "two_body", "mu_km3_s2": 398600.4418,
                  "torques": [{"type": "gravity_gradient", "mu_km3_s2": 398600.4418}]},
    )
    run = simulation.run(time_span=(0.0, 600.0))
"""

from __future__ import annotations

import copy
import math

from .._time import resolve_fsw_clock_inputs, validated_integer


class AdcsComponentSpec:
    """Closed-loop AOCS component (FSW) spec builder.

    Fluent builder over the frozen, FSW-only ADCS component JSON schema:
    every setter fills one block of the spec and returns ``self``. Call
    :meth:`to_spec_dict` for the raw spec dict; execution and truth happen
    only through :class:`leibniz.api.Simulation` (hardware on the parent
    :class:`~leibniz.api.mission.spacecraft.Spacecraft`, initial state on
    :meth:`~leibniz.api.mission.spacecraft.SpacecraftState.rigid_body`, truth
    dynamics on ``add_spacecraft(..., dynamics=...)``).

    See the module docstring for the end-to-end usage pattern.
    """

    def __init__(self) -> None:
        self._environment: dict = {}
        self._fsw: dict | None = None
        self._run: dict | None = None

    # ── Builder setters ───────────────────────────────────────────────────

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
        ``{"type": "igrf", "epoch_decimal_year", "gmst0_rad", "n_max"}``,
        ``eclipse`` is
        ``{"model", "occulting_body_radius_km", "sun_radius_km"}``.

        The TRUTH-side field the magnetorquers physically actuate against is
        a lane property; declare it on the lane dynamics block passed to
        ``Simulation.add_spacecraft(..., dynamics=...)``.
        """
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
    ) -> AdcsComponentSpec:
        """Set the run controls. The run block carries ``t_start_s``,
        ``tick_count`` and ``seed`` only.

        Truth integration is a lane property — configure the
        simulation-level propagation options (or ``/spec/simulate/integrator``
        for the assess payload); the FSW run block carries no integrator.
        """
        resolved_tick_count, _ = resolve_fsw_clock_inputs(
            time_span=None,
            tick_count=tick_count,
            control_dt_s=1.0,
            label="ADCS",
            required=True,
        )
        assert resolved_tick_count is not None
        t_start_s = float(t_start_s)
        if not math.isfinite(t_start_s):
            raise ValueError("ADCS t_start_s must be finite")
        run: dict = {
            "t_start_s": t_start_s,
            "tick_count": resolved_tick_count,
            "seed": validated_integer(
                seed,
                label="ADCS seed",
                minimum=0,
                maximum=(1 << 64) - 1,
            ),
        }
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
    ) -> dict:
        """Assemble the frozen FSW-only ADCS spec dict
        ``{"environment", "fsw", "run"}`` (the ``run`` block keeps
        ``t_start_s``).

        The ``run`` block carries exactly ``t_start_s``, ``tick_count`` and
        ``seed``. Truth integration is a lane property — configure the
        simulation-level propagation options (or ``/spec/simulate/integrator``
        for the assess payload); the FSW run block carries no integrator.
        """
        run = self._runtime_run_block(
            time_span=time_span,
            tick_count=tick_count,
            t_start_s=t_start_s,
            seed=seed,
        )
        missing = [
            name
            for name, value in (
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
            "environment": self._environment,
            "fsw": self._fsw,
            "run": run,
        }
        return copy.deepcopy(spec)

    def to_component_spec_dict(
        self,
        *,
        time_span: tuple[float, float] | None = None,
        tick_count: int | None = None,
        t_start_s: float | None = None,
        seed: int | None = None,
    ) -> dict:
        """Assemble the embedded ADCS component spec consumed by
        ``Simulation.add_component(..., "adcs", spec)``.

        Identical to :meth:`to_spec_dict` except the parent simulation clock
        owns start time, so ``t_start_s`` is removed from the run block.
        """
        spec = self.to_spec_dict(
            time_span=time_span,
            tick_count=tick_count,
            t_start_s=t_start_s,
            seed=seed,
        )
        run = copy.deepcopy(spec["run"])
        run.pop("t_start_s", None)
        component_spec: dict = {
            "environment": spec["environment"],
            "fsw": spec["fsw"],
            "run": run,
        }
        return copy.deepcopy(component_spec)

    def _runtime_run_block(
        self,
        *,
        time_span: tuple[float, float] | None,
        tick_count: int | None,
        t_start_s: float | None,
        seed: int | None,
    ) -> dict | None:
        """Resolve the effective run block (``t_start_s``/``tick_count``/
        ``seed`` only). Truth integration is a lane property — configure the
        simulation-level propagation options (or ``/spec/simulate/integrator``
        for the assess payload); this block never carries an integrator."""
        run = copy.deepcopy(self._run)
        if self._fsw is None:
            return run
        requested_tick_count = tick_count
        if requested_tick_count is None and time_span is None and run is not None:
            requested_tick_count = run.get("tick_count")
        tick_count, span_start_s = resolve_fsw_clock_inputs(
            time_span=time_span,
            tick_count=requested_tick_count,
            control_dt_s=float(self._fsw["control_dt_s"]),
            label="ADCS",
        )
        if span_start_s is not None and t_start_s is None:
            t_start_s = span_start_s
        if tick_count is None:
            return run

        if run is None:
            run = {}
        effective_start = float(
            run.get("t_start_s", 0.0) if t_start_s is None else t_start_s
        )
        if not math.isfinite(effective_start):
            raise ValueError("ADCS t_start_s must be finite")
        run["t_start_s"] = effective_start
        run["tick_count"] = tick_count
        run["seed"] = validated_integer(
            run.get("seed", 0) if seed is None else seed,
            label="ADCS seed",
            minimum=0,
            maximum=(1 << 64) - 1,
        )
        return run
