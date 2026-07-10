"""Closed-loop RPO component (FSW) spec facade.

Thin wrapper: builds the frozen, FSW-only RPO component JSON spec for
``Simulation.add_component(..., "rpo", spec)`` or a component list passed to
``run_simulation()``.

The frozen JSON schema home is ``native/config/src/dto/rpo.rs`` (the
SINGLE source of truth shared by the CLI, the Python bindings, and the
golden tests) — this module emits EXACTLY that schema and never grows a
parallel one; every dataclass ``to_dict()`` mirrors one DTO block
field-for-field.

K4 conventions: an RPO component carries FSW, guidance, and safety
configuration ONLY. Everything that was chaser truth is a LANE property:

* Attitude HARDWARE lives on the parent
  :class:`~leibniz.api.mission.spacecraft.Spacecraft` via
  ``Spacecraft(..., attitude=AttitudeSubsystem(...))``.
* The absolute coupled rigid-body TRUTH STATE (inertial position/velocity,
  attitude, rates, wheel momenta, optional live mass) lives on
  :meth:`~leibniz.api.mission.spacecraft.SpacecraftState.rigid_body`.
* The truth DYNAMICS (coupled two-body base, disturbance torques, truth-side
  magnetic field) live on ``Simulation.add_spacecraft(..., dynamics=...)``.
* The target is another object in the same simulation, referenced by
  ``target_object_id``.

Attitude guidance modes reuse the ``leibniz.api.adcs`` dataclasses
(``InertialHold``, ``LvlhHold``, ``SunPointing``, ...); the two M9
RPO-specific modes (:class:`TargetPointing`, :class:`PortAlignment`) live
here.

FROZEN conventions: scalar-first Hamilton quaternion ``[qw, qx, qy, qz]``,
body-to-inertial; translational km, km/s; rotational SI units; target LVLH
frame rows R/S/W, relative order ``[x, y, z, vx, vy, vz]``.
"""

from __future__ import annotations

import copy
from dataclasses import dataclass
from typing import Sequence

import numpy as np

from .._time import resolve_fsw_clock_inputs, validated_integer
from ..adcs.hardware import _quat, _vec3

# ── Target attitude profiles ─────────────────────────────────────────────────


@dataclass(frozen=True, slots=True)
class TargetLvlhHold:
    """Scripted target attitude: hold the target LVLH frame."""

    def to_dict(self) -> dict:
        return {"type": "lvlh_hold"}


@dataclass(frozen=True, slots=True)
class TargetInertialHold:
    """Scripted target attitude: hold a fixed inertial attitude."""

    q_bi: Sequence[float]
    """Held body-to-inertial quaternion, scalar-first Hamilton."""

    def to_dict(self) -> dict:
        return {"type": "inertial_hold", "q_bi": _quat(self.q_bi)}


@dataclass(frozen=True, slots=True)
class TargetSpin:
    """Scripted target attitude: constant-rate spin about a body axis."""

    q0_bi: Sequence[float]
    """Attitude at ``t0_s``, scalar-first Hamilton body-to-inertial."""
    axis_b: Sequence[float]
    """Spin axis in the body frame (unit)."""
    rate_rad_s: float
    """Spin rate, rad/s."""
    t0_s: float = 0.0
    """Reference time for ``q0_bi``, s."""

    def to_dict(self) -> dict:
        return {
            "type": "spin",
            "q0_bi": _quat(self.q0_bi),
            "axis_b": _vec3(self.axis_b),
            "rate_rad_s": float(self.rate_rad_s),
            "t0_s": float(self.t0_s),
        }


@dataclass(frozen=True, slots=True)
class DockingPort:
    """Docking port fixed to the target body frame."""

    name: str
    """Port name."""
    position_b_m: Sequence[float]
    """Port position in the body frame, meters (SI)."""
    boresight_b: Sequence[float]
    """Outward approach axis in the body frame (unit)."""
    reference_b: Sequence[float]
    """Roll-reference direction in the body frame (unit, orthogonal to
    the boresight)."""

    def to_dict(self) -> dict:
        return {
            "name": self.name,
            "position_b_m": _vec3(self.position_b_m),
            "boresight_b": _vec3(self.boresight_b),
            "reference_b": _vec3(self.reference_b),
        }


# ── Translational guidance ───────────────────────────────────────────────────


@dataclass(frozen=True, slots=True)
class Coast:
    """No translational actuation."""

    def to_dict(self) -> dict:
        return {"type": "coast"}


@dataclass(frozen=True, slots=True)
class HoldPoint:
    """Station-keep at a fixed LVLH hold point via periodic CW
    correction impulses."""

    position_lvlh_km: Sequence[float]
    """Hold position in target LVLH, km."""
    correction_period_s: float
    """Interval between station-keeping correction impulses, s."""

    def to_dict(self) -> dict:
        return {
            "type": "hold_point",
            "position_lvlh_km": _vec3(self.position_lvlh_km),
            "correction_period_s": float(self.correction_period_s),
        }


@dataclass(frozen=True, slots=True)
class TransferToHold:
    """CW two-impulse transfer to a hold point."""

    target_lvlh_km: Sequence[float]
    """Transfer destination in target LVLH, km."""
    transfer_time_s: float
    """Transfer time of flight, s."""
    midcourse_correction: bool = False
    """Re-target with a mid-course correction impulse."""

    def to_dict(self) -> dict:
        return {
            "type": "transfer_to_hold",
            "target_lvlh_km": _vec3(self.target_lvlh_km),
            "transfer_time_s": float(self.transfer_time_s),
            "midcourse_correction": bool(self.midcourse_correction),
        }


@dataclass(frozen=True, slots=True)
class GlideslopeImpulsive:
    """Hablani multi-impulse glideslope approach."""

    target_lvlh_km: Sequence[float]
    """Approach destination in target LVLH, km."""
    rho_dot_0_km_s: float
    """Initial range rate, km/s (negative closes)."""
    rho_dot_t_km_s: float
    """Arrival range rate, km/s (negative closes)."""
    impulse_count: int
    """Number of impulses along the glideslope (at least 2)."""

    def to_dict(self) -> dict:
        impulse_count = validated_integer(
            self.impulse_count,
            label="glideslope impulse_count",
            minimum=2,
        )
        return {
            "type": "glideslope_impulsive",
            "target_lvlh_km": _vec3(self.target_lvlh_km),
            "rho_dot_0_km_s": float(self.rho_dot_0_km_s),
            "rho_dot_t_km_s": float(self.rho_dot_t_km_s),
            "impulse_count": impulse_count,
        }


@dataclass(frozen=True, slots=True)
class GlideslopeContinuous:
    """Continuous (velocity-setpoint) glideslope approach."""

    target_lvlh_km: Sequence[float]
    """Approach destination in target LVLH, km."""
    rho_dot_0_km_s: float
    """Initial range rate, km/s (negative closes)."""
    rho_dot_t_km_s: float
    """Arrival range rate, km/s (negative closes)."""

    def to_dict(self) -> dict:
        return {
            "type": "glideslope_continuous",
            "target_lvlh_km": _vec3(self.target_lvlh_km),
            "rho_dot_0_km_s": float(self.rho_dot_0_km_s),
            "rho_dot_t_km_s": float(self.rho_dot_t_km_s),
        }


@dataclass(frozen=True, slots=True)
class ProfiledApproach:
    """Corridor approach along a piecewise closing-rate-vs-range profile."""

    target_lvlh_km: Sequence[float]
    """Approach destination in target LVLH, km."""
    knots: Sequence[Sequence[float]]
    """Profile knots ``(range_km, closing_rate_km_s)``, strictly
    decreasing in range."""

    def to_dict(self) -> dict:
        return {
            "type": "profiled_approach",
            "target_lvlh_km": _vec3(self.target_lvlh_km),
            "knots": [[float(r), float(rate)] for r, rate in self.knots],
        }


@dataclass(frozen=True, slots=True)
class FlyAround:
    """Football/safety-ellipse fly-around of the target."""

    amplitude_km: float
    """Along-track semi-axis of the 2x1 CW football ellipse, km."""

    def to_dict(self) -> dict:
        return {"type": "fly_around", "amplitude_km": float(self.amplitude_km)}


@dataclass(frozen=True, slots=True)
class Retreat:
    """Open-loop retreat along a fixed LVLH direction."""

    direction_lvlh: Sequence[float]
    """Retreat direction in target LVLH (unit)."""
    rate_km_s: float
    """Retreat rate, km/s (positive opens)."""

    def to_dict(self) -> dict:
        return {
            "type": "retreat",
            "direction_lvlh": _vec3(self.direction_lvlh),
            "rate_km_s": float(self.rate_km_s),
        }


# ── RPO attitude guidance modes (the adcs modes are reused as-is) ────────────


@dataclass(frozen=True, slots=True)
class TargetPointing:
    """Point ``boresight_b`` at the RPO target; ``secondary_b`` resolves
    roll (M9 RPO-specific attitude mode)."""

    boresight_b: Sequence[float]
    """Body-frame boresight direction."""
    secondary_b: Sequence[float]
    """Body-frame secondary (roll-resolving) direction."""

    def to_dict(self) -> dict:
        return {
            "type": "target_pointing",
            "boresight_b": _vec3(self.boresight_b),
            "secondary_b": _vec3(self.secondary_b),
        }


@dataclass(frozen=True, slots=True)
class PortAlignment:
    """Align the chaser boresight/reference pair with the target docking
    port (M9 RPO-specific attitude mode; requires ``target.port``)."""

    chaser_boresight_b: Sequence[float]
    """Chaser body-frame approach boresight."""
    chaser_reference_b: Sequence[float]
    """Chaser body-frame roll-reference direction."""

    def to_dict(self) -> dict:
        return {
            "type": "port_alignment",
            "chaser_boresight_b": _vec3(self.chaser_boresight_b),
            "chaser_reference_b": _vec3(self.chaser_reference_b),
        }


# ── Exit rules ───────────────────────────────────────────────────────────────


@dataclass(frozen=True, slots=True)
class RangeBelow:
    """Exit when the target range drops below ``range_km``."""

    range_km: float
    """Range threshold, km."""

    def to_dict(self) -> dict:
        return {"type": "range_below", "range_km": float(self.range_km)}


@dataclass(frozen=True, slots=True)
class RangeAbove:
    """Exit when the target range rises above ``range_km``."""

    range_km: float
    """Range threshold, km."""

    def to_dict(self) -> dict:
        return {"type": "range_above", "range_km": float(self.range_km)}


@dataclass(frozen=True, slots=True)
class ElapsedInPhase:
    """Exit after ``duration_s`` seconds inside the phase."""

    duration_s: float
    """In-phase dwell, seconds."""

    def to_dict(self) -> dict:
        return {"type": "elapsed_in_phase", "duration_s": float(self.duration_s)}


@dataclass(frozen=True, slots=True)
class HoldBox:
    """Exit after dwelling ``hold_s`` seconds continuously inside an LVLH
    box below a relative-speed ceiling."""

    center_lvlh_km: Sequence[float]
    """Box center in target LVLH, km."""
    half_extents_km: Sequence[float]
    """Box half extents in target LVLH, km (each positive)."""
    max_speed_km_s: float
    """Relative-speed ceiling inside the box, km/s."""
    hold_s: float
    """Required continuous dwell inside the box, seconds."""

    def to_dict(self) -> dict:
        return {
            "type": "hold_box",
            "center_lvlh_km": _vec3(self.center_lvlh_km),
            "half_extents_km": _vec3(self.half_extents_km),
            "max_speed_km_s": float(self.max_speed_km_s),
            "hold_s": float(self.hold_s),
        }


# ── Phases and abort policy ──────────────────────────────────────────────────


@dataclass(frozen=True, slots=True)
class Phase:
    """One declarative RPO phase."""

    name: str
    """Human-readable phase name (unique within the sequence)."""
    translational: object
    """Translational guidance dataclass active during the phase."""
    attitude: object
    """Attitude guidance mode active during the phase (an
    ``leibniz.api.adcs`` mode, :class:`TargetPointing`, or
    :class:`PortAlignment`)."""
    exit: Sequence[object] = ()
    """Exit rules; the phase exits when ANY rule is satisfied. Empty means
    the phase never exits on its own (timeout/abort ends the run)."""
    max_duration_s: float | None = None
    """Optional phase timeout, seconds: exceeding it without an exit rule
    firing routes through the abort policy."""

    def to_dict(self) -> dict:
        out: dict = {
            "name": self.name,
            "translational": self.translational.to_dict(),
            "attitude": self.attitude.to_dict(),
            "exit": [rule.to_dict() for rule in self.exit],
        }
        if self.max_duration_s is not None:
            out["max_duration_s"] = float(self.max_duration_s)
        return out


@dataclass(frozen=True, slots=True)
class AbortPolicy:
    """Run-level abort policy."""

    dv_budget_km_s: float | None = None
    """Hard cap on the total commanded delta-v, km/s; ``None`` disables
    the budget check."""
    abort_phase_index: int | None = None
    """Index of the phase entered on an abort trigger; ``None`` means
    abort triggers terminate the run instead."""

    def to_dict(self) -> dict:
        out: dict = {}
        if self.dv_budget_km_s is not None:
            out["dv_budget_km_s"] = float(self.dv_budget_km_s)
        if self.abort_phase_index is not None:
            out["abort_phase_index"] = validated_integer(
                self.abort_phase_index,
                label="RPO abort_phase_index",
                minimum=0,
            )
        return out


# ── Result wrapper ───────────────────────────────────────────────────────────


class RpoResult:
    """Closed-loop RPO component result (wraps the native ``PyRpoResult``
    carried by unified ``SimulationRun`` nested RPO results).

    Float channels are NumPy arrays allocated on access; ``burns`` and
    ``phase_transitions`` are lists of plain dicts.

    K6 (frozen DECIDED): the LVLH relative-state series is kept as DERIVED
    NAV TELEMETRY — it is the FSW view of the encounter, not authoritative
    truth. Authoritative absolute state lives only on the run trace
    (``SpacecraftSimulationResult.object_state_samples`` / ``trajectory``).
    """

    def __init__(self, native) -> None:
        self._native = native

    @property
    def native(self):
        """The underlying native ``PyRpoResult``."""
        return self._native

    # ── Telemetry channels (one row per control tick plus terminal) ──────

    @property
    def times_s(self):
        """Telemetry sample times, seconds."""
        return np.asarray(self._native.times_s)

    @property
    def position_lvlh_km(self):
        """Chaser position relative to the target, target LVLH,
        ``n x 3`` km. DERIVED NAV TELEMETRY (frozen DECIDED): kept as the
        FSW-derived relative-navigation view, not authoritative truth."""
        return np.asarray(self._native.position_lvlh_km)

    @property
    def velocity_lvlh_km_s(self):
        """Chaser velocity relative to the target, target LVLH,
        ``n x 3`` km/s. DERIVED NAV TELEMETRY (frozen DECIDED): kept as the
        FSW-derived relative-navigation view, not authoritative truth."""
        return np.asarray(self._native.velocity_lvlh_km_s)

    @property
    def range_km(self):
        """Chaser-to-target range per sample, km."""
        return np.asarray(self._native.range_km)

    @property
    def range_rate_km_s(self):
        """Range rate per sample, km/s (positive opening)."""
        return np.asarray(self._native.range_rate_km_s)

    @property
    def phase_index(self):
        """Index of the RPO phase active at each sample."""
        return np.asarray(self._native.phase_index)

    @property
    def q_true_bi(self):
        """True chaser body-to-inertial attitude, ``n x 4`` scalar-first
        Hamilton."""
        return np.asarray(self._native.q_true_bi)

    @property
    def q_ref_bi(self):
        """Reference (commanded) chaser attitude, ``n x 4`` scalar-first
        Hamilton."""
        return np.asarray(self._native.q_ref_bi)

    # ── Raw sensor telemetry (rows on each sensor's due control ticks) ────

    @property
    def sensors(self) -> list:
        """Raw per-sensor measurement telemetry of the chaser's configured
        attitude sensors — the SAME dict/NumPy shape as
        :attr:`leibniz.api.adcs.AdcsResult.sensors` (shared native
        builder): a list of dicts, one per configured sensor, with keys
        ``id``, ``kind`` (``gyro`` / ``star_tracker`` / ``magnetometer`` /
        ``sun_sensor`` / ``orbit``), ``times_s`` (due control-tick times,
        seconds), ``valid`` (per-row bool array; ``False`` = the due
        sample dropped out and the measurement row repeats the last valid
        value — gate on ``valid``; for sensors sampling faster than the
        control tick each row reflects ONLY the tick-boundary sub-sample),
        plus the kind-specific measurement arrays in the BODY frame with
        SI units: gyro ``omega_meas_b_rad_s`` (``n x 3`` rad/s), star
        tracker ``q_meas_bi`` (``n x 4`` scalar-first Hamilton,
        body-to-inertial), magnetometer ``b_meas_b_t`` (``n x 3`` tesla),
        sun sensor ``sun_meas_b`` (``n x 3`` unit body direction), orbit
        ``r_meas_i_km`` / ``v_meas_i_km_s`` (``n x 3`` inertial km, km/s).
        Empty list = no sensors configured."""
        return list(self._native.sensors)

    @property
    def target_attitude_provenance(self) -> dict:
        """Source of target attitude/rate used by RPO.

        ``source`` is ``"authoritative_object_state"`` for live target
        truth or ``"scripted_override"`` when an explicit target attitude
        profile replaced it. Scripted provenance also carries ``mode``.
        """
        return dict(self._native.target_attitude_provenance)

    # ── Run summary ───────────────────────────────────────────────────────

    @property
    def outcome(self) -> str:
        """How the run ended: ``'sequence_complete'``,
        ``'span_complete'``, or ``'aborted'``."""
        return self._native.outcome

    @property
    def abort_reason(self) -> str | None:
        """Human-readable abort reason; ``None`` unless aborted."""
        return self._native.abort_reason

    @property
    def total_dv_km_s(self) -> float:
        """Total commanded delta-v magnitude, km/s."""
        return self._native.total_dv_km_s

    @property
    def seed(self) -> int:
        """Master determinism seed the run used."""
        return self._native.seed

    @property
    def t_final_s(self) -> float:
        """Final simulation time, seconds."""
        return self._native.t_final_s

    # ── Event ledgers ─────────────────────────────────────────────────────

    @property
    def burns(self) -> list:
        """Executed-burn ledger, chronological: dicts with keys ``t_s``,
        ``phase_index``, ``phase_name``, ``kind`` (``'impulse'`` or
        ``'velocity_match'``), ``dv_lvlh_km_s``, ``dv_inertial_km_s``,
        ``dv_mag_km_s``."""
        return list(self._native.burns)

    @property
    def phase_transitions(self) -> list:
        """Phase transitions, chronological: dicts with keys ``t_s``,
        ``from_phase``, ``to_phase``, ``reason``."""
        return list(self._native.phase_transitions)

    def to_dict(self) -> dict:
        """The full result payload as one plain dict (native
        passthrough)."""
        return dict(self._native.to_dict())


# ── Component spec builder ──────────────────────────────────────────────────


class RpoComponentSpec:
    """Closed-loop RPO component (FSW) spec builder.

    Fluent builder over the frozen, FSW-only RPO component JSON schema
    (``native/config/src/dto/rpo.rs``): every setter fills one block of
    the spec and returns ``self``. Call :meth:`to_component_spec_dict` for
    the raw component spec dict; execution and truth happen only through
    :class:`leibniz.api.Simulation` (hardware on the parent
    :class:`~leibniz.api.mission.spacecraft.Spacecraft`, the absolute
    coupled rigid-body initial state on
    :meth:`~leibniz.api.mission.spacecraft.SpacecraftState.rigid_body`,
    truth dynamics on ``add_spacecraft(..., dynamics=...)``).

    Usage::

        rpo = (
            RpoComponentSpec()
            .target(mu_km3_s2=398600.4418, attitude=TargetLvlhHold())
            .fsw(control_dt_s=2.0, estimator=PerfectNav(), controller=pd)
            .phases([Phase("hold", HoldPoint([0, -0.5, 0], 600.0),
                           LvlhHold(), exit=[ElapsedInPhase(60.0)])])
        )
        simulation.add_spacecraft(
            Spacecraft("target", mass_kg=500.0),
            SpacecraftState.translational(target_state, frame="J2000", epoch=0.0),
        )
        simulation.add_spacecraft(
            Spacecraft("chaser", mass_kg=500.0, attitude=attitude),
            SpacecraftState.rigid_body(
                q_bi=[1, 0, 0, 0], omega_b_rad_s=[0, 0, 0],
                frame="J2000", epoch=0.0,
                position_km=chaser_r0_km, velocity_km_s=chaser_v0_km_s,
                wheel_momenta_nms=[0.0, 0.0, 0.0],
            ),
            components=[{"type": "rpo", "spec": rpo,
                         "spec_kwargs": {"target_object_id": "target"}}],
            dynamics={"type": "two_body", "mu_km3_s2": 398600.4418,
                      "torques": [{"type": "gravity_gradient",
                                   "mu_km3_s2": 398600.4418}]},
        )
        run = simulation.run(time_span=(0.0, 600.0))
    """

    def __init__(self) -> None:
        self._target: dict | None = None
        self._environment: dict = {}
        self._fsw: dict | None = None
        self._phases: list[dict] | None = None
        self._abort: dict | None = None

    # ── Builder setters ───────────────────────────────────────────────────

    def target(
        self,
        mu_km3_s2: float,
        attitude=None,
        docking_port_name: str | None = None,
    ) -> RpoComponentSpec:
        """Set the target block: the central-body gravitational parameter
        (the frozen single-mu decision — this ONE ``mu_km3_s2`` drives the
        target truth, the chaser truth base, and the CW guidance model), an
        optional scripted attitude profile (:class:`TargetLvlhHold`,
        :class:`TargetInertialHold`, or :class:`TargetSpin`; when absent the
        target object state drives the default attitude source), and an
        optional docking-port name resolved on the target object model.

        The target's spacecraft model and initial state come from the
        simulation object referenced by ``target_object_id`` at
        :meth:`to_component_spec_dict` time.
        """
        target: dict = {"mu_km3_s2": float(mu_km3_s2)}
        if attitude is not None:
            target["attitude"] = attitude.to_dict()
        if docking_port_name is not None:
            target["docking_port_name"] = str(docking_port_name)
        self._target = target
        return self

    def environment(
        self,
        sun: dict | None = None,
        magnetic_field: dict | None = None,
        eclipse: dict | None = None,
    ) -> RpoComponentSpec:
        """Set the FSW-side AOCS environment (what the chaser flight
        software believes); defaults to no sun, no field, no eclipse.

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
        controller,
        allocator=None,
        slew=None,
        cmg_allocator=None,
        momentum_manager=None,
    ) -> RpoComponentSpec:
        """Set the chaser flight-software block.

        The block reuses ADCS component schema dataclasses except for the
        guidance timeline; per-phase attitude modes live on the RPO phases.
        ``estimator``, ``controller``, ``allocator``, ``slew``,
        ``cmg_allocator`` and ``momentum_manager`` are the
        ``leibniz.api.adcs`` fsw dataclasses.
        """
        fsw: dict = {
            "control_dt_s": float(control_dt_s),
            "estimator": estimator.to_dict(),
            "controller": controller.to_dict(),
        }
        if allocator is not None:
            fsw["allocator"] = allocator.to_dict()
        if slew is not None:
            fsw["slew"] = slew.to_dict()
        if cmg_allocator is not None:
            fsw["cmg_allocator"] = cmg_allocator.to_dict()
        if momentum_manager is not None:
            fsw["momentum_manager"] = momentum_manager.to_dict()
        self._fsw = fsw
        return self

    def phases(self, phases: Sequence[Phase]) -> RpoComponentSpec:
        """Set the declarative RPO phase sequence, in order (at least
        one :class:`Phase`)."""
        self._phases = [phase.to_dict() for phase in phases]
        return self

    def abort(self, policy: AbortPolicy) -> RpoComponentSpec:
        """Set the run-level abort policy; the default is no delta-v
        budget and terminate-on-abort."""
        self._abort = policy.to_dict()
        return self

    # ── Spec assembly ────────────────────────────────────────────────────

    def to_component_spec_dict(
        self,
        tick_count: int | None = None,
        *,
        time_span: tuple[float, float] | None = None,
        seed: int = 0,
        target_object_id: str = "target",
    ) -> dict:
        """Assemble the frozen embedded RPO component spec consumed by
        ``Simulation.add_component(..., "rpo", spec)`` or a component list
        passed to ``add_spacecraft(components=...)``.

        The parent simulation chaser object owns spacecraft hardware,
        absolute initial state, and (via its ``dynamics`` block) the truth
        models; the parent simulation clock owns the start time. The target
        is another object in the same simulation, referenced by
        ``target_object_id``.

        The ``run`` block carries exactly ``tick_count`` and ``seed``. Truth
        integration is a lane property — configure the simulation-level
        propagation options (or ``/spec/simulate/integrator`` for the assess
        payload); the FSW run block carries no integrator.
        """
        missing = [
            name
            for name, value in (
                ("target", self._target),
                ("fsw", self._fsw),
                ("phases", self._phases),
            )
            if value is None
        ]
        if missing:
            raise ValueError(
                "RpoComponentSpec is missing required blocks: " + ", ".join(missing)
            )
        tick_count, _ = resolve_fsw_clock_inputs(
            time_span=time_span,
            tick_count=tick_count,
            control_dt_s=float(self._fsw["control_dt_s"]),
            label="RPO",
            required=True,
        )
        assert tick_count is not None
        target = {"object_id": str(target_object_id), **self._target}
        run: dict = {
            "tick_count": tick_count,
            "seed": validated_integer(
                seed,
                label="RPO seed",
                minimum=0,
                maximum=(1 << 64) - 1,
            ),
        }
        spec: dict = {
            "target": target,
            "chaser": {
                "environment": self._environment,
                "fsw": self._fsw,
            },
            "phases": self._phases,
            "run": run,
        }
        if self._abort is not None:
            spec["abort"] = self._abort
        return copy.deepcopy(spec)
