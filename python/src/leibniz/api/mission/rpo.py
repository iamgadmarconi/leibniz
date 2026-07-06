"""Closed-loop RPO component spec facade.

Thin wrapper: builds the frozen RPO component JSON spec for
``Simulation.add_component(..., "rpo", spec)`` or a component list passed to
``run_simulation()``.

The frozen JSON schema home is ``native/config/src/dto/rpo.rs`` (the
SINGLE source of truth shared by the CLI, the Python bindings, and the
golden tests) — this module emits EXACTLY that schema and never grows a
parallel one; every dataclass ``to_dict()`` mirrors one DTO block
field-for-field.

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

from .._time import tick_count_from_span
from ..adcs.hardware import AttitudeSubsystem, _quat, _vec3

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
        return {
            "type": "glideslope_impulsive",
            "target_lvlh_km": _vec3(self.target_lvlh_km),
            "rho_dot_0_km_s": float(self.rho_dot_0_km_s),
            "rho_dot_t_km_s": float(self.rho_dot_t_km_s),
            "impulse_count": int(self.impulse_count),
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
            out["abort_phase_index"] = int(self.abort_phase_index)
        return out


# ── Result wrapper ───────────────────────────────────────────────────────────


class RpoResult:
    """Closed-loop RPO simulation result (wraps the native ``PyRpoResult``
    carried by unified ``SimulationRun`` nested RPO results).

    Float channels are NumPy arrays allocated on access; ``burns`` and
    ``phase_transitions`` are lists of plain dicts.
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
        ``n x 3`` km."""
        return np.asarray(self._native.position_lvlh_km)

    @property
    def velocity_lvlh_km_s(self):
        """Chaser velocity relative to the target, target LVLH,
        ``n x 3`` km/s."""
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

    # ── Run summary ───────────────────────────────────────────────────────

    @property
    def outcome(self) -> str:
        """How the run ended: ``'sequence_complete'``,
        ``'span_complete'``, ``'aborted'``, ``'captured'``, or
        ``'koz_violation'``."""
        return self._native.outcome

    @property
    def outcome_reason(self) -> str | None:
        """Abort reason or violated safety-condition id when applicable."""
        return self._native.outcome_reason

    @property
    def abort_reason(self) -> str | None:
        """Human-readable abort reason; ``None`` unless aborted."""
        return self._native.abort_reason

    @property
    def t_capture_s(self) -> float | None:
        """Capture time in seconds, present only for ``'captured'`` runs."""
        return self._native.t_capture_s

    @property
    def t_violation_s(self) -> float | None:
        """Safety violation time in seconds, present only for KOZ stops."""
        return self._native.t_violation_s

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

    @property
    def target_r_i_km(self):
        """Target inertial position per sample, ``n x 3`` km."""
        return np.asarray(self._native.target_r_i_km)

    @property
    def target_v_i_km_s(self):
        """Target inertial velocity per sample, ``n x 3`` km/s."""
        return np.asarray(self._native.target_v_i_km_s)

    @property
    def chaser_r_i_km(self):
        """Chaser inertial position per sample, ``n x 3`` km."""
        return np.asarray(self._native.chaser_r_i_km)

    @property
    def chaser_v_i_km_s(self):
        """Chaser inertial velocity per sample, ``n x 3`` km/s."""
        return np.asarray(self._native.chaser_v_i_km_s)

    @property
    def port_axial_offset_m(self):
        """Port-to-port axial offset per sample, meters; empty when absent."""
        return np.asarray(self._native.port_axial_offset_m)

    @property
    def port_lateral_offset_m(self):
        """Port-to-port lateral offset per sample, meters; empty when absent."""
        return np.asarray(self._native.port_lateral_offset_m)

    @property
    def port_closing_rate_m_s(self):
        """Port-to-port closing rate per sample, m/s; empty when absent."""
        return np.asarray(self._native.port_closing_rate_m_s)

    @property
    def port_misalignment_rad(self):
        """Port boresight misalignment per sample, rad; empty when absent."""
        return np.asarray(self._native.port_misalignment_rad)

    @property
    def port_roll_error_rad(self):
        """Port roll error per sample, rad; empty when absent."""
        return np.asarray(self._native.port_roll_error_rad)

    @property
    def passive_abort_margin(self):
        """Passive-abort minimum CW-coast margin per sample, km."""
        return np.asarray(self._native.passive_abort_margin)

    @property
    def safety_condition_ids(self) -> list[str]:
        """Safety condition ids in the safety-margin column order."""
        return list(self._native.safety_condition_ids)

    @property
    def safety_margins_flat(self):
        """Sample-major positive-safe safety margins; empty when absent."""
        return np.asarray(self._native.safety_margins_flat)

    @property
    def final_chaser_state_flat(self):
        """Final chaser truth state in the canonical flat layout order."""
        return np.asarray(self._native.final_chaser_state_flat)

    # ── Event ledgers ─────────────────────────────────────────────────────

    @property
    def burns(self) -> list:
        """Executed-burn ledger, chronological: dicts with keys ``t_s``,
        ``phase_index``, ``phase_name``, ``kind`` (``'impulse'``,
        ``'velocity_match'``, or ``'rcs_finite'``), ``dv_lvlh_km_s``,
        ``dv_inertial_km_s``, ``dv_mag_km_s``, and ``duration_s``."""
        return list(self._native.burns)

    @property
    def phase_transitions(self) -> list:
        """Phase transitions, chronological: dicts with keys ``t_s``,
        ``from_phase``, ``to_phase``, ``reason``."""
        return list(self._native.phase_transitions)

    @property
    def safety_events(self) -> list:
        """Safety events, chronological, with policy and event-kind metadata."""
        return list(self._native.safety_events)

    @property
    def capture(self) -> dict | None:
        """Capture detector summary when docking was configured."""
        return self._native.capture

    @property
    def attitude_telemetry(self) -> dict:
        """Embedded chaser attitude telemetry produced by the RPO FSW."""
        return dict(self._native.attitude_telemetry)

    @property
    def nav(self) -> dict:
        """Embedded navigation telemetry produced by the RPO estimator."""
        return dict(self._native.nav)

    def to_dict(self) -> dict:
        """The full result payload as one plain dict (native
        passthrough)."""
        return dict(self._native.to_dict())


# ── Simulation spec builder ─────────────────────────────────────────────────


class RpoSimulation:
    """Closed-loop RPO component spec builder.

    Fluent builder over the frozen RPO component JSON schema
    (``native/config/src/dto/rpo.rs``): every setter fills one block of
    the spec and returns ``self``. Call :meth:`to_spec_dict` for the raw
    spec dict consumed by :class:`leibniz.api.Simulation`; execution
    happens only through ``Simulation.run()`` / ``run_simulation()``.

    Usage::

        rpo = (
            RpoSimulation()
            .spacecraft(mass_kg=500.0, area_m2=10.0, cd=2.2, cr=1.2,
                        attitude=attitude)
            .initial_state(r0_lvlh_km=[0.0, -2.0, 0.0],
                           v0_lvlh_km_s=[0.0, 0.0, 0.0],
                           q0_bi=[1, 0, 0, 0], omega0_b_rad_s=[0, 0, 0])
            .target(mu_km3_s2=398600.4418, r0_km=[7000, 0, 0],
                    v0_km_s=[0, 7.546053, 0], attitude=TargetLvlhHold())
            .torques([{"type": "gravity_gradient", "mu_km3_s2": 398600.4418}])
            .fsw(control_dt_s=2.0, estimator=PerfectNav(), controller=pd)
            .phases([Phase("hold", HoldPoint([0, -0.5, 0], 600.0),
                           LvlhHold(), exit=[ElapsedInPhase(60.0)])])
        )
        simulation.add_component("chaser", "rpo", rpo)
        result = simulation.run(time_span=(0.0, 600.0))
    """

    def __init__(self) -> None:
        self._spacecraft: dict | None = None
        self._initial_state: dict | None = None
        self._carry_mass: bool = False
        self._target: dict | None = None
        self._torques: list[dict] = []
        self._truth_magnetic_field: dict | None = None
        self._environment: dict = {}
        self._fsw: dict | None = None
        self._phases: list[dict] | None = None
        self._abort: dict | None = None

    # ── Builder setters ───────────────────────────────────────────────────

    def spacecraft(
        self,
        mass_kg: float,
        area_m2: float,
        cd: float,
        cr: float,
        attitude: AttitudeSubsystem,
    ) -> RpoSimulation:
        """Set the chaser spacecraft block; the RPO component spec
        requires the attitude subsystem."""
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
        r0_lvlh_km: Sequence[float],
        v0_lvlh_km_s: Sequence[float],
        q0_bi: Sequence[float],
        omega0_b_rad_s: Sequence[float],
        wheel_momenta0_nms: Sequence[float] | None = None,
    ) -> RpoSimulation:
        """Set the initial chaser state: translational RELATIVE to the
        target in target LVLH (km, km/s; frozen order ``[x, y, z, vx, vy,
        vz]``) plus the initial truth attitude (scalar-first Hamilton
        quaternion; rad/s; wheel momenta N*m*s default to zeros)."""
        state: dict = {
            "r0_lvlh_km": _vec3(r0_lvlh_km),
            "v0_lvlh_km_s": _vec3(v0_lvlh_km_s),
            "q0_bi": _quat(q0_bi),
            "omega0_b_rad_s": _vec3(omega0_b_rad_s),
        }
        if wheel_momenta0_nms is not None:
            state["wheel_momenta0_nms"] = [float(h) for h in wheel_momenta0_nms]
        self._initial_state = state
        return self

    def carry_mass(self, carry: bool = True) -> RpoSimulation:
        """Carry a live mass state on the coupled chaser truth, seeded
        from ``spacecraft.mass_kg`` (required for an RCS suite)."""
        self._carry_mass = bool(carry)
        return self

    def target(
        self,
        mu_km3_s2: float,
        r0_km: Sequence[float],
        v0_km_s: Sequence[float],
        attitude,
        port: DockingPort | None = None,
    ) -> RpoSimulation:
        """Set the target vehicle: two-body orbit (the frozen single-mu
        decision — this ONE ``mu_km3_s2`` drives the target truth, the
        chaser truth base, and the CW guidance model), a scripted attitude
        profile (:class:`TargetLvlhHold`, :class:`TargetInertialHold`, or
        :class:`TargetSpin`), and an optional docking port."""
        target: dict = {
            "mu_km3_s2": float(mu_km3_s2),
            "r0_km": _vec3(r0_km),
            "v0_km_s": _vec3(v0_km_s),
            "attitude": attitude.to_dict(),
        }
        if port is not None:
            target["port"] = port.to_dict()
        self._target = target
        return self

    def torques(self, torques: list[dict]) -> RpoSimulation:
        """Set the chaser environmental disturbance torque configurations
        (raw frozen-schema dicts, e.g.
        ``{"type": "gravity_gradient", "mu_km3_s2": 398600.4418}``)."""
        self._torques = [dict(torque) for torque in torques]
        return self

    def truth_magnetic_field(
        self,
        epoch_decimal_year: float,
        gmst0_rad: float,
    ) -> RpoSimulation:
        """Set the TRUTH-side tilted-dipole magnetic field the chaser
        magnetorquers physically actuate against; required exactly when
        magnetorquers are declared."""
        self._truth_magnetic_field = {
            "type": "dipole",
            "epoch_decimal_year": float(epoch_decimal_year),
            "gmst0_rad": float(gmst0_rad),
        }
        return self

    def environment(
        self,
        sun: dict | None = None,
        magnetic_field: dict | None = None,
        eclipse: dict | None = None,
    ) -> RpoSimulation:
        """Set the FSW-side AOCS environment (what the chaser flight
        software believes); defaults to no sun, no field, no eclipse."""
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
    ) -> RpoSimulation:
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

    def phases(self, phases: Sequence[Phase]) -> RpoSimulation:
        """Set the declarative RPO phase sequence, in order (at least
        one :class:`Phase`)."""
        self._phases = [phase.to_dict() for phase in phases]
        return self

    def abort(self, policy: AbortPolicy) -> RpoSimulation:
        """Set the run-level abort policy; the default is no delta-v
        budget and terminate-on-abort."""
        self._abort = policy.to_dict()
        return self

    # ── Spec assembly ────────────────────────────────────────────────────

    def to_spec_dict(
        self,
        tick_count: int | None = None,
        *,
        time_span: tuple[float, float] | None = None,
        t_start_s: float = 0.0,
        seed: int = 0,
        integrator: dict | None = None,
    ) -> dict:
        """Assemble the frozen RPO component spec dict consumed by
        ``Simulation.run()`` / ``run_simulation()``."""
        missing = [
            name
            for name, value in (
                ("spacecraft", self._spacecraft),
                ("initial_state", self._initial_state),
                ("target", self._target),
                ("fsw", self._fsw),
                ("phases", self._phases),
            )
            if value is None
        ]
        if missing:
            raise ValueError(
                "RpoSimulation is missing required blocks: " + ", ".join(missing)
            )
        if time_span is not None:
            if len(time_span) != 2:
                raise ValueError("RPO time_span must be a two-item tuple")
            t_start_s = float(time_span[0])
            tick_count = tick_count_from_span(
                start_s=t_start_s,
                end_s=float(time_span[1]),
                control_dt_s=float(self._fsw["control_dt_s"]),
                label="RPO",
            )
        if tick_count is None:
            raise ValueError("RpoSimulation.to_spec_dict requires tick_count or time_span")
        chaser: dict = {
            "spacecraft": self._spacecraft,
            "initial_state": self._initial_state,
            "torques": self._torques,
            "environment": self._environment,
            "fsw": self._fsw,
        }
        if self._carry_mass:
            chaser["carry_mass"] = True
        if self._truth_magnetic_field is not None:
            chaser["truth_magnetic_field"] = self._truth_magnetic_field
        run: dict = {
            "t_start_s": float(t_start_s),
            "tick_count": int(tick_count),
            "seed": int(seed),
        }
        if integrator is not None:
            run["integrator"] = dict(integrator)
        spec: dict = {
            "target": self._target,
            "chaser": chaser,
            "phases": self._phases,
            "run": run,
        }
        if self._abort is not None:
            spec["abort"] = self._abort
        return copy.deepcopy(spec)
