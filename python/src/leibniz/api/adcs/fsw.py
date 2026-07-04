"""ADCS flight-software config dataclasses — guidance modes, slew shaping,
controllers, estimators, momentum management (owned by the
adcs-python-facade package). Field names mirror the frozen JSON schema in
``native/config/src/dto/adcs.rs`` (single source of truth) — every
``to_dict()`` emits exactly the corresponding DTO block.

FROZEN conventions: scalar-first Hamilton quaternion ``[qw, qx, qy, qz]``,
body-to-inertial; SI rotational units (rad, rad/s, N*m, N*m*s, tesla).
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Sequence

from .hardware import _quat, _vec3

# ── Guidance modes ───────────────────────────────────────────────────────────


@dataclass
class InertialHold:
    """Hold a fixed reference-to-inertial quaternion."""

    q_ri: Sequence[float]
    """Reference-to-inertial quaternion, scalar-first Hamilton."""

    def to_dict(self) -> dict:
        return {"type": "inertial_hold", "q_ri": _quat(self.q_ri)}


@dataclass
class LvlhHold:
    """Track the LVLH frame of the reference orbit."""

    def to_dict(self) -> dict:
        return {"type": "lvlh_hold"}


@dataclass
class SunPointing:
    """Point ``boresight_b`` at the sun; ``secondary_b`` resolves roll."""

    boresight_b: Sequence[float]
    """Body-frame boresight direction."""
    secondary_b: Sequence[float]
    """Body-frame secondary (roll-resolving) direction."""

    def to_dict(self) -> dict:
        return {
            "type": "sun_pointing",
            "boresight_b": _vec3(self.boresight_b),
            "secondary_b": _vec3(self.secondary_b),
        }


@dataclass
class GroundTargetTrack:
    """Track a fixed ground target on a rotating spherical central body."""

    boresight_b: Sequence[float]
    """Body-frame boresight direction."""
    secondary_b: Sequence[float]
    """Body-frame secondary (roll-resolving) direction."""
    target_lat_rad: float
    """Target geodetic latitude, rad."""
    target_lon_rad: float
    """Target longitude, rad."""
    body_radius_km: float
    """Central-body radius, km."""
    rotation_rate_rad_s: float
    """Central-body rotation rate, rad/s."""
    gmst0_rad: float
    """Greenwich mean sidereal time at ``t = 0``, rad."""

    def to_dict(self) -> dict:
        return {
            "type": "ground_target_track",
            "boresight_b": _vec3(self.boresight_b),
            "secondary_b": _vec3(self.secondary_b),
            "target_lat_rad": float(self.target_lat_rad),
            "target_lon_rad": float(self.target_lon_rad),
            "body_radius_km": float(self.body_radius_km),
            "rotation_rate_rad_s": float(self.rotation_rate_rad_s),
            "gmst0_rad": float(self.gmst0_rad),
        }


@dataclass
class VelocityAligned:
    """Align ``boresight_b`` with the inertial velocity direction."""

    boresight_b: Sequence[float]
    """Body-frame boresight direction."""
    secondary_b: Sequence[float]
    """Body-frame secondary (roll-resolving) direction."""

    def to_dict(self) -> dict:
        return {
            "type": "velocity_aligned",
            "boresight_b": _vec3(self.boresight_b),
            "secondary_b": _vec3(self.secondary_b),
        }


@dataclass
class QuaternionProfile:
    """Interpolate a time-tagged reference quaternion track."""

    times_s: Sequence[float]
    """Knot times, seconds (strictly increasing)."""
    q_ri: Sequence[Sequence[float]]
    """Reference-to-inertial quaternion per knot, scalar-first."""

    def to_dict(self) -> dict:
        return {
            "type": "quaternion_profile",
            "times_s": [float(t) for t in self.times_s],
            "q_ri": [_quat(q) for q in self.q_ri],
        }


@dataclass
class Detumble:
    """Rate-damping detumble reference (for the B-dot controller)."""

    def to_dict(self) -> dict:
        return {"type": "detumble"}


@dataclass
class TimelineEntry:
    """One guidance timeline entry: ``mode`` becomes active at ``start_s``."""

    start_s: float
    """Activation time of this entry, seconds."""
    mode: object
    """Guidance mode active from ``start_s`` (any mode dataclass above)."""

    def to_dict(self) -> dict:
        return {"start_s": float(self.start_s), "mode": self.mode.to_dict()}


@dataclass
class Slew:
    """Eigenaxis slew shaping applied on guidance mode transitions."""

    max_rate_rad_s: float
    """Maximum slew rate about the eigenaxis, rad/s."""
    max_accel_rad_s2: float
    """Maximum slew angular acceleration about the eigenaxis, rad/s^2."""

    def to_dict(self) -> dict:
        return {
            "max_rate_rad_s": float(self.max_rate_rad_s),
            "max_accel_rad_s2": float(self.max_accel_rad_s2),
        }


# ── Controllers ──────────────────────────────────────────────────────────────


@dataclass
class Pd:
    """Quaternion-feedback PD controller."""

    kp_nm_per_rad: Sequence[float]
    """Proportional gains, N*m per rad, per body axis."""
    kd_nms_per_rad: Sequence[float]
    """Derivative gains, N*m*s per rad, per body axis."""

    def to_dict(self) -> dict:
        return {
            "type": "pd",
            "kp_nm_per_rad": _vec3(self.kp_nm_per_rad),
            "kd_nms_per_rad": _vec3(self.kd_nms_per_rad),
        }


@dataclass
class Pid:
    """Quaternion-feedback PID with clamped anti-windup integral state."""

    kp_nm_per_rad: Sequence[float]
    """Proportional gains, N*m per rad, per body axis."""
    kd_nms_per_rad: Sequence[float]
    """Derivative gains, N*m*s per rad, per body axis."""
    ki_nm_per_rad_s: Sequence[float]
    """Integral gains, N*m per (rad*s), per body axis."""
    integral_limit_rad_s: Sequence[float]
    """Anti-windup clamp on the integrated attitude error, rad*s."""

    def to_dict(self) -> dict:
        return {
            "type": "pid",
            "kp_nm_per_rad": _vec3(self.kp_nm_per_rad),
            "kd_nms_per_rad": _vec3(self.kd_nms_per_rad),
            "ki_nm_per_rad_s": _vec3(self.ki_nm_per_rad_s),
            "integral_limit_rad_s": _vec3(self.integral_limit_rad_s),
        }


@dataclass
class Lqr:
    """Per-axis analytic-CARE LQR controller."""

    inertia_b_kg_m2_diag: Sequence[float]
    """FSW-assumed principal-axis inertia diagonal, kg*m^2."""
    q_angle_per_rad2: Sequence[float]
    """State weight on the attitude error, 1/rad^2, per axis."""
    q_rate_s2_per_rad2: Sequence[float]
    """State weight on the rate error, s^2/rad^2, per axis."""
    r_per_n2m2: Sequence[float]
    """Control weight, 1/(N*m)^2, per axis."""

    def to_dict(self) -> dict:
        return {
            "type": "lqr",
            "inertia_b_kg_m2_diag": _vec3(self.inertia_b_kg_m2_diag),
            "q_angle_per_rad2": _vec3(self.q_angle_per_rad2),
            "q_rate_s2_per_rad2": _vec3(self.q_rate_s2_per_rad2),
            "r_per_n2m2": _vec3(self.r_per_n2m2),
        }


@dataclass
class Bdot:
    """B-dot magnetic detumble controller."""

    gain_a_m2_s_per_t: float
    """Dipole gain on the filtered field rate, A*m^2*s per tesla."""
    filter_time_constant_s: float
    """First-order filter time constant on dB_B/dt, seconds."""

    def to_dict(self) -> dict:
        return {
            "type": "bdot",
            "gain_a_m2_s_per_t": float(self.gain_a_m2_s_per_t),
            "filter_time_constant_s": float(self.filter_time_constant_s),
        }


@dataclass
class Scripted:
    """Expression-scripted controller: three jit-VM expressions evaluated
    per control tick over the FROZEN 22-slot input vector.

    In every expression ``t`` is the absolute tick time ``inputs.t_s`` in
    seconds, and ``y`` has 22 slots (the frozen contract owned by
    ``native/core/src/adcs/control/scripted.rs``):

    ============== ============================================================ =======
    slot           value                                                        units
    ============== ============================================================ =======
    ``y[0]..y[3]`` ``dq = quat_error(reference.q_ri, nav.q_bi)`` — canonicalized
                   scalar-first Hamilton error quaternion ``(qw, qx, qy, qz)``,
                   computed exactly as the native PD (``pd.rs`` frozen law
                   steps 1-3)                                                   —
    ``y[4]..y[6]`` ``e = quat_rotation_vector(dq)`` — eigenaxis attitude-error
                   rotation vector                                              rad
    ``y[7]..y[9]`` ``omega_err = nav.omega_b_rad_s - reference.omega_ref_b_rad_s``
                   (componentwise)                                              rad/s
    ``y[10]..y[12]`` ``omega_est = nav.omega_b_rad_s``                          rad/s
    ``y[13]..y[15]`` harness-owned leaky integral slots, updated BEFORE
                   evaluation each tick (the current tick's error is
                   included): per axis ``k``,
                   ``i_new = (1 - integral_leak_per_s * dt) * i_old + e_k * dt``,
                   clamped to ``±integral_limit_rad_s``                         rad*s
    ``y[16]..y[18]`` FSW body-frame magnetic field ``inputs.b_field_b_t``, or
                   zeros when ``None``                                          tesla
    ``y[19]``      wheel momentum RSS ``sqrt(sum h_i^2)`` over
                   ``inputs.wheel_momenta_nms`` (axis-agnostic, mirroring
                   ``analysis/adcs`` budgets)                                   N*m*s
    ``y[20]``      ``t_in_mode_s`` — seconds since the last ``reset()`` (the
                   ``FswPipeline`` resets on every guidance mode transition);
                   ``0.0`` on the first control call after construction or
                   reset                                                        s
    ``y[21]``      ``dt_s = inputs.dt_s`` — control tick length                 s
    ============== ============================================================ =======
    """

    tau_x: str
    """X-axis output expression (jit-VM source)."""
    tau_y: str
    """Y-axis output expression (jit-VM source)."""
    tau_z: str
    """Z-axis output expression (jit-VM source)."""
    params: dict[str, float] = field(default_factory=dict)
    """Named parameters resolved at expression compile time."""
    output: str = "body_torque"
    """Output interpretation: ``"body_torque"`` or ``"dipole"``."""
    integral_leak_per_s: float = 0.0
    """Leak rate applied to the harness-owned integral slots, 1/s."""
    integral_limit_rad_s: float = 1.0
    """Clamp applied to the harness-owned integral slots, rad*s."""
    output_limit: Sequence[float] = (1.0e3, 1.0e3, 1.0e3)
    """Per-axis output clamp (N*m or A*m^2, per ``output``)."""

    def to_dict(self) -> dict:
        return {
            "type": "scripted",
            "tau_x": self.tau_x,
            "tau_y": self.tau_y,
            "tau_z": self.tau_z,
            "params": {name: float(value) for name, value in self.params.items()},
            "output": self.output,
            "integral_leak_per_s": float(self.integral_leak_per_s),
            "integral_limit_rad_s": float(self.integral_limit_rad_s),
            "output_limit": _vec3(self.output_limit),
        }


# ── Estimators ───────────────────────────────────────────────────────────────


@dataclass
class PerfectNav:
    """Perfect navigation (truth echoed as the estimate)."""

    def to_dict(self) -> dict:
        return {"type": "perfect_nav"}


@dataclass
class Mekf:
    """Multiplicative EKF estimator."""

    sigma_v_rad_per_sqrt_s: float
    """Gyro angle random walk density, rad/sqrt(s)."""
    sigma_u_rad_per_s_per_sqrt_s: float
    """Gyro rate random walk density, (rad/s)/sqrt(s)."""
    sigma_att0_rad: float
    """Initial per-axis attitude uncertainty, rad (1-sigma)."""
    sigma_bias0_rad_s: float
    """Initial per-axis gyro-bias uncertainty, rad/s (1-sigma)."""
    q0_bi: Sequence[float] | None = None
    """Explicit initial body-to-inertial quaternion (scalar-first Hamilton);
    ``None`` initializes from the first simultaneous vector pair via TRIAD."""
    gate_chi2: float | None = None
    """Optional innovation chi-square gate threshold."""

    def to_dict(self) -> dict:
        initial_attitude: dict
        if self.q0_bi is None:
            initial_attitude = {"type": "triad"}
        else:
            initial_attitude = {"type": "quaternion", "q_bi": _quat(self.q0_bi)}
        out = {
            "type": "mekf",
            "sigma_v_rad_per_sqrt_s": float(self.sigma_v_rad_per_sqrt_s),
            "sigma_u_rad_per_s_per_sqrt_s": float(self.sigma_u_rad_per_s_per_sqrt_s),
            "initial_attitude": initial_attitude,
            "sigma_att0_rad": float(self.sigma_att0_rad),
            "sigma_bias0_rad_s": float(self.sigma_bias0_rad_s),
        }
        if self.gate_chi2 is not None:
            out["gate_chi2"] = float(self.gate_chi2)
        return out


# ── Allocation and momentum management ───────────────────────────────────────


@dataclass
class Allocator:
    """Wheel torque allocator configuration (``fsw.allocator`` block)."""

    null_space_unload_per_s: float = 0.0
    """Null-space momentum unload gain, 1/s (0 disables unloading)."""

    def to_dict(self) -> dict:
        return {"null_space_unload_per_s": float(self.null_space_unload_per_s)}


@dataclass
class CmgSteering:
    """CMG steering allocator (selects the CMG cluster as the primary
    torque actuator)."""

    lambda0_n2m2s2: float
    """SR-inverse damping at full singularity, (N*m)^2*s^2."""
    singularity_measure_scale: float
    """Scale of the singularity measure in the damping schedule."""

    def to_dict(self) -> dict:
        return {
            "lambda0_n2m2s2": float(self.lambda0_n2m2s2),
            "singularity_measure_scale": float(self.singularity_measure_scale),
        }


@dataclass
class MomentumManager:
    """Wheel momentum manager (MTQ/RCS desaturation)."""

    h_trigger_nms: float
    """Total stored wheel momentum (RSS, N*m*s) triggering desaturation."""
    h_target_nms: float
    """Target total momentum (N*m*s) ending the desaturation stage."""
    k_mtq_per_s: float = 0.0
    """MTQ momentum-unload staging gain, 1/s (0 disables the MTQ stage)."""
    rcs_k_per_s: float | None = None
    """Optional RCS desaturation staging gain, 1/s (``None`` disables the
    RCS stage)."""

    def to_dict(self) -> dict:
        out = {
            "h_trigger_nms": float(self.h_trigger_nms),
            "h_target_nms": float(self.h_target_nms),
            "k_mtq_per_s": float(self.k_mtq_per_s),
        }
        if self.rcs_k_per_s is not None:
            out["rcs"] = {"k_per_s": float(self.rcs_k_per_s)}
        return out
