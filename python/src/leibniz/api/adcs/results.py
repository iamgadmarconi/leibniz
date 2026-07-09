"""ADCS component result wrapper (owned by the adcs-python-facade
package). Thin numpy passthrough over the ``PyAdcsResult`` binding getters;
optional channels follow the frozen empty-equals-absent convention and
surface as ``None``.

FROZEN conventions: scalar-first Hamilton quaternion ``[qw, qx, qy, qz]``,
body-to-inertial; rotational SI units (rad, rad/s, N*m, N*m*s, tesla).
"""

from __future__ import annotations

import numpy as np


class AdcsResult:
    """Closed-loop AOCS component result (wraps the native
    ``PyAdcsResult`` carried by unified ``SimulationRun`` nested ADCS
    results).

    Array properties allocate NumPy arrays on access via the binding
    getters. Per-wheel channels are ``n x wheel_count`` matrices; optional
    channels are ``None`` when absent.
    """

    def __init__(self, native) -> None:
        self._native = native

    @property
    def native(self):
        """The underlying native ``PyAdcsResult``."""
        return self._native

    # ── Truth telemetry (one row per control tick plus the terminal row) ──

    @property
    def times_s(self) -> np.ndarray:
        """Telemetry sample times, seconds."""
        return np.asarray(self._native.times_s)

    @property
    def q_true(self) -> np.ndarray:
        """True body-to-inertial attitude, ``n x 4`` scalar-first Hamilton."""
        return np.asarray(self._native.q_true)

    @property
    def q_ref(self) -> np.ndarray:
        """Reference (commanded) attitude, ``n x 4`` scalar-first Hamilton."""
        return np.asarray(self._native.q_ref)

    @property
    def omega_true(self) -> np.ndarray:
        """True body angular rate, ``n x 3`` rad/s."""
        return np.asarray(self._native.omega_true)

    @property
    def omega_ref(self) -> np.ndarray | None:
        """Reference body angular rate, ``n x 3`` rad/s; ``None`` when absent."""
        return self._optional(self._native.omega_ref)

    @property
    def torque_cmd(self) -> np.ndarray | None:
        """Commanded body control torque, ``n x 3`` N*m; ``None`` when absent."""
        return self._optional(self._native.torque_cmd)

    @property
    def torque_achieved(self) -> np.ndarray | None:
        """Achieved body control torque, ``n x 3`` N*m; ``None`` when absent."""
        return self._optional(self._native.torque_achieved)

    @property
    def mtq_dipole_cmd(self) -> np.ndarray | None:
        """Commanded TOTAL body-frame magnetorquer dipole, ``n x 3`` A*m^2;
        ``None`` when absent (no magnetorquers configured). Ticks whose
        controller output carried no dipole record zeros."""
        return self._optional(self._native.mtq_dipole_cmd)

    @property
    def wheel_momentum(self) -> np.ndarray | None:
        """Per-wheel momentum, ``n x wheel_count`` N*m*s; ``None`` when absent."""
        return self._optional(self._native.wheel_momentum)

    @property
    def wheel_torque(self) -> np.ndarray | None:
        """Per-wheel torque, ``n x wheel_count`` N*m; ``None`` when absent."""
        return self._optional(self._native.wheel_torque)

    @property
    def final_attitude(self) -> np.ndarray:
        """Attitude-only terminal convenience block in the frozen layout
        ``[q(4), omega(3), h_wheels(N), delta_gimbals(M)]`` (scalar-first
        Hamilton quaternion, body-to-inertial; rad/s; N*m*s; rad).

        K6: renamed from ``final_state`` when the translational ``r/v``
        (and mass) prefix was deleted, so stale ``final_state[:3]``
        position readers break loudly instead of silently reading
        quaternion components — component payloads never carry
        authoritative absolute state. Authoritative truth lives on the run
        trace: ``SpacecraftSimulationResult.object_state_samples`` /
        ``trajectory``."""
        return np.asarray(self._native.final_attitude)

    @property
    def t_final_s(self) -> float:
        """Final simulation time, seconds."""
        return self._native.t_final_s

    @property
    def seed(self) -> int:
        """Master determinism seed the run used."""
        return self._native.seed

    # ── Navigation telemetry (one row per control tick, no terminal row) ──

    @property
    def nav_times_s(self) -> np.ndarray:
        """Navigation telemetry tick times, seconds."""
        return np.asarray(self._native.nav_times_s)

    @property
    def q_est(self) -> np.ndarray:
        """Estimated body-to-inertial attitude, ``m x 4`` scalar-first."""
        return np.asarray(self._native.q_est)

    @property
    def omega_est(self) -> np.ndarray:
        """Estimated body angular rate, ``m x 3`` rad/s."""
        return np.asarray(self._native.omega_est)

    @property
    def bias_est(self) -> np.ndarray | None:
        """Estimated gyro bias, ``m x 3`` rad/s; ``None`` for estimators
        without a covariance (PerfectNav)."""
        return self._optional(self._native.bias_est)

    @property
    def cov_diag(self) -> np.ndarray | None:
        """Error-state covariance diagonal, ``m x 6``; ``None`` for
        estimators without a covariance."""
        return self._optional(self._native.cov_diag)

    @property
    def attitude_err(self) -> np.ndarray | None:
        """True attitude error (rotation vector, estimate vs truth),
        ``m x 3`` rad; ``None`` for estimators without a covariance."""
        return self._optional(self._native.attitude_err)

    @property
    def nees(self) -> np.ndarray | None:
        """Normalized estimation error squared per tick; ``None`` for
        estimators without a covariance."""
        return self._optional(self._native.nees)

    # ── Raw sensor telemetry (rows on each sensor's due control ticks) ────

    @property
    def sensors(self) -> list:
        """Raw per-sensor measurement telemetry: a list of dicts, one per
        configured sensor, with keys ``id``, ``kind`` (``gyro`` /
        ``star_tracker`` / ``magnetometer`` / ``sun_sensor`` / ``orbit``),
        ``times_s`` (due control-tick times, seconds), ``valid`` (per-row
        bool array; ``False`` = the due sample dropped out and the
        measurement row repeats the last valid value — gate on ``valid``;
        for sensors sampling faster than the control tick each row
        reflects ONLY the tick-boundary sub-sample, while ``dropouts``
        records every sub-sample dropout, so the two can disagree —
        reconcile dropout statistics against ``dropouts``),
        plus the kind-specific measurement arrays in the BODY frame with SI
        units: gyro ``omega_meas_b_rad_s`` (``n x 3`` rad/s), star tracker
        ``q_meas_bi`` (``n x 4`` scalar-first Hamilton, body-to-inertial),
        magnetometer ``b_meas_b_t`` (``n x 3`` tesla), sun sensor
        ``sun_meas_b`` (``n x 3`` unit body direction), orbit
        ``r_meas_i_km`` / ``v_meas_i_km_s`` (``n x 3`` inertial km, km/s).
        Empty list = no sensors configured."""
        return list(self._native.sensors)

    # ── Event records ─────────────────────────────────────────────────────

    @property
    def mode_transitions(self) -> list:
        """Attitude-mode transitions as dicts with keys ``time_s``,
        ``from_mode``, ``to_mode``."""
        return list(self._native.mode_transitions)

    @property
    def desat_events(self) -> list:
        """Momentum desaturation events as dicts with keys
        ``start_time_s``, ``end_time_s``, ``delta_momentum_nms``."""
        return list(self._native.desat_events)

    @property
    def dropouts(self) -> list:
        """Sensor dropouts as dicts with keys ``t_s``, ``sensor``.

        This ledger records EVERY dropped sub-sample (sensors sampling
        faster than the control tick contribute one record per dropped
        interior sub-sample), so per-sensor counts here are the
        authoritative dropout statistics — the per-sensor ``valid`` masks
        in :attr:`sensors` reflect only tick-boundary sub-samples."""
        return list(self._native.dropouts)

    # ── Derived metrics ───────────────────────────────────────────────────

    @property
    def pointing_error_rad(self) -> np.ndarray:
        """Per-sample total pointing error, rad.

        Frozen formula (scalar-first Hamilton, body-to-inertial): with the
        error quaternion ``dq = conj(q_ref) ⊗ q_true`` (Hamilton product),
        the error angle is ``2 * arccos(clip(|dq_w|, -1, 1))`` — the
        absolute scalar part makes the angle independent of the q/-q
        double cover, and the clamp guards round-off outside ``[-1, 1]``.
        """
        q_ref = self.q_ref
        q_true = self.q_true
        # conj(q_ref): negate the vector part (scalar-first Hamilton).
        pw = q_ref[:, 0]
        px, py, pz = -q_ref[:, 1], -q_ref[:, 2], -q_ref[:, 3]
        qw, qx, qy, qz = q_true[:, 0], q_true[:, 1], q_true[:, 2], q_true[:, 3]
        # Scalar part of the Hamilton product conj(q_ref) ⊗ q_true.
        dq_w = pw * qw - px * qx - py * qy - pz * qz
        return 2.0 * np.arccos(np.clip(np.abs(dq_w), -1.0, 1.0))

    # ── Helpers ───────────────────────────────────────────────────────────

    @staticmethod
    def _optional(value) -> np.ndarray | None:
        """Pass an optional binding channel through as a NumPy array
        (``None`` stays ``None`` — the frozen empty-equals-absent
        convention)."""
        return None if value is None else np.asarray(value)
