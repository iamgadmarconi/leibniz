//! Relative-state computation between a target and a chaser — M8.
//!
//! Frame convention (frozen, see `rpo/mod.rs`): target-centered RSW/LVLH from
//! `LocalOrbitalBasis::rsw` (rows R radial, S along-track, W cross-track).
//! Translational quantities are km and km/s; [`PortRelativeState`] quantities
//! are SI meters — the km-to-meters factor `1e3` inside
//! [`PortRelativeState::compute`] is a named, documented conversion point.
//!
//! Quaternions are scalar-first Hamilton `[qw, qx, qy, qz]`, body-to-inertial
//! (single home `math/numerics/quaternion.rs`).

use crate::{
    environment::frames::LocalOrbitalBasis,
    math::numerics::{
        math::{add3, cross3, dot3, is_finite_vec3, norm3, normalize3, scale3, sub3},
        quaternion::{
            QUAT_IDENTITY, Quat, quat_canonicalize, quat_conj, quat_mul, quat_normalize,
            quat_rotate, quat_rotate_inv,
        },
    },
    mission::spacecraft::DockingPort,
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Minimum target position norm (km) for a well-defined RSW/LVLH frame.
const MIN_TARGET_RADIUS_KM: f64 = 1e-6;
/// Minimum target specific angular momentum norm (km^2/s) for a well-defined
/// RSW/LVLH frame.
const MIN_TARGET_ANGULAR_MOMENTUM: f64 = 1e-12;
/// Minimum range (km) below which the range rate is reported as zero.
const MIN_RANGE_KM: f64 = 1e-12;
/// Minimum norm of a roll-reference vector projected onto the plane
/// perpendicular to the approach axis.
const MIN_ROLL_PROJECTION: f64 = 1e-9;

/// Validate the translational inputs and return the normalized quaternions.
///
/// Shared by [`RelativeState::compute`] and [`PortRelativeState::compute`].
#[allow(
    clippy::too_many_arguments,
    reason = "The named domain operation keeps validated physical inputs explicit; grouping them would obscure the contract."
)]
fn validate_inputs(
    target_r_km: [f64; 3],
    target_v_km_s: [f64; 3],
    chaser_r_km: [f64; 3],
    chaser_v_km_s: [f64; 3],
    target_q_bi: Quat,
    target_omega_b_rad_s: [f64; 3],
    chaser_q_bi: Quat,
    chaser_omega_b_rad_s: [f64; 3],
) -> LeibnizResult<(Quat, Quat)> {
    for (label, v) in [
        ("target position", target_r_km),
        ("target velocity", target_v_km_s),
        ("chaser position", chaser_r_km),
        ("chaser velocity", chaser_v_km_s),
        ("target angular rate", target_omega_b_rad_s),
        ("chaser angular rate", chaser_omega_b_rad_s),
    ] {
        if !is_finite_vec3(v) {
            return Err(LeibnizError::validation(format!(
                "relative state: {label} must be finite, got {v:?}"
            )));
        }
    }

    // Keep RPO-specific tolerance diagnostics ahead of the fallible shared
    // basis constructor so callers receive the relevant target-state error.
    if norm3(target_r_km) <= MIN_TARGET_RADIUS_KM {
        return Err(LeibnizError::validation(format!(
            "relative state: target position norm {} km is below {} km; \
             the RSW/LVLH frame is undefined",
            norm3(target_r_km),
            MIN_TARGET_RADIUS_KM,
        )));
    }
    let h_km2_s = cross3(target_r_km, target_v_km_s);
    if norm3(h_km2_s) <= MIN_TARGET_ANGULAR_MOMENTUM {
        return Err(LeibnizError::validation(format!(
            "relative state: target angular momentum norm {} km^2/s is below {}; \
             position and velocity are parallel so the RSW/LVLH frame is undefined",
            norm3(h_km2_s),
            MIN_TARGET_ANGULAR_MOMENTUM,
        )));
    }

    let q_t_n = quat_normalize(target_q_bi).ok_or_else(|| {
        LeibnizError::validation(format!(
            "relative state: degenerate target quaternion {target_q_bi:?}"
        ))
    })?;
    let q_c_n = quat_normalize(chaser_q_bi).ok_or_else(|| {
        LeibnizError::validation(format!(
            "relative state: degenerate chaser quaternion {chaser_q_bi:?}"
        ))
    })?;

    Ok((q_t_n, q_c_n))
}

/// Relative angular rate in the chaser body frame (rad/s).
///
/// `q_rel` maps chaser-body vectors to target-body vectors, so
/// `quat_rotate_inv(q_rel, ...)` maps target-body to chaser-body.
fn relative_body_rate(
    q_rel: Quat,
    target_omega_b_rad_s: [f64; 3],
    chaser_omega_b_rad_s: [f64; 3],
) -> [f64; 3] {
    sub3(
        chaser_omega_b_rad_s,
        quat_rotate_inv(q_rel, target_omega_b_rad_s),
    )
}

/// Chaser state relative to the target, expressed in the target LVLH frame
/// (translational) and target body frame (rotational).
///
/// Pure computed-output struct: all fields public, telemetry-output style.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RelativeState {
    /// Chaser position relative to the target in target LVLH (km).
    pub position_lvlh_km: [f64; 3],
    /// Chaser velocity relative to the target in target LVLH (km/s).
    pub velocity_lvlh_km_s: [f64; 3],
    /// Range between chaser and target (km).
    pub range_km: f64,
    /// Range rate (km/s), positive opening.
    pub range_rate_km_s: f64,
    /// Relative attitude quaternion (scalar-first Hamilton).
    ///
    /// Maps chaser-body vectors to target-body vectors:
    /// `v_targetbody = C(q_rel) v_chaserbody`.
    pub q_rel: Quat,
    /// Relative angular rate expressed in the chaser body frame (rad/s).
    pub omega_rel_b_rad_s: [f64; 3],
}

impl RelativeState {
    /// Compute the full relative state (translational + rotational) from
    /// inertial target/chaser states.
    ///
    /// Positions km, velocities km/s; quaternions body-to-inertial; angular
    /// rates rad/s in the respective body frames.
    ///
    /// The LVLH velocity uses the exact RSW transport rate for two-body
    /// motion, `omega_I = h / |r|^2` (transport theorem), rather than a
    /// finite-differenced rotation rate.
    #[allow(
        clippy::too_many_arguments,
        reason = "The named domain operation keeps validated physical inputs explicit; grouping them would obscure the contract."
    )]
    pub fn compute(
        target_r_km: [f64; 3],
        target_v_km_s: [f64; 3],
        chaser_r_km: [f64; 3],
        chaser_v_km_s: [f64; 3],
        target_q_bi: Quat,
        target_omega_b_rad_s: [f64; 3],
        chaser_q_bi: Quat,
        chaser_omega_b_rad_s: [f64; 3],
    ) -> LeibnizResult<Self> {
        let (q_t_n, q_c_n) = validate_inputs(
            target_r_km,
            target_v_km_s,
            chaser_r_km,
            chaser_v_km_s,
            target_q_bi,
            target_omega_b_rad_s,
            chaser_q_bi,
            chaser_omega_b_rad_s,
        )?;

        // Rows of C_LI are R, S, W in inertial coordinates, so
        // v_lvlh = C_LI * v_inertial.
        let c_li = LocalOrbitalBasis::rsw(target_r_km, target_v_km_s)?;

        let dr_i = sub3(chaser_r_km, target_r_km);
        let dv_i = sub3(chaser_v_km_s, target_v_km_s);

        // Exact RSW frame rate for two-body motion (transport theorem):
        // omega_I = (r x v) / |r|^2.
        let r_mag = norm3(target_r_km);
        let omega_i = scale3(cross3(target_r_km, target_v_km_s), 1.0 / (r_mag * r_mag));

        let position_lvlh_km = c_li.source_to_local(dr_i);
        let velocity_lvlh_km_s = c_li.source_to_local(sub3(dv_i, cross3(omega_i, dr_i)));

        let range_km = norm3(dr_i);
        let range_rate_km_s = if range_km > MIN_RANGE_KM {
            dot3(dr_i, dv_i) / range_km
        } else {
            0.0
        };

        // q_rel maps chaser-body vectors to target-body vectors:
        // v_targetbody = C(q_rel) v_chaserbody.
        let q_rel = quat_canonicalize(quat_mul(quat_conj(q_t_n), q_c_n));
        let omega_rel_b_rad_s =
            relative_body_rate(q_rel, target_omega_b_rad_s, chaser_omega_b_rad_s);

        Ok(Self {
            position_lvlh_km,
            velocity_lvlh_km_s,
            range_km,
            range_rate_km_s,
            q_rel,
            omega_rel_b_rad_s,
        })
    }

    /// Compute the translational-only relative state (attitude fields take
    /// neutral values).
    pub fn compute_translational(
        target_r_km: [f64; 3],
        target_v_km_s: [f64; 3],
        chaser_r_km: [f64; 3],
        chaser_v_km_s: [f64; 3],
    ) -> LeibnizResult<Self> {
        Self::compute(
            target_r_km,
            target_v_km_s,
            chaser_r_km,
            chaser_v_km_s,
            QUAT_IDENTITY,
            [0.0; 3],
            QUAT_IDENTITY,
            [0.0; 3],
        )
    }

    /// Relative state as `[x, y, z, vx, vy, vz]` in km and km/s (LVLH).
    ///
    /// Matches the frozen RSW ordering consumed by
    /// [`crate::dynamics::rpo::CwModel`] (`propagate`).
    pub fn lvlh_state6(&self) -> [f64; 6] {
        [
            self.position_lvlh_km[0],
            self.position_lvlh_km[1],
            self.position_lvlh_km[2],
            self.velocity_lvlh_km_s[0],
            self.velocity_lvlh_km_s[1],
            self.velocity_lvlh_km_s[2],
        ]
    }
}

/// Docking-port-to-docking-port relative state in SI meters.
///
/// Pure computed-output struct: all fields public, telemetry-output style.
/// The km-to-meters factor `1e3` inside [`PortRelativeState::compute`] is a
/// named, documented conversion point.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PortRelativeState {
    /// Offset along the target port boresight (m). Positive means the chaser
    /// port sits on the plus-boresight side of the target port.
    pub axial_offset_m: f64,
    /// Offset perpendicular to the target port boresight (m).
    pub lateral_offset_m: f64,
    /// Closing rate along the approach axis (m/s), positive closing.
    pub closing_rate_m_s: f64,
    /// Angular misalignment between port boresights (rad); zero when the
    /// chaser boresight is anti-parallel to the target boresight
    /// (docking-facing).
    pub misalignment_rad: f64,
    /// Roll error about the target port boresight (rad), signed.
    pub roll_error_rad: f64,
    /// Relative angular rate expressed in the chaser body frame (rad/s).
    pub omega_rel_b_rad_s: [f64; 3],
}

impl PortRelativeState {
    /// Compute the port-to-port relative state from inertial target/chaser
    /// states and the two docking ports.
    ///
    /// NAMED CONVERSION POINT (docking scale): port lever arms
    /// (`DockingPort::position_b_m`) are METERS in the body frame, while
    /// orbital states are km — lever arms are converted to km via `1e-3` for
    /// the geometry, and offsets/rates are reported in METERS via `1e3`.
    /// This is the single documented km-to-meters conversion point for M8.
    #[allow(
        clippy::too_many_arguments,
        reason = "The named domain operation keeps validated physical inputs explicit; grouping them would obscure the contract."
    )]
    pub fn compute(
        target_r_km: [f64; 3],
        target_v_km_s: [f64; 3],
        chaser_r_km: [f64; 3],
        chaser_v_km_s: [f64; 3],
        target_q_bi: Quat,
        target_omega_b_rad_s: [f64; 3],
        chaser_q_bi: Quat,
        chaser_omega_b_rad_s: [f64; 3],
        chaser_port: &DockingPort,
        target_port: &DockingPort,
    ) -> LeibnizResult<Self> {
        // Reuse RelativeState::compute for input validation and the shared
        // relative-body-rate term.
        let relative = RelativeState::compute(
            target_r_km,
            target_v_km_s,
            chaser_r_km,
            chaser_v_km_s,
            target_q_bi,
            target_omega_b_rad_s,
            chaser_q_bi,
            chaser_omega_b_rad_s,
        )?;
        // Normalized quaternions (validate_inputs already established both are
        // non-degenerate inside RelativeState::compute).
        let (q_t_n, q_c_n) = validate_inputs(
            target_r_km,
            target_v_km_s,
            chaser_r_km,
            chaser_v_km_s,
            target_q_bi,
            target_omega_b_rad_s,
            chaser_q_bi,
            chaser_omega_b_rad_s,
        )?;

        // Port inertial position: r_p = r + C_BI(q) * (p_b * 1e-3)  [km]
        // Port inertial velocity includes the rigid-body point-velocity term:
        // v_p = v + C_BI(q) * (omega_b x p_b) * 1e-3  [km/s]
        let port_state = |r_km: [f64; 3],
                          v_km_s: [f64; 3],
                          q_n: Quat,
                          omega_b: [f64; 3],
                          port: &DockingPort|
         -> ([f64; 3], [f64; 3]) {
            let p_b_m = port.position_b_m();
            // Named conversion: meters -> km (1e-3).
            let lever_km = scale3(p_b_m, 1e-3);
            let r_p = add3(r_km, quat_rotate(q_n, lever_km));
            // omega_b x p_b is m/s; scale by 1e-3 into km/s.
            let point_vel_km_s = scale3(quat_rotate(q_n, cross3(omega_b, p_b_m)), 1e-3);
            let v_p = add3(v_km_s, point_vel_km_s);
            (r_p, v_p)
        };

        let (r_pt, v_pt) = port_state(
            target_r_km,
            target_v_km_s,
            q_t_n,
            target_omega_b_rad_s,
            target_port,
        );
        let (r_pc, v_pc) = port_state(
            chaser_r_km,
            chaser_v_km_s,
            q_c_n,
            chaser_omega_b_rad_s,
            chaser_port,
        );

        let dp_i = sub3(r_pc, r_pt); // km
        let dvp_i = sub3(v_pc, v_pt); // km/s

        // Target port approach axis in inertial coordinates.
        let a_t = quat_rotate(q_t_n, target_port.boresight_b());

        // Named conversion: km -> meters (1e3), docking scale.
        let axial_km = dot3(dp_i, a_t);
        let axial_offset_m = 1e3 * axial_km;
        let lateral_offset_m = 1e3 * norm3(sub3(dp_i, scale3(a_t, axial_km)));
        // Positive when the chaser port moves toward the target port along
        // the approach axis.
        let closing_rate_m_s = -1e3 * dot3(dvp_i, a_t);

        // Misalignment: zero when the chaser boresight is anti-parallel to
        // the target boresight (docking-facing).
        let a_c = quat_rotate(q_c_n, chaser_port.boresight_b());
        let misalignment_rad = dot3(a_c, scale3(a_t, -1.0)).clamp(-1.0, 1.0).acos();

        // Roll error: signed angle about a_t between the two roll-reference
        // vectors projected onto the plane perpendicular to a_t.
        let r_ref_t = quat_rotate(q_t_n, target_port.reference_b());
        let r_ref_c = quat_rotate(q_c_n, chaser_port.reference_b());
        let project = |r_ref: [f64; 3], label: &str| -> LeibnizResult<[f64; 3]> {
            let projected = sub3(r_ref, scale3(a_t, dot3(r_ref, a_t)));
            if norm3(projected) < MIN_ROLL_PROJECTION {
                return Err(LeibnizError::validation(format!(
                    "port relative state: {label} port roll-reference vector is parallel \
                     to the approach axis (projection norm {} below {MIN_ROLL_PROJECTION})",
                    norm3(projected),
                )));
            }
            normalize3(projected).ok_or_else(|| {
                LeibnizError::validation(format!(
                    "port relative state: {label} port roll-reference projection is degenerate"
                ))
            })
        };
        let u = project(r_ref_t, "target")?;
        let w = project(r_ref_c, "chaser")?;
        let roll_error_rad = dot3(cross3(u, w), a_t).atan2(dot3(u, w));

        Ok(Self {
            axial_offset_m,
            lateral_offset_m,
            closing_rate_m_s,
            misalignment_rad,
            roll_error_rad,
            omega_rel_b_rad_s: relative.omega_rel_b_rad_s,
        })
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI};

    use super::*;
    use crate::math::numerics::quaternion::{
        quat_angle, quat_error, quat_from_axis_angle, quat_kinematics,
    };

    const MU_KM3_S2: f64 = 398600.4418;

    fn assert_vec3_close(actual: [f64; 3], expected: [f64; 3], tol: f64, label: &str) {
        for i in 0..3 {
            assert!(
                (actual[i] - expected[i]).abs() < tol,
                "{label}: component {i} differs: {} vs {} (delta {})",
                actual[i],
                expected[i],
                (actual[i] - expected[i]).abs()
            );
        }
    }

    /// Circular-orbit state at phase angle `phase` (equatorial).
    fn circular_state(radius_km: f64, phase: f64) -> ([f64; 3], [f64; 3]) {
        let v = (MU_KM3_S2 / radius_km).sqrt();
        let (s, c) = phase.sin_cos();
        ([radius_km * c, radius_km * s, 0.0], [-v * s, v * c, 0.0])
    }

    fn sample_orbit() -> ([f64; 3], [f64; 3]) {
        circular_state(7000.0, 0.0)
    }

    // -- (1) identical states -------------------------------------------------

    #[test]
    fn identical_chaser_and_target_gives_zero_relative_state() {
        let (r, v) = sample_orbit();
        let q = quat_from_axis_angle([0.3, -0.4, 0.5], 0.7).unwrap();
        let omega = [0.01, -0.02, 0.03];

        let rel = RelativeState::compute(r, v, r, v, q, omega, q, omega).unwrap();

        assert_vec3_close(rel.position_lvlh_km, [0.0; 3], 1e-15, "position");
        assert_vec3_close(rel.velocity_lvlh_km_s, [0.0; 3], 1e-15, "velocity");
        assert_eq!(rel.range_km, 0.0);
        assert_eq!(rel.range_rate_km_s, 0.0);
        assert!(
            quat_angle(quat_error(QUAT_IDENTITY, rel.q_rel)) < 1e-12,
            "q_rel should be identity, got {:?}",
            rel.q_rel
        );
        assert_vec3_close(rel.omega_rel_b_rad_s, [0.0; 3], 1e-15, "omega_rel");
    }

    // -- (2) radial / along-track offsets ------------------------------------

    #[test]
    fn radial_offset_maps_to_lvlh_x() {
        let (r_t, v_t) = sample_orbit();
        let d = 0.5;
        // r_hat = [1, 0, 0] for the sample orbit at phase 0.
        let r_c = [r_t[0] + d, r_t[1], r_t[2]];

        let rel = RelativeState::compute_translational(r_t, v_t, r_c, v_t).unwrap();

        assert_vec3_close(rel.position_lvlh_km, [d, 0.0, 0.0], 1e-12, "radial offset");
        assert_eq!(rel.q_rel, QUAT_IDENTITY);
        assert_eq!(rel.omega_rel_b_rad_s, [0.0; 3]);
    }

    #[test]
    fn leading_along_track_offset_gives_positive_y() {
        let (r_t, v_t) = sample_orbit();
        let d = 0.5;
        // s_hat = [0, 1, 0] for the sample orbit at phase 0 (velocity direction).
        let r_c = [r_t[0], r_t[1] + d, r_t[2]];

        let rel = RelativeState::compute_translational(r_t, v_t, r_c, v_t).unwrap();

        assert!(
            rel.position_lvlh_km[1] > 0.0,
            "leading offset should give positive y, got {:?}",
            rel.position_lvlh_km
        );
        assert!((rel.position_lvlh_km[1] - d).abs() < 1e-12);
    }

    // -- (3) exact transport-theorem test -------------------------------------

    #[test]
    fn same_circular_orbit_phase_offset_is_stationary_in_rsw() {
        let radius = 7000.0;
        let dphase = 0.01;
        let mut ranges = Vec::new();
        for phase in [0.0, 0.3] {
            let (r_t, v_t) = circular_state(radius, phase);
            let (r_c, v_c) = circular_state(radius, phase + dphase);
            let rel = RelativeState::compute_translational(r_t, v_t, r_c, v_c).unwrap();
            assert_vec3_close(
                rel.velocity_lvlh_km_s,
                [0.0; 3],
                1e-12,
                "co-orbiting relative velocity",
            );
            assert!(rel.range_rate_km_s.abs() < 1e-12);
            ranges.push(rel.range_km);
        }
        assert!(
            (ranges[0] - ranges[1]).abs() < 1e-12,
            "range should be constant, got {} vs {}",
            ranges[0],
            ranges[1]
        );
    }

    // -- (4) relative attitude -------------------------------------------------

    #[test]
    fn equal_attitudes_give_identity_q_rel() {
        let (r, v) = sample_orbit();
        let q = quat_from_axis_angle([1.0, 2.0, -0.5], 1.1).unwrap();
        let rel =
            RelativeState::compute(r, v, [r[0] + 1.0, r[1], r[2]], v, q, [0.0; 3], q, [0.0; 3])
                .unwrap();
        assert!(quat_angle(quat_error(QUAT_IDENTITY, rel.q_rel)) < 1e-12);
    }

    #[test]
    fn yawed_chaser_reproduces_axis_angle_q_rel() {
        let (r, v) = sample_orbit();
        let q_t = quat_from_axis_angle([0.2, 0.9, -0.3], 0.4).unwrap();
        let q_yaw = quat_from_axis_angle([0.0, 0.0, 1.0], FRAC_PI_2).unwrap();
        // Chaser yawed 90 deg about body z relative to the target.
        let q_c = quat_mul(q_t, q_yaw);

        let rel = RelativeState::compute(
            r,
            v,
            [r[0] + 1.0, r[1], r[2]],
            v,
            q_t,
            [0.0; 3],
            q_c,
            [0.0; 3],
        )
        .unwrap();

        assert!(
            quat_angle(quat_error(q_yaw, rel.q_rel)) < 1e-12,
            "q_rel {:?} should match yaw quaternion {q_yaw:?}",
            rel.q_rel
        );
    }

    #[test]
    fn same_attitude_and_body_rate_gives_zero_omega_rel() {
        let (r, v) = sample_orbit();
        let q = quat_from_axis_angle([0.1, -0.7, 0.7], 2.0).unwrap();
        let omega = [0.02, -0.01, 0.005];
        let rel =
            RelativeState::compute(r, v, [r[0] + 1.0, r[1], r[2]], v, q, omega, q, omega).unwrap();
        assert_vec3_close(rel.omega_rel_b_rad_s, [0.0; 3], 1e-15, "omega_rel");
    }

    // -- (5) rejections ---------------------------------------------------------

    #[test]
    fn rejects_degenerate_inputs() {
        let (r, v) = sample_orbit();

        // Zero target position.
        assert!(matches!(
            RelativeState::compute_translational([0.0; 3], v, r, v),
            Err(LeibnizError::Validation(_))
        ));

        // Zero angular momentum (r parallel to v).
        assert!(matches!(
            RelativeState::compute_translational(r, scale3(r, 1e-3), r, v),
            Err(LeibnizError::Validation(_))
        ));

        // NaN components.
        assert!(matches!(
            RelativeState::compute_translational([f64::NAN, 0.0, 0.0], v, r, v),
            Err(LeibnizError::Validation(_))
        ));
        assert!(matches!(
            RelativeState::compute_translational(r, v, r, [0.0, f64::NAN, 0.0]),
            Err(LeibnizError::Validation(_))
        ));

        // Zero-norm quaternion.
        assert!(matches!(
            RelativeState::compute(r, v, r, v, [0.0; 4], [0.0; 3], QUAT_IDENTITY, [0.0; 3],),
            Err(LeibnizError::Validation(_))
        ));
        assert!(matches!(
            RelativeState::compute(r, v, r, v, QUAT_IDENTITY, [0.0; 3], [0.0; 4], [0.0; 3],),
            Err(LeibnizError::Validation(_))
        ));
    }

    // -- (6) aligned docking geometry -------------------------------------------

    /// Unit boresight/reference, mutually orthogonal (within 1e-12), non-empty
    /// name — valid under the stricter mission-docking-payload validation.
    fn port_x(name: &str, position_b_m: [f64; 3]) -> DockingPort {
        DockingPort::new(name, position_b_m, [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]).unwrap()
    }

    #[test]
    fn aligned_docking_geometry() {
        let (r_t, v_t) = sample_orbit();
        let q_t = QUAT_IDENTITY;
        // Target port boresight body/inertial x, reference body/inertial y.
        let target_port = port_x("target-port", [0.0; 3]);
        // Chaser rotated 180 deg about y: body x -> inertial -x (anti-parallel
        // boresight), body y -> inertial y (roll-aligned reference).
        let q_c = quat_from_axis_angle([0.0, 1.0, 0.0], PI).unwrap();
        let chaser_port = port_x("chaser-port", [0.0; 3]);
        // Chaser 10 m along the target port axis (inertial x).
        let r_c = [r_t[0] + 10.0e-3, r_t[1], r_t[2]];

        let port_rel = PortRelativeState::compute(
            r_t,
            v_t,
            r_c,
            v_t,
            q_t,
            [0.0; 3],
            q_c,
            [0.0; 3],
            &chaser_port,
            &target_port,
        )
        .unwrap();

        assert!((port_rel.axial_offset_m - 10.0).abs() < 1e-9);
        assert!(port_rel.lateral_offset_m.abs() < 1e-9);
        assert!(port_rel.misalignment_rad.abs() < 1e-9);
        assert!(port_rel.roll_error_rad.abs() < 1e-9);

        // Pure approach velocity v (km/s) along the axis toward the target
        // port: closing_rate_m_s = +1e3 * v.
        let v_approach_km_s = 2e-3;
        let v_c = [v_t[0] - v_approach_km_s, v_t[1], v_t[2]];
        let closing = PortRelativeState::compute(
            r_t,
            v_t,
            r_c,
            v_c,
            q_t,
            [0.0; 3],
            q_c,
            [0.0; 3],
            &chaser_port,
            &target_port,
        )
        .unwrap();
        assert!(
            (closing.closing_rate_m_s - 1e3 * v_approach_km_s).abs() < 1e-9,
            "closing rate {} should be {}",
            closing.closing_rate_m_s,
            1e3 * v_approach_km_s
        );

        // Rolling the chaser 45 deg about the port axis gives roll = pi/4.
        let a_t = [1.0, 0.0, 0.0];
        let q_roll = quat_from_axis_angle(a_t, FRAC_PI_4).unwrap();
        let q_c_rolled = quat_mul(q_roll, q_c);
        let rolled = PortRelativeState::compute(
            r_t,
            v_t,
            r_c,
            v_t,
            q_t,
            [0.0; 3],
            q_c_rolled,
            [0.0; 3],
            &chaser_port,
            &target_port,
        )
        .unwrap();
        assert!(
            (rolled.roll_error_rad - FRAC_PI_4).abs() < 1e-9,
            "roll error {} should be pi/4",
            rolled.roll_error_rad
        );
    }

    // -- (7) point-velocity term -------------------------------------------------

    /// Exact attitude propagation for a constant body rate: the
    /// quat-kinematics-consistent rotation is q(t) = q0 * exp(omega t / 2),
    /// i.e. a body-frame axis-angle rotation by |omega| t.
    fn propagate_attitude(q0: Quat, omega_b: [f64; 3], dt: f64) -> Quat {
        let rate = norm3(omega_b);
        if rate * dt.abs() < 1e-300 {
            return q0;
        }
        let axis = scale3(omega_b, 1.0 / rate);
        quat_mul(q0, quat_from_axis_angle(axis, rate * dt).unwrap())
    }

    #[test]
    fn propagate_attitude_is_quat_kinematics_consistent() {
        // Sanity-check the test helper against the frozen kinematics:
        // dq/dt = quat_kinematics(q, omega_b).
        let q0 = quat_from_axis_angle([0.3, 0.2, -0.9], 0.6).unwrap();
        let omega = [0.02, -0.01, 0.015];
        let h = 1e-6;
        let q_plus = propagate_attitude(q0, omega, h);
        let q_minus = propagate_attitude(q0, omega, -h);
        let qdot_expected = quat_kinematics(q0, omega);
        for i in 0..4 {
            let fd = (q_plus[i] - q_minus[i]) / (2.0 * h);
            assert!(
                (fd - qdot_expected[i]).abs() < 1e-9,
                "component {i}: fd {fd} vs kinematics {}",
                qdot_expected[i]
            );
        }
    }

    #[test]
    fn closing_rate_includes_point_velocity_term() {
        let (r_t0, v_t0) = sample_orbit();
        // Spinning target about body x with a lever-armed port whose boresight
        // is body z: the point-velocity term has a component along the
        // approach axis (omega x p_b = [0, 0.02, 0.01] m/s, 0.01 along z).
        let omega_t = [0.02, 0.0, 0.0];
        let q_t0 = QUAT_IDENTITY;
        let lever_b_m = [2.0, 0.5, -1.0];
        let target_port =
            DockingPort::new("target-port", lever_b_m, [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]).unwrap();

        // Static chaser (port at body origin) placed 20 m from the target
        // port, exactly along the target port boresight a_t = inertial z at
        // t=0, so -d|dp|/dt equals the closing rate exactly at t=0.
        let q_c = quat_from_axis_angle([1.0, 0.0, 0.0], PI).unwrap();
        let chaser_port =
            DockingPort::new("chaser-port", [0.0; 3], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]).unwrap();
        let separation_km = 20.0e-3;
        let r_c0 = [
            r_t0[0] + lever_b_m[0] * 1e-3,
            r_t0[1] + lever_b_m[1] * 1e-3,
            r_t0[2] + lever_b_m[2] * 1e-3 + separation_km,
        ];
        let v_c0 = v_t0;

        // State family over t: linear translational motion (v exact derivative
        // of r) and exact constant-body-rate attitude propagation.
        let compute_at = |t: f64| {
            let r_t = [
                r_t0[0] + v_t0[0] * t,
                r_t0[1] + v_t0[1] * t,
                r_t0[2] + v_t0[2] * t,
            ];
            let r_c = [
                r_c0[0] + v_c0[0] * t,
                r_c0[1] + v_c0[1] * t,
                r_c0[2] + v_c0[2] * t,
            ];
            let q_t = propagate_attitude(q_t0, omega_t, t);
            PortRelativeState::compute(
                r_t,
                v_t0,
                r_c,
                v_c0,
                q_t,
                omega_t,
                q_c,
                [0.0; 3],
                &chaser_port,
                &target_port,
            )
            .unwrap()
        };

        let h = 0.1;
        let now = compute_at(0.0);
        let plus = compute_at(h);
        let minus = compute_at(-h);

        // Port separation norm is basis-independent: |dp| = hypot(axial,
        // lateral). Closing rate is minus its central finite difference.
        let separation_m = |s: &PortRelativeState| s.axial_offset_m.hypot(s.lateral_offset_m);
        let fd_closing = -(separation_m(&plus) - separation_m(&minus)) / (2.0 * h);
        assert!(
            (now.closing_rate_m_s - fd_closing).abs() < 1e-6,
            "closing rate {} vs finite difference {} (delta {})",
            now.closing_rate_m_s,
            fd_closing,
            (now.closing_rate_m_s - fd_closing).abs()
        );
        // The point-velocity term must actually contribute: translational
        // velocities are identical, so the closing rate comes from spin alone.
        // (omega x p_b)_z = 0.02 * 0.5 = 0.01 m/s toward the chaser port.
        assert!(
            (now.closing_rate_m_s - 0.01).abs() < 1e-12,
            "expected 0.01 m/s point-velocity closing rate, got {}",
            now.closing_rate_m_s
        );
    }

    // -- misc --------------------------------------------------------------------

    #[test]
    fn lvlh_state6_packs_position_then_velocity() {
        let (r_t, v_t) = sample_orbit();
        let r_c = [r_t[0] + 0.1, r_t[1] + 0.2, r_t[2] + 0.3];
        let v_c = [v_t[0] + 0.001, v_t[1] - 0.002, v_t[2] + 0.003];
        let rel = RelativeState::compute_translational(r_t, v_t, r_c, v_c).unwrap();
        let packed = rel.lvlh_state6();
        assert_eq!(&packed[..3], &rel.position_lvlh_km);
        assert_eq!(&packed[3..], &rel.velocity_lvlh_km_s);
    }

    #[test]
    fn roll_reference_parallel_to_approach_axis_is_rejected() {
        let (r_t, v_t) = sample_orbit();
        // Reference orthogonal to boresight in the body frame, but the chaser
        // attitude maps it parallel to a_t? Instead, build a target port whose
        // reference is orthogonal in body axes while the CHASER reference maps
        // onto the approach axis: rotate the chaser so its reference vector
        // (body y) lands on inertial x = a_t.
        let target_port = port_x("target-port", [0.0; 3]);
        // Chaser body y -> inertial x: rotate -90 deg about z maps y to x.
        let q_c = quat_from_axis_angle([0.0, 0.0, 1.0], -FRAC_PI_2).unwrap();
        let chaser_port = port_x("chaser-port", [0.0; 3]);
        let r_c = [r_t[0] + 10.0e-3, r_t[1], r_t[2]];

        let result = PortRelativeState::compute(
            r_t,
            v_t,
            r_c,
            v_t,
            QUAT_IDENTITY,
            [0.0; 3],
            q_c,
            [0.0; 3],
            &chaser_port,
            &target_port,
        );
        assert!(matches!(result, Err(LeibnizError::Validation(_))));
    }
}
