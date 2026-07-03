//! Pointing guidance modes (M6): sun pointing, ground target tracking, and
//! velocity-aligned pointing.
//!
//! All three modes are TRIAD-style constructions over a primary inertial
//! direction `d_i` (mapped onto `boresight_b` exactly) and a secondary
//! inertial direction `h_i` resolving the roll degree of freedom (mapped
//! onto `secondary_b` as closely as possible). The single-home TRIAD solver
//! [`crate::adcs::estimation::triad_attitude`] is reused; it is never
//! reimplemented here.
//!
//! FROZEN conventions: scalar-first Hamilton quaternion `[qw, qx, qy, qz]`,
//! body-to-inertial; rotational SI units (rad, rad/s); translational km,
//! km/s. Frozen mode ids: `sun_pointing`, `ground_target_track`,
//! `velocity_aligned`.

use super::{AttitudeGuidance, AttitudeReference, GuidanceContext};
use crate::{
    adcs::estimation::triad_attitude,
    math::numerics::{
        math::{cross3, dot3, is_finite_vec3, norm3, scale3, sub3},
        quaternion::{Quat, quat_canonicalize, quat_error, quat_rotation_vector},
    },
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        validation::require_finite,
    },
};

/// Maximum allowed deviation of a configured body axis norm from unity, and
/// maximum allowed |dot| between the boresight and secondary axes (mirrors
/// the `CmgSpec` orthogonality guard in `mission/attitude.rs`).
const AXIS_TOL: f64 = 1e-9;

/// Half step (s) of the FROZEN central finite difference used by
/// [`GroundTargetTrack`] to derive `omega_ref_b_rad_s`.
const GROUND_TRACK_RATE_HALF_STEP_S: f64 = 0.1;

/// Validate a boresight/secondary body-axis pair: finite components, unit
/// norm within [`AXIS_TOL`], mutually orthogonal within [`AXIS_TOL`].
fn validate_pointing_axes(
    boresight_b: [f64; 3],
    secondary_b: [f64; 3],
    mode: &str,
) -> LeibnizResult<()> {
    for (axis, label) in [(boresight_b, "boresight_b"), (secondary_b, "secondary_b")] {
        if !is_finite_vec3(axis) {
            return Err(LeibnizError::validation(format!(
                "{mode} {label} components must be finite"
            )));
        }
        if (norm3(axis) - 1.0).abs() > AXIS_TOL {
            return Err(LeibnizError::validation(format!(
                "{mode} {label} must be a unit vector within {AXIS_TOL:e}"
            )));
        }
    }
    if dot3(boresight_b, secondary_b).abs() > AXIS_TOL {
        return Err(LeibnizError::validation(format!(
            "{mode} boresight_b must be orthogonal to secondary_b within {AXIS_TOL:e}"
        )));
    }
    Ok(())
}

/// Unit orbit-normal direction `cross(r, v) / |cross(r, v)|`, with the same
/// degenerate-geometry guards as `LvlhHold` (finite inputs, non-rectilinear
/// geometry). `mode` labels validation errors.
fn orbit_normal_unit(r: [f64; 3], v: [f64; 3], mode: &str) -> LeibnizResult<[f64; 3]> {
    if !is_finite_vec3(r) || !is_finite_vec3(v) {
        return Err(LeibnizError::validation(format!(
            "{mode} guidance requires finite orbit position and velocity"
        )));
    }
    let h = cross3(r, v);
    let h_norm = norm3(h);
    if h_norm <= 1e-12 {
        return Err(LeibnizError::validation(format!(
            "{mode} guidance rejects rectilinear geometry (|r x v| <= 1e-12 km^2/s)"
        )));
    }
    Ok(scale3(h, 1.0 / h_norm))
}

/// Sun-pointing guidance: align `boresight_b` with the spacecraft-to-sun
/// direction, `secondary_b` resolving the roll degree of freedom toward the
/// orbit normal. Internal representation is owned by the m6-guidance-slew
/// package.
///
/// The M5 analytic sun model is a fixed inertial direction, so the
/// reference attitude is (piecewise) inertially fixed and
/// `omega_ref = alpha_ref = 0` exactly.
pub struct SunPointing {
    /// Body axis pointed at the sun (unit).
    boresight_b: [f64; 3],
    /// Body axis resolving the roll DOF (unit, orthogonal to boresight).
    secondary_b: [f64; 3],
}

impl SunPointing {
    /// New sun-pointing mode: `boresight_b` is the body axis to point at
    /// the sun, `secondary_b` the body axis resolving the roll DOF.
    ///
    /// Both axes must be finite, unit within 1e-9, and mutually orthogonal
    /// within 1e-9.
    pub fn new(boresight_b: [f64; 3], secondary_b: [f64; 3]) -> LeibnizResult<Self> {
        validate_pointing_axes(boresight_b, secondary_b, "sun pointing")?;
        Ok(Self {
            boresight_b,
            secondary_b,
        })
    }
}

impl AttitudeGuidance for SunPointing {
    fn mode_id(&self) -> &'static str {
        "sun_pointing"
    }

    fn reference(&self, ctx: &GuidanceContext<'_>) -> LeibnizResult<AttitudeReference> {
        // Self-guard: the request-level pairing check (sun mode requires a
        // sun model) lives in the integration package, but the mode must
        // fail explicitly on its own too — never silently hold identity.
        let d_i = ctx.sun_direction_i.ok_or_else(|| {
            LeibnizError::validation(
                "sun pointing guidance requires a sun model: the guidance \
                 context carries no sun direction (sun_direction_i is None)",
            )
        })?;
        let h_i = orbit_normal_unit(ctx.orbit_r_i_km, ctx.orbit_v_i_km_s, "sun pointing")?;
        let q_ri = quat_canonicalize(triad_attitude(
            self.boresight_b,
            self.secondary_b,
            d_i,
            h_i,
        )?);
        Ok(AttitudeReference {
            q_ri,
            // The M5 analytic sun is a fixed inertial direction; the
            // reference rotates only through the slowly varying orbit
            // normal, absorbed by feedback (documented v1 decision).
            omega_ref_b_rad_s: [0.0; 3],
            alpha_ref_b_rad_s2: [0.0; 3],
        })
    }
}

/// Velocity-aligned guidance: align `boresight_b` with the inertial
/// velocity direction, `secondary_b` resolving the roll degree of freedom
/// toward the orbit normal. Internal representation is owned by the
/// m6-guidance-slew package.
///
/// First-order approximation: `omega_ref = alpha_ref = 0`; the orbital-rate
/// rotation of the velocity direction is absorbed by feedback.
pub struct VelocityAligned {
    /// Body axis aligned with the velocity (unit).
    boresight_b: [f64; 3],
    /// Body axis resolving the roll DOF (unit, orthogonal to boresight).
    secondary_b: [f64; 3],
}

impl VelocityAligned {
    /// New velocity-aligned mode: `boresight_b` is the body axis to align
    /// with the velocity, `secondary_b` the body axis resolving the roll
    /// DOF.
    ///
    /// Both axes must be finite, unit within 1e-9, and mutually orthogonal
    /// within 1e-9.
    pub fn new(boresight_b: [f64; 3], secondary_b: [f64; 3]) -> LeibnizResult<Self> {
        validate_pointing_axes(boresight_b, secondary_b, "velocity aligned")?;
        Ok(Self {
            boresight_b,
            secondary_b,
        })
    }
}

impl AttitudeGuidance for VelocityAligned {
    fn mode_id(&self) -> &'static str {
        "velocity_aligned"
    }

    fn reference(&self, ctx: &GuidanceContext<'_>) -> LeibnizResult<AttitudeReference> {
        let v = ctx.orbit_v_i_km_s;
        if !is_finite_vec3(v) {
            return Err(LeibnizError::validation(
                "velocity aligned guidance requires a finite orbit velocity",
            ));
        }
        let speed = norm3(v);
        if speed <= 1e-9 {
            return Err(LeibnizError::validation(
                "velocity aligned guidance rejects a degenerate velocity \
                 (|v| <= 1e-9 km/s)",
            ));
        }
        let d_i = scale3(v, 1.0 / speed);
        let h_i = orbit_normal_unit(ctx.orbit_r_i_km, v, "velocity aligned")?;
        let q_ri = quat_canonicalize(triad_attitude(
            self.boresight_b,
            self.secondary_b,
            d_i,
            h_i,
        )?);
        Ok(AttitudeReference {
            q_ri,
            // First-order approximation: the velocity direction rotates at
            // the orbital rate; feedback absorbs it (documented).
            omega_ref_b_rad_s: [0.0; 3],
            alpha_ref_b_rad_s2: [0.0; 3],
        })
    }
}

/// Ground-target-tracking guidance: point `boresight_b` at a fixed
/// body-surface target on a rotating spherical central body, `secondary_b`
/// resolving the roll degree of freedom toward the velocity direction.
/// Internal representation is owned by the m6-guidance-slew package.
///
/// FROZEN rate model: `omega_ref_b_rad_s` is a central finite difference of
/// the full attitude construction with half step 0.1 s, evaluated on the
/// LINEARIZED spacecraft state `r(t ± h) = r ± h v` (v held constant) with
/// the target rotated analytically — a named first-order approximation of
/// the true relative motion; `alpha_ref = 0`.
pub struct GroundTargetTrack {
    /// Body axis pointed at the target (unit).
    boresight_b: [f64; 3],
    /// Body axis resolving the roll DOF (unit, orthogonal to boresight).
    secondary_b: [f64; 3],
    /// Target geocentric latitude, rad, in `[-pi/2, pi/2]`.
    target_lat_rad: f64,
    /// Target longitude, rad.
    target_lon_rad: f64,
    /// Spherical central-body radius, km.
    body_radius_km: f64,
    /// Central-body rotation rate, rad/s.
    rotation_rate_rad_s: f64,
    /// Greenwich sidereal angle at t = 0, rad.
    gmst0_rad: f64,
}

impl GroundTargetTrack {
    /// New ground-target-tracking mode over a spherical rotating central
    /// body: target at geocentric latitude/longitude (rad), body radius
    /// (km), rotation rate (rad/s), and Greenwich sidereal angle at t = 0
    /// (rad).
    ///
    /// Validation: axes finite/unit/orthogonal within 1e-9; latitude in
    /// `[-pi/2, pi/2]`; longitude, rotation rate, and gmst0 finite; radius
    /// strictly positive finite.
    pub fn new(
        boresight_b: [f64; 3],
        secondary_b: [f64; 3],
        target_lat_rad: f64,
        target_lon_rad: f64,
        body_radius_km: f64,
        rotation_rate_rad_s: f64,
        gmst0_rad: f64,
    ) -> LeibnizResult<Self> {
        validate_pointing_axes(boresight_b, secondary_b, "ground target track")?;
        if !target_lat_rad.is_finite()
            || !(-std::f64::consts::FRAC_PI_2..=std::f64::consts::FRAC_PI_2)
                .contains(&target_lat_rad)
        {
            return Err(LeibnizError::validation(
                "ground target track target_lat_rad must lie in [-pi/2, pi/2]",
            ));
        }
        require_finite(target_lon_rad, "ground target track target_lon_rad")?;
        if !body_radius_km.is_finite() || body_radius_km <= 0.0 {
            return Err(LeibnizError::validation(
                "ground target track body_radius_km must be positive and finite",
            ));
        }
        require_finite(
            rotation_rate_rad_s,
            "ground target track rotation_rate_rad_s",
        )?;
        require_finite(gmst0_rad, "ground target track gmst0_rad")?;
        Ok(Self {
            boresight_b,
            secondary_b,
            target_lat_rad,
            target_lon_rad,
            body_radius_km,
            rotation_rate_rad_s,
            gmst0_rad,
        })
    }

    /// Inertial target position at time `t` (s): the fixed ECEF target
    /// vector rotated analytically about +z by
    /// `theta = gmst0 + rotation_rate * t`.
    fn target_position_i_km(&self, t_s: f64) -> [f64; 3] {
        let theta = self.gmst0_rad + self.rotation_rate_rad_s * t_s;
        let (sin_lat, cos_lat) = self.target_lat_rad.sin_cos();
        let (sin_lon, cos_lon) = self.target_lon_rad.sin_cos();
        let e = [
            self.body_radius_km * cos_lat * cos_lon,
            self.body_radius_km * cos_lat * sin_lon,
            self.body_radius_km * sin_lat,
        ];
        let (sin_theta, cos_theta) = theta.sin_cos();
        [
            e[0] * cos_theta - e[1] * sin_theta,
            e[0] * sin_theta + e[1] * cos_theta,
            e[2],
        ]
    }

    /// Full TRIAD attitude construction at time `t` for spacecraft position
    /// `r_sc` (km) and velocity `v` (km/s): `d_i` toward the target, `h_i`
    /// along the velocity.
    fn attitude_at(&self, t_s: f64, r_sc_km: [f64; 3], v_km_s: [f64; 3]) -> LeibnizResult<Quat> {
        if !is_finite_vec3(r_sc_km) || !is_finite_vec3(v_km_s) {
            return Err(LeibnizError::validation(
                "ground target track guidance requires finite orbit position \
                 and velocity",
            ));
        }
        let los = sub3(self.target_position_i_km(t_s), r_sc_km);
        let range = norm3(los);
        if range <= 1e-6 {
            return Err(LeibnizError::validation(
                "ground target track guidance rejects a degenerate \
                 spacecraft-to-target range (|r_target - r_sc| <= 1e-6 km)",
            ));
        }
        let d_i = scale3(los, 1.0 / range);
        let speed = norm3(v_km_s);
        if speed <= 1e-9 {
            return Err(LeibnizError::validation(
                "ground target track guidance rejects a degenerate velocity \
                 (|v| <= 1e-9 km/s)",
            ));
        }
        let h_i = scale3(v_km_s, 1.0 / speed);
        // triad_attitude rejects near-parallel pairs; wrap its error with
        // the mode name so failures are attributable.
        let q = triad_attitude(self.boresight_b, self.secondary_b, d_i, h_i)
            .map_err(|e| LeibnizError::validation(format!("ground target track guidance: {e}")))?;
        Ok(quat_canonicalize(q))
    }
}

impl AttitudeGuidance for GroundTargetTrack {
    fn mode_id(&self) -> &'static str {
        "ground_target_track"
    }

    fn reference(&self, ctx: &GuidanceContext<'_>) -> LeibnizResult<AttitudeReference> {
        let t = ctx.t_s;
        let r = ctx.orbit_r_i_km;
        let v = ctx.orbit_v_i_km_s;
        let q_ri = self.attitude_at(t, r, v)?;

        // FROZEN rate model: central finite difference with h = 0.1 s on
        // the linearized spacecraft state r(t ± h) = r ± h v (v held
        // constant; named first-order approximation), target rotated
        // analytically.
        let h = GROUND_TRACK_RATE_HALF_STEP_S;
        let r_minus = sub3(r, scale3(v, h));
        let r_plus = [r[0] + h * v[0], r[1] + h * v[1], r[2] + h * v[2]];
        let q_minus = self.attitude_at(t - h, r_minus, v)?;
        let q_plus = self.attitude_at(t + h, r_plus, v)?;
        let dq = quat_error(q_minus, q_plus);
        let omega_ref_b_rad_s = scale3(quat_rotation_vector(dq), 1.0 / (2.0 * h));

        Ok(AttitudeReference {
            q_ri,
            omega_ref_b_rad_s,
            alpha_ref_b_rad_s2: [0.0; 3],
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        adcs::estimation::NavigationState,
        math::numerics::{
            math::normalize3,
            quaternion::{QUAT_IDENTITY, quat_to_dcm},
        },
    };

    const MU_EARTH_KM3_S2: f64 = 398600.4418;

    fn nav_stub() -> NavigationState {
        NavigationState {
            t_s: 0.0,
            q_bi: QUAT_IDENTITY,
            omega_b_rad_s: [0.0; 3],
            gyro_bias_rad_s: None,
            covariance: None,
        }
    }

    fn circular_orbit_rv() -> ([f64; 3], [f64; 3]) {
        let radius_km = 7000.0;
        (
            [radius_km, 0.0, 0.0],
            [0.0, (MU_EARTH_KM3_S2 / radius_km).sqrt(), 0.0],
        )
    }

    fn ctx_with_sun<'a>(
        nav: &'a NavigationState,
        t_s: f64,
        r_km: [f64; 3],
        v_km_s: [f64; 3],
        sun: Option<[f64; 3]>,
    ) -> GuidanceContext<'a> {
        GuidanceContext {
            t_s,
            nav,
            orbit_r_i_km: r_km,
            orbit_v_i_km_s: v_km_s,
            sun_direction_i: sun,
            target: None,
        }
    }

    /// Boresight column of C_BI(q): the boresight body axis expressed on
    /// inertial axes, for a body-axis-aligned boresight.
    fn boresight_direction_i(q: Quat, boresight_b: [f64; 3]) -> [f64; 3] {
        crate::math::numerics::quaternion::quat_rotate(q, boresight_b)
    }

    // -------------------------------------------------------------------
    // (a) SunPointing
    // -------------------------------------------------------------------

    #[test]
    fn sun_pointing_maps_boresight_onto_sun_direction() {
        let sun = normalize3([1.0, 2.0, 3.0]).expect("sun normalizes");
        let (r_km, v_km_s) = circular_orbit_rv();
        let nav = nav_stub();
        let ctx = ctx_with_sun(&nav, 0.0, r_km, v_km_s, Some(sun));

        let boresight_b = [1.0, 0.0, 0.0];
        let mode = SunPointing::new(boresight_b, [0.0, 1.0, 0.0]).expect("valid axes");
        assert_eq!(mode.mode_id(), "sun_pointing");

        let reference = mode.reference(&ctx).expect("sun reference");
        // Same column-identity check style as
        // lvlh_generic_state_matches_rsw_oracle: the boresight body axis
        // expressed in inertial axes must equal the sun direction.
        let c_bi = quat_to_dcm(reference.q_ri);
        for (i, row) in c_bi.iter().enumerate() {
            assert!(
                (row[0] - sun[i]).abs() <= 1e-12,
                "C_BI[{i}][0] = {} must equal sun[{i}] = {} within 1e-12",
                row[0],
                sun[i]
            );
        }
        assert_eq!(reference.omega_ref_b_rad_s, [0.0; 3]);
        assert_eq!(reference.alpha_ref_b_rad_s2, [0.0; 3]);
    }

    #[test]
    fn sun_pointing_missing_sun_is_a_validation_error_naming_sun() {
        let (r_km, v_km_s) = circular_orbit_rv();
        let nav = nav_stub();
        let ctx = ctx_with_sun(&nav, 0.0, r_km, v_km_s, None);

        let mode = SunPointing::new([1.0, 0.0, 0.0], [0.0, 1.0, 0.0]).expect("valid axes");
        match mode.reference(&ctx) {
            Err(LeibnizError::Validation(message)) => {
                assert!(
                    message.contains("sun"),
                    "message must name the sun model, got: {message}"
                );
            }
            other => panic!("expected a validation error, got {other:?}"),
        }
    }

    #[test]
    fn sun_pointing_rejects_non_orthogonal_and_non_unit_axes() {
        assert!(matches!(
            SunPointing::new([1.0, 0.0, 0.0], [0.5, 0.5, 0.0]),
            Err(LeibnizError::Validation(_))
        ));
        assert!(matches!(
            SunPointing::new([1.1, 0.0, 0.0], [0.0, 1.0, 0.0]),
            Err(LeibnizError::Validation(_))
        ));
        assert!(matches!(
            SunPointing::new([f64::NAN, 0.0, 0.0], [0.0, 1.0, 0.0]),
            Err(LeibnizError::Validation(_))
        ));
    }

    #[test]
    fn sun_pointing_rejects_degenerate_orbit_geometry() {
        let sun = normalize3([1.0, 2.0, 3.0]).unwrap();
        let nav = nav_stub();
        let mode = SunPointing::new([1.0, 0.0, 0.0], [0.0, 1.0, 0.0]).expect("valid axes");

        // r parallel to v: rectilinear geometry.
        let ctx = ctx_with_sun(&nav, 0.0, [7000.0, 0.0, 0.0], [1.0, 0.0, 0.0], Some(sun));
        assert!(matches!(
            mode.reference(&ctx),
            Err(LeibnizError::Validation(_))
        ));

        let ctx = ctx_with_sun(&nav, 0.0, [f64::NAN, 0.0, 0.0], [0.0, 7.5, 0.0], Some(sun));
        assert!(matches!(
            mode.reference(&ctx),
            Err(LeibnizError::Validation(_))
        ));
    }

    // -------------------------------------------------------------------
    // (b) VelocityAligned
    // -------------------------------------------------------------------

    #[test]
    fn velocity_aligned_maps_boresight_onto_unit_velocity() {
        let r_km = [6500.0, 2500.0, -1200.0];
        let v_km_s = [-2.1, 6.8, 1.3];
        let nav = nav_stub();
        let ctx = ctx_with_sun(&nav, 0.0, r_km, v_km_s, None);

        let boresight_b = [0.0, 0.0, 1.0];
        let mode = VelocityAligned::new(boresight_b, [1.0, 0.0, 0.0]).expect("valid axes");
        assert_eq!(mode.mode_id(), "velocity_aligned");

        let reference = mode.reference(&ctx).expect("velocity reference");
        let v_hat = normalize3(v_km_s).unwrap();
        let bore_i = boresight_direction_i(reference.q_ri, boresight_b);
        for i in 0..3 {
            assert!(
                (bore_i[i] - v_hat[i]).abs() <= 1e-12,
                "boresight_i[{i}] = {} must equal v_hat[{i}] = {} within 1e-12",
                bore_i[i],
                v_hat[i]
            );
        }
        assert_eq!(reference.omega_ref_b_rad_s, [0.0; 3]);
        assert_eq!(reference.alpha_ref_b_rad_s2, [0.0; 3]);
    }

    #[test]
    fn velocity_aligned_rejects_degenerate_velocity() {
        let nav = nav_stub();
        let mode = VelocityAligned::new([1.0, 0.0, 0.0], [0.0, 1.0, 0.0]).expect("valid axes");

        let ctx = ctx_with_sun(&nav, 0.0, [7000.0, 0.0, 0.0], [0.0; 3], None);
        assert!(matches!(
            mode.reference(&ctx),
            Err(LeibnizError::Validation(_))
        ));

        let ctx = ctx_with_sun(&nav, 0.0, [7000.0, 0.0, 0.0], [f64::NAN, 0.0, 0.0], None);
        assert!(matches!(
            mode.reference(&ctx),
            Err(LeibnizError::Validation(_))
        ));

        assert!(matches!(
            VelocityAligned::new([1.0, 0.0, 0.0], [0.7, 0.7, 0.0]),
            Err(LeibnizError::Validation(_))
        ));
    }

    // -------------------------------------------------------------------
    // (c) GroundTargetTrack
    // -------------------------------------------------------------------

    const EARTH_RADIUS_KM: f64 = 6378.137;
    const EARTH_ROTATION_RAD_S: f64 = 7.2921159e-5;

    /// Overhead-pass fixture: equatorial circular orbit with the spacecraft
    /// on the +x axis at t = 0, target on the equator at longitude 0 with
    /// gmst0 = 0, so the target is exactly sub-satellite at t = 0.
    fn overhead_mode_and_state() -> (GroundTargetTrack, [f64; 3], [f64; 3]) {
        let mode = GroundTargetTrack::new(
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            0.0,
            0.0,
            EARTH_RADIUS_KM,
            EARTH_ROTATION_RAD_S,
            0.0,
        )
        .expect("valid ground target config");
        let (r_km, v_km_s) = circular_orbit_rv();
        (mode, r_km, v_km_s)
    }

    #[test]
    fn ground_target_overhead_boresight_is_minus_unit_r() {
        let (mode, r_km, v_km_s) = overhead_mode_and_state();
        assert_eq!(mode.mode_id(), "ground_target_track");
        let nav = nav_stub();
        let ctx = ctx_with_sun(&nav, 0.0, r_km, v_km_s, None);

        let reference = mode.reference(&ctx).expect("overhead reference");
        let bore_i = boresight_direction_i(reference.q_ri, [1.0, 0.0, 0.0]);
        let minus_r_hat = scale3(normalize3(r_km).unwrap(), -1.0);
        for i in 0..3 {
            assert!(
                (bore_i[i] - minus_r_hat[i]).abs() <= 1e-9,
                "boresight_i[{i}] = {} must equal -r_hat[{i}] = {} within 1e-9",
                bore_i[i],
                minus_r_hat[i]
            );
        }
    }

    #[test]
    fn ground_target_overhead_rate_matches_analytic_los_rate() {
        let (mode, r_km, v_km_s) = overhead_mode_and_state();
        let nav = nav_stub();
        let ctx = ctx_with_sun(&nav, 0.0, r_km, v_km_s, None);

        let reference = mode.reference(&ctx).expect("overhead reference");
        let omega_mag = norm3(reference.omega_ref_b_rad_s);
        assert!(
            reference.omega_ref_b_rad_s.iter().all(|w| w.is_finite()),
            "omega_ref must be finite"
        );

        // Analytic LOS rate directly overhead: the line of sight from the
        // sub-satellite target to the spacecraft rotates at
        // (v_sc - v_target) / altitude, where the target moves at
        // omega_earth * R_body and the spacecraft at orbital speed.
        let altitude_km = norm3(r_km) - EARTH_RADIUS_KM;
        let v_target = EARTH_ROTATION_RAD_S * EARTH_RADIUS_KM;
        let expected = (norm3(v_km_s) - v_target) / altitude_km;
        let rel_err = (omega_mag - expected).abs() / expected;
        assert!(
            rel_err <= 1e-3,
            "omega_ref magnitude {omega_mag} must match analytic LOS rate \
             {expected} within relative 1e-3 (rel err {rel_err:e})"
        );
    }

    #[test]
    fn ground_target_rate_is_continuous_across_time() {
        // Sweep the near-overhead window where the ANALYTIC LOS-rate
        // derivative stays below ~6e-6 rad/s^2 (it grows to ~1e-5 rad/s^2
        // by t = 3.5 s as the pass geometry opens up); within this window
        // any adjacent-sample jump beyond 1e-6 rad/s exposes a
        // finite-difference or canonicalization discontinuity rather than
        // physical rate change.
        let (mode, r_km, v_km_s) = overhead_mode_and_state();
        let nav = nav_stub();
        let dt = 0.1;

        let mut previous: Option<[f64; 3]> = None;
        for k in 0..=20 {
            let t = k as f64 * dt;
            // Linearized state consistent with the frozen rate model.
            let r_t = [
                r_km[0] + t * v_km_s[0],
                r_km[1] + t * v_km_s[1],
                r_km[2] + t * v_km_s[2],
            ];
            let ctx = ctx_with_sun(&nav, t, r_t, v_km_s, None);
            let reference = mode.reference(&ctx).expect("reference along pass");
            let omega = reference.omega_ref_b_rad_s;
            assert!(omega.iter().all(|w| w.is_finite()), "omega finite at t {t}");
            if let Some(prev) = previous {
                let jump = norm3(sub3(omega, prev));
                assert!(
                    jump <= 1e-6,
                    "adjacent omega_ref samples at t = {t} differ by {jump:e} \
                     > 1e-6 rad/s for dt = {dt} s"
                );
            }
            previous = Some(omega);
        }
    }

    #[test]
    fn ground_target_config_validation_rejections() {
        let bore = [1.0, 0.0, 0.0];
        let sec = [0.0, 1.0, 0.0];
        // Latitude out of [-pi/2, pi/2].
        assert!(matches!(
            GroundTargetTrack::new(bore, sec, 2.0, 0.0, 6378.0, 7.3e-5, 0.0),
            Err(LeibnizError::Validation(_))
        ));
        // Non-finite longitude.
        assert!(matches!(
            GroundTargetTrack::new(bore, sec, 0.0, f64::NAN, 6378.0, 7.3e-5, 0.0),
            Err(LeibnizError::Validation(_))
        ));
        // Non-positive radius.
        assert!(matches!(
            GroundTargetTrack::new(bore, sec, 0.0, 0.0, 0.0, 7.3e-5, 0.0),
            Err(LeibnizError::Validation(_))
        ));
        // Non-finite rotation rate / gmst0.
        assert!(matches!(
            GroundTargetTrack::new(bore, sec, 0.0, 0.0, 6378.0, f64::INFINITY, 0.0),
            Err(LeibnizError::Validation(_))
        ));
        assert!(matches!(
            GroundTargetTrack::new(bore, sec, 0.0, 0.0, 6378.0, 7.3e-5, f64::NAN),
            Err(LeibnizError::Validation(_))
        ));
        // Non-orthogonal axes.
        assert!(matches!(
            GroundTargetTrack::new(bore, [0.7, 0.7, 0.0], 0.0, 0.0, 6378.0, 7.3e-5, 0.0),
            Err(LeibnizError::Validation(_))
        ));
    }

    #[test]
    fn ground_target_rejects_degenerate_range() {
        // Spacecraft exactly at the target position: zero range.
        let mode = GroundTargetTrack::new(
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            0.0,
            0.0,
            EARTH_RADIUS_KM,
            0.0,
            0.0,
        )
        .expect("valid config");
        let nav = nav_stub();
        let ctx = ctx_with_sun(
            &nav,
            0.0,
            [EARTH_RADIUS_KM, 0.0, 0.0],
            [0.0, 7.5, 0.0],
            None,
        );
        assert!(matches!(
            mode.reference(&ctx),
            Err(LeibnizError::Validation(_))
        ));
    }
}
