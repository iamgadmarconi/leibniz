//! Shared eclipse/shadow geometry home (M2).
//!
//! Both the SRP force perturbation (`dynamics/dynamics/perturbations/srp.rs`)
//! and the SRP torque model (`dynamics/attitude/torques/srp.rs`) must use the
//! SAME shadow functions defined here. Positions are inertial J2000 km; the
//! returned shadow fraction `nu` is the visible-Sun fraction in [0, 1]
//! (1.0 fully sunlit, 0.0 full umbra, (0, 1) penumbra).
//!
//! The geometry below preserves the floating-point operation order extracted
//! from the SRP force perturbation for valid inputs; external Orekit SRP
//! validation baselines depend on those results staying bit-identical.
//! Invalid or degenerate geometry is fallible so it cannot be published as a
//! physically meaningful fully-sunlit or eclipsed sample.

use crate::{
    math::numerics::math::{dot3, is_finite_vec3, norm3, scale3, sub3},
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Selector for the shared eclipse/shadow-geometry functions in this module
/// (the single eclipse home; consumed by the SRP force perturbation, the SRP
/// torque model, and future eclipse-aware components such as sun sensors).
///
/// Chooses how the visible-Sun fraction `nu` in [0, 1] is computed:
/// - cylindrical: binary lit/eclipsed shadow cylinder (legacy)
/// - conical: smooth umbra/penumbra using finite Sun/body angular radii
///
/// This enum carries only shadow geometry; spacecraft optical properties
/// (reflectivity, area) belong to the individual force/torque models.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EclipseModel {
    Cylindrical,
    Conical,
}

impl EclipseModel {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Cylindrical => "cylindrical",
            Self::Conical => "conical",
        }
    }

    pub fn parse(value: &str) -> Option<Self> {
        match value.trim().to_ascii_lowercase().as_str() {
            "cylindrical" => Some(Self::Cylindrical),
            "conical" => Some(Self::Conical),
            _ => None,
        }
    }

    pub fn supported_ids() -> [&'static str; 2] {
        [Self::Conical.as_str(), Self::Cylindrical.as_str()]
    }
}

/// Cylindrical shadow test: binary lit/eclipsed. Returns 1.0 (sunlit) or 0.0
/// (eclipsed). All positions are inertial J2000 km. Invalid or degenerate
/// geometry returns an error.
pub fn cylindrical_shadow_fraction(
    sc_pos_km: [f64; 3],
    sun_pos_km: [f64; 3],
    occulting_body_pos_km: [f64; 3],
    occulting_body_radius_km: f64,
) -> LeibnizResult<f64> {
    if !is_finite_vec3(sc_pos_km)
        || !is_finite_vec3(sun_pos_km)
        || !is_finite_vec3(occulting_body_pos_km)
    {
        return Err(LeibnizError::validation(format!(
            "cylindrical eclipse positions must be finite (spacecraft={sc_pos_km:?}, \
             sun={sun_pos_km:?}, occulting_body={occulting_body_pos_km:?})",
        )));
    }
    if !occulting_body_radius_km.is_finite() || occulting_body_radius_km <= 0.0 {
        return Err(LeibnizError::validation(format!(
            "cylindrical eclipse occulting-body radius must be positive finite, got \
             {occulting_body_radius_km}",
        )));
    }

    // Vector from body to Sun
    let bs = sub3(sun_pos_km, occulting_body_pos_km);
    if !is_finite_vec3(bs) {
        return Err(LeibnizError::validation(
            "cylindrical eclipse body-to-Sun vector overflowed",
        ));
    }
    let bs_mag = norm3(bs);
    if !bs_mag.is_finite() || bs_mag < 1.0 {
        return Err(LeibnizError::validation(format!(
            "cylindrical eclipse body-to-Sun distance must be finite and at least 1 km, got \
             {bs_mag}",
        )));
    }
    let bs_hat = scale3(bs, 1.0 / bs_mag);

    // Vector from body to spacecraft
    let bp = sub3(sc_pos_km, occulting_body_pos_km);
    if !is_finite_vec3(bp) {
        return Err(LeibnizError::validation(
            "cylindrical eclipse body-to-spacecraft vector overflowed",
        ));
    }
    let bp_mag = norm3(bp);
    if !bp_mag.is_finite() || bp_mag <= occulting_body_radius_km {
        return Err(LeibnizError::validation(format!(
            "cylindrical eclipse spacecraft must be outside the occulting body; distance \
             {bp_mag} km, radius {occulting_body_radius_km} km",
        )));
    }

    // Projection of bp onto the body->Sun direction
    let proj = dot3(bp, bs_hat);
    if !proj.is_finite() {
        return Err(LeibnizError::validation(
            "cylindrical eclipse shadow-axis projection is non-finite",
        ));
    }

    // Spacecraft is on the Sun side of the body -> lit
    if proj >= 0.0 {
        return Ok(1.0);
    }

    // Perpendicular distance from the shadow axis
    let perp = sub3(bp, scale3(bs_hat, proj));
    let perp_dist = norm3(perp);
    if !perp_dist.is_finite() {
        return Err(LeibnizError::validation(
            "cylindrical eclipse perpendicular distance is non-finite",
        ));
    }

    if perp_dist < occulting_body_radius_km {
        Ok(0.0)
    } else {
        Ok(1.0)
    }
}

/// Circle-circle overlap area (both radii and the center distance in the
/// same angular units); private helper for the conical penumbra fraction.
fn overlap_area(r1: f64, r2: f64, d: f64) -> f64 {
    use std::f64::consts::PI;

    if r1 <= 0.0 || r2 <= 0.0 {
        return 0.0;
    }
    if d >= r1 + r2 {
        return 0.0;
    }
    if d <= (r1 - r2).abs() {
        let r = r1.min(r2);
        return PI * r * r;
    }
    if d <= 0.0 {
        let r = r1.min(r2);
        return PI * r * r;
    }

    let c1 = ((d * d + r1 * r1 - r2 * r2) / (2.0 * d * r1)).clamp(-1.0, 1.0);
    let c2 = ((d * d + r2 * r2 - r1 * r1) / (2.0 * d * r2)).clamp(-1.0, 1.0);
    let term = ((-d + r1 + r2) * (d + r1 - r2) * (d - r1 + r2) * (d + r1 + r2)).max(0.0);

    r1 * r1 * c1.acos() + r2 * r2 * c2.acos() - 0.5 * term.sqrt()
}

/// Conical eclipse using finite Sun/body apparent radii. Returns the visible
/// Sun fraction `nu` in [0, 1]: 1.0 full sun, 0.0 full umbra, (0, 1)
/// penumbra. All positions are inertial J2000 km. Invalid or degenerate
/// geometry returns an error.
pub fn conical_shadow_fraction(
    sc_pos_km: [f64; 3],
    sun_pos_km: [f64; 3],
    occulting_body_pos_km: [f64; 3],
    sun_radius_km: f64,
    occulting_body_radius_km: f64,
) -> LeibnizResult<f64> {
    use std::f64::consts::PI;

    if !is_finite_vec3(sc_pos_km)
        || !is_finite_vec3(sun_pos_km)
        || !is_finite_vec3(occulting_body_pos_km)
    {
        return Err(LeibnizError::validation(format!(
            "conical eclipse positions must be finite (spacecraft={sc_pos_km:?}, \
             sun={sun_pos_km:?}, occulting_body={occulting_body_pos_km:?})",
        )));
    }
    if !sun_radius_km.is_finite() || sun_radius_km <= 0.0 {
        return Err(LeibnizError::validation(format!(
            "conical eclipse Sun radius must be positive finite, got {sun_radius_km}",
        )));
    }
    if !occulting_body_radius_km.is_finite() || occulting_body_radius_km <= 0.0 {
        return Err(LeibnizError::validation(format!(
            "conical eclipse occulting-body radius must be positive finite, got \
             {occulting_body_radius_km}",
        )));
    }

    let to_sun = sub3(sun_pos_km, sc_pos_km);
    let to_body = sub3(occulting_body_pos_km, sc_pos_km);
    let body_to_sun = sub3(sun_pos_km, occulting_body_pos_km);
    if !is_finite_vec3(to_sun) || !is_finite_vec3(to_body) || !is_finite_vec3(body_to_sun) {
        return Err(LeibnizError::validation(
            "conical eclipse relative-position vector overflowed",
        ));
    }
    let d_sun = norm3(to_sun);
    let d_body = norm3(to_body);
    let d_body_sun = norm3(body_to_sun);

    if !d_body_sun.is_finite() || d_body_sun < 1.0 {
        return Err(LeibnizError::validation(format!(
            "conical eclipse body-to-Sun distance must be finite and at least 1 km, got \
             {d_body_sun}",
        )));
    }

    if !d_sun.is_finite() || d_sun <= sun_radius_km {
        return Err(LeibnizError::validation(format!(
            "conical eclipse spacecraft must be outside the Sun; distance {d_sun} km, \
             radius {sun_radius_km} km",
        )));
    }
    if !d_body.is_finite() || d_body <= occulting_body_radius_km {
        return Err(LeibnizError::validation(format!(
            "conical eclipse spacecraft must be outside the occulting body; distance \
             {d_body} km, radius {occulting_body_radius_km} km",
        )));
    }

    let alpha_sun = (sun_radius_km / d_sun).clamp(0.0, 1.0).asin();
    let alpha_body = (occulting_body_radius_km / d_body).clamp(0.0, 1.0).asin();

    if alpha_sun <= 0.0 {
        return Err(LeibnizError::validation(
            "conical eclipse apparent Sun radius underflowed to zero",
        ));
    }

    let distance_product = d_sun * d_body;
    if !distance_product.is_finite() {
        return Err(LeibnizError::validation(
            "conical eclipse angular-separation denominator overflowed",
        ));
    }
    let cos_sep = (dot3(to_sun, to_body) / distance_product).clamp(-1.0, 1.0);
    if !cos_sep.is_finite() {
        return Err(LeibnizError::validation(
            "conical eclipse angular separation is non-finite",
        ));
    }
    let sep = cos_sep.acos();

    // No apparent overlap.
    if sep >= alpha_sun + alpha_body {
        return Ok(1.0);
    }

    // Full occultation of the solar disk (umbra).
    if alpha_body >= alpha_sun && sep <= alpha_body - alpha_sun {
        return Ok(0.0);
    }

    let sun_disk_area = PI * alpha_sun * alpha_sun;
    if sun_disk_area <= 0.0 {
        return Err(LeibnizError::validation(
            "conical eclipse apparent Sun disk area underflowed to zero",
        ));
    }

    // Annular case: occulting body fully inside the solar disk.
    if alpha_sun > alpha_body && sep <= alpha_sun - alpha_body {
        let blocked = PI * alpha_body * alpha_body;
        return Ok((1.0 - blocked / sun_disk_area).clamp(0.0, 1.0));
    }

    // Penumbra: partial overlap.
    let blocked = overlap_area(alpha_sun, alpha_body, sep);
    let fraction = (1.0 - blocked / sun_disk_area).clamp(0.0, 1.0);
    if !fraction.is_finite() {
        return Err(LeibnizError::runtime(
            "conical eclipse overlap calculation produced a non-finite visible fraction",
        ));
    }
    Ok(fraction)
}

/// Dispatch to the shadow model selected by `model`. Returns the visible Sun
/// fraction `nu` in [0, 1]. All positions inertial J2000 km.
pub fn shadow_fraction(
    model: EclipseModel,
    sc_pos_km: [f64; 3],
    sun_pos_km: [f64; 3],
    occulting_body_pos_km: [f64; 3],
    sun_radius_km: f64,
    occulting_body_radius_km: f64,
) -> LeibnizResult<f64> {
    if !sun_radius_km.is_finite() || sun_radius_km <= 0.0 {
        return Err(LeibnizError::validation(format!(
            "eclipse Sun radius must be positive finite, got {sun_radius_km}",
        )));
    }
    if !occulting_body_radius_km.is_finite() || occulting_body_radius_km <= 0.0 {
        return Err(LeibnizError::validation(format!(
            "eclipse occulting-body radius must be positive finite, got \
             {occulting_body_radius_km}",
        )));
    }
    match model {
        EclipseModel::Cylindrical => cylindrical_shadow_fraction(
            sc_pos_km,
            sun_pos_km,
            occulting_body_pos_km,
            occulting_body_radius_km,
        ),
        EclipseModel::Conical => conical_shadow_fraction(
            sc_pos_km,
            sun_pos_km,
            occulting_body_pos_km,
            sun_radius_km,
            occulting_body_radius_km,
        ),
    }
}

#[cfg(test)]
mod tests {
    use super::{
        EclipseModel, conical_shadow_fraction, cylindrical_shadow_fraction, shadow_fraction,
    };

    const AU_KM: f64 = 1.495978707e8;
    const SUN_RADIUS_KM: f64 = 696_340.0;
    const EARTH_RADIUS_KM: f64 = 6378.0;

    const SUN: [f64; 3] = [AU_KM, 0.0, 0.0];
    const BODY: [f64; 3] = [0.0, 0.0, 0.0];

    #[test]
    fn cylindrical_full_sun_umbra_and_cylinder_edge() {
        // Sunlit: spacecraft on the Sun side of the body.
        let lit = cylindrical_shadow_fraction([7000.0, 0.0, 0.0], SUN, BODY, EARTH_RADIUS_KM)
            .expect("valid sun-side geometry");
        assert_eq!(lit, 1.0, "sun-side point must be exactly fully lit");

        // Umbra: behind the body, inside the shadow cylinder.
        let umbra = cylindrical_shadow_fraction([-7000.0, 0.0, 0.0], SUN, BODY, EARTH_RADIUS_KM)
            .expect("valid umbra geometry");
        assert_eq!(umbra, 0.0, "anti-sun axis point must be exactly eclipsed");

        // Just outside the cylinder radius: lit again.
        let edge = cylindrical_shadow_fraction([-7000.0, 6379.0, 0.0], SUN, BODY, EARTH_RADIUS_KM)
            .expect("valid cylinder-edge geometry");
        assert_eq!(
            edge, 1.0,
            "point outside cylinder radius must be exactly lit"
        );
    }

    #[test]
    fn conical_umbra_penumbra_and_annular_closed_forms() {
        // Deep umbra: anti-sun axis, close behind Earth.
        let umbra = conical_shadow_fraction(
            [-7000.0, 0.0, 0.0],
            SUN,
            BODY,
            SUN_RADIUS_KM,
            EARTH_RADIUS_KM,
        )
        .expect("valid conical umbra geometry");
        assert_eq!(umbra, 0.0, "deep-umbra point must return exactly 0.0");

        // Unobstructed: sun side of the body.
        let lit = conical_shadow_fraction(
            [7000.0, 0.0, 0.0],
            SUN,
            BODY,
            SUN_RADIUS_KM,
            EARTH_RADIUS_KM,
        )
        .expect("valid unobstructed geometry");
        assert_eq!(lit, 1.0, "unobstructed point must return exactly 1.0");

        // Annular: small occulter fully inside the solar disk. Spacecraft at
        // the origin, occulter of radius 1000 km at 1e6 km directly along the
        // Sun line: alpha_body < alpha_sun and sep = 0.
        let occulter_pos = [1.0e6, 0.0, 0.0];
        let occulter_radius_km = 1000.0;
        let nu = conical_shadow_fraction(
            [0.0, 0.0, 0.0],
            SUN,
            occulter_pos,
            SUN_RADIUS_KM,
            occulter_radius_km,
        )
        .expect("valid annular geometry");
        let alpha_sun = (SUN_RADIUS_KM / AU_KM).asin();
        let alpha_body = (occulter_radius_km / 1.0e6).asin();
        assert!(
            alpha_sun > alpha_body,
            "test geometry must be annular (occulter inside solar disk)",
        );
        let expected = 1.0 - (alpha_body / alpha_sun) * (alpha_body / alpha_sun);
        assert!(
            (nu - expected).abs() <= 1.0e-12,
            "annular fraction: nu = {nu:e}, expected {expected:e}",
        );

        // Straight transect from full sun into umbra: fraction must be
        // monotonically non-increasing and pass through the open penumbra
        // interval (0, 1). The transition zone is roughly 65 km wide around
        // y ~ 6378 km at 7000 km behind the body.
        let mut previous = f64::INFINITY;
        let mut interior_count = 0usize;
        let mut y_km = 6600.0;
        while y_km >= 6100.0 {
            let nu = conical_shadow_fraction(
                [-7000.0, y_km, 0.0],
                SUN,
                BODY,
                SUN_RADIUS_KM,
                EARTH_RADIUS_KM,
            )
            .expect("valid transect geometry");
            assert!(
                nu <= previous,
                "transect must be monotonically non-increasing: nu({y_km}) = {nu:e} \
                 > previous {previous:e}",
            );
            if nu > 0.0 && nu < 1.0 {
                interior_count += 1;
            }
            previous = nu;
            y_km -= 10.0;
        }
        assert!(
            interior_count >= 1,
            "transect must take at least one value strictly inside (0, 1)",
        );
        assert_eq!(previous, 0.0, "transect must end in full umbra");
    }

    #[test]
    fn shadow_fraction_dispatch_is_bit_exact() {
        // Penumbra geometry so the conical value is nontrivial, plus umbra
        // and lit points; tolerance is exactly 0 (bit-identical dispatch).
        let points = [
            [-7000.0, 6378.0, 0.0],
            [-7000.0, 0.0, 0.0],
            [7000.0, 0.0, 0.0],
            [-7000.0, 6379.0, 0.0],
        ];
        for sc in points {
            let via_dispatch_cyl = shadow_fraction(
                EclipseModel::Cylindrical,
                sc,
                SUN,
                BODY,
                SUN_RADIUS_KM,
                EARTH_RADIUS_KM,
            )
            .expect("valid cylindrical dispatch geometry");
            let direct_cyl = cylindrical_shadow_fraction(sc, SUN, BODY, EARTH_RADIUS_KM)
                .expect("valid direct cylindrical geometry");
            assert_eq!(
                via_dispatch_cyl.to_bits(),
                direct_cyl.to_bits(),
                "cylindrical dispatch must be bit-exact at {sc:?}",
            );

            let via_dispatch_con = shadow_fraction(
                EclipseModel::Conical,
                sc,
                SUN,
                BODY,
                SUN_RADIUS_KM,
                EARTH_RADIUS_KM,
            )
            .expect("valid conical dispatch geometry");
            let direct_con = conical_shadow_fraction(sc, SUN, BODY, SUN_RADIUS_KM, EARTH_RADIUS_KM)
                .expect("valid direct conical geometry");
            assert_eq!(
                via_dispatch_con.to_bits(),
                direct_con.to_bits(),
                "conical dispatch must be bit-exact at {sc:?}",
            );
        }
    }

    #[test]
    fn shadow_fractions_reject_non_finite_inputs() {
        // Umbra geometry poisoned one input at a time must remain an error,
        // never a fabricated fully-lit result.
        let sc = [-7000.0, 0.0, 0.0];
        let nan_vec = [f64::NAN, 0.0, 0.0];
        let inf_vec = [0.0, f64::INFINITY, 0.0];
        type Case = ([f64; 3], [f64; 3], [f64; 3], f64, f64);
        let cases: [Case; 6] = [
            (nan_vec, SUN, BODY, SUN_RADIUS_KM, EARTH_RADIUS_KM),
            (inf_vec, SUN, BODY, SUN_RADIUS_KM, EARTH_RADIUS_KM),
            (sc, nan_vec, BODY, SUN_RADIUS_KM, EARTH_RADIUS_KM),
            (sc, SUN, nan_vec, SUN_RADIUS_KM, EARTH_RADIUS_KM),
            (sc, SUN, BODY, f64::NAN, EARTH_RADIUS_KM),
            (sc, SUN, BODY, SUN_RADIUS_KM, f64::NAN),
        ];
        for (i, (sc_pos, sun_pos, body_pos, sun_r, body_r)) in cases.into_iter().enumerate() {
            // The NaN-sun-radius case (index 4) leaves every cylindrical
            // input finite (that model takes no sun radius), so the
            // cylindrical assertion is skipped there.
            if i != 4 {
                let cyl = cylindrical_shadow_fraction(sc_pos, sun_pos, body_pos, body_r);
                assert!(
                    cyl.is_err(),
                    "case {i}: cylindrical must reject invalid geometry"
                );
            }
            let con = conical_shadow_fraction(sc_pos, sun_pos, body_pos, sun_r, body_r);
            assert!(
                con.is_err(),
                "case {i}: conical must reject invalid geometry"
            );
        }
    }

    #[test]
    fn shadow_fractions_reject_nonpositive_radii_and_degenerate_geometry() {
        let sc = [-7000.0, 0.0, 0.0];
        assert!(cylindrical_shadow_fraction(sc, SUN, BODY, 0.0).is_err());
        assert!(conical_shadow_fraction(sc, SUN, BODY, 0.0, EARTH_RADIUS_KM).is_err());
        assert!(conical_shadow_fraction(sc, SUN, BODY, SUN_RADIUS_KM, 0.0).is_err());
        assert!(
            shadow_fraction(
                EclipseModel::Cylindrical,
                sc,
                SUN,
                BODY,
                0.0,
                EARTH_RADIUS_KM,
            )
            .is_err()
        );
        assert!(cylindrical_shadow_fraction(sc, BODY, BODY, EARTH_RADIUS_KM).is_err());
        assert!(conical_shadow_fraction(sc, BODY, BODY, SUN_RADIUS_KM, EARTH_RADIUS_KM).is_err());
        assert!(
            conical_shadow_fraction(
                [f64::MAX, 0.0, 0.0],
                [-f64::MAX, 0.0, 0.0],
                BODY,
                SUN_RADIUS_KM,
                EARTH_RADIUS_KM,
            )
            .is_err()
        );
    }
}
