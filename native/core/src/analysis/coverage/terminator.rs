//! Independent day/night terminator computation.
//!
//! Computes the terminator curve (day/night boundary) and subsolar point on a
//! reference body's surface for each time sample.  All outputs are body-fixed.
//!
//! This module has **no dependency on `frames::FrameSpec`** — it takes a
//! `reference_body` name directly and uses SPICE to rotate from ECLIPJ2000
//! to the body-fixed (IAU) frame when needed.

use crate::{
    analysis::coverage::groundtrack::{body_fixed_rotations, resample_positions},
    dynamics::dynamics::providers::EnvironmentResolutionRequirements,
    environment::frames::{FrameBundle, resolve_body_positions},
    math::numerics::math::{cross3, mul_mat3_vec3, norm3, normalize3, sub3},
    mission::scenario::{BodyId, DynamicsSpec, ScenarioSpec},
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
    },
};

/// Validation limits (moved from `frames::request`).
pub const MAX_TERMINATOR_TIMES: usize = 250_000;
pub const MAX_TERMINATOR_CURVE_POINTS: usize = 721;

// ── Public types ─────────────────────────────────────────────────────

/// Day/night terminator: the boundary curve and subsolar point per time sample.
#[derive(Clone, Debug)]
pub struct Terminator {
    /// Terminator curve longitudes per sample \[deg\]; outer len = n\_samples.
    pub lon: Vec<Vec<f64>>,
    /// Terminator curve latitudes per sample \[deg\]; outer len = n\_samples.
    pub lat: Vec<Vec<f64>>,
    /// Subsolar point longitude per sample \[deg\].
    pub subsolar_lon: Vec<f64>,
    /// Subsolar point latitude per sample \[deg\].
    pub subsolar_lat: Vec<f64>,
}

// ── Service ──────────────────────────────────────────────────────────

pub struct TerminatorService;

impl TerminatorService {
    /// Compute the terminator by rotating ECLIPJ2000 ephemeris to body-fixed
    /// via SPICE.  This is the general-purpose entry point.
    pub(crate) fn compute(
        ctx: &Context<'_>,
        reference_body: &str,
        body_ephemeris: &FrameBundle,
        sample_times: Option<&[f64]>,
        n_curve_points: usize,
    ) -> Option<Terminator> {
        let (rotations, ref_positions, _, n_samples) =
            body_fixed_rotations(ctx, reference_body, body_ephemeris, sample_times)?;

        let sun_pos = resolve_body_positions(body_ephemeris, "sun")?;
        let sun_arr = resample_positions(sun_pos, n_samples);
        let ref_arr = resample_positions(ref_positions, n_samples);
        let sun_bf: Vec<[f64; 3]> = sun_arr
            .iter()
            .zip(ref_arr.iter())
            .zip(rotations.iter())
            .map(|((s, r), rot)| mul_mat3_vec3(*rot, sub3(*s, *r)))
            .collect();
        Some(terminator_from_sun_positions(&sun_bf, n_curve_points))
    }

    /// Fast path: compute terminator when ephemeris is already in a body-fixed
    /// frame.  No SPICE call needed.
    pub(crate) fn from_body_fixed(
        body_ephemeris: &FrameBundle,
        n_samples: usize,
        n_curve_points: usize,
    ) -> Option<Terminator> {
        let sun_pos = resolve_body_positions(body_ephemeris, "sun")?;
        let sun_arr = resample_positions(sun_pos, n_samples);
        Some(terminator_from_sun_positions(&sun_arr, n_curve_points))
    }

    /// Compute terminator from pre-transform ephemeris without SPICE rotation.
    ///
    /// This path handles the case where ephemeris positions are already in a
    /// frame where sun position relative to the reference body can be computed
    /// directly (e.g. body-centered inertial frames).
    pub(crate) fn from_ephemeris(
        body_ephemeris: &FrameBundle,
        reference_body: &str,
        n_times: usize,
        n_curve_points: usize,
    ) -> Option<Terminator> {
        if n_times == 0 {
            return None;
        }
        let sun_positions = resolve_body_positions(body_ephemeris, "sun")?;
        let sun_arr = resample_positions(sun_positions, n_times);
        let ref_positions = resolve_body_positions(body_ephemeris, reference_body)?;
        let ref_arr = resample_positions(ref_positions, n_times);
        let sun_rel: Vec<[f64; 3]> = sun_arr
            .iter()
            .zip(ref_arr.iter())
            .map(|(s, r)| sub3(*s, *r))
            .collect();
        Some(terminator_from_sun_positions(&sun_rel, n_curve_points))
    }

    /// Compute the terminator from a `Context`, resolving the reference body's
    /// rotation and the Sun's ephemeris via the scenario environment.
    ///
    /// Returns `Ok(None)` when `sample_times` is empty.
    ///
    /// # Errors
    ///
    /// Returns [`LeibnizError`] when `reference_body` is not a valid body id,
    /// when environment resolution fails, or when the prepared environment is
    /// missing a rotation provider for the reference body or a Sun provider.
    pub fn compute_from_context(
        ctx: &Context<'_>,
        reference_body: &str,
        sample_times: &[f64],
        n_curve_points: usize,
    ) -> LeibnizResult<Option<Terminator>> {
        if sample_times.is_empty() {
            return Ok(None);
        }

        let reference_body_id = BodyId::new(reference_body)?;
        let sun = BodyId::new("sun").expect("static body ids should always be valid");
        let time_origin_epoch = sample_times[0];
        let resolve_times = sample_times
            .iter()
            .map(|epoch_et| *epoch_et - time_origin_epoch)
            .collect::<Vec<_>>();
        // Frame-audit note: "ECLIPJ2000" here is correct. Environment
        // providers are sampled in the scenario frame, so the sun vector and
        // the reference body's inertial-to-fixed rotation below are both
        // expressed against these same axes; the terminator output is
        // body-fixed and therefore invariant to this intermediate choice.
        let scenario = ScenarioSpec::new(
            DynamicsSpec::TwoBody,
            "ECLIPJ2000",
            Some(time_origin_epoch),
            Some(reference_body_id.clone()),
            vec![reference_body_id.clone(), sun.clone()],
            Vec::new(),
        )?
        .into_inner();
        let requirements =
            EnvironmentResolutionRequirements::default().with_rotation_body(&reference_body_id);
        let environment =
            ctx.resolve_environment_with_requirements(&scenario, &resolve_times, &requirements)?;
        let rotation_provider = environment
            .rotation_provider(&reference_body_id)
            .ok_or_else(|| {
                LeibnizError::runtime(format!(
                    "prepared terminator environment is missing a rotation provider for '{}'",
                    reference_body_id.as_str()
                ))
            })?;
        let sun_provider = environment.body_provider(&sun).ok_or_else(|| {
            LeibnizError::runtime("prepared terminator environment is missing a sun provider")
        })?;
        let sun_bf = resolve_times
            .iter()
            .map(|sample_time| {
                let sun_position = sun_provider.position_at(*sample_time);
                rotation_provider.inertial_to_fixed(*sample_time, &sun_position)
            })
            .collect::<Vec<_>>();
        Ok(Some(terminator_from_sun_positions(&sun_bf, n_curve_points)))
    }
}

/// Validate `n_curve_points` is within allowed bounds.
///
/// # Errors
///
/// Returns [`LeibnizError::validation`] when `n_curve_points` is not within
/// `2..=`[`MAX_TERMINATOR_CURVE_POINTS`].
pub fn validate_curve_points(n_curve_points: usize) -> LeibnizResult<()> {
    if !(2..=MAX_TERMINATOR_CURVE_POINTS).contains(&n_curve_points) {
        return Err(LeibnizError::validation(format!(
            "n_curve_points must be in 2..={MAX_TERMINATOR_CURVE_POINTS}"
        )));
    }
    Ok(())
}

// ── Private helpers ──────────────────────────────────────────────────

fn clamp_lon_deg(angle: f64) -> f64 {
    ((angle + 180.0).rem_euclid(360.0)) - 180.0
}

fn terminator_from_sun_positions(sun_bf: &[[f64; 3]], n_curve_points: usize) -> Terminator {
    let n_times = sun_bf.len();
    let mut lon_series = Vec::with_capacity(n_times);
    let mut lat_series = Vec::with_capacity(n_times);
    let mut subsolar_lon = Vec::with_capacity(n_times);
    let mut subsolar_lat = Vec::with_capacity(n_times);

    for vec in sun_bf {
        let v_norm = norm3(*vec);
        if v_norm > 0.0 && v_norm.is_finite() {
            let ux = vec[0] / v_norm;
            let uy = vec[1] / v_norm;
            let uz = vec[2] / v_norm;
            subsolar_lon.push(clamp_lon_deg(uy.atan2(ux).to_degrees()));
            subsolar_lat.push(uz.atan2(norm3([ux, uy, 0.0])).to_degrees());
        } else {
            subsolar_lon.push(0.0);
            subsolar_lat.push(0.0);
        }
        let (lon, lat) = build_terminator_curve_from_sun_vector(*vec, n_curve_points);
        lon_series.push(lon);
        lat_series.push(lat);
    }

    Terminator {
        lon: lon_series,
        lat: lat_series,
        subsolar_lon,
        subsolar_lat,
    }
}

fn build_terminator_curve_from_sun_vector(
    sun_vec: [f64; 3],
    n_curve_points: usize,
) -> (Vec<f64>, Vec<f64>) {
    if n_curve_points == 0 {
        return (Vec::new(), Vec::new());
    }
    let n = match normalize3(sun_vec) {
        Some(v) => v,
        None => return (Vec::new(), Vec::new()),
    };

    let ref_axis = if n[2].abs() > 0.95 {
        [0.0, 1.0, 0.0]
    } else {
        [0.0, 0.0, 1.0]
    };
    let mut e1 = cross3(n, ref_axis);
    let e1_norm = norm3(e1);
    if e1_norm <= 0.0 || !e1_norm.is_finite() {
        return (Vec::new(), Vec::new());
    }
    e1 = [e1[0] / e1_norm, e1[1] / e1_norm, e1[2] / e1_norm];
    let e2 = cross3(n, e1);

    let mut lon = Vec::with_capacity(n_curve_points);
    let mut lat = Vec::with_capacity(n_curve_points);
    let denom = (n_curve_points - 1).max(1) as f64;
    for idx in 0..n_curve_points {
        let theta = 2.0 * std::f64::consts::PI * (idx as f64) / denom;
        let c = theta.cos();
        let s = theta.sin();
        let p = [
            c * e1[0] + s * e2[0],
            c * e1[1] + s * e2[1],
            c * e1[2] + s * e2[2],
        ];
        lon.push(clamp_lon_deg(p[1].atan2(p[0]).to_degrees()));
        lat.push(p[2].atan2(norm3([p[0], p[1], 0.0])).to_degrees());
    }
    (lon, lat)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::environment::frames::{FrameBody, FrameBundle};

    fn sun_earth_ephemeris() -> FrameBundle {
        FrameBundle::new(vec![
            FrameBody {
                name: "sun".into(),
                positions: vec![[1.0e8, 0.0, 0.0], [1.0e8, 0.0, 0.0]],
                velocities: None,
            },
            FrameBody {
                name: "earth".into(),
                positions: vec![[0.0, 0.0, 0.0], [0.0, 0.0, 0.0]],
                velocities: None,
            },
        ])
        .unwrap()
    }

    #[test]
    fn from_body_fixed_produces_terminator() {
        let ephem = sun_earth_ephemeris();
        let term = TerminatorService::from_body_fixed(&ephem, 2, 16).unwrap();
        assert_eq!(term.lon.len(), 2);
        assert_eq!(term.lat.len(), 2);
        assert_eq!(term.subsolar_lon.len(), 2);
        assert_eq!(term.subsolar_lat.len(), 2);
        assert_eq!(term.lon[0].len(), 16);
    }

    #[test]
    fn from_ephemeris_produces_terminator() {
        let ephem = sun_earth_ephemeris();
        let term = TerminatorService::from_ephemeris(&ephem, "earth", 2, 16).unwrap();
        assert_eq!(term.lon.len(), 2);
        assert_eq!(term.subsolar_lon.len(), 2);
    }

    #[test]
    fn from_ephemeris_returns_none_for_zero_times() {
        let ephem = sun_earth_ephemeris();
        assert!(TerminatorService::from_ephemeris(&ephem, "earth", 0, 16).is_none());
    }

    #[test]
    fn validate_curve_points_rejects_out_of_range() {
        assert!(validate_curve_points(1).is_err());
        assert!(validate_curve_points(722).is_err());
        assert!(validate_curve_points(2).is_ok());
        assert!(validate_curve_points(721).is_ok());
        assert!(validate_curve_points(181).is_ok());
    }
}
