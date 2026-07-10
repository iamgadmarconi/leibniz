//! Independent day/night terminator computation.
//!
//! Computes the terminator curve (day/night boundary) and subsolar point on a
//! reference body's surface for each time sample.  All outputs are body-fixed.
//!
//! Environment providers resolve the body-to-Sun direction directly into the
//! reference body's fixed frame. This module has one context-resolved
//! execution path and one fallible geometry implementation.

use crate::{
    analysis::budget::{AnalysisBudget, MAX_ANALYSIS_SAMPLES},
    dynamics::dynamics::providers::EnvironmentResolutionRequirements,
    math::numerics::math::{cross3, norm3},
    mission::scenario::{BodyRegistryKey, DynamicsSpec, ScenarioSpec},
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
    },
};

/// Validation limits (moved from `frames::request`).
pub const MAX_TERMINATOR_TIMES: usize = MAX_ANALYSIS_SAMPLES;
pub const MAX_TERMINATOR_CURVE_POINTS: usize = 721;

/// Directions below this magnitude are undefined for terminator geometry.
const MIN_BODY_TO_SUN_NORM_KM: f64 = 1.0e-12;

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
        Self::compute_from_context_with_budget(
            ctx,
            reference_body,
            sample_times,
            n_curve_points,
            AnalysisBudget::default(),
        )
    }

    /// Compute the terminator under an explicit checked analysis budget.
    pub fn compute_from_context_with_budget(
        ctx: &Context<'_>,
        reference_body: &str,
        sample_times: &[f64],
        n_curve_points: usize,
        budget: AnalysisBudget,
    ) -> LeibnizResult<Option<Terminator>> {
        let reference_body_id = BodyRegistryKey::new(reference_body)?;
        validate_reference_body(&reference_body_id)?;
        if sample_times.is_empty() {
            return Ok(None);
        }
        validate_terminator_budget(sample_times.len(), n_curve_points, budget)?;

        let sun = BodyRegistryKey::from_static("sun");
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
                let sun_position = sun_provider.try_position_at(*sample_time)?;
                rotation_provider.inertial_to_fixed(*sample_time, &sun_position)
            })
            .collect::<LeibnizResult<Vec<_>>>()?;
        Ok(Some(terminator_from_sun_positions(
            &sun_bf,
            n_curve_points,
        )?))
    }
}

fn validate_terminator_budget(
    sample_count: usize,
    n_curve_points: usize,
    budget: AnalysisBudget,
) -> LeibnizResult<()> {
    budget.validate_sample_count(sample_count)?;
    validate_curve_points(n_curve_points)?;
    budget.checked_total_work(&[
        ("terminator samples", sample_count),
        ("terminator curve points", n_curve_points),
    ])?;
    Ok(())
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

fn validate_reference_body(reference_body: &BodyRegistryKey) -> LeibnizResult<()> {
    if reference_body.as_str() == "sun" {
        return Err(LeibnizError::validation(
            "terminator reference body must not be the Sun because the body-to-Sun direction is undefined",
        ));
    }
    Ok(())
}

fn body_to_sun_direction(sun_vector: [f64; 3], sample_index: usize) -> LeibnizResult<[f64; 3]> {
    if sun_vector.iter().any(|component| !component.is_finite()) {
        return Err(LeibnizError::validation(format!(
            "terminator body-to-Sun direction at sample {sample_index} must contain only finite components"
        )));
    }

    let magnitude = norm3(sun_vector);
    if !magnitude.is_finite() || magnitude <= MIN_BODY_TO_SUN_NORM_KM {
        return Err(LeibnizError::validation(format!(
            "terminator body-to-Sun direction at sample {sample_index} is undefined: magnitude must be finite and greater than {MIN_BODY_TO_SUN_NORM_KM:e} km"
        )));
    }

    Ok([
        sun_vector[0] / magnitude,
        sun_vector[1] / magnitude,
        sun_vector[2] / magnitude,
    ])
}

fn terminator_from_sun_positions(
    sun_bf: &[[f64; 3]],
    n_curve_points: usize,
) -> LeibnizResult<Terminator> {
    validate_curve_points(n_curve_points)?;
    let directions = sun_bf
        .iter()
        .enumerate()
        .map(|(sample_index, vector)| body_to_sun_direction(*vector, sample_index))
        .collect::<LeibnizResult<Vec<_>>>()?;

    let n_times = sun_bf.len();
    let mut lon_series = Vec::with_capacity(n_times);
    let mut lat_series = Vec::with_capacity(n_times);
    let mut subsolar_lon = Vec::with_capacity(n_times);
    let mut subsolar_lat = Vec::with_capacity(n_times);

    for direction in directions {
        subsolar_lon.push(clamp_lon_deg(direction[1].atan2(direction[0]).to_degrees()));
        subsolar_lat.push(
            direction[2]
                .atan2(norm3([direction[0], direction[1], 0.0]))
                .to_degrees(),
        );
        let (lon, lat) = build_terminator_curve_from_sun_direction(direction, n_curve_points)?;
        lon_series.push(lon);
        lat_series.push(lat);
    }

    Ok(Terminator {
        lon: lon_series,
        lat: lat_series,
        subsolar_lon,
        subsolar_lat,
    })
}

fn build_terminator_curve_from_sun_direction(
    direction: [f64; 3],
    n_curve_points: usize,
) -> LeibnizResult<(Vec<f64>, Vec<f64>)> {
    let ref_axis = if direction[2].abs() > 0.95 {
        [0.0, 1.0, 0.0]
    } else {
        [0.0, 0.0, 1.0]
    };
    let mut e1 = cross3(direction, ref_axis);
    let e1_norm = norm3(e1);
    if !e1_norm.is_finite() || e1_norm <= MIN_BODY_TO_SUN_NORM_KM {
        return Err(LeibnizError::validation(
            "terminator body-to-Sun direction could not produce a finite curve basis",
        ));
    }
    e1 = [e1[0] / e1_norm, e1[1] / e1_norm, e1[2] / e1_norm];
    let e2 = cross3(direction, e1);

    let mut lon = Vec::with_capacity(n_curve_points);
    let mut lat = Vec::with_capacity(n_curve_points);
    let denom = (n_curve_points - 1) as f64;
    for idx in 0..n_curve_points {
        let theta = 2.0 * std::f64::consts::PI * (idx as f64) / denom;
        let c = theta.cos();
        let s = theta.sin();
        let p = [
            c * e1[0] + s * e2[0],
            c * e1[1] + s * e2[1],
            c * e1[2] + s * e2[2],
        ];
        let longitude = clamp_lon_deg(p[1].atan2(p[0]).to_degrees());
        let latitude = p[2].atan2(norm3([p[0], p[1], 0.0])).to_degrees();
        if !longitude.is_finite() || !latitude.is_finite() {
            return Err(LeibnizError::validation(
                "terminator body-to-Sun direction produced non-finite curve geometry",
            ));
        }
        lon.push(longitude);
        lat.push(latitude);
    }
    Ok((lon, lat))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn validate_curve_points_rejects_out_of_range() {
        assert!(validate_curve_points(1).is_err());
        assert!(validate_curve_points(722).is_err());
        assert!(validate_curve_points(2).is_ok());
        assert!(validate_curve_points(721).is_ok());
        assert!(validate_curve_points(181).is_ok());
    }

    #[test]
    fn explicit_terminator_budget_controls_samples_and_curve_work() {
        let defaults = AnalysisBudget::default();
        let low_samples = AnalysisBudget::new(
            2,
            defaults.max_cells(),
            defaults.max_total_work(),
            defaults.max_refinement_iterations(),
        )
        .unwrap();
        assert!(validate_terminator_budget(3, 2, low_samples).is_err());

        let exact = AnalysisBudget::new(
            3,
            defaults.max_cells(),
            6,
            defaults.max_refinement_iterations(),
        )
        .unwrap();
        validate_terminator_budget(3, 2, exact)
            .expect("the exact sample-by-curve-point budget must validate");
        assert!(validate_terminator_budget(3, 3, exact).is_err());
    }

    #[test]
    fn groundtrack_and_terminator_have_one_resolved_environment_execution_path() {
        let groundtrack_source = include_str!("groundtrack.rs")
            .split("\n#[cfg(test)]")
            .next()
            .unwrap();
        let terminator_source = include_str!("terminator.rs")
            .split("\n#[cfg(test)]")
            .next()
            .unwrap();

        assert!(!groundtrack_source.contains("pub(crate) fn compute("));
        assert!(!groundtrack_source.contains("fn compute_batch"));
        assert!(!groundtrack_source.contains("body_fixed_rotations"));
        assert!(groundtrack_source.contains("pub(crate) fn from_body_fixed("));
        assert!(!terminator_source.contains("pub(crate) fn compute("));
        assert!(!terminator_source.contains("fn from_body_fixed("));
        assert!(!terminator_source.contains("fn from_ephemeris("));
        assert!(terminator_source.contains("pub fn compute_from_context("));

        let body_fixed_states = vec![vec![1.0, 0.0, 0.0]];
        let groundtrack =
            crate::analysis::coverage::groundtrack::GroundTrackService::from_body_fixed(Some(
                &body_fixed_states,
            ))
            .unwrap()
            .unwrap();
        assert_eq!(groundtrack.sc_lat, vec![0.0]);

        let terminator = terminator_from_sun_positions(&[[1.0, 0.0, 0.0]], 16).unwrap();
        assert_eq!(terminator.lon.len(), 1);
        assert_eq!(terminator.lon[0].len(), 16);
    }

    #[test]
    fn terminator_rejects_zero_or_nonfinite_body_to_sun_direction() {
        let invalid_vectors = [
            [0.0, 0.0, 0.0],
            [MIN_BODY_TO_SUN_NORM_KM, 0.0, 0.0],
            [f64::NAN, 0.0, 0.0],
            [f64::INFINITY, 0.0, 0.0],
        ];
        for vector in invalid_vectors {
            let error = terminator_from_sun_positions(&[vector], 16)
                .expect_err("undefined body-to-Sun geometry must be rejected");
            assert!(error.to_string().contains("body-to-Sun direction"));
        }

        let self_sun = BodyRegistryKey::from_static("sun");
        let error = validate_reference_body(&self_sun)
            .expect_err("the Sun cannot be its own terminator reference body");
        assert!(error.to_string().contains("undefined"));

        let nominal = terminator_from_sun_positions(&[[1.0e8, 0.0, 0.0]], 16).unwrap();
        assert_eq!(nominal.lon[0].len(), 16);
        assert_eq!(nominal.subsolar_lon, vec![0.0]);
        assert_eq!(nominal.subsolar_lat, vec![0.0]);
    }
}
