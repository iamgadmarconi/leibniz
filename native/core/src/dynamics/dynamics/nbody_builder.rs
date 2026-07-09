//! Builder for N-body ephemeris data from SPICE.
//!
//! This module provides [`build_nbody_ephemeris`], which pre-samples body
//! positions from SPICE and packages them into a transport-neutral
//! [`NBodyEphemerisData`] struct suitable for constructing an N-body
//! dynamics model.

use std::sync::Arc;

use crate::runtime::{
    context::Context,
    errors::{LeibnizError, LeibnizResult},
};

// ---------------------------------------------------------------------------
// Types
// ---------------------------------------------------------------------------

/// Input descriptor for a body in N-body dynamics.
#[derive(Debug, Clone)]
pub struct NBodyBodySpec {
    pub name: String,
    /// SPICE body ID string, e.g. `"399"` for Earth.
    pub spice_id: String,
    /// Gravitational parameter in km^3/s^2.
    pub mu: f64,
}

/// Complete N-body ephemeris data (transport-neutral).
///
/// Contains pre-sampled positions for all bodies in the system, plus the
/// subsets needed by the N-body dynamics model (third-body positions and
/// gravitational parameters, excluding the central body).
#[derive(Debug, Clone)]
pub struct NBodyEphemerisData {
    /// Gravitational parameter of the central body (km^3/s^2).
    pub central_mu: f64,
    /// Gravitational parameters of all third bodies (excludes central body).
    pub third_body_mus: Vec<f64>,
    /// Flat array of third-body positions relative to the central body.
    /// Layout: `[body_0_sample_0_x, y, z, body_0_sample_1_x, ..., body_N_sample_M_z]`
    ///
    /// Stored as `Arc<[f64]>` so consumers (e.g. `ResolvedDynamicsData::to_model_spec`)
    /// can hand out cheap clones without reallocating and copying the whole array.
    pub third_body_positions_flat: Arc<[f64]>,
    /// Sample times relative to the epoch (seconds).
    ///
    /// Stored as `Arc<[f64]>` so consumers can clone the handle cheaply.
    pub sample_times_rel: Arc<[f64]>,
    /// Number of third bodies (excludes central body).
    pub n_third_bodies: usize,
    /// Flat array of ALL body positions relative to the central body (including
    /// the central body itself, whose entries are zeros).
    /// Layout: same as `third_body_positions_flat` but includes all bodies.
    pub all_positions_flat: Vec<f64>,
    /// Total number of bodies (including central body).
    pub all_n_bodies: usize,
    /// Canonical body ids in the same order used by `all_positions_flat` and
    /// any derived per-body metadata vectors.
    pub body_ids: Vec<String>,
    /// Physical body radii aligned with `body_ids`.
    pub body_radii: Vec<f64>,
    /// Sphere-of-influence radii aligned with `body_ids`.
    pub soi_radii: Vec<f64>,
    /// Index of the Sun in the `bodies` input slice, if present.
    pub sun_body_index: Option<usize>,
    /// Index of the central body in the `bodies` input slice.
    pub central_body_index: Option<usize>,
}

// ---------------------------------------------------------------------------
// Sample-time computation (matches Python's compute_sample_times exactly)
// ---------------------------------------------------------------------------

/// Compute linearly-spaced absolute sample times between `start` and `end`.
///
/// Mirrors `EphemerisManager.compute_sample_times` in the Python package so
/// that both paths produce identical grids.
fn compute_sample_times(
    start: f64,
    end: f64,
    min_samples: usize,
    max_samples: usize,
    samples_per_day: f64,
) -> Vec<f64> {
    let duration_s = (end - start).max(0.0);
    let n_raw = (duration_s / 86400.0 * samples_per_day).ceil() as usize + 1;
    let n = n_raw.clamp(min_samples, max_samples);

    if n <= 1 {
        return vec![start];
    }

    let step = (end - start) / (n - 1) as f64;
    (0..n).map(|i| start + i as f64 * step).collect()
}

// ---------------------------------------------------------------------------
// Builder
// ---------------------------------------------------------------------------

/// Build N-body ephemeris from a [`Context`], resolving SPICE IDs and
/// gravitational parameters automatically via the body registry.
///
/// The `body_names` are resolved via case-insensitive lookup in the registry.
///
/// `frame` is the SPICE name of the inertial frame the positions are sampled
/// in. It must match the frame the propagated state rides in (the scenario
/// frame — `J2000` for mission scenarios), otherwise third-body accelerations
/// are tilted by the inter-frame rotation.
pub fn build_nbody_ephemeris_from_registry(
    body_names: &[&str],
    central_body: &str,
    epoch_et: f64,
    t0_rel: f64,
    t1_rel: f64,
    min_samples: usize,
    max_samples: usize,
    samples_per_day: f64,
    frame: &str,
    ctx: &Context<'_>,
) -> LeibnizResult<NBodyEphemerisData> {
    let registry = ctx.bodies();
    let mut body_specs = Vec::with_capacity(body_names.len());
    let mut bodies = Vec::with_capacity(body_names.len());
    let mut body_radii = Vec::with_capacity(body_names.len());
    let mut soi_radii = Vec::with_capacity(body_names.len());
    for &name in body_names {
        let body = registry.get(name).ok_or_else(|| {
            LeibnizError::validation(format!("Unknown body '{name}' in N-body setup"))
        })?;
        body_radii.push(body.radius_km);
        soi_radii.push(registry.soi_km(name));
        body_specs.push(NBodyBodySpec {
            name: body.key.clone(),
            spice_id: body.naif_id.to_string(),
            mu: body.mu_km3_s2,
        });
        bodies.push(body);
    }

    // Compute absolute sample times.
    let sample_times_abs = compute_sample_times(
        epoch_et + t0_rel,
        epoch_et + t1_rel,
        min_samples,
        max_samples,
        samples_per_day,
    );
    let n_samples = sample_times_abs.len();

    // Find the central body.
    let central_idx = body_specs
        .iter()
        .position(|b| b.name.eq_ignore_ascii_case(central_body))
        .ok_or_else(|| {
            LeibnizError::validation(format!(
                "central body '{central_body}' not found in bodies list"
            ))
        })?;
    let central_body = bodies[central_idx];

    // Sample positions for every body relative to the central body. Routing
    // through `CelestialBody::states_at` supports element-based custom
    // bodies (Keplerian/TLE) alongside SPICE-backed catalog bodies.
    let mut all_positions_flat: Vec<f64> = Vec::with_capacity(body_specs.len() * n_samples * 3);

    for body in &bodies {
        if body.key == central_body.key {
            all_positions_flat.extend(std::iter::repeat_n(0.0, n_samples * 3));
        } else {
            let states = body.states_at(&sample_times_abs, central_body, frame, ctx)?;
            for st in &states {
                all_positions_flat.push(st[0]);
                all_positions_flat.push(st[1]);
                all_positions_flat.push(st[2]);
            }
        }
    }

    // Build third-body subsets.
    let mut third_body_mus: Vec<f64> = Vec::with_capacity(body_specs.len() - 1);
    let mut third_body_positions_flat: Vec<f64> =
        Vec::with_capacity((body_specs.len() - 1) * n_samples * 3);

    for (i, spec) in body_specs.iter().enumerate() {
        if i == central_idx {
            continue;
        }
        third_body_mus.push(spec.mu);
        let start = i * n_samples * 3;
        let end = start + n_samples * 3;
        third_body_positions_flat.extend_from_slice(&all_positions_flat[start..end]);
    }

    let sun_body_index = body_specs
        .iter()
        .position(|b| b.name.eq_ignore_ascii_case("sun"));

    let sample_times_rel: Vec<f64> = sample_times_abs.iter().map(|&t| t - epoch_et).collect();

    Ok(NBodyEphemerisData {
        central_mu: body_specs[central_idx].mu,
        third_body_mus,
        third_body_positions_flat: Arc::from(third_body_positions_flat),
        sample_times_rel: Arc::from(sample_times_rel),
        n_third_bodies: body_specs.len() - 1,
        all_positions_flat,
        all_n_bodies: body_specs.len(),
        body_ids: body_specs.iter().map(|spec| spec.name.clone()).collect(),
        body_radii,
        soi_radii,
        sun_body_index,
        central_body_index: Some(central_idx),
    })
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        environment::{bodies::BodyRegistry, spice::SpiceBackend},
        runtime::{context::Context, errors::LeibnizResult},
    };

    #[derive(Clone, Copy)]
    struct MockSpice;

    impl SpiceBackend for MockSpice {
        fn load_kernels(&self) -> LeibnizResult<()> {
            Ok(())
        }

        fn validate_body_fixed_frame(&self, body_name: &str) -> LeibnizResult<String> {
            Ok(format!("IAU_{}", body_name.to_ascii_uppercase()))
        }

        fn pxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> LeibnizResult<[[f64; 3]; 3]> {
            Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
        }

        fn sxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> LeibnizResult<[[f64; 6]; 6]> {
            Ok([
                [1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
                [0.0, 0.0, 0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
            ])
        }

        fn spkezr(
            &self,
            target: &str,
            et: f64,
            _frame: &str,
            _abcorr: &str,
            observer: &str,
        ) -> LeibnizResult<[f64; 6]> {
            let target = target.parse::<f64>().unwrap_or(0.0);
            let observer = observer.parse::<f64>().unwrap_or(0.0);
            Ok([
                target - observer + et,
                target - observer + et,
                target - observer + et,
                0.0,
                0.0,
                0.0,
            ])
        }
    }

    // -- compute_sample_times ------------------------------------------------

    #[test]
    fn compute_sample_times_basic() {
        // 1-day window at 256 samples_per_day → ceil(1 * 256) + 1 = 257,
        // clamped to [256, 8192] → 257.
        let times = compute_sample_times(0.0, 86400.0, 256, 8192, 256.0);
        assert_eq!(times.len(), 257);
        assert!((times[0] - 0.0).abs() < 1e-12);
        assert!((times[times.len() - 1] - 86400.0).abs() < 1e-12);
    }

    #[test]
    fn compute_sample_times_long_span() {
        // 365-day window at 1.0 samples/day → ceil(365 * 1) + 1 = 366.
        let times = compute_sample_times(0.0, 365.0 * 86400.0, 256, 8192, 1.0);
        assert_eq!(times.len(), 366);
    }

    #[test]
    fn compute_sample_times_clamp_min() {
        // Very short window: duration≈0 → n_raw = 1, clamped up to min_samples.
        let times = compute_sample_times(100.0, 100.0, 256, 8192, 1.0);
        assert_eq!(times.len(), 256);
        // All points should be at start since end == start.
        assert!((times[0] - 100.0).abs() < 1e-12);
        assert!((times[255] - 100.0).abs() < 1e-12);
    }

    #[test]
    fn compute_sample_times_clamp_max() {
        // Huge window with high samples_per_day → clamped down to max_samples.
        let times = compute_sample_times(0.0, 3650.0 * 86400.0, 256, 8192, 100.0);
        assert_eq!(times.len(), 8192);
    }

    // -- index identification ------------------------------------------------

    #[test]
    fn central_body_index_case_insensitive() {
        let bodies = vec![
            NBodyBodySpec {
                name: "Sun".to_string(),
                spice_id: "10".to_string(),
                mu: 132712.0,
            },
            NBodyBodySpec {
                name: "Earth".to_string(),
                spice_id: "399".to_string(),
                mu: 398600.0,
            },
            NBodyBodySpec {
                name: "Moon".to_string(),
                spice_id: "301".to_string(),
                mu: 4902.0,
            },
        ];

        // Lookup with different cases should all find index 1.
        for query in &["earth", "EARTH", "Earth", "eArTh"] {
            let idx = bodies
                .iter()
                .position(|b| b.name.eq_ignore_ascii_case(query));
            assert_eq!(idx, Some(1), "failed for query '{query}'");
        }
    }

    #[test]
    fn sun_body_index_found() {
        let bodies = vec![
            NBodyBodySpec {
                name: "Earth".to_string(),
                spice_id: "399".to_string(),
                mu: 398600.0,
            },
            NBodyBodySpec {
                name: "Sun".to_string(),
                spice_id: "10".to_string(),
                mu: 132712.0,
            },
            NBodyBodySpec {
                name: "Mars".to_string(),
                spice_id: "499".to_string(),
                mu: 42828.0,
            },
        ];

        let sun_idx = bodies
            .iter()
            .position(|b| b.name.eq_ignore_ascii_case("sun"));
        assert_eq!(sun_idx, Some(1));
    }

    #[test]
    fn sun_body_index_absent() {
        let bodies = vec![NBodyBodySpec {
            name: "Earth".to_string(),
            spice_id: "399".to_string(),
            mu: 398600.0,
        }];

        let sun_idx = bodies
            .iter()
            .position(|b| b.name.eq_ignore_ascii_case("sun"));
        assert_eq!(sun_idx, None);
    }

    #[test]
    fn build_nbody_ephemeris_populates_body_identity_and_layout_metadata() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let ephemeris = build_nbody_ephemeris_from_registry(
            &["earth", "moon", "sun"],
            "earth",
            0.0,
            0.0,
            0.0,
            1,
            1,
            1.0,
            "J2000",
            &ctx,
        )
        .expect("n-body ephemeris should build");

        assert_eq!(ephemeris.body_ids, vec!["earth", "moon", "sun"]);
        assert_eq!(ephemeris.all_n_bodies, 3);
        assert_eq!(ephemeris.n_third_bodies, 2);
        assert_eq!(ephemeris.central_body_index, Some(0));
        assert_eq!(ephemeris.sun_body_index, Some(2));
        assert_eq!(ephemeris.all_positions_flat.len(), 3 * 3);
        assert_eq!(ephemeris.third_body_positions_flat.len(), 2 * 3);
        assert_eq!(ephemeris.sample_times_rel.as_ref(), [0.0].as_slice());
        assert_eq!(ephemeris.central_mu, bodies.get("earth").unwrap().mu_km3_s2);
        assert_eq!(
            ephemeris.third_body_mus,
            vec![
                bodies.get("moon").unwrap().mu_km3_s2,
                bodies.get("sun").unwrap().mu_km3_s2
            ]
        );
        assert_eq!(
            ephemeris.body_radii,
            vec![
                bodies.get("earth").unwrap().radius_km,
                bodies.get("moon").unwrap().radius_km,
                bodies.get("sun").unwrap().radius_km,
            ]
        );
        assert_eq!(
            ephemeris.soi_radii,
            vec![
                bodies.soi_km("earth"),
                bodies.soi_km("moon"),
                bodies.soi_km("sun")
            ]
        );
    }
}
