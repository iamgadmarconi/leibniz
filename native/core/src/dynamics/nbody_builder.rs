//! Builder for N-body ephemeris data from SPICE.
//!
//! This module provides [`build_nbody_ephemeris`], which pre-samples body
//! positions from SPICE and packages them into a transport-neutral
//! [`NBodyEphemerisData`] struct suitable for constructing an N-body
//! dynamics model.

use crate::{
    bodies::BodyRegistry,
    errors::{LeibnizError, LeibnizResult},
    spice::{SpiceBackend, native::NativeSpiceBackend},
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
    pub third_body_positions_flat: Vec<f64>,
    /// Sample times relative to the epoch (seconds).
    pub sample_times_rel: Vec<f64>,
    /// Number of third bodies (excludes central body).
    pub n_third_bodies: usize,
    /// Flat array of ALL body positions relative to the central body (including
    /// the central body itself, whose entries are zeros).
    /// Layout: same as `third_body_positions_flat` but includes all bodies.
    pub all_positions_flat: Vec<f64>,
    /// Total number of bodies (including central body).
    pub all_n_bodies: usize,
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

/// Build pre-sampled N-body ephemeris data from SPICE.
///
/// Queries SPICE for body positions over the propagation window, producing a
/// transport-neutral [`NBodyEphemerisData`] that can be forwarded to an N-body
/// dynamics model without any SPICE dependency at propagation time.
pub fn build_nbody_ephemeris(
    spice: &NativeSpiceBackend,
    bodies: &[NBodyBodySpec],
    central_body: &str,
    epoch_et: f64,
    t0_rel: f64,
    t1_rel: f64,
    min_samples: usize,
    max_samples: usize,
    samples_per_day: f64,
) -> LeibnizResult<NBodyEphemerisData> {
    // 1. Compute absolute sample times.
    let sample_times_abs = compute_sample_times(
        epoch_et + t0_rel,
        epoch_et + t1_rel,
        min_samples,
        max_samples,
        samples_per_day,
    );
    let n_samples = sample_times_abs.len();

    // 2. Find the central body (case-insensitive name match).
    let central_idx = bodies
        .iter()
        .position(|b| b.name.eq_ignore_ascii_case(central_body))
        .ok_or_else(|| {
            LeibnizError::validation(format!(
                "central body '{central_body}' not found in bodies list"
            ))
        })?;
    let central_spice_id = &bodies[central_idx].spice_id;

    // 3-4. Sample positions for every body relative to the central body.
    let mut all_positions_flat: Vec<f64> = Vec::with_capacity(bodies.len() * n_samples * 3);

    for body in bodies {
        if body.spice_id == *central_spice_id {
            // Central body is at the origin — emit zeros.
            all_positions_flat.extend(std::iter::repeat_n(0.0, n_samples * 3));
        } else {
            let states = spice.spkezr_batch(
                &body.spice_id,
                &sample_times_abs,
                "ECLIPJ2000",
                "NONE",
                central_spice_id,
            )?;
            for st in &states {
                all_positions_flat.push(st[0]);
                all_positions_flat.push(st[1]);
                all_positions_flat.push(st[2]);
            }
        }
    }

    // 5. Build third-body subsets (skip the central body).
    let mut third_body_mus: Vec<f64> = Vec::with_capacity(bodies.len() - 1);
    let mut third_body_positions_flat: Vec<f64> =
        Vec::with_capacity((bodies.len() - 1) * n_samples * 3);

    for (i, body) in bodies.iter().enumerate() {
        if i == central_idx {
            continue;
        }
        third_body_mus.push(body.mu);
        let start = i * n_samples * 3;
        let end = start + n_samples * 3;
        third_body_positions_flat.extend_from_slice(&all_positions_flat[start..end]);
    }

    // 6. Find special body indices.
    let sun_body_index = bodies
        .iter()
        .position(|b| b.name.eq_ignore_ascii_case("sun"));

    // 7. Convert sample times to epoch-relative.
    let sample_times_rel: Vec<f64> = sample_times_abs.iter().map(|&t| t - epoch_et).collect();

    // 8. Assemble result.
    Ok(NBodyEphemerisData {
        central_mu: bodies[central_idx].mu,
        third_body_mus,
        third_body_positions_flat,
        sample_times_rel,
        n_third_bodies: bodies.len() - 1,
        all_positions_flat,
        all_n_bodies: bodies.len(),
        sun_body_index,
        central_body_index: Some(central_idx),
    })
}

// ---------------------------------------------------------------------------
// Registry-based builder
// ---------------------------------------------------------------------------

/// Build N-body ephemeris from a [`BodyRegistry`], resolving SPICE IDs and
/// gravitational parameters automatically.
///
/// This is the preferred entry point when a `BodyRegistry` is available.
/// The `body_names` are resolved via case-insensitive lookup in the registry.
pub fn build_nbody_ephemeris_from_registry(
    registry: &BodyRegistry,
    body_names: &[&str],
    central_body: &str,
    epoch_et: f64,
    t0_rel: f64,
    t1_rel: f64,
    min_samples: usize,
    max_samples: usize,
    samples_per_day: f64,
    spice: &dyn SpiceBackend,
) -> LeibnizResult<NBodyEphemerisData> {
    let mut body_specs = Vec::with_capacity(body_names.len());
    for &name in body_names {
        let body = registry.get(name).ok_or_else(|| {
            LeibnizError::validation(format!("Unknown body '{name}' in N-body setup"))
        })?;
        body_specs.push(NBodyBodySpec {
            name: body.key.clone(),
            spice_id: body.naif_id.to_string(),
            mu: body.mu_km3_s2,
        });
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
    let central_spice_id = &body_specs[central_idx].spice_id;

    // Sample positions for every body relative to the central body.
    let mut all_positions_flat: Vec<f64> =
        Vec::with_capacity(body_specs.len() * n_samples * 3);

    for spec in &body_specs {
        if spec.spice_id == *central_spice_id {
            all_positions_flat.extend(std::iter::repeat_n(0.0, n_samples * 3));
        } else {
            let states = spice.spkezr_batch(
                &spec.spice_id,
                &sample_times_abs,
                "ECLIPJ2000",
                "NONE",
                central_spice_id,
            )?;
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
        third_body_positions_flat,
        sample_times_rel,
        n_third_bodies: body_specs.len() - 1,
        all_positions_flat,
        all_n_bodies: body_specs.len(),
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
}
