//! Builder for N-body ephemeris data from the runtime body registry.
//!
//! This module pre-samples authoritative body states and packages them into a transport-neutral
//! [`NBodyEphemerisData`] struct suitable for constructing an N-body
//! dynamics model.

use std::sync::Arc;

use crate::{
    environment::{
        bodies::BodyRegistryKey,
        frames::{Frame, FrameAxes, FrameOrigin, InertialAxes},
    },
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
    },
};

// ---------------------------------------------------------------------------
// Types
// ---------------------------------------------------------------------------

/// Input descriptor for a body in N-body dynamics.
#[derive(Debug, Clone)]
pub struct NBodyBodySpec {
    pub name: BodyRegistryKey,
    /// SPICE body ID string, e.g. `"399"` for Earth.
    pub spice_id: String,
    /// Gravitational parameter in km^3/s^2.
    pub mu: f64,
}

/// Complete N-body ephemeris data (transport-neutral).
///
/// Contains pre-sampled states for all bodies in the system, plus the
/// subsets needed by the N-body dynamics model (third-body positions and
/// gravitational parameters, excluding the central body).
#[derive(Debug, Clone)]
pub struct NBodyEphemerisData {
    /// Body-centered inertial coordinate system shared by every stored state.
    pub reference_frame: Frame,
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
    /// Flat array of authoritative third-body velocities aligned exactly with
    /// `third_body_positions_flat`.
    pub third_body_velocities_flat: Arc<[f64]>,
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
    /// Flat array of authoritative velocities for every body, aligned exactly
    /// with `all_positions_flat`. The central body's entries are zeros because
    /// every state is expressed relative to that body.
    pub all_velocities_flat: Vec<f64>,
    /// Total number of bodies (including central body).
    pub all_n_bodies: usize,
    /// Canonical body ids in the same order used by `all_positions_flat` and
    /// any derived per-body metadata vectors.
    pub body_ids: Vec<BodyRegistryKey>,
    /// Physical body radii aligned with `body_ids`.
    pub body_radii: Vec<f64>,
    /// Optional sphere-of-influence radii aligned with `body_ids`. A body
    /// without an orbital parent has no SOI value.
    pub soi_radii: Vec<Option<f64>>,
    /// Index of the Sun in the `bodies` input slice, if present.
    pub sun_body_index: Option<usize>,
    /// Index of the central body in the `bodies` input slice.
    pub central_body_index: Option<usize>,
}

impl NBodyEphemerisData {
    fn state_scalar_count(&self) -> LeibnizResult<usize> {
        self.all_n_bodies
            .checked_mul(self.sample_times_rel.len())
            .and_then(|count| count.checked_mul(3))
            .ok_or_else(|| LeibnizError::validation("n-body ephemeris cardinality overflow"))
    }

    /// Validate that the serialized body ordering and coordinate-system origin
    /// identify one and the same center.
    pub(crate) fn validate_reference_frame(&self) -> LeibnizResult<()> {
        let central_index = self.central_body_index.ok_or_else(|| {
            LeibnizError::validation("n-body ephemeris is missing its central-body index")
        })?;
        let central_body = self.body_ids.get(central_index).ok_or_else(|| {
            LeibnizError::validation(format!(
                "n-body central-body index {central_index} is outside {} body ids",
                self.body_ids.len()
            ))
        })?;
        let FrameOrigin::CentralBody(frame_origin) = &self.reference_frame.origin else {
            return Err(LeibnizError::validation(
                "n-body ephemeris reference frame must have a central-body origin",
            ));
        };
        if frame_origin != central_body {
            return Err(LeibnizError::validation(format!(
                "n-body ephemeris frame origin '{frame_origin}' does not match indexed central body '{central_body}'"
            )));
        }
        if !matches!(self.reference_frame.axes, FrameAxes::Inertial(_)) {
            return Err(LeibnizError::validation(
                "n-body ephemeris reference frame must use inertial axes",
            ));
        }
        if self.body_ids.len() != self.all_n_bodies
            || self.body_radii.len() != self.all_n_bodies
            || self.soi_radii.len() != self.all_n_bodies
        {
            return Err(LeibnizError::validation(
                "n-body ephemeris body metadata cardinalities are inconsistent",
            ));
        }
        for (index, body_id) in self.body_ids.iter().enumerate() {
            if self.body_ids[..index].contains(body_id) {
                return Err(LeibnizError::validation(format!(
                    "n-body ephemeris contains duplicate body id '{body_id}'"
                )));
            }
        }
        if self
            .soi_radii
            .iter()
            .flatten()
            .any(|radius| !radius.is_finite() || *radius <= 0.0)
        {
            return Err(LeibnizError::validation(
                "n-body ephemeris SOI radii must be absent or finite and positive",
            ));
        }
        if let Some(sun_index) = self.sun_body_index
            && self.body_ids.get(sun_index).map(BodyRegistryKey::as_str) != Some("sun")
        {
            return Err(LeibnizError::validation(
                "n-body ephemeris Sun index does not identify the Sun",
            ));
        }
        if self.n_third_bodies != self.all_n_bodies.saturating_sub(1)
            || self.third_body_mus.len() != self.n_third_bodies
        {
            return Err(LeibnizError::validation(
                "n-body ephemeris third-body metadata cardinalities are inconsistent",
            ));
        }
        let expected_all = self.state_scalar_count()?;
        if self.all_positions_flat.len() != expected_all
            || self.all_velocities_flat.len() != expected_all
        {
            return Err(LeibnizError::validation(
                "n-body ephemeris all-body state arrays are inconsistent with their declared shape",
            ));
        }
        let expected_third = self
            .n_third_bodies
            .checked_mul(self.sample_times_rel.len())
            .and_then(|count| count.checked_mul(3))
            .ok_or_else(|| {
                LeibnizError::validation("n-body third-body ephemeris cardinality overflow")
            })?;
        if self.third_body_positions_flat.len() != expected_third
            || self.third_body_velocities_flat.len() != expected_third
        {
            return Err(LeibnizError::validation(
                "n-body ephemeris third-body states are inconsistent with their declared shape",
            ));
        }
        if self.sample_times_rel.is_empty()
            || self.sample_times_rel.iter().any(|time| !time.is_finite())
            || self
                .sample_times_rel
                .windows(2)
                .any(|window| window[1] <= window[0])
        {
            return Err(LeibnizError::validation(
                "n-body ephemeris sample times must be finite and strictly increasing",
            ));
        }
        if self
            .all_positions_flat
            .iter()
            .chain(&self.all_velocities_flat)
            .chain(self.third_body_positions_flat.iter())
            .chain(self.third_body_velocities_flat.iter())
            .any(|value| !value.is_finite())
        {
            return Err(LeibnizError::validation(
                "n-body ephemeris states must be finite",
            ));
        }
        let n_samples = self.sample_times_rel.len();
        let central_start = central_index * n_samples * 3;
        let central_end = central_start + n_samples * 3;
        if self.all_positions_flat[central_start..central_end]
            .iter()
            .chain(&self.all_velocities_flat[central_start..central_end])
            .any(|value| *value != 0.0)
        {
            return Err(LeibnizError::validation(
                "n-body ephemeris central-body states must be zero in its own reference frame",
            ));
        }
        let mut third_offset = 0;
        for body_index in 0..self.all_n_bodies {
            if body_index == central_index {
                continue;
            }
            let all_start = body_index * n_samples * 3;
            let all_end = all_start + n_samples * 3;
            let third_end = third_offset + n_samples * 3;
            if self.all_positions_flat[all_start..all_end]
                != self.third_body_positions_flat[third_offset..third_end]
                || self.all_velocities_flat[all_start..all_end]
                    != self.third_body_velocities_flat[third_offset..third_end]
            {
                return Err(LeibnizError::validation(
                    "n-body ephemeris third-body states disagree with all-body states",
                ));
            }
            third_offset = third_end;
        }
        if !self.central_mu.is_finite() || self.central_mu <= 0.0 {
            return Err(LeibnizError::validation(
                "n-body ephemeris central gravitational parameter must be finite and positive",
            ));
        }
        if self
            .third_body_mus
            .iter()
            .any(|mu| !mu.is_finite() || *mu <= 0.0)
        {
            return Err(LeibnizError::validation(
                "n-body ephemeris third-body gravitational parameters must be finite and positive",
            ));
        }
        Ok(())
    }

    pub(crate) fn central_body_id(&self) -> LeibnizResult<&BodyRegistryKey> {
        self.validate_reference_frame()?;
        let index = self.central_body_index.ok_or_else(|| {
            LeibnizError::runtime("validated n-body ephemeris lost its central-body index")
        })?;
        self.body_ids.get(index).ok_or_else(|| {
            LeibnizError::runtime("validated n-body ephemeris lost its central-body identity")
        })
    }

    pub(crate) fn inertial_axes(&self) -> LeibnizResult<InertialAxes> {
        self.validate_reference_frame()?;
        match &self.reference_frame.axes {
            FrameAxes::Inertial(axes) => Ok(*axes),
            _ => Err(LeibnizError::runtime(
                "validated n-body ephemeris lost its inertial axes",
            )),
        }
    }

    fn body_mus(&self) -> LeibnizResult<Vec<f64>> {
        self.validate_reference_frame()?;
        let central_index = self.central_body_index.ok_or_else(|| {
            LeibnizError::runtime("validated n-body ephemeris lost its central-body index")
        })?;
        let mut third_mus = self.third_body_mus.iter().copied();
        let mut mus = Vec::with_capacity(self.all_n_bodies);
        for index in 0..self.all_n_bodies {
            if index == central_index {
                mus.push(self.central_mu);
            } else {
                mus.push(third_mus.next().ok_or_else(|| {
                    LeibnizError::runtime(
                        "validated n-body ephemeris lost a third-body gravitational parameter",
                    )
                })?);
            }
        }
        if third_mus.next().is_some() {
            return Err(LeibnizError::runtime(
                "validated n-body ephemeris retained an unassigned gravitational parameter",
            ));
        }
        Ok(mus)
    }

    /// Re-express every body state relative to `center`, preserving the
    /// original inertial axes and ephemeris time origin.
    pub(crate) fn centered_on(&self, center: &BodyRegistryKey) -> LeibnizResult<Self> {
        self.validate_reference_frame()?;
        let center_index = self
            .body_ids
            .iter()
            .position(|body| body == center)
            .ok_or_else(|| {
                LeibnizError::validation(format!(
                    "n-body ephemeris cannot center on missing body '{center}'"
                ))
            })?;
        if self.central_body_index == Some(center_index) {
            return Ok(self.clone());
        }

        let mus = self.body_mus()?;
        let n_samples = self.sample_times_rel.len();
        let mut all_positions_flat = Vec::with_capacity(self.all_positions_flat.len());
        let mut all_velocities_flat = Vec::with_capacity(self.all_velocities_flat.len());
        for body_index in 0..self.all_n_bodies {
            for sample_index in 0..n_samples {
                let body_offset = (body_index * n_samples + sample_index) * 3;
                let center_offset = (center_index * n_samples + sample_index) * 3;
                for axis in 0..3 {
                    all_positions_flat.push(
                        self.all_positions_flat[body_offset + axis]
                            - self.all_positions_flat[center_offset + axis],
                    );
                    all_velocities_flat.push(
                        self.all_velocities_flat[body_offset + axis]
                            - self.all_velocities_flat[center_offset + axis],
                    );
                }
            }
        }

        let mut third_body_mus = Vec::with_capacity(self.all_n_bodies.saturating_sub(1));
        let mut third_body_positions_flat = Vec::with_capacity(
            self.all_n_bodies
                .saturating_sub(1)
                .checked_mul(n_samples)
                .and_then(|count| count.checked_mul(3))
                .ok_or_else(|| {
                    LeibnizError::validation("centered n-body ephemeris cardinality overflow")
                })?,
        );
        let mut third_body_velocities_flat =
            Vec::with_capacity(third_body_positions_flat.capacity());
        for body_index in 0..self.all_n_bodies {
            if body_index == center_index {
                continue;
            }
            third_body_mus.push(mus[body_index]);
            let start = body_index * n_samples * 3;
            let end = start + n_samples * 3;
            third_body_positions_flat.extend_from_slice(&all_positions_flat[start..end]);
            third_body_velocities_flat.extend_from_slice(&all_velocities_flat[start..end]);
        }

        let axes = self.inertial_axes()?;
        let centered = Self {
            reference_frame: Frame::new(
                FrameOrigin::CentralBody(center.clone()),
                FrameAxes::Inertial(axes),
            ),
            central_mu: mus[center_index],
            third_body_mus,
            third_body_positions_flat: Arc::from(third_body_positions_flat),
            third_body_velocities_flat: Arc::from(third_body_velocities_flat),
            sample_times_rel: self.sample_times_rel.clone(),
            n_third_bodies: self.all_n_bodies.saturating_sub(1),
            all_positions_flat,
            all_velocities_flat,
            all_n_bodies: self.all_n_bodies,
            body_ids: self.body_ids.clone(),
            body_radii: self.body_radii.clone(),
            soi_radii: self.soi_radii.clone(),
            sun_body_index: self.sun_body_index,
            central_body_index: Some(center_index),
        };
        centered.validate_reference_frame()?;
        Ok(centered)
    }
}

// ---------------------------------------------------------------------------
// Sample-time computation (matches Python's compute_sample_times exactly)
// ---------------------------------------------------------------------------

/// Compute linearly-spaced absolute sample times between `start` and `end`.
///
/// Mirrors `EphemerisManager.compute_sample_times` in the Python package so
/// that both paths produce identical grids.
pub(crate) fn nbody_sample_count(
    start: f64,
    end: f64,
    min_samples: usize,
    max_samples: usize,
    samples_per_day: f64,
) -> usize {
    let duration_s = (end - start).max(0.0);
    let raw_intervals = (duration_s / 86400.0 * samples_per_day).ceil();
    let n_raw = if !raw_intervals.is_finite() || raw_intervals >= usize::MAX as f64 {
        usize::MAX
    } else {
        (raw_intervals as usize).saturating_add(1)
    };
    n_raw.clamp(min_samples, max_samples)
}

fn compute_sample_times(
    start: f64,
    end: f64,
    min_samples: usize,
    max_samples: usize,
    samples_per_day: f64,
) -> Vec<f64> {
    let n = nbody_sample_count(start, end, min_samples, max_samples, samples_per_day);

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
/// `axes` identifies the inertial axes the positions are sampled in. It must
/// match the frame the propagated state rides in (the scenario
/// frame — `J2000` for mission scenarios), otherwise third-body accelerations
/// are tilted by the inter-frame rotation.
pub fn build_nbody_ephemeris_from_registry(
    body_names: &[BodyRegistryKey],
    central_body: &BodyRegistryKey,
    epoch_et: f64,
    t0_rel: f64,
    t1_rel: f64,
    min_samples: usize,
    max_samples: usize,
    samples_per_day: f64,
    axes: InertialAxes,
    ctx: &Context<'_>,
) -> LeibnizResult<NBodyEphemerisData> {
    if body_names.is_empty() {
        return Err(LeibnizError::validation(
            "n-body setup requires at least one body",
        ));
    }
    let registry = ctx.bodies();
    let mut body_specs = Vec::with_capacity(body_names.len());
    let mut bodies = Vec::with_capacity(body_names.len());
    let mut body_radii = Vec::with_capacity(body_names.len());
    let mut soi_radii = Vec::with_capacity(body_names.len());
    for name in body_names {
        let body = registry.get_by_key(name).ok_or_else(|| {
            LeibnizError::validation(format!("Unknown body '{name}' in N-body setup"))
        })?;
        body_radii.push(body.radius_km);
        soi_radii.push(registry.soi_km(name)?);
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
        .position(|b| &b.name == central_body)
        .ok_or_else(|| {
            LeibnizError::validation(format!(
                "central body '{central_body}' not found in bodies list"
            ))
        })?;
    let central_body = bodies[central_idx];

    // Sample authoritative states for every body relative to the central body. Routing
    // through `CelestialBody::states_at` supports element-based custom
    // bodies (Keplerian/TLE) alongside SPICE-backed catalog bodies.
    let mut all_positions_flat: Vec<f64> = Vec::with_capacity(body_specs.len() * n_samples * 3);
    let mut all_velocities_flat: Vec<f64> = Vec::with_capacity(body_specs.len() * n_samples * 3);

    for body in &bodies {
        if body.key == central_body.key {
            all_positions_flat.extend(std::iter::repeat_n(0.0, n_samples * 3));
            all_velocities_flat.extend(std::iter::repeat_n(0.0, n_samples * 3));
        } else {
            let states = body.states_at(&sample_times_abs, central_body, axes.spice_name(), ctx)?;
            if states.len() != n_samples {
                return Err(LeibnizError::runtime(format!(
                    "body '{}' returned {} states for {} requested N-body epochs",
                    body.key,
                    states.len(),
                    n_samples
                )));
            }
            for st in &states {
                all_positions_flat.extend_from_slice(&st[..3]);
                all_velocities_flat.extend_from_slice(&st[3..]);
            }
        }
    }

    // Build third-body subsets.
    let mut third_body_mus: Vec<f64> = Vec::with_capacity(body_specs.len() - 1);
    let mut third_body_positions_flat: Vec<f64> =
        Vec::with_capacity((body_specs.len() - 1) * n_samples * 3);
    let mut third_body_velocities_flat: Vec<f64> =
        Vec::with_capacity((body_specs.len() - 1) * n_samples * 3);

    for (i, spec) in body_specs.iter().enumerate() {
        if i == central_idx {
            continue;
        }
        third_body_mus.push(spec.mu);
        let start = i * n_samples * 3;
        let end = start + n_samples * 3;
        third_body_positions_flat.extend_from_slice(&all_positions_flat[start..end]);
        third_body_velocities_flat.extend_from_slice(&all_velocities_flat[start..end]);
    }

    let sun_body_index = body_specs.iter().position(|b| b.name.as_str() == "sun");

    let sample_times_rel: Vec<f64> = sample_times_abs.iter().map(|&t| t - epoch_et).collect();

    let ephemeris = NBodyEphemerisData {
        reference_frame: Frame::new(
            FrameOrigin::CentralBody(central_body.key.clone()),
            FrameAxes::Inertial(axes),
        ),
        central_mu: body_specs[central_idx].mu,
        third_body_mus,
        third_body_positions_flat: Arc::from(third_body_positions_flat),
        third_body_velocities_flat: Arc::from(third_body_velocities_flat),
        sample_times_rel: Arc::from(sample_times_rel),
        n_third_bodies: body_specs.len() - 1,
        all_positions_flat,
        all_velocities_flat,
        all_n_bodies: body_specs.len(),
        body_ids: body_specs.iter().map(|spec| spec.name.clone()).collect(),
        body_radii,
        soi_radii,
        sun_body_index,
        central_body_index: Some(central_idx),
    };
    ephemeris.validate_reference_frame()?;
    Ok(ephemeris)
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

    fn body_key(value: &'static str) -> BodyRegistryKey {
        BodyRegistryKey::from_static(value)
    }

    #[derive(Clone, Copy)]
    struct MockSpice;

    impl SpiceBackend for MockSpice {
        fn capabilities(&self) -> crate::environment::spice::SpiceCapabilities {
            crate::environment::spice::SpiceCapabilities::only(
                crate::environment::spice::SpiceCapability::EphemerisStates,
            )
            .with(crate::environment::spice::SpiceCapability::FrameTransforms)
        }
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
            let relative_id = target - observer;
            Ok([
                relative_id + et,
                relative_id + et,
                relative_id + et,
                relative_id * 0.1,
                relative_id * 0.2,
                relative_id * 0.3,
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
                name: body_key("sun"),
                spice_id: "10".to_string(),
                mu: 132712.0,
            },
            NBodyBodySpec {
                name: body_key("earth"),
                spice_id: "399".to_string(),
                mu: 398600.0,
            },
            NBodyBodySpec {
                name: body_key("moon"),
                spice_id: "301".to_string(),
                mu: 4902.0,
            },
        ];

        // Every external spelling canonicalizes to the same typed identity.
        for query in &["earth", "EARTH", "Earth", "eArTh"] {
            let query = BodyRegistryKey::new(query).expect("query key must canonicalize");
            let idx = bodies.iter().position(|body| body.name == query);
            assert_eq!(idx, Some(1), "failed for query '{query}'");
        }
    }

    #[test]
    fn sun_body_index_found() {
        let bodies = vec![
            NBodyBodySpec {
                name: body_key("earth"),
                spice_id: "399".to_string(),
                mu: 398600.0,
            },
            NBodyBodySpec {
                name: body_key("sun"),
                spice_id: "10".to_string(),
                mu: 132712.0,
            },
            NBodyBodySpec {
                name: body_key("mars"),
                spice_id: "499".to_string(),
                mu: 42828.0,
            },
        ];

        let sun_idx = bodies.iter().position(|body| body.name == body_key("sun"));
        assert_eq!(sun_idx, Some(1));
    }

    #[test]
    fn sun_body_index_absent() {
        let bodies = vec![NBodyBodySpec {
            name: body_key("earth"),
            spice_id: "399".to_string(),
            mu: 398600.0,
        }];

        let sun_idx = bodies.iter().position(|body| body.name == body_key("sun"));
        assert_eq!(sun_idx, None);
    }

    #[test]
    fn build_nbody_ephemeris_populates_body_identity_and_layout_metadata() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let ephemeris = build_nbody_ephemeris_from_registry(
            &[body_key("earth"), body_key("moon"), body_key("sun")],
            &body_key("earth"),
            0.0,
            0.0,
            0.0,
            1,
            1,
            1.0,
            InertialAxes::J2000,
            &ctx,
        )
        .expect("n-body ephemeris should build");

        assert_eq!(
            ephemeris.body_ids,
            vec![body_key("earth"), body_key("moon"), body_key("sun")]
        );
        assert_eq!(ephemeris.all_n_bodies, 3);
        assert_eq!(ephemeris.n_third_bodies, 2);
        assert_eq!(ephemeris.central_body_index, Some(0));
        assert_eq!(ephemeris.sun_body_index, Some(2));
        assert_eq!(ephemeris.all_positions_flat.len(), 3 * 3);
        assert_eq!(ephemeris.all_velocities_flat.len(), 3 * 3);
        assert_eq!(
            &ephemeris.all_velocities_flat[3..6],
            [-9.8, -19.6, -29.4].as_slice()
        );
        assert_eq!(ephemeris.third_body_positions_flat.len(), 2 * 3);
        assert_eq!(ephemeris.third_body_velocities_flat.len(), 2 * 3);
        assert_eq!(
            &ephemeris.third_body_velocities_flat[..3],
            [-9.8, -19.6, -29.4].as_slice()
        );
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
                bodies.soi_km("earth").expect("Earth metadata"),
                bodies.soi_km("moon").expect("Moon metadata"),
                bodies.soi_km("sun").expect("Sun metadata")
            ]
        );
    }

    fn sun_centered_mars_ephemeris() -> NBodyEphemerisData {
        NBodyEphemerisData {
            reference_frame: Frame::new(
                FrameOrigin::CentralBody(body_key("sun")),
                FrameAxes::Inertial(InertialAxes::EclipJ2000),
            ),
            central_mu: 1_000.0,
            third_body_mus: vec![10.0],
            third_body_positions_flat: Arc::from(vec![100.0, 0.0, 0.0, 110.0, 0.0, 0.0]),
            third_body_velocities_flat: Arc::from(vec![1.0, 0.0, 0.0, 1.0, 0.0, 0.0]),
            sample_times_rel: Arc::from(vec![0.0, 10.0]),
            n_third_bodies: 1,
            all_positions_flat: vec![
                0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 100.0, 0.0, 0.0, 110.0, 0.0, 0.0,
            ],
            all_velocities_flat: vec![0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0],
            all_n_bodies: 2,
            body_ids: vec![body_key("sun"), body_key("mars")],
            body_radii: vec![696_340.0, 3_396.2],
            soi_radii: vec![None, Some(577_227.0)],
            sun_body_index: Some(0),
            central_body_index: Some(0),
        }
    }

    #[test]
    fn centered_on_reprojects_sun_ephemeris_to_mars_with_provenance() {
        let centered = sun_centered_mars_ephemeris()
            .centered_on(&body_key("mars"))
            .expect("Mars-centered ephemeris should be prepared");

        assert_eq!(
            centered.reference_frame,
            Frame::new(
                FrameOrigin::CentralBody(body_key("mars")),
                FrameAxes::Inertial(InertialAxes::EclipJ2000),
            )
        );
        assert_eq!(centered.central_body_id().unwrap(), &body_key("mars"));
        assert_eq!(centered.central_mu, 10.0);
        assert_eq!(centered.third_body_mus, vec![1_000.0]);
        assert_eq!(
            centered.third_body_positions_flat.as_ref(),
            [-100.0, 0.0, 0.0, -110.0, 0.0, 0.0]
        );
        assert_eq!(
            centered.third_body_velocities_flat.as_ref(),
            [-1.0, 0.0, 0.0, -1.0, 0.0, 0.0]
        );
        assert_eq!(
            &centered.all_positions_flat[0..6],
            [-100.0, 0.0, 0.0, -110.0, 0.0, 0.0]
        );
        assert_eq!(&centered.all_positions_flat[6..12], [0.0; 6]);
        assert_eq!(
            &centered.all_velocities_flat[0..6],
            [-1.0, 0.0, 0.0, -1.0, 0.0, 0.0]
        );
        assert_eq!(&centered.all_velocities_flat[6..12], [0.0; 6]);
        assert_eq!(centered.sample_times_rel.as_ref(), [0.0, 10.0]);
    }

    #[test]
    fn validation_rejects_frame_origin_that_disagrees_with_center_index() {
        let mut ephemeris = sun_centered_mars_ephemeris();
        ephemeris.reference_frame = Frame::new(
            FrameOrigin::CentralBody(body_key("mars")),
            FrameAxes::Inertial(InertialAxes::EclipJ2000),
        );

        let error = ephemeris
            .validate_reference_frame()
            .expect_err("wrong-center ephemeris provenance must fail");

        assert!(
            error
                .to_string()
                .contains("does not match indexed central body")
        );
    }

    #[test]
    fn centered_on_rejects_unprepared_target_body() {
        let error = sun_centered_mars_ephemeris()
            .centered_on(&body_key("earth"))
            .expect_err("an unprepared target cannot produce a centered N-body model");

        assert!(
            error
                .to_string()
                .contains("cannot center on missing body 'earth'")
        );
    }
}
