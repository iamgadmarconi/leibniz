//! Frame basis vectors (XYZ axes) and satellite LVLH frame.
//!
//! All math is computed in Rust. Returns unit vectors expressed in the
//! J2000 inertial frame.

use std::collections::HashMap;

use crate::{
    environment::{
        bodies::BodyRegistryKey,
        frames::{
            Frame, FrameContext, FrameParamValue, FrameRequest, LocalOrbitalBasis,
            MAX_FRAME_TIME_SAMPLES, MAX_FRAME_TRAJECTORY_STATES, engines::frame_basis,
            resolve_body_positions, validate_len_limit,
        },
    },
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
        validation::{require_all_finite, require_strictly_increasing},
    },
};

// ---------------------------------------------------------------------------
// Types
// ---------------------------------------------------------------------------

/// 3x3 matrix of unit vectors: rows are x, y, z axes in inertial frame.
pub type Basis3 = crate::environment::frames::engines::Basis3;

/// Result of frame vectors computation.
#[derive(Clone, Debug)]
pub struct FrameVectorsResult {
    /// Frame type identifier.
    pub frame_type: String,
    /// XYZ basis at each time sample. `basis[i]` = [x_axis, y_axis, z_axis].
    pub basis: Vec<Basis3>,
}

/// LVLH (Local Vertical Local Horizontal) basis at satellite.
#[derive(Clone, Debug)]
pub struct LvlhResult {
    /// R, S, W basis at each trajectory point. `basis[i]` = [r_axis, s_axis, w_axis].
    pub basis: Vec<Basis3>,
}

// ---------------------------------------------------------------------------
// Frame XYZ basis
// ---------------------------------------------------------------------------

/// Compute XYZ unit vectors for a frame at each time sample.
///
/// Returns basis matrices where `basis[i][axis]` is the axis vector (x=0, y=1, z=2)
/// expressed in J2000 inertial coordinates.
///
/// Dispatches through the `FrameEngineRegistry`. Local-orbital frames
/// (LVLH/RTN/VNB/QSW/TNW) require trajectory-defining states in `frame_ctx`
/// and will return an error when those are missing — there is no silent
/// identity-basis fallback.
pub(crate) fn frame_xyz_basis(
    ctx: &Context<'_>,
    frame_type: &str,
    reference_body: &str,
    frame_params: &HashMap<String, FrameParamValue>,
    frame_ctx: &FrameContext<'_>,
) -> LeibnizResult<FrameVectorsResult> {
    let frame = Frame::parse(frame_type, reference_body, frame_params)?;
    let basis = frame_basis(ctx, &frame, frame_ctx)?;
    Ok(FrameVectorsResult {
        frame_type: frame_type.to_string(),
        basis,
    })
}

pub fn frame_xyz_basis_from_context(
    ctx: &Context<'_>,
    frame_type: &str,
    reference_body: &str,
    frame_params: &HashMap<String, FrameParamValue>,
    sample_times: &[f64],
) -> LeibnizResult<FrameVectorsResult> {
    frame_xyz_basis_with_trajectory(
        ctx,
        frame_type,
        reference_body,
        frame_params,
        sample_times,
        None,
        None,
    )
}

/// Variant of [`frame_xyz_basis_from_context`] that forwards an optional
/// spacecraft trajectory. Local-orbital frames need the trajectory to
/// produce a non-identity basis; supplying it here is the correct call shape
/// from the Python bindings.
pub fn frame_xyz_basis_with_trajectory(
    ctx: &Context<'_>,
    frame_type: &str,
    reference_body: &str,
    frame_params: &HashMap<String, FrameParamValue>,
    sample_times: &[f64],
    trajectory_states: Option<Vec<Vec<f64>>>,
    trajectory_times: Option<Vec<f64>>,
) -> LeibnizResult<FrameVectorsResult> {
    validate_time_axis("sample_times", sample_times, MAX_FRAME_TIME_SAMPLES)?;
    validate_optional_trajectory(trajectory_states.as_deref(), trajectory_times.as_deref())?;
    let frame = Frame::parse(frame_type, reference_body, frame_params)?;
    let request = FrameRequest::from_frame(
        &frame,
        sample_times,
        trajectory_states,
        trajectory_times,
        None,
        None,
        ctx,
    )?;
    let frame_ctx = request.context();
    frame_xyz_basis(ctx, frame_type, reference_body, frame_params, &frame_ctx)
}

// ---------------------------------------------------------------------------
// LVLH (Local Vertical Local Horizontal)
// ---------------------------------------------------------------------------

/// Allocation-free validation for the externally supplied LVLH sample shape.
///
/// Bindings use this before copying payloads. A trajectory always has an
/// explicit, exactly aligned time axis. Reference positions, velocities, and
/// their sample times are either all absent or all present with one exact
/// cardinality.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FrameVectorSampleShape {
    trajectory_count: usize,
    reference_count: Option<usize>,
}

impl FrameVectorSampleShape {
    pub fn validate(
        trajectory_state_count: usize,
        trajectory_time_count: Option<usize>,
        reference_position_count: Option<usize>,
        reference_velocity_count: Option<usize>,
        reference_time_count: Option<usize>,
    ) -> LeibnizResult<Self> {
        require_non_empty_count(
            "trajectory_states",
            trajectory_state_count,
            MAX_FRAME_TRAJECTORY_STATES,
        )?;

        let trajectory_time_count = trajectory_time_count.ok_or_else(|| {
            LeibnizError::validation("trajectory_times must be supplied with trajectory_states")
        })?;
        require_cardinality(
            "trajectory_times",
            trajectory_state_count,
            trajectory_time_count,
        )?;

        let reference_count = match (
            reference_position_count,
            reference_velocity_count,
            reference_time_count,
        ) {
            (None, None, None) => None,
            (Some(position_count), Some(velocity_count), Some(time_count)) => Some(
                validate_reference_shape(position_count, velocity_count, time_count)?,
            ),
            _ => {
                return Err(LeibnizError::validation(
                    "ref_positions, ref_velocities, and sample_times must be supplied together",
                ));
            }
        };

        Ok(Self {
            trajectory_count: trajectory_state_count,
            reference_count,
        })
    }

    pub const fn trajectory_count(self) -> usize {
        self.trajectory_count
    }

    pub const fn reference_count(self) -> Option<usize> {
        self.reference_count
    }
}

/// Valid-by-construction reference state samples used by frame-vector math.
#[derive(Clone, Debug)]
pub struct FrameVectorReferenceSeries {
    sample_times: Vec<f64>,
    states: Vec<[f64; 6]>,
}

impl FrameVectorReferenceSeries {
    pub fn new(
        sample_times: Vec<f64>,
        positions: Vec<[f64; 3]>,
        velocities: Vec<[f64; 3]>,
    ) -> LeibnizResult<Self> {
        validate_reference_shape(positions.len(), velocities.len(), sample_times.len())?;
        validate_time_axis("sample_times", &sample_times, MAX_FRAME_TIME_SAMPLES)?;
        validate_vec3_series("ref_positions", &positions)?;
        validate_vec3_series("ref_velocities", &velocities)?;

        let states = positions
            .into_iter()
            .zip(velocities)
            .map(|(position, velocity)| {
                [
                    position[0],
                    position[1],
                    position[2],
                    velocity[0],
                    velocity[1],
                    velocity[2],
                ]
            })
            .collect();

        Ok(Self {
            sample_times,
            states,
        })
    }

    fn len(&self) -> usize {
        self.states.len()
    }

    fn interval(&self) -> (f64, f64) {
        // Construction rejects an empty series, so both accesses are safe.
        (self.sample_times[0], self.sample_times[self.len() - 1])
    }

    /// Interpolate inside the closed reference interval.
    ///
    /// Unlike the legacy frame interpolation helper this never clamps and
    /// never manufactures a zero vector for an empty series.
    fn sample_at(&self, time: f64) -> LeibnizResult<[f64; 6]> {
        if !time.is_finite() {
            return Err(LeibnizError::validation(
                "reference query time must be finite",
            ));
        }

        let (first, last) = self.interval();
        if time < first || time > last {
            return Err(LeibnizError::validation(format!(
                "trajectory time {time} lies outside reference sample interval [{first}, {last}]"
            )));
        }

        match self
            .sample_times
            .binary_search_by(|sample_time| sample_time.total_cmp(&time))
        {
            Ok(index) => Ok(self.states[index]),
            Err(upper) => {
                let lower = upper.checked_sub(1).ok_or_else(|| {
                    LeibnizError::runtime("validated reference interpolation lost its lower bound")
                })?;
                let t0 = self.sample_times[lower];
                let t1 = self.sample_times[upper];
                let fraction = (time - t0) / (t1 - t0);
                let sample = std::array::from_fn(|component| {
                    self.states[lower][component] * (1.0 - fraction)
                        + self.states[upper][component] * fraction
                });
                if sample.iter().any(|component| !component.is_finite()) {
                    return Err(LeibnizError::runtime(
                        "reference-state interpolation produced a non-finite value",
                    ));
                }
                Ok(sample)
            }
        }
    }
}

/// Exactly aligned, finite, time-ordered inputs for LVLH frame-vector math.
#[derive(Clone, Debug)]
pub struct FrameVectorSamples {
    trajectory_states: Vec<[f64; 6]>,
    trajectory_times: Vec<f64>,
    reference: Option<FrameVectorReferenceSeries>,
}

impl FrameVectorSamples {
    pub fn new(
        trajectory_states: Vec<[f64; 6]>,
        trajectory_times: Vec<f64>,
        reference: Option<FrameVectorReferenceSeries>,
    ) -> LeibnizResult<Self> {
        let reference_count = reference.as_ref().map(FrameVectorReferenceSeries::len);
        FrameVectorSampleShape::validate(
            trajectory_states.len(),
            Some(trajectory_times.len()),
            reference_count,
            reference_count,
            reference_count,
        )?;
        validate_time_axis(
            "trajectory_times",
            &trajectory_times,
            MAX_FRAME_TRAJECTORY_STATES,
        )?;
        validate_state_series("trajectory_states", &trajectory_states)?;

        if let Some(reference) = &reference {
            let (first, last) = reference.interval();
            if let Some((index, time)) = trajectory_times
                .iter()
                .copied()
                .enumerate()
                .find(|(_, time)| *time < first || *time > last)
            {
                return Err(LeibnizError::validation(format!(
                    "trajectory_times[{index}]={time} lies outside reference sample interval [{first}, {last}]"
                )));
            }
        }

        Ok(Self {
            trajectory_states,
            trajectory_times,
            reference,
        })
    }

    pub(crate) fn from_rows(
        trajectory_states: &[Vec<f64>],
        trajectory_times: &[f64],
        reference: Option<FrameVectorReferenceSeries>,
    ) -> LeibnizResult<Self> {
        let reference_count = reference.as_ref().map(FrameVectorReferenceSeries::len);
        FrameVectorSampleShape::validate(
            trajectory_states.len(),
            Some(trajectory_times.len()),
            reference_count,
            reference_count,
            reference_count,
        )?;
        validate_time_axis(
            "trajectory_times",
            trajectory_times,
            MAX_FRAME_TRAJECTORY_STATES,
        )?;
        validate_trajectory_rows(trajectory_states)?;
        let states = trajectory_states
            .iter()
            .map(|row| [row[0], row[1], row[2], row[3], row[4], row[5]])
            .collect();
        Self::new(states, trajectory_times.to_vec(), reference)
    }
}

/// Compute LVLH (RSW) basis at satellite from position and velocity.
///
/// - R (radial): along position vector
/// - W (cross-track): along angular momentum (r x v)
/// - S (along-track): W x R
///
/// All vectors are in ECLIPJ2000. Degenerate states are rejected because they
/// do not define a local-orbital frame. Relative states use the validated,
/// in-range reference interpolation policy embedded in `samples`.
pub fn lvlh_basis(samples: &FrameVectorSamples) -> LeibnizResult<LvlhResult> {
    let mut basis = Vec::with_capacity(samples.trajectory_states.len());
    for (state, time) in samples
        .trajectory_states
        .iter()
        .zip(samples.trajectory_times.iter().copied())
    {
        let mut r = [state[0], state[1], state[2]];
        let mut v = [state[3], state[4], state[5]];

        if let Some(reference) = &samples.reference {
            let reference_state = reference.sample_at(time)?;
            r = [
                r[0] - reference_state[0],
                r[1] - reference_state[1],
                r[2] - reference_state[2],
            ];
            v = [
                v[0] - reference_state[3],
                v[1] - reference_state[4],
                v[2] - reference_state[5],
            ];
        }

        basis.push(LocalOrbitalBasis::rsw(r, v)?.rows());
    }

    Ok(LvlhResult { basis })
}

// ---------------------------------------------------------------------------
// Convenience: compute both frame XYZ and LVLH in one call
// ---------------------------------------------------------------------------

/// Combined result with frame XYZ and LVLH.
#[derive(Clone, Debug)]
pub struct FrameVectorsBundle {
    pub frame_xyz: FrameVectorsResult,
    pub lvlh: Option<LvlhResult>,
}

pub fn compute_frame_vectors_from_context(
    ctx: &Context<'_>,
    frame_type: &str,
    reference_body: &str,
    frame_params: &HashMap<String, FrameParamValue>,
    sample_times: &[f64],
    trajectory_states: Option<Vec<Vec<f64>>>,
    trajectory_times: Option<Vec<f64>>,
) -> LeibnizResult<FrameVectorsBundle> {
    validate_time_axis("sample_times", sample_times, MAX_FRAME_TIME_SAMPLES)?;
    validate_optional_trajectory(trajectory_states.as_deref(), trajectory_times.as_deref())?;
    let frame = Frame::parse(frame_type, reference_body, frame_params)?;
    let reference_key = BodyRegistryKey::new(reference_body)?;
    let request = FrameRequest::from_frame(
        &frame,
        sample_times,
        trajectory_states,
        trajectory_times,
        None,
        None,
        ctx,
    )?;
    let frame_ctx = request.context();
    let lvlh_samples = frame_ctx
        .trajectory
        .trajectory_states
        .map(|states| {
            frame_vector_samples_from_bundle(
                states,
                frame_ctx.trajectory.trajectory_times,
                frame_ctx.body_ephemeris,
                frame_ctx.trajectory.sample_times,
                &reference_key,
            )
        })
        .transpose()?;
    let frame_xyz = frame_xyz_basis(ctx, frame_type, reference_body, frame_params, &frame_ctx)?;
    let lvlh = lvlh_samples.as_ref().map(lvlh_basis).transpose()?;

    Ok(FrameVectorsBundle { frame_xyz, lvlh })
}

fn frame_vector_samples_from_bundle(
    trajectory_states: &[Vec<f64>],
    trajectory_times: Option<&[f64]>,
    body_ephemeris: &crate::environment::frames::FrameBundle,
    sample_times: Option<&[f64]>,
    reference_key: &BodyRegistryKey,
) -> LeibnizResult<FrameVectorSamples> {
    let trajectory_times = trajectory_times.ok_or_else(|| {
        LeibnizError::validation("trajectory_times must be supplied with trajectory_states")
    })?;
    let sample_times = sample_times.ok_or_else(|| {
        LeibnizError::validation(
            "sample_times must be supplied when computing reference-relative LVLH vectors",
        )
    })?;
    let positions = resolve_body_positions(body_ephemeris, reference_key).ok_or_else(|| {
        LeibnizError::validation(format!(
            "reference body '{reference_key}' is missing from frame ephemeris"
        ))
    })?;

    require_cardinality("sample_times", positions.len(), sample_times.len())?;
    validate_time_axis("sample_times", sample_times, MAX_FRAME_TIME_SAMPLES)?;
    validate_vec3_series("ref_positions", positions)?;

    let velocities = body_ephemeris
        .body_velocities(reference_key)
        .ok_or_else(|| {
            LeibnizError::validation(format!(
                "reference body '{reference_key}' requires authoritative velocity samples"
            ))
        })?;
    require_cardinality("ref_velocities", positions.len(), velocities.len())?;
    validate_vec3_series("ref_velocities", velocities)?;

    let reference = FrameVectorReferenceSeries::new(
        sample_times.to_vec(),
        positions.to_vec(),
        velocities.to_vec(),
    )?;
    FrameVectorSamples::from_rows(trajectory_states, trajectory_times, Some(reference))
}

fn validate_optional_trajectory(
    trajectory_states: Option<&[Vec<f64>]>,
    trajectory_times: Option<&[f64]>,
) -> LeibnizResult<()> {
    match (trajectory_states, trajectory_times) {
        (None, None) => Ok(()),
        (Some(states), Some(times)) => {
            FrameVectorSampleShape::validate(states.len(), Some(times.len()), None, None, None)?;
            validate_time_axis("trajectory_times", times, MAX_FRAME_TRAJECTORY_STATES)?;
            validate_trajectory_rows(states)
        }
        (Some(_), None) => Err(LeibnizError::validation(
            "trajectory_times must be supplied with trajectory_states",
        )),
        (None, Some(_)) => Err(LeibnizError::validation(
            "trajectory_states must be supplied with trajectory_times",
        )),
    }
}

fn require_non_empty_count(label: &str, count: usize, max: usize) -> LeibnizResult<()> {
    if count == 0 {
        return Err(LeibnizError::validation(format!(
            "{label} must contain at least one sample"
        )));
    }
    validate_len_limit(label, count, max)
}

fn require_cardinality(label: &str, expected: usize, actual: usize) -> LeibnizResult<()> {
    if actual != expected {
        return Err(LeibnizError::dimension_mismatch(label, expected, actual));
    }
    Ok(())
}

fn validate_reference_shape(
    position_count: usize,
    velocity_count: usize,
    time_count: usize,
) -> LeibnizResult<usize> {
    require_non_empty_count("ref_positions", position_count, MAX_FRAME_TIME_SAMPLES)?;
    require_cardinality("ref_velocities", position_count, velocity_count)?;
    require_cardinality("sample_times", position_count, time_count)?;
    Ok(position_count)
}

fn validate_time_axis(label: &str, times: &[f64], max: usize) -> LeibnizResult<()> {
    require_non_empty_count(label, times.len(), max)?;
    require_all_finite(times, label)?;
    require_strictly_increasing(times, label)
}

fn validate_vec3_series(label: &str, values: &[[f64; 3]]) -> LeibnizResult<()> {
    if let Some((index, value)) = values
        .iter()
        .enumerate()
        .find(|(_, value)| value.iter().any(|component| !component.is_finite()))
    {
        return Err(LeibnizError::validation(format!(
            "{label}[{index}] must contain only finite values, got {value:?}"
        )));
    }
    Ok(())
}

fn validate_state_series(label: &str, values: &[[f64; 6]]) -> LeibnizResult<()> {
    if let Some((index, value)) = values
        .iter()
        .enumerate()
        .find(|(_, value)| value.iter().any(|component| !component.is_finite()))
    {
        return Err(LeibnizError::validation(format!(
            "{label}[{index}] must contain only finite values, got {value:?}"
        )));
    }
    Ok(())
}

fn validate_trajectory_rows(states: &[Vec<f64>]) -> LeibnizResult<()> {
    require_non_empty_count(
        "trajectory_states",
        states.len(),
        MAX_FRAME_TRAJECTORY_STATES,
    )?;
    for (index, row) in states.iter().enumerate() {
        require_cardinality(&format!("trajectory_states[{index}]"), 6, row.len())?;
        require_all_finite(row, &format!("trajectory_states[{index}]"))?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn circular_state() -> [f64; 6] {
        [7_000.0, 0.0, 0.0, 0.0, 7.5, 0.0]
    }

    fn reference_series() -> FrameVectorReferenceSeries {
        FrameVectorReferenceSeries::new(
            vec![0.0, 2.0],
            vec![[10.0, 0.0, 0.0], [12.0, 0.0, 0.0]],
            vec![[1.0, 0.0, 0.0], [1.0, 0.0, 0.0]],
        )
        .unwrap()
    }

    #[test]
    fn frame_vector_shape_requires_explicit_exact_trajectory_times() {
        let missing = FrameVectorSampleShape::validate(2, None, None, None, None)
            .unwrap_err()
            .to_string();
        assert!(missing.contains("trajectory_times"), "{missing}");

        for time_count in [1, 3] {
            let error = FrameVectorSampleShape::validate(2, Some(time_count), None, None, None)
                .unwrap_err()
                .to_string();
            assert!(error.contains("trajectory_times"), "{error}");
        }
    }

    #[test]
    fn frame_vector_shape_rejects_every_partial_reference_combination() {
        let partials = [
            (Some(2), None, None),
            (None, Some(2), None),
            (None, None, Some(2)),
            (Some(2), Some(2), None),
            (Some(2), None, Some(2)),
            (None, Some(2), Some(2)),
        ];
        for (positions, velocities, times) in partials {
            let error = FrameVectorSampleShape::validate(1, Some(1), positions, velocities, times)
                .unwrap_err()
                .to_string();
            assert!(error.contains("must be supplied together"), "{error}");
        }
    }

    #[test]
    fn frame_vector_shape_rejects_every_reference_cardinality_mismatch() {
        let velocity_error =
            FrameVectorSampleShape::validate(1, Some(1), Some(2), Some(1), Some(2))
                .unwrap_err()
                .to_string();
        assert!(
            velocity_error.contains("ref_velocities"),
            "{velocity_error}"
        );

        // Regression: a longer sample-time array used to survive validation
        // and could drive an indexed cardinality panic downstream.
        let longer_times_error =
            FrameVectorSampleShape::validate(1, Some(1), Some(2), Some(2), Some(3))
                .unwrap_err()
                .to_string();
        assert!(
            longer_times_error.contains("sample_times"),
            "{longer_times_error}"
        );

        let shorter_times_error =
            FrameVectorSampleShape::validate(1, Some(1), Some(2), Some(2), Some(1))
                .unwrap_err()
                .to_string();
        assert!(
            shorter_times_error.contains("sample_times"),
            "{shorter_times_error}"
        );
    }

    #[test]
    fn frame_vector_samples_reject_empty_and_nonfinite_inputs() {
        let empty = FrameVectorSamples::new(Vec::new(), Vec::new(), None)
            .unwrap_err()
            .to_string();
        assert!(empty.contains("trajectory_states"), "{empty}");

        let empty_reference = FrameVectorReferenceSeries::new(Vec::new(), Vec::new(), Vec::new())
            .unwrap_err()
            .to_string();
        assert!(
            empty_reference.contains("ref_positions"),
            "{empty_reference}"
        );

        let mut state = circular_state();
        state[4] = f64::NAN;
        let state_error = FrameVectorSamples::new(vec![state], vec![0.0], None)
            .unwrap_err()
            .to_string();
        assert!(state_error.contains("trajectory_states"), "{state_error}");

        let time_error = FrameVectorSamples::new(vec![circular_state()], vec![f64::INFINITY], None)
            .unwrap_err()
            .to_string();
        assert!(time_error.contains("finite"), "{time_error}");

        let position_error = FrameVectorReferenceSeries::new(
            vec![0.0],
            vec![[f64::NAN, 0.0, 0.0]],
            vec![[0.0, 0.0, 0.0]],
        )
        .unwrap_err()
        .to_string();
        assert!(position_error.contains("ref_positions"), "{position_error}");

        let velocity_error = FrameVectorReferenceSeries::new(
            vec![0.0],
            vec![[0.0, 0.0, 0.0]],
            vec![[0.0, f64::NEG_INFINITY, 0.0]],
        )
        .unwrap_err()
        .to_string();
        assert!(
            velocity_error.contains("ref_velocities"),
            "{velocity_error}"
        );

        let reference_time_error = FrameVectorReferenceSeries::new(
            vec![f64::NAN],
            vec![[0.0, 0.0, 0.0]],
            vec![[0.0, 0.0, 0.0]],
        )
        .unwrap_err()
        .to_string();
        assert!(
            reference_time_error.contains("finite"),
            "{reference_time_error}"
        );
    }

    #[test]
    fn frame_vector_samples_reject_nonmonotonic_time_axes() {
        for times in [vec![0.0, 0.0], vec![1.0, 0.0]] {
            let error = FrameVectorSamples::new(vec![circular_state(); 2], times, None)
                .unwrap_err()
                .to_string();
            assert!(error.contains("strictly increasing"), "{error}");
        }

        for times in [vec![0.0, 0.0], vec![1.0, 0.0]] {
            let error = FrameVectorReferenceSeries::new(
                times,
                vec![[0.0, 0.0, 0.0]; 2],
                vec![[0.0, 0.0, 0.0]; 2],
            )
            .unwrap_err()
            .to_string();
            assert!(error.contains("strictly increasing"), "{error}");
        }
    }

    #[test]
    fn reference_interpolation_is_fallible_and_closed_interval_only() {
        let reference = reference_series();
        for time in [-0.1, 2.1, f64::NAN] {
            assert!(reference.sample_at(time).is_err(), "accepted {time}");
        }

        let error = FrameVectorSamples::new(vec![circular_state()], vec![3.0], Some(reference))
            .unwrap_err()
            .to_string();
        assert!(
            error.contains("outside reference sample interval"),
            "{error}"
        );
    }

    #[test]
    fn lvlh_basis_retains_fallible_degenerate_geometry() {
        for state in [
            [0.0, 0.0, 0.0, 0.0, 7.5, 0.0],
            [7_000.0, 0.0, 0.0, 1.0, 0.0, 0.0],
        ] {
            let samples = FrameVectorSamples::new(vec![state], vec![0.0], None).unwrap();
            assert!(lvlh_basis(&samples).is_err());
        }
    }

    #[test]
    fn lvlh_basis_nominal_relative_interpolation_matches_absolute_oracle() {
        let absolute = FrameVectorSamples::new(vec![circular_state()], vec![1.0], None).unwrap();
        let absolute_basis = lvlh_basis(&absolute).unwrap().basis;

        // At t=1 the reference interpolates to r=[11,0,0], v=[1,0,0].
        let relative = FrameVectorSamples::new(
            vec![[7_011.0, 0.0, 0.0, 1.0, 7.5, 0.0]],
            vec![1.0],
            Some(reference_series()),
        )
        .unwrap();
        let relative_basis = lvlh_basis(&relative).unwrap().basis;

        for (absolute_row, relative_row) in absolute_basis[0].iter().zip(relative_basis[0]) {
            for (absolute_component, relative_component) in absolute_row.iter().zip(relative_row) {
                assert!((absolute_component - relative_component).abs() <= f64::EPSILON);
            }
        }
        let identity = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        for (actual_row, expected_row) in relative_basis[0].iter().zip(identity) {
            for (actual, expected) in actual_row.iter().zip(expected_row) {
                assert!((actual - expected).abs() <= f64::EPSILON);
            }
        }
    }

    #[test]
    fn row_adapter_rejects_non_exact_width_before_indexing() {
        for width in [5, 7] {
            let error = FrameVectorSamples::from_rows(&[vec![0.0; width]], &[0.0], None)
                .unwrap_err()
                .to_string();
            assert!(error.contains("trajectory_states[0]"), "{error}");
        }
    }
}
