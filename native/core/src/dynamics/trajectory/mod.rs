//! Trajectory storage and frame metadata for propagation results.
//!
//! A [`Trajectory`] holds a time-ordered sequence of states produced by a
//! propagator, together with the [`Frame`] that describes the coordinate
//! system and origin those states are expressed in.
//!
//! Frame type definitions live in [`crate::environment::frames`]; this module re-exports
//! them as part of the public trajectory API.

use std::sync::Arc;

mod interpolation;
pub mod quantities;
use interpolation::{InterpolationOutputKind, InterpolationPlan};
pub use quantities::{
    PreparedTrajectoryQuantities, TrajectoryQuantities, TrajectoryQuantitiesService,
};

use crate::{
    dynamics::dynamics::context::{Cr3bpScaling, StateLayout, UnitSystem},
    environment::{
        coordinates::cr3bp::{dimensionalize_synodic_trajectory, dimensionalize_trajectory},
        frames::{
            Frame, FrameAxes, FrameOrigin, FrameTransformService, InertialAxes, LocalOrbitalBasis,
            LocalOrbitalType, finite_difference_rotation_rate,
        },
    },
    math::numerics::{
        math::{add3, mul_mat3_vec3},
        quaternion::quat_normalize,
    },
    mission::spacecraft::{FrameSpec, SpacecraftState, TimeTag},
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
        rigid_body_layout::RigidBodyLayout,
    },
};

/// Maximum number of requested points in one trajectory resampling operation.
pub const MAX_TRAJECTORY_SAMPLE_POINTS: usize = crate::dynamics::propagation::MAX_T_EVAL_POINTS;
/// Maximum state scalars produced by one trajectory resampling operation.
pub const MAX_TRAJECTORY_OUTPUT_SCALARS: usize = 100_000_000;

/// Interpolate raw integration history onto a smaller ordered grid while
/// preserving derivative rows for subsequent Hermite interpolation.
///
/// This is the crate-internal counterpart of
/// [`Trajectory::sample_at_carrying_derivatives`] for propagation segments
/// that have not acquired frame metadata yet.
pub(crate) fn sample_history_carrying_derivatives(
    source_times: &[f64],
    source_states_flat: &[f64],
    source_derivatives_flat: &[f64],
    state_dim: usize,
    target_times: &[f64],
) -> LeibnizResult<(Vec<f64>, Vec<f64>)> {
    let interpolated = InterpolationPlan::prepare_internal_history(
        source_times,
        source_states_flat,
        source_derivatives_flat,
        state_dim,
        target_times,
    )?
    .execute()?;
    let derivatives_flat = interpolated.derivatives_flat.ok_or_else(|| {
        LeibnizError::runtime(
            "derivative-carrying integration-history interpolation omitted derivative output",
        )
    })?;
    Ok((interpolated.states_flat, derivatives_flat))
}

/// Allocation-free validation of a trajectory resampling output shape.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TrajectorySampleBudget {
    output_scalars: usize,
}

impl TrajectorySampleBudget {
    /// Validate target cardinality and checked target-by-state-dimension work.
    pub fn new(target_count: usize, state_dim: usize) -> LeibnizResult<Self> {
        Self::validate("target", "output", target_count, state_dim)
    }

    /// Validate a stored trajectory history before its buffers are copied.
    pub fn for_history(sample_count: usize, state_dim: usize) -> LeibnizResult<Self> {
        Self::validate("history", "state", sample_count, state_dim)
    }

    fn validate(
        sample_label: &str,
        scalar_label: &str,
        sample_count: usize,
        state_dim: usize,
    ) -> LeibnizResult<Self> {
        if sample_count == 0 {
            return Err(LeibnizError::validation(format!(
                "trajectory {sample_label} sample count must be greater than zero"
            )));
        }
        if sample_count > MAX_TRAJECTORY_SAMPLE_POINTS {
            return Err(LeibnizError::validation(format!(
                "trajectory {sample_label} sample count {sample_count} exceeds the supported limit of {MAX_TRAJECTORY_SAMPLE_POINTS}"
            )));
        }
        if state_dim == 0 {
            return Err(LeibnizError::validation(
                "trajectory state dimension must be greater than zero",
            ));
        }
        let output_scalars = sample_count.checked_mul(state_dim).ok_or_else(|| {
            LeibnizError::validation(format!(
                "trajectory {scalar_label} scalar arithmetic overflow for {sample_count} samples and state dimension {state_dim}"
            ))
        })?;
        if output_scalars > MAX_TRAJECTORY_OUTPUT_SCALARS {
            return Err(LeibnizError::validation(format!(
                "trajectory {scalar_label} scalar work {output_scalars} exceeds the supported limit of {MAX_TRAJECTORY_OUTPUT_SCALARS}"
            )));
        }
        Ok(Self { output_scalars })
    }

    /// Number of output state scalars implied by the validated shape.
    pub const fn output_scalars(self) -> usize {
        self.output_scalars
    }
}

/// Non-frame metadata from the propagation.
#[derive(Clone, Debug)]
pub struct TrajectoryMetadata {
    /// Epoch in Ephemeris Time (TDB seconds past J2000).
    ///
    /// `None` when the propagation uses a non-dimensional or relative time
    /// scale (e.g. CR3BP nondimensional time).
    pub epoch_et: Option<f64>,
    /// Describes which state components are present (e.g. translational-only
    /// 6-element state vs. full 42-element STM-augmented state).
    pub state_layout: StateLayout,
    /// Number of integrator steps that were accepted.
    pub accepted_steps: usize,
    /// Number of integrator steps that were rejected (step-size control).
    pub rejected_steps: usize,
}

impl TrajectoryMetadata {
    /// Whether this layout is the variational 42-state (6 base + 36 STM).
    pub fn is_variational(&self) -> bool {
        matches!(self.state_layout, StateLayout::Variational42)
    }

    /// Whether this layout supports frame conversion.
    /// Only Translational6 and TranslationalMass7 support frame transforms.
    /// Intentionally false for RigidBody: attitude blocks are not frame-convertible here (M1).
    pub fn supports_frame_conversion(&self) -> bool {
        matches!(
            self.state_layout,
            StateLayout::Translational6 | StateLayout::TranslationalMass7
        )
    }
}

/// Time-ordered sequence of states from a propagation, with frame metadata.
///
/// Stores data in the propagation-native frame. Use [`Trajectory::transform_frame`]
/// or [`Trajectory::to_target_frame`] to convert to other frames on demand.
///
/// Internally stores a [`Frame`] (origin + axes) and [`UnitSystem`] separately,
/// following the Origin + Axes separation pattern.
#[derive(Clone, Debug)]
pub struct Trajectory {
    times: Arc<[f64]>,
    states_flat: Arc<[f64]>,
    derivatives_flat: Option<Arc<[f64]>>,
    dim: usize,
    frame: Frame,
    units: UnitSystem,
    metadata: TrajectoryMetadata,
}

impl Trajectory {
    /// Create a new `Trajectory`, validating history, layout, and buffer shape
    /// invariants up front.
    ///
    /// # Errors
    ///
    /// Returns [`LeibnizError`] if the history is empty, any sampled value is
    /// non-finite, times are not strictly increasing, the fixed layout and
    /// `dim` disagree, or the state / derivative buffers do not match
    /// `times.len() * dim`.
    pub fn new(
        times: Vec<f64>,
        states_flat: Vec<f64>,
        dim: usize,
        frame: Frame,
        units: UnitSystem,
        metadata: TrajectoryMetadata,
        derivatives_flat: Option<Vec<f64>>,
    ) -> LeibnizResult<Self> {
        Self::new_with_layout_policy(
            times,
            states_flat,
            dim,
            frame,
            units,
            metadata,
            derivatives_flat,
            false,
        )
    }

    pub(crate) fn new_internal(
        times: Vec<f64>,
        states_flat: Vec<f64>,
        dim: usize,
        frame: Frame,
        units: UnitSystem,
        metadata: TrajectoryMetadata,
        derivatives_flat: Option<Vec<f64>>,
    ) -> LeibnizResult<Self> {
        Self::new_with_layout_policy(
            times,
            states_flat,
            dim,
            frame,
            units,
            metadata,
            derivatives_flat,
            true,
        )
    }

    fn new_with_layout_policy(
        times: Vec<f64>,
        states_flat: Vec<f64>,
        dim: usize,
        frame: Frame,
        units: UnitSystem,
        metadata: TrajectoryMetadata,
        derivatives_flat: Option<Vec<f64>>,
        allow_internal_arbitrary_layout: bool,
    ) -> LeibnizResult<Self> {
        Self::validate_construction(
            &times,
            &states_flat,
            dim,
            metadata.state_layout,
            derivatives_flat.as_deref(),
            allow_internal_arbitrary_layout,
        )?;
        Ok(Self {
            times: Arc::from(times),
            states_flat: Arc::from(states_flat),
            derivatives_flat: derivatives_flat.map(Arc::from),
            dim,
            frame,
            units,
            metadata,
        })
    }

    /// Propagation-relative time values.
    pub fn times(&self) -> &[f64] {
        &self.times
    }

    /// Absolute trajectory time span in ET seconds when an epoch anchor is
    /// present, or the raw sample span for relative/nondimensional histories.
    ///
    /// # Errors
    ///
    /// Returns an error if the trajectory has no samples, its epoch anchor is
    /// non-finite, or adding the anchor would produce a non-finite bound.
    pub fn absolute_time_span(&self) -> LeibnizResult<(f64, f64)> {
        let (first, last) = self.time_span()?;
        let epoch = match self.metadata.epoch_et {
            Some(epoch) if epoch.is_finite() => epoch,
            Some(_) => {
                return Err(LeibnizError::validation(
                    "trajectory metadata epoch_et must be finite",
                ));
            }
            None => 0.0,
        };
        let start = epoch + first;
        let end = epoch + last;
        if !start.is_finite() || !end.is_finite() {
            return Err(LeibnizError::validation(
                "trajectory absolute time span must be finite",
            ));
        }
        Ok((start, end))
    }

    /// Flat state buffer: `[n_points * dim]` elements in row-major order.
    pub fn states_flat(&self) -> &[f64] {
        &self.states_flat
    }

    /// Flat derivative buffer, if available. Same layout as `states_flat`.
    pub fn derivatives_flat(&self) -> Option<&[f64]> {
        self.derivatives_flat.as_deref()
    }

    /// Whether this trajectory carries derivative data at knot points.
    pub fn has_derivatives(&self) -> bool {
        self.derivatives_flat.is_some()
    }

    /// State dimension (number of elements per point).
    pub fn dim(&self) -> usize {
        self.dim
    }

    /// Frame (origin + axes) the data is expressed in.
    pub fn frame(&self) -> &Frame {
        &self.frame
    }

    /// Unit system for the trajectory data.
    pub fn units(&self) -> UnitSystem {
        self.units
    }

    /// Propagation metadata.
    pub fn metadata(&self) -> &TrajectoryMetadata {
        &self.metadata
    }

    /// Number of time/state points in the trajectory.
    pub fn n_points(&self) -> usize {
        self.times.len()
    }

    /// Borrow the state slice for point `i`.
    ///
    /// # Errors
    ///
    /// Returns [`LeibnizError`] if `i >= n_points()`.
    pub fn state_at_index(&self, i: usize) -> LeibnizResult<&[f64]> {
        if i >= self.n_points() {
            return Err(LeibnizError::validation(format!(
                "index {i} out of range for trajectory with {} points",
                self.n_points(),
            )));
        }
        let start = i * self.dim;
        Ok(&self.states_flat[start..start + self.dim])
    }

    /// Materialize a typed spacecraft state for knot `i`.
    ///
    /// # Errors
    ///
    /// Returns [`LeibnizError`] if `i >= n_points()`, if the trajectory layout
    /// is unsupported for typed point queries, or if the trajectory metadata
    /// is inconsistent with the underlying state dimension.
    pub fn typed_state_at_index(&self, i: usize) -> LeibnizResult<SpacecraftState> {
        let state_time = *self.times.get(i).ok_or_else(|| {
            LeibnizError::validation(format!(
                "index {i} out of range for trajectory with {} points",
                self.n_points(),
            ))
        })?;
        let flat_state = self.state_at_index(i)?;
        self.decode_spacecraft_state(flat_state, state_time)
    }

    /// Materialize the full logical spacecraft state at trajectory time `t`.
    ///
    /// Uses Hermite interpolation when derivative data is present and linear
    /// interpolation otherwise. Unlike [`Trajectory::sample_at`], this typed
    /// point-query surface rejects out-of-bounds times instead of clamping.
    pub fn state_at(&self, t: f64) -> LeibnizResult<SpacecraftState> {
        let flat_state = self.interpolate_state_vector_at(t)?;
        self.decode_spacecraft_state(&flat_state, t)
    }

    /// Materialize the first trajectory knot as a typed spacecraft state.
    pub fn initial_state(&self) -> LeibnizResult<SpacecraftState> {
        self.typed_state_at_index(0)
    }

    /// Materialize the last trajectory knot as a typed spacecraft state.
    pub fn final_state(&self) -> LeibnizResult<SpacecraftState> {
        let last_index = self
            .n_points()
            .checked_sub(1)
            .ok_or_else(|| LeibnizError::validation("trajectory has no points"))?;
        self.typed_state_at_index(last_index)
    }

    /// Return the inclusive knot window `[t_start, t_end]` as a new trajectory.
    ///
    /// Preserves frame, units, metadata, and any derivative rows that align
    /// with the retained knots.
    pub fn window(&self, t_start: f64, t_end: f64) -> LeibnizResult<Trajectory> {
        if t_start > t_end {
            return Err(LeibnizError::validation(format!(
                "trajectory window requires t_start <= t_end, got {t_start} > {t_end}",
            )));
        }

        let selected_indices: Vec<usize> = self
            .times
            .iter()
            .enumerate()
            .filter_map(|(index, &time)| ((t_start..=t_end).contains(&time)).then_some(index))
            .collect();

        if selected_indices.is_empty() {
            return Err(LeibnizError::validation(format!(
                "no trajectory points fall within the requested window [{t_start}, {t_end}]",
            )));
        }

        let mut window_times = Vec::with_capacity(selected_indices.len());
        let mut window_states = Vec::with_capacity(selected_indices.len() * self.dim);
        let mut window_derivatives = self
            .derivatives_flat
            .as_ref()
            .map(|_| Vec::with_capacity(selected_indices.len() * self.dim));

        for index in selected_indices {
            window_times.push(self.times[index]);

            let state_start = index * self.dim;
            let state_end = state_start + self.dim;
            window_states.extend_from_slice(&self.states_flat[state_start..state_end]);

            if let (Some(source_derivatives), Some(target_derivatives)) =
                (self.derivatives_flat.as_ref(), window_derivatives.as_mut())
            {
                target_derivatives.extend_from_slice(&source_derivatives[state_start..state_end]);
            }
        }

        Trajectory::new_internal(
            window_times,
            window_states,
            self.dim,
            self.frame.clone(),
            self.units,
            self.metadata.clone(),
            window_derivatives,
        )
    }

    /// Consume the trajectory and materialize owned buffers.
    ///
    /// The immutable buffers may still be shared by clones, so this conversion
    /// copies their elements into caller-owned vectors.
    pub fn into_parts(
        self,
    ) -> (
        Vec<f64>,
        Vec<f64>,
        usize,
        Frame,
        UnitSystem,
        TrajectoryMetadata,
    ) {
        (
            self.times.to_vec(),
            self.states_flat.to_vec(),
            self.dim,
            self.frame,
            self.units,
            self.metadata,
        )
    }

    /// Return a copy with the given epoch ET.
    pub fn with_epoch_et(mut self, epoch_et: Option<f64>) -> Self {
        self.metadata.epoch_et = epoch_et;
        self
    }

    /// Return a copy with the frame origin replaced.
    pub fn with_origin(mut self, origin: FrameOrigin) -> Self {
        self.frame.origin = origin;
        self
    }

    /// Return a new trajectory with a different frame but the same data.
    pub fn with_frame(self, frame: Frame, units: UnitSystem) -> Self {
        Self {
            frame,
            units,
            times: self.times,
            states_flat: self.states_flat,
            derivatives_flat: self.derivatives_flat,
            dim: self.dim,
            metadata: self.metadata,
        }
    }

    /// Return a new trajectory with replaced state data.
    ///
    /// Clears derivatives since they are invalidated by new states.
    ///
    /// # Errors
    ///
    /// Returns [`LeibnizError`] if `new_states_flat.len() != n_points() * dim()`.
    pub fn with_states(self, new_states_flat: Vec<f64>) -> LeibnizResult<Self> {
        Self::validate_construction(
            &self.times,
            &new_states_flat,
            self.dim,
            self.metadata.state_layout,
            None,
            true,
        )?;
        Ok(Self {
            states_flat: Arc::from(new_states_flat),
            derivatives_flat: None,
            times: self.times,
            dim: self.dim,
            frame: self.frame,
            units: self.units,
            metadata: self.metadata,
        })
    }

    /// Attach or replace derivative data on this trajectory.
    ///
    /// # Errors
    ///
    /// Returns [`LeibnizError`] if the derivative buffer length does not match
    /// `n_points() * dim()`.
    pub fn with_derivatives(self, derivatives_flat: Option<Vec<f64>>) -> LeibnizResult<Self> {
        Self::validate_construction(
            &self.times,
            &self.states_flat,
            self.dim,
            self.metadata.state_layout,
            derivatives_flat.as_deref(),
            true,
        )?;
        Ok(Self {
            derivatives_flat: derivatives_flat.map(Arc::from),
            times: self.times,
            states_flat: self.states_flat,
            dim: self.dim,
            frame: self.frame,
            units: self.units,
            metadata: self.metadata,
        })
    }

    /// Convert the trajectory to a different inertial axis set while preserving origin.
    ///
    /// This is the canonical trajectory-owned path for analysis services that
    /// need a stable inertial axis convention before mixing trajectory states
    /// with pre-resolved environment providers.
    pub fn to_inertial_axes(
        &self,
        target_axes: InertialAxes,
        ctx: &Context<'_>,
    ) -> LeibnizResult<Trajectory> {
        let target = Frame::new(self.frame.origin.clone(), FrameAxes::Inertial(target_axes));
        self.transform_frame(&target, ctx, None)
    }

    /// Normalize one translational state vector into the requested inertial axes.
    ///
    /// This keeps point-query frame policy inside `Trajectory` instead of
    /// duplicating axis-conversion logic across analysis consumers.
    pub fn normalize_translational_state_to_inertial_axes(
        &self,
        state: [f64; 6],
        epoch_et: f64,
        target_axes: InertialAxes,
        ctx: &Context<'_>,
    ) -> LeibnizResult<[f64; 6]> {
        match &self.frame.axes {
            FrameAxes::Inertial(current_axes)
                if *current_axes == target_axes
                    || matches!(
                        (*current_axes, target_axes),
                        (InertialAxes::J2000, InertialAxes::Icrf)
                            | (InertialAxes::Icrf, InertialAxes::J2000)
                    ) =>
            {
                Ok(state)
            }
            FrameAxes::Inertial(_) => {
                let target =
                    Frame::new(self.frame.origin.clone(), FrameAxes::Inertial(target_axes));
                let transform = FrameTransformService::new(ctx).compute(
                    &self.frame,
                    &target,
                    self.metadata.epoch_et.unwrap_or(epoch_et),
                    None,
                )?;
                Ok(transform.apply(&state))
            }
            FrameAxes::BodyFixed(_) | FrameAxes::Synodic { .. } => {
                self.metadata.epoch_et.ok_or_else(|| {
                    LeibnizError::validation(
                        "trajectory-backed state normalization requires trajectory metadata epoch_et \
                         before time-dependent frame axes can be converted to inertial axes",
                    )
                })?;
                let target =
                    Frame::new(self.frame.origin.clone(), FrameAxes::Inertial(target_axes));
                let transform = FrameTransformService::new(ctx).compute(
                    &self.frame,
                    &target,
                    epoch_et,
                    None,
                )?;
                Ok(transform.apply(&state))
            }
            FrameAxes::LocalOrbital(_) => Err(LeibnizError::validation(
                "trajectory-backed state normalization does not support local orbital frames; convert the full trajectory to a non-local-orbital inertial frame first",
            )),
            FrameAxes::Unknown => Err(LeibnizError::validation(
                "trajectory-backed state normalization requires explicit frame semantics; got Unknown axes",
            )),
        }
    }

    // ------------------------------------------------------------------
    // Frame conversion
    // ------------------------------------------------------------------

    /// Dimensionalize a nondimensional CR3BP rotating-frame trajectory.
    ///
    /// Converts nondimensional synodic coordinates to dimensional barycentric
    /// J2000 inertial coordinates (km, km/s, seconds).
    ///
    /// # Errors
    ///
    /// Returns an error if the trajectory is not nondimensional, not in a
    /// synodic frame, or does not use a supported translational state layout.
    pub fn dimensionalize(&self, scaling: &Cr3bpScaling) -> LeibnizResult<Trajectory> {
        if self.units != UnitSystem::Nondimensional {
            return Err(LeibnizError::validation(
                "dimensionalize requires a nondimensional trajectory",
            ));
        }
        if !self.frame.is_synodic() {
            return Err(LeibnizError::validation(
                "dimensionalize requires a CR3BP rotating-frame trajectory",
            ));
        }

        if !self.metadata.supports_frame_conversion() {
            return Err(LeibnizError::validation(format!(
                "dimensionalization requires a translational state layout, got {:?}",
                self.metadata.state_layout,
            )));
        }
        let (states_6, masses, output_dim) = Self::extract_translational_states(
            &self.states_flat,
            self.dim,
            self.metadata.state_layout,
        )?;
        let velocity_km_s = scaling.l_star / scaling.t_star;

        let (dim_states, dim_times) = dimensionalize_trajectory(
            &states_6,
            &self.times,
            scaling.l_star,
            velocity_km_s,
            scaling.t_star,
        )?;

        let new_flat = match masses.as_deref() {
            Some(masses) => states6_with_mass_to_flat(&dim_states, masses),
            None => states6_to_flat(&dim_states),
        };
        let new_frame = Frame::new(
            self.frame.origin.clone(),
            FrameAxes::Inertial(InertialAxes::J2000),
        );
        let new_metadata = TrajectoryMetadata {
            epoch_et: self.metadata.epoch_et,
            state_layout: self.metadata.state_layout,
            accepted_steps: self.metadata.accepted_steps,
            rejected_steps: self.metadata.rejected_steps,
        };

        Trajectory::new_internal(
            dim_times,
            new_flat,
            output_dim,
            new_frame,
            UnitSystem::DimensionalKm,
            new_metadata,
            None,
        )
    }

    /// Dimensionalize a nondimensional CR3BP trajectory without changing its
    /// synodic rotating frame.
    ///
    /// Converts nondimensional coordinates to km, km/s, and seconds while
    /// preserving the original CR3BP barycentric synodic origin/axes.
    ///
    /// # Errors
    ///
    /// Returns an error if the trajectory is not nondimensional, not in a
    /// synodic frame, or does not use a supported translational state layout.
    pub fn dimensionalize_synodic(&self, scaling: &Cr3bpScaling) -> LeibnizResult<Trajectory> {
        if self.units != UnitSystem::Nondimensional {
            return Err(LeibnizError::validation(
                "dimensionalize_synodic requires a nondimensional trajectory",
            ));
        }
        if !self.frame.is_synodic() {
            return Err(LeibnizError::validation(
                "dimensionalize_synodic requires a CR3BP rotating-frame trajectory",
            ));
        }

        if !self.metadata.supports_frame_conversion() {
            return Err(LeibnizError::validation(format!(
                "dimensionalization requires a translational state layout, got {:?}",
                self.metadata.state_layout,
            )));
        }
        let (states_6, masses, output_dim) = Self::extract_translational_states(
            &self.states_flat,
            self.dim,
            self.metadata.state_layout,
        )?;
        let velocity_km_s = scaling.l_star / scaling.t_star;

        let (dim_states, dim_times) = dimensionalize_synodic_trajectory(
            &states_6,
            &self.times,
            scaling.l_star,
            velocity_km_s,
            scaling.t_star,
        )?;

        let new_flat = match masses.as_deref() {
            Some(masses) => states6_with_mass_to_flat(&dim_states, masses),
            None => states6_to_flat(&dim_states),
        };
        let new_metadata = TrajectoryMetadata {
            epoch_et: self.metadata.epoch_et,
            state_layout: self.metadata.state_layout,
            accepted_steps: self.metadata.accepted_steps,
            rejected_steps: self.metadata.rejected_steps,
        };

        Trajectory::new_internal(
            dim_times,
            new_flat,
            output_dim,
            self.frame.clone(),
            UnitSystem::DimensionalKm,
            new_metadata,
            None,
        )
    }

    /// Convert this trajectory to a different reference frame.
    ///
    /// Computes a [`FrameTransform`] at each epoch via
    /// [`FrameTransformService::compute()`] and applies it to every state.
    ///
    /// For time-independent transforms (e.g. J2000 → ECLIPJ2000) the
    /// transform is computed once and reused.
    ///
    /// # Errors
    ///
    /// Returns an error if `epoch_et` is missing, the state layout does not
    /// support full-state frame conversion, or any SPICE call fails.
    pub fn transform_frame(
        &self,
        target: &Frame,
        ctx: &Context<'_>,
        reference: Option<&Trajectory>,
    ) -> LeibnizResult<Trajectory> {
        if self.frame == *target && reference.is_none() {
            return Ok(self.clone());
        }

        // Local orbital frames need the full trajectory for batch basis
        // computation and finite-differenced rotation rates (R_dot).
        if let FrameAxes::LocalOrbital(lot) = &target.axes {
            return self.transform_to_local_orbital(target, *lot, ctx, reference);
        }

        if reference.is_some() {
            return Err(LeibnizError::validation(
                "reference trajectory is only meaningful for local orbital target frames",
            ));
        }

        let epoch_et = self.metadata.epoch_et.ok_or_else(|| {
            LeibnizError::validation("transform_frame requires epoch_et in trajectory metadata")
        })?;

        if !self.metadata.supports_frame_conversion() {
            return Err(LeibnizError::validation(format!(
                "frame conversion requires a translational state layout, got {:?}",
                self.metadata.state_layout,
            )));
        }
        let (states_6, masses, output_dim) = Self::extract_translational_states(
            &self.states_flat,
            self.dim,
            self.metadata.state_layout,
        )?;
        let svc = FrameTransformService::new(ctx);

        // Check time-independence: compute at first epoch, reuse if no
        // rotation rate and no time-dependent translation.
        let first_et = epoch_et + self.times[0];
        let first_xf = svc.compute(&self.frame, target, first_et, None)?;

        let time_independent = first_xf.rotation_rate.is_none() && first_xf.translation.is_none();

        let transformed = if time_independent {
            states_6.iter().map(|s| first_xf.apply(s)).collect()
        } else {
            states_6
                .iter()
                .zip(self.times.iter())
                .map(|(s, &t)| {
                    let et = epoch_et + t;
                    let xf = svc.compute(&self.frame, target, et, None)?;
                    Ok(xf.apply(s))
                })
                .collect::<LeibnizResult<Vec<_>>>()?
        };

        let new_flat = match masses.as_deref() {
            Some(masses) => states6_with_mass_to_flat(&transformed, masses),
            None => states6_to_flat(&transformed),
        };
        let new_metadata = TrajectoryMetadata {
            epoch_et: self.metadata.epoch_et,
            state_layout: self.metadata.state_layout,
            accepted_steps: self.metadata.accepted_steps,
            rejected_steps: self.metadata.rejected_steps,
        };

        Trajectory::new_internal(
            self.times.to_vec(),
            new_flat,
            output_dim,
            target.clone(),
            self.units,
            new_metadata,
            None,
        )
    }

    /// Transform this trajectory to a local orbital frame (LVLH, VNB, RTN, etc.).
    ///
    /// Computes basis matrices from the basis-defining trajectory's position
    /// and velocity (relative to the frame origin), finite-differences R_dot
    /// across the full time series, then applies the transport theorem at
    /// each point:
    ///
    /// ```text
    /// r' = R * (r_self - r_basis)
    /// v' = R_dot * (r_self - r_basis) + R * (v_self - v_basis)
    /// ```
    ///
    /// When `reference` is `None`, the basis-defining trajectory is `self` and
    /// `r_basis = v_basis = 0` is implied — the result is body-centered LVLH
    /// where `self` lies along the radial axis at `[|r|, 0, 0]`.
    ///
    /// When `reference` is `Some(ref)`, the basis is computed from `ref`'s
    /// states and the output is centered on `ref` — `ref` itself maps to the
    /// origin and other trajectories are placed relative to it. The reference
    /// must share the same time grid as `self`.
    ///
    /// When trajectory origins match the target origin (the common case), no
    /// ephemeris/SPICE queries are needed.
    fn transform_to_local_orbital(
        &self,
        target: &Frame,
        lot: LocalOrbitalType,
        ctx: &Context<'_>,
        reference: Option<&Trajectory>,
    ) -> LeibnizResult<Trajectory> {
        let epoch_et = self.metadata.epoch_et.ok_or_else(|| {
            LeibnizError::validation(
                "transform_to_local_orbital requires epoch_et in trajectory metadata",
            )
        })?;

        if !self.metadata.supports_frame_conversion() {
            return Err(LeibnizError::validation(format!(
                "local orbital frame conversion requires a translational state layout, got {:?}",
                self.metadata.state_layout,
            )));
        }
        let (states_6, masses, output_dim) = Self::extract_translational_states(
            &self.states_flat,
            self.dim,
            self.metadata.state_layout,
        )?;

        let basis_fn: fn([f64; 3], [f64; 3]) -> LeibnizResult<LocalOrbitalBasis> = match lot {
            LocalOrbitalType::Lvlh | LocalOrbitalType::Rtn | LocalOrbitalType::Qsw => {
                LocalOrbitalBasis::rsw
            }
            LocalOrbitalType::Vnb | LocalOrbitalType::Tnw => LocalOrbitalBasis::vnb,
        };

        // Resolve the basis-defining trajectory. When a reference is provided,
        // its time grid must match self's so the same R_dot can be applied to
        // every output sample.
        let ref_data = match reference {
            None => None,
            Some(ref_traj) => {
                if ref_traj.times.len() != self.times.len()
                    || ref_traj
                        .times
                        .iter()
                        .zip(self.times.iter())
                        .any(|(a, b)| (a - b).abs() > 1e-9)
                {
                    return Err(LeibnizError::validation(
                        "reference trajectory must share the same time grid as self",
                    ));
                }
                if !ref_traj.metadata.supports_frame_conversion() {
                    return Err(LeibnizError::validation(format!(
                        "reference trajectory layout does not support frame conversion: {:?}",
                        ref_traj.metadata.state_layout,
                    )));
                }
                let (ref_states, _, _) = Self::extract_translational_states(
                    &ref_traj.states_flat,
                    ref_traj.dim,
                    ref_traj.metadata.state_layout,
                )?;
                Some((ref_traj, ref_states))
            }
        };

        let abs_times: Vec<f64> = self.times.iter().map(|&t| epoch_et + t).collect();

        // Bring an arbitrary trajectory's states into target-origin coords. When
        // origins already match, the input states are returned untouched.
        let shift_to_target = |source_origin: &FrameOrigin,
                               src_states: &[[f64; 6]]|
         -> LeibnizResult<Vec<[f64; 6]>> {
            if *source_origin == target.origin {
                return Ok(src_states.to_vec());
            }
            let source_node =
                crate::environment::frames::tree::EphemerisNode::from_origin(source_origin);
            let target_node =
                crate::environment::frames::tree::EphemerisNode::from_origin(&target.origin);
            src_states
                .iter()
                .zip(abs_times.iter())
                .map(|(s, &et)| {
                    let shift = crate::environment::frames::tree::translate_between(
                        &source_node,
                        &target_node,
                        et,
                        ctx,
                    )?;
                    Ok(shift.apply(s))
                })
                .collect::<LeibnizResult<Vec<_>>>()
        };

        let self_target = shift_to_target(&self.frame.origin, &states_6)?;

        // Decide what defines the basis at each sample, and what (if anything)
        // to subtract from `self` before rotating into the local-orbital axes.
        //   - No reference: basis = self's own r,v; the implicit centre is the
        //     target origin (origin term is zero); result = R * self_target.
        //   - With reference: basis = ref's r,v in target-origin coords;
        //     result = R * (self_target - ref_target).
        let (bases, origin_term): (Vec<[[f64; 3]; 3]>, Vec<[f64; 6]>) = match &ref_data {
            None => {
                let bases = self_target
                    .iter()
                    .map(|s| {
                        let r = [s[0], s[1], s[2]];
                        let v = [s[3], s[4], s[5]];
                        Ok(basis_fn(r, v)?.rows())
                    })
                    .collect::<LeibnizResult<Vec<_>>>()?;
                let zeros = vec![[0.0_f64; 6]; self_target.len()];
                (bases, zeros)
            }
            Some((ref_traj, ref_states)) => {
                let ref_target = shift_to_target(&ref_traj.frame.origin, ref_states)?;
                let bases = ref_target
                    .iter()
                    .map(|s| {
                        let r = [s[0], s[1], s[2]];
                        let v = [s[3], s[4], s[5]];
                        Ok(basis_fn(r, v)?.rows())
                    })
                    .collect::<LeibnizResult<Vec<_>>>()?;
                (bases, ref_target)
            }
        };

        let basis_rates = finite_difference_rotation_rate(&bases, &abs_times)?;

        // Apply: r' = R * (r_self - r_origin), v' = R_dot * (...) + R * (v_self - v_origin)
        let transformed: Vec<[f64; 6]> = self_target
            .iter()
            .zip(origin_term.iter())
            .zip(bases.iter())
            .zip(basis_rates.iter())
            .map(|(((self_s, origin_s), basis), r_dot)| {
                let r = [
                    self_s[0] - origin_s[0],
                    self_s[1] - origin_s[1],
                    self_s[2] - origin_s[2],
                ];
                let v = [
                    self_s[3] - origin_s[3],
                    self_s[4] - origin_s[4],
                    self_s[5] - origin_s[5],
                ];
                let r_new = mul_mat3_vec3(*basis, r);
                let v_new = add3(mul_mat3_vec3(*r_dot, r), mul_mat3_vec3(*basis, v));
                [r_new[0], r_new[1], r_new[2], v_new[0], v_new[1], v_new[2]]
            })
            .collect();

        let new_flat = match masses.as_deref() {
            Some(masses) => states6_with_mass_to_flat(&transformed, masses),
            None => states6_to_flat(&transformed),
        };
        let new_metadata = TrajectoryMetadata {
            epoch_et: self.metadata.epoch_et,
            state_layout: self.metadata.state_layout,
            accepted_steps: self.metadata.accepted_steps,
            rejected_steps: self.metadata.rejected_steps,
        };

        Trajectory::new_internal(
            self.times.to_vec(),
            new_flat,
            output_dim,
            target.clone(),
            self.units,
            new_metadata,
            None,
        )
    }

    /// Convert this trajectory to a target frame, optionally dimensionalizing
    /// first.
    ///
    /// Pipeline:
    /// 1. If nondimensional and `scaling` is provided, dimensionalize.
    /// 2. Convert from current frame to `target` via [`FrameTransformService`].
    ///
    /// # Errors
    ///
    /// Returns an error if dimensionalization is needed but `scaling` is
    /// `None`, or if the frame transform fails.
    pub fn to_target_frame(
        &self,
        target: &Frame,
        scaling: Option<&Cr3bpScaling>,
        ctx: &Context<'_>,
        reference: Option<&Trajectory>,
    ) -> LeibnizResult<Trajectory> {
        if self.units == UnitSystem::Nondimensional {
            let s = scaling.ok_or_else(|| {
                LeibnizError::validation("scaling is required for nondimensional trajectories")
            })?;
            if self.frame == *target && reference.is_none() {
                return self.dimensionalize_synodic(s);
            }

            let traj = self.dimensionalize(s)?;
            if traj.frame == *target && reference.is_none() {
                return Ok(traj);
            }
            return traj.transform_frame(target, ctx, reference);
        }

        if self.frame == *target && reference.is_none() {
            return Ok(self.clone());
        }
        self.transform_frame(target, ctx, reference)
    }

    // ------------------------------------------------------------------
    // Interpolation
    // ------------------------------------------------------------------

    /// Interpolate the trajectory at ordered target times.
    ///
    /// Uses Hermite interpolation when derivative data is available on this
    /// trajectory, otherwise falls back to linear interpolation.
    ///
    /// Layout policy:
    /// - [`StateLayout::Translational6`]: interpolate all 6 translational
    ///   components (Hermite or linear depending on derivative availability).
    /// - [`StateLayout::TranslationalMass7`]: interpolate the translational
    ///   prefix and preserve the mass column.
    /// - [`StateLayout::Variational42`]: interpolate all 42 components.
    ///   This is valid for resampling, but the STM block is interpolated
    ///   element-wise and may not preserve symplectic structure.
    /// - [`StateLayout::RigidBody`]: interpolate all components element-wise,
    ///   then project the quaternion block back onto the unit sphere
    ///   (element-wise interpolation is a chord of the unit 4-sphere, so any
    ///   attitude change between knots would otherwise shrink the norm below
    ///   the strict `SpacecraftState` unit-norm gate).
    /// - [`StateLayout::Arbitrary`]: interpolate all components without
    ///   semantic guarantees beyond numeric continuity.
    ///
    /// The returned trajectory does **not** carry derivatives; use
    /// [`Trajectory::sample_at_carrying_derivatives`] when downstream
    /// consumers must be able to re-sample the result at Hermite accuracy.
    ///
    /// # Out-of-bounds behavior
    ///
    /// Target times before the first knot are clamped to the first state.
    /// Target times after the last knot are clamped to the last state.
    /// This is explicit native-core policy, not an interpolation accident.
    ///
    /// # Errors
    ///
    /// Returns [`LeibnizError`] if `target_times` is empty, non-finite, or not
    /// strictly increasing, or if the complete interpolation shape exceeds
    /// the trajectory work budget.
    pub fn sample_at(&self, target_times: &[f64]) -> LeibnizResult<Trajectory> {
        let interpolated = InterpolationPlan::prepare(
            &self.times,
            &self.states_flat,
            self.derivatives_flat.as_deref(),
            self.dim,
            target_times,
            InterpolationOutputKind::StatesOnly,
        )?
        .execute()?;
        let mut new_flat = interpolated.states_flat;

        if let StateLayout::RigidBody(layout) = self.metadata.state_layout {
            Self::renormalize_rigid_body_quaternion_blocks(&mut new_flat, self.dim, layout)?;
        }

        Trajectory::new_internal(
            target_times.to_vec(),
            new_flat,
            self.dim,
            self.frame.clone(),
            self.units,
            self.metadata.clone(),
            None,
        )
    }

    /// Interpolate the trajectory at ordered target times, carrying the
    /// interpolant's first time derivative on the result when this trajectory
    /// has derivative data.
    ///
    /// Identical to [`Trajectory::sample_at`] in interpolation math, layout
    /// policy, clamping, and the state block of the result (bit-for-bit),
    /// with ONE addition: for non-rigid-body layouts with derivative data the
    /// result keeps derivative columns (the cubic Hermite interpolant's exact
    /// time derivative — at source knot times this reproduces the stored
    /// derivative rows exactly), so downstream consumers that re-sample the
    /// result stay at Hermite accuracy instead of silently degrading to
    /// linear interpolation. This is the run-surface output-grid contract:
    /// the pre-unification batch path always returned derivative-bearing
    /// trajectories, and the comms link-budget evaluation depends on it
    /// (linear re-sampling of a ~30 s LEO grid is a ~0.7 km position error).
    ///
    /// Rigid-body layouts fall back to the exact [`Trajectory::sample_at`]
    /// behavior (no derivatives): the post-interpolation quaternion
    /// renormalization invalidates the raw interpolant derivative for the
    /// quaternion block, and no consumer Hermite-resamples rigid-body truth.
    ///
    /// # Errors
    ///
    /// Returns [`LeibnizError`] if `target_times` is empty.
    pub fn sample_at_carrying_derivatives(
        &self,
        target_times: &[f64],
    ) -> LeibnizResult<Trajectory> {
        if matches!(self.metadata.state_layout, StateLayout::RigidBody(_)) {
            return self.sample_at(target_times);
        }
        let Some(ref derivs) = self.derivatives_flat else {
            return self.sample_at(target_times);
        };
        let interpolated = InterpolationPlan::prepare(
            &self.times,
            &self.states_flat,
            Some(derivs),
            self.dim,
            target_times,
            InterpolationOutputKind::StatesAndDerivatives,
        )?
        .execute()?;
        let new_derivs = interpolated.derivatives_flat.ok_or_else(|| {
            LeibnizError::runtime(
                "prepared derivative-carrying interpolation omitted derivative output",
            )
        })?;

        Trajectory::new_internal(
            target_times.to_vec(),
            interpolated.states_flat,
            self.dim,
            self.frame.clone(),
            self.units,
            self.metadata.clone(),
            Some(new_derivs),
        )
    }
}

#[cfg(test)]
mod sample_budget_tests {
    use super::*;

    #[test]
    fn trajectory_sample_budget_checks_max_plus_one_and_multiplication_overflow() {
        assert!(TrajectorySampleBudget::new(MAX_TRAJECTORY_SAMPLE_POINTS, 1).is_ok());
        assert!(TrajectorySampleBudget::new(MAX_TRAJECTORY_SAMPLE_POINTS + 1, 1).is_err());
        assert!(TrajectorySampleBudget::new(2, usize::MAX).is_err());
        assert!(
            TrajectorySampleBudget::new(
                MAX_TRAJECTORY_SAMPLE_POINTS,
                MAX_TRAJECTORY_OUTPUT_SCALARS / MAX_TRAJECTORY_SAMPLE_POINTS + 1,
            )
            .is_err()
        );
    }

    #[test]
    fn internal_event_history_compaction_accepts_more_than_public_sample_cap() {
        let sample_count = MAX_TRAJECTORY_SAMPLE_POINTS + 1;
        let source_times = (0..sample_count)
            .map(|index| index as f64)
            .collect::<Vec<_>>();
        let source_states = source_times.clone();
        let source_derivatives = vec![1.0; sample_count];
        let target_times = [0.0, (sample_count - 1) as f64];

        let (states, derivatives) = sample_history_carrying_derivatives(
            &source_times,
            &source_states,
            &source_derivatives,
            1,
            &target_times,
        )
        .expect("transient integrator history is governed by IntegrationWorkBudget");

        assert_eq!(states, target_times);
        assert_eq!(derivatives, vec![1.0, 1.0]);
    }
}

// ---------------------------------------------------------------------------
// Private helpers
// ---------------------------------------------------------------------------

impl Trajectory {
    fn validate_construction(
        times: &[f64],
        states_flat: &[f64],
        dim: usize,
        state_layout: StateLayout,
        derivatives_flat: Option<&[f64]>,
        allow_internal_arbitrary_layout: bool,
    ) -> LeibnizResult<()> {
        if times.is_empty() {
            return Err(LeibnizError::validation(
                "trajectory histories cannot be empty",
            ));
        }

        if times.iter().any(|time| !time.is_finite()) {
            return Err(LeibnizError::validation(
                "trajectory times must contain only finite values",
            ));
        }

        if let Some((index, pair)) = times
            .windows(2)
            .enumerate()
            .find(|(_, pair)| pair[1] <= pair[0])
        {
            return Err(LeibnizError::validation(format!(
                "trajectory times must be strictly increasing; indices {index} and {} contain {} then {}",
                index + 1,
                pair[0],
                pair[1],
            )));
        }

        if dim == 0 {
            return Err(LeibnizError::validation(
                "trajectory dim must be greater than zero",
            ));
        }

        if state_layout == StateLayout::Arbitrary && !allow_internal_arbitrary_layout {
            return Err(LeibnizError::validation(
                "trajectory layout Arbitrary is internal-only and cannot be constructed through the public trajectory API",
            ));
        }

        if let Some(expected_dim) = state_layout.expected_dim()
            && dim != expected_dim
        {
            return Err(LeibnizError::validation(format!(
                "trajectory layout {:?} expects dim {}, got {}",
                state_layout, expected_dim, dim
            )));
        }

        let expected_len = TrajectorySampleBudget::for_history(times.len(), dim)?.output_scalars();
        if states_flat.len() != expected_len {
            return Err(LeibnizError::validation(format!(
                "states_flat length {} does not match times.len() ({}) * dim ({}) = {}",
                states_flat.len(),
                times.len(),
                dim,
                expected_len,
            )));
        }
        if states_flat.iter().any(|value| !value.is_finite()) {
            return Err(LeibnizError::validation(
                "states_flat must contain only finite values",
            ));
        }

        if let Some(derivatives_flat) = derivatives_flat
            && derivatives_flat.len() != expected_len
        {
            return Err(LeibnizError::validation(format!(
                "derivatives_flat length {} does not match times.len() ({}) * dim ({}) = {}",
                derivatives_flat.len(),
                times.len(),
                dim,
                expected_len,
            )));
        }
        if derivatives_flat.is_some_and(|values| values.iter().any(|value| !value.is_finite())) {
            return Err(LeibnizError::validation(
                "derivatives_flat must contain only finite values",
            ));
        }

        let stored_values = times
            .len()
            .checked_add(expected_len)
            .and_then(|count| count.checked_add(derivatives_flat.map_or(0, <[f64]>::len)))
            .ok_or_else(|| {
                LeibnizError::validation("trajectory storage-count arithmetic overflow")
            })?;
        if stored_values > MAX_TRAJECTORY_OUTPUT_SCALARS {
            return Err(LeibnizError::validation(format!(
                "trajectory storage requires {stored_values} values, exceeding the supported limit of {MAX_TRAJECTORY_OUTPUT_SCALARS}"
            )));
        }

        Ok(())
    }

    fn interpolate_state_vector_at(&self, t: f64) -> LeibnizResult<Vec<f64>> {
        if !t.is_finite() {
            return Err(LeibnizError::validation(
                "trajectory query time must be finite",
            ));
        }

        let (t0, t1) = self.time_span()?;
        if t < t0 || t > t1 {
            return Err(LeibnizError::validation(format!(
                "trajectory query time {t} lies outside [{t0}, {t1}]",
            )));
        }

        let target = [t];
        let mut flat_state = InterpolationPlan::prepare(
            &self.times,
            &self.states_flat,
            self.derivatives_flat(),
            self.dim,
            &target,
            InterpolationOutputKind::StatesOnly,
        )?
        .execute()?
        .states_flat;

        if flat_state.len() != self.dim {
            return Err(LeibnizError::validation(format!(
                "interpolated state length {} does not match trajectory dim {}",
                flat_state.len(),
                self.dim,
            )));
        }

        if let StateLayout::RigidBody(layout) = self.metadata.state_layout {
            Self::renormalize_rigid_body_quaternion_blocks(&mut flat_state, self.dim, layout)?;
        }

        Ok(flat_state)
    }

    /// Project interpolated rigid-body quaternion blocks back onto the unit
    /// sphere (project-on-read, matching the propagation RHS policy).
    ///
    /// Element-wise (linear/Hermite) interpolation between two unit
    /// quaternions cuts a chord through the unit 4-sphere, so any attitude
    /// change between knots produces a sub-unit norm that the strict
    /// `SpacecraftState` unit-norm gate (1e-9) would reject. Renormalizing
    /// here keeps interpolated rigid-body states materializable and keeps
    /// resampled rigid-body trajectories valid attitude data.
    ///
    /// # Errors
    ///
    /// Returns [`LeibnizError`] if a quaternion block has near-zero or
    /// non-finite norm and cannot be projected (e.g. adjacent knots storing
    /// antipodal `q`/`-q` representations of the same rotation interpolate
    /// through zero).
    fn renormalize_rigid_body_quaternion_blocks(
        states_flat: &mut [f64],
        dim: usize,
        layout: RigidBodyLayout,
    ) -> LeibnizResult<()> {
        let offset = layout.quat_offset();
        for (row_index, row) in states_flat.chunks_exact_mut(dim).enumerate() {
            let q = [
                row[offset],
                row[offset + 1],
                row[offset + 2],
                row[offset + 3],
            ];
            let unit_q = quat_normalize(q).ok_or_else(|| {
                LeibnizError::validation(format!(
                    "interpolated rigid-body quaternion {q:?} (sample {row_index}) has \
                     near-zero or non-finite norm and cannot be renormalized; adjacent \
                     knots may store antipodal quaternion representations of the same \
                     rotation",
                ))
            })?;
            row[offset..offset + 4].copy_from_slice(&unit_q);
        }
        Ok(())
    }

    fn decode_spacecraft_state(
        &self,
        flat_state: &[f64],
        state_time: f64,
    ) -> LeibnizResult<SpacecraftState> {
        let frame = self.materialized_frame_spec();
        let time = self.materialized_time_tag(state_time);

        // Reject Arbitrary up front with a clear error mentioning the layout name,
        // then validate buffer dimensions.
        let expected_dim = self.metadata.state_layout.expected_dim().ok_or_else(|| {
            LeibnizError::validation(
                "typed trajectory state queries require a concrete supported state layout, got Arbitrary",
            )
        })?;
        self.ensure_layout_dimension(expected_dim, flat_state.len())?;

        // Per-variant decoding: each layout calls a different SpacecraftState constructor.
        match self.metadata.state_layout {
            StateLayout::Translational6 => SpacecraftState::translational(
                time,
                frame,
                [flat_state[0], flat_state[1], flat_state[2]],
                [flat_state[3], flat_state[4], flat_state[5]],
            ),
            StateLayout::TranslationalMass7 => SpacecraftState::translational_mass(
                time,
                frame,
                [flat_state[0], flat_state[1], flat_state[2]],
                [flat_state[3], flat_state[4], flat_state[5]],
                flat_state[6],
            ),
            StateLayout::Variational42 => SpacecraftState::from_state_vector(
                time,
                frame,
                StateLayout::Variational42,
                flat_state.to_vec(),
            ),
            StateLayout::Hamiltonian6 => SpacecraftState::hamiltonian(
                time,
                frame,
                [flat_state[0], flat_state[1], flat_state[2]],
                [flat_state[3], flat_state[4], flat_state[5]],
            ),
            StateLayout::RigidBody(_) => SpacecraftState::from_state_vector(
                time,
                frame,
                self.metadata.state_layout,
                flat_state.to_vec(),
            ),
            // Arbitrary is rejected by the metadata state-layout guard above; this arm
            // is required for exhaustive matching.
            StateLayout::Arbitrary => Err(LeibnizError::validation(
                "typed trajectory state queries require a concrete supported state layout, got Arbitrary",
            )),
        }
    }

    /// Extract 6-element translational states (and optional mass column) from the
    /// flat state buffer. Only valid for layouts that pass `supports_frame_conversion()`.
    fn extract_translational_states(
        states_flat: &[f64],
        dim: usize,
        layout: StateLayout,
    ) -> LeibnizResult<(Vec<[f64; 6]>, Option<Vec<f64>>, usize)> {
        match layout {
            StateLayout::Translational6 => Ok((flat_to_states6(states_flat, dim)?, None, 6)),
            StateLayout::TranslationalMass7 => {
                let (states, masses) = flat_to_states6_with_mass(states_flat, dim)?;
                Ok((states, Some(masses), 7))
            }
            _ => Err(LeibnizError::validation(format!(
                "extract_translational_states requires Translational6 or TranslationalMass7, got {:?}",
                layout,
            ))),
        }
    }

    fn ensure_layout_dimension(&self, expected_dim: usize, actual_dim: usize) -> LeibnizResult<()> {
        let layout = self.metadata.state_layout;
        if self.dim != expected_dim {
            return Err(LeibnizError::validation(format!(
                "trajectory layout {:?} expects dim {}, got trajectory dim {}",
                layout, expected_dim, self.dim,
            )));
        }
        if actual_dim != expected_dim {
            return Err(LeibnizError::validation(format!(
                "trajectory layout {:?} expects {} state values, got {}",
                layout, expected_dim, actual_dim,
            )));
        }
        Ok(())
    }

    fn materialized_time_tag(&self, state_time: f64) -> TimeTag {
        if let Some(epoch_et) = self.metadata.epoch_et {
            TimeTag::EphemerisTime(epoch_et + state_time)
        } else if self.units == UnitSystem::Nondimensional {
            TimeTag::Nondimensional(state_time)
        } else {
            TimeTag::RelativeSeconds(state_time)
        }
    }

    fn materialized_frame_spec(&self) -> FrameSpec {
        if self.metadata.state_layout == StateLayout::Hamiltonian6 {
            let label = match &self.frame.origin {
                FrameOrigin::Opaque(label) => label.clone(),
                _ => self.frame.to_string(),
            };
            FrameSpec::hamiltonian(label)
        } else if self.units == UnitSystem::Nondimensional || self.frame.is_synodic() {
            FrameSpec::rotating_nondimensional(self.frame.to_string())
        } else {
            FrameSpec::physical(self.frame.to_string())
        }
    }

    fn time_span(&self) -> LeibnizResult<(f64, f64)> {
        let first = *self
            .times
            .first()
            .ok_or_else(|| LeibnizError::validation("trajectory has no points"))?;
        let last = *self
            .times
            .last()
            .ok_or_else(|| LeibnizError::validation("trajectory has no points"))?;
        Ok((first, last))
    }
}

/// Interpret a flat state buffer as a slice of 6-element state vectors.
fn flat_to_states6(flat: &[f64], dim: usize) -> LeibnizResult<Vec<[f64; 6]>> {
    debug_assert_eq!(
        dim, 6,
        "Translational6 trajectories must reach flat_to_states6 with dim=6"
    );
    if dim != 6 {
        return Err(LeibnizError::validation(format!(
            "frame transforms require 6-element states, got dim={dim}",
        )));
    }
    Ok(flat
        .chunks_exact(6)
        .map(|c| [c[0], c[1], c[2], c[3], c[4], c[5]])
        .collect())
}

fn flat_to_states6_with_mass(flat: &[f64], dim: usize) -> LeibnizResult<(Vec<[f64; 6]>, Vec<f64>)> {
    debug_assert_eq!(
        dim, 7,
        "TranslationalMass7 trajectories must reach flat_to_states6_with_mass with dim=7"
    );
    if dim != 7 {
        return Err(LeibnizError::validation(format!(
            "frame transforms require 7-element translational-mass states, got dim={dim}",
        )));
    }

    let mut states = Vec::with_capacity(flat.len() / 7);
    let mut masses = Vec::with_capacity(flat.len() / 7);
    for chunk in flat.chunks_exact(7) {
        states.push([chunk[0], chunk[1], chunk[2], chunk[3], chunk[4], chunk[5]]);
        masses.push(chunk[6]);
    }
    Ok((states, masses))
}

/// Flatten a slice of 6-element states into a contiguous `Vec<f64>`.
fn states6_to_flat(states: &[[f64; 6]]) -> Vec<f64> {
    let mut out = Vec::with_capacity(states.len() * 6);
    for s in states {
        out.extend_from_slice(s);
    }
    out
}

fn states6_with_mass_to_flat(states: &[[f64; 6]], masses: &[f64]) -> Vec<f64> {
    debug_assert_eq!(
        states.len(),
        masses.len(),
        "TranslationalMass7 state and mass counts must match"
    );
    let mut out = Vec::with_capacity(states.len() * 7);
    for (state, mass) in states.iter().zip(masses.iter().copied()) {
        out.extend_from_slice(state);
        out.push(mass);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        environment::spice::SpiceBackend,
        mission::spacecraft::{FrameSpec, TimeTag},
    };

    fn sample_frame() -> Frame {
        Frame::body_j2000("earth")
    }

    fn sample_units() -> UnitSystem {
        UnitSystem::DimensionalKm
    }

    fn sample_metadata() -> TrajectoryMetadata {
        TrajectoryMetadata {
            epoch_et: Some(0.0),
            state_layout: StateLayout::Translational6,
            accepted_steps: 100,
            rejected_steps: 2,
        }
    }

    fn sample_trajectory() -> Trajectory {
        // 3 points, dim=6 => 18 elements
        let times = vec![0.0, 1.0, 2.0];
        let states_flat: Vec<f64> = (0..18).map(|i| i as f64).collect();
        Trajectory::new(
            times,
            states_flat,
            6,
            sample_frame(),
            sample_units(),
            sample_metadata(),
            None,
        )
        .unwrap()
    }

    #[test]
    fn source_does_not_reexport_frame_types_from_trajectory_namespace() {
        let source = include_str!("mod.rs");
        let production_source = source.split("#[cfg(test)]").next().unwrap_or(source);

        assert!(
            !production_source.contains("pub use crate::environment::frames::{"),
            "trajectory should own trajectory APIs, not re-export frame types/services",
        );
    }

    #[test]
    fn new_should_create_trajectory_with_valid_inputs() {
        let traj = sample_trajectory();
        assert_eq!(traj.n_points(), 3);
        assert_eq!(traj.dim(), 6);
        assert_eq!(traj.times().len(), 3);
        assert_eq!(traj.states_flat().len(), 18);
    }

    #[test]
    fn clone_shares_all_immutable_history_buffers() {
        let trajectory = sample_trajectory()
            .with_derivatives(Some(vec![0.0; 18]))
            .expect("derivatives should match the trajectory shape");
        let cloned = trajectory.clone();

        assert!(Arc::ptr_eq(&trajectory.times, &cloned.times));
        assert!(Arc::ptr_eq(&trajectory.states_flat, &cloned.states_flat));
        assert!(Arc::ptr_eq(
            trajectory.derivatives_flat.as_ref().expect("derivatives"),
            cloned.derivatives_flat.as_ref().expect("derivatives"),
        ));
    }

    #[test]
    fn new_should_reject_empty_histories() {
        let result = Trajectory::new(
            vec![],
            vec![],
            6,
            sample_frame(),
            sample_units(),
            sample_metadata(),
            None,
        );

        let err = result.expect_err("empty trajectories should be rejected");
        assert!(err.to_string().contains("empty"), "unexpected error: {err}");
    }

    #[test]
    fn new_should_reject_non_monotonic_times() {
        let result = Trajectory::new(
            vec![0.0, 1.0, 1.0],
            vec![0.0; 18],
            6,
            sample_frame(),
            sample_units(),
            sample_metadata(),
            None,
        );

        let err = result.expect_err("duplicate knot times should be rejected");
        assert!(
            err.to_string().contains("strictly increasing"),
            "unexpected error: {err}"
        );
    }

    #[test]
    fn new_should_reject_mismatched_state_dimensions() {
        let times = vec![0.0, 1.0];
        let states_flat = vec![1.0, 2.0, 3.0]; // 3 != 2 * 6 = 12
        let result = Trajectory::new(
            times,
            states_flat,
            6,
            sample_frame(),
            sample_units(),
            sample_metadata(),
            None,
        );
        assert!(result.is_err());
        let msg = result.unwrap_err().to_string();
        assert!(
            msg.contains("does not match"),
            "error should describe mismatch, got: {msg}"
        );
    }

    #[test]
    fn new_should_reject_mismatched_derivatives_dimensions() {
        let times = vec![0.0, 1.0, 2.0];
        let states = vec![0.0; 18];
        let bad_derivs = vec![0.0; 10]; // 10 != 18
        let result = Trajectory::new(
            times,
            states,
            6,
            sample_frame(),
            sample_units(),
            sample_metadata(),
            Some(bad_derivs),
        );
        assert!(result.is_err());
        assert!(result.unwrap_err().to_string().contains("derivatives_flat"));
    }

    #[test]
    fn new_should_reject_fixed_layout_dim_mismatches() {
        let result = Trajectory::new(
            vec![0.0, 1.0],
            vec![0.0; 14],
            7,
            sample_frame(),
            sample_units(),
            trajectory_metadata_with_layout(StateLayout::Translational6),
            None,
        );

        let err = result.expect_err("fixed-layout dim mismatches should be rejected");
        assert!(
            err.to_string().contains("expects dim"),
            "unexpected error: {err}"
        );
    }

    #[test]
    fn state_at_index_should_return_correct_slice() {
        let traj = sample_trajectory();
        let s0 = traj.state_at_index(0).unwrap();
        assert_eq!(s0, &[0.0, 1.0, 2.0, 3.0, 4.0, 5.0]);

        let s2 = traj.state_at_index(2).unwrap();
        assert_eq!(s2, &[12.0, 13.0, 14.0, 15.0, 16.0, 17.0]);
    }

    #[test]
    fn state_at_index_should_reject_out_of_bounds() {
        let traj = sample_trajectory();
        assert!(traj.state_at_index(3).is_err());
    }

    #[test]
    fn state_at_materializes_translational_state_with_time_and_frame_metadata() {
        let traj = sample_trajectory();

        let state = traj
            .state_at(0.0)
            .expect("query at knot should materialize a spacecraft state");
        let (position, velocity) = state
            .translational_components()
            .expect("translational state should expose position/velocity");

        assert_eq!(state.state_layout(), StateLayout::Translational6);
        assert_eq!(position, [0.0, 1.0, 2.0]);
        assert_eq!(velocity, [3.0, 4.0, 5.0]);
        assert_eq!(state.time(), &TimeTag::EphemerisTime(0.0));
        assert_eq!(state.frame(), &FrameSpec::physical("j2000@earth"));
        assert_eq!(state.to_state_vector(), traj.state_at_index(0).unwrap());
    }

    #[test]
    fn state_at_interpolates_between_knots() {
        let traj = sample_trajectory();

        let state = traj
            .state_at(0.5)
            .expect("midpoint query should interpolate between knots");
        let (position, velocity) = state
            .translational_components()
            .expect("translational state should expose position/velocity");

        assert_eq!(state.state_layout(), StateLayout::Translational6);
        assert_eq!(position, [3.0, 4.0, 5.0]);
        assert_eq!(velocity, [6.0, 7.0, 8.0]);
        assert_eq!(state.time(), &TimeTag::EphemerisTime(0.5));
        assert_eq!(state.to_state_vector(), vec![3.0, 4.0, 5.0, 6.0, 7.0, 8.0]);
    }

    #[test]
    fn typed_state_at_index_materializes_translational_mass7_layout() {
        let traj = Trajectory::new(
            vec![0.0, 1.0],
            vec![
                7000.0, 10.0, -5.0, 0.1, 7.4, -0.2, 500.0, 6995.0, 20.0, -7.0, -0.1, 7.3, -0.3,
                497.5,
            ],
            7,
            sample_frame(),
            sample_units(),
            trajectory_metadata_with_layout(StateLayout::TranslationalMass7),
            None,
        )
        .unwrap();

        let state = traj
            .typed_state_at_index(1)
            .expect("knot lookup should decode the full logical state");
        let (position, velocity) = state
            .translational_components()
            .expect("mass-extended state should expose translational prefix");

        assert_eq!(state.state_layout(), StateLayout::TranslationalMass7);
        assert_eq!(position, [6995.0, 20.0, -7.0]);
        assert_eq!(velocity, [-0.1, 7.3, -0.3]);
        assert_eq!(state.mass_kg(), Some(497.5));
        assert_eq!(state.time(), &TimeTag::EphemerisTime(1.0));
        assert_eq!(
            state.to_state_vector(),
            vec![6995.0, 20.0, -7.0, -0.1, 7.3, -0.3, 497.5]
        );
    }

    #[test]
    fn initial_state_and_final_state_materialize_boundary_knots() {
        let traj = sample_trajectory();

        let initial = traj
            .initial_state()
            .expect("first state should materialize successfully");
        let final_state = traj
            .final_state()
            .expect("last state should materialize successfully");

        assert_eq!(initial.to_state_vector(), traj.state_at_index(0).unwrap());
        assert_eq!(
            final_state.to_state_vector(),
            traj.state_at_index(2).unwrap()
        );
    }

    #[test]
    fn window_preserves_metadata_and_derivative_rows_for_the_selected_knots() {
        let traj = sample_trajectory()
            .with_derivatives(Some(vec![0.5; 18]))
            .unwrap();

        let windowed = traj
            .window(0.5, 1.5)
            .expect("window should keep knots inside the requested range");

        assert_eq!(windowed.times(), &[1.0]);
        assert_eq!(windowed.states_flat(), &[6.0, 7.0, 8.0, 9.0, 10.0, 11.0]);
        assert_eq!(
            windowed
                .derivatives_flat()
                .expect("window should preserve derivatives"),
            &[0.5, 0.5, 0.5, 0.5, 0.5, 0.5]
        );
        assert_eq!(windowed.frame(), traj.frame());
        assert_eq!(windowed.units(), traj.units());
        assert_eq!(
            windowed.metadata().accepted_steps,
            traj.metadata().accepted_steps
        );
        assert_eq!(
            windowed.metadata().rejected_steps,
            traj.metadata().rejected_steps
        );
    }

    #[test]
    fn window_rejects_ranges_that_keep_no_knots() {
        let traj = sample_trajectory();

        let err = traj
            .window(2.5, 3.0)
            .expect_err("window should reject ranges that keep no knots");

        assert!(err.to_string().contains("no trajectory points"));
    }

    #[test]
    fn state_at_rejects_queries_outside_time_span() {
        let traj = sample_trajectory();

        assert!(traj.state_at(-0.1).is_err());
        assert!(traj.state_at(2.1).is_err());
    }

    #[test]
    fn state_at_materializes_variational42_additional_state() {
        let times = vec![0.0, 1.0];
        let state0: Vec<f64> = (0..42).map(|value| value as f64).collect();
        let state1: Vec<f64> = (0..42).map(|value| value as f64 + 42.0).collect();
        let mut states_flat = state0.clone();
        states_flat.extend_from_slice(&state1);
        let traj = Trajectory::new(
            times,
            states_flat,
            42,
            sample_frame(),
            sample_units(),
            trajectory_metadata_with_layout(StateLayout::Variational42),
            None,
        )
        .unwrap();

        let state = traj
            .state_at(0.5)
            .expect("variational midpoint should materialize");
        let (position, velocity) = state
            .translational_components()
            .expect("variational state should expose translational prefix");

        assert_eq!(state.state_layout(), StateLayout::Variational42);
        assert_eq!(state.time(), &TimeTag::EphemerisTime(0.5));
        assert_eq!(position, [57.0, 58.0, 59.0]);
        assert_eq!(velocity, [60.0, 61.0, 62.0]);
        assert_eq!(state.additional_state().len(), 36);
        assert_eq!(state.additional_state()[0], 21.0);
        assert_eq!(state.additional_state()[35], 56.0);
        assert_eq!(
            state.to_state_vector(),
            (21..=62).map(|value| value as f64).collect::<Vec<_>>()
        );
    }

    #[test]
    fn state_at_materializes_hamiltonian_state_with_canonical_coordinates() {
        let traj = Trajectory::new(
            vec![0.0, 1.0],
            vec![
                1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0, 10.0, 11.0, 12.0,
            ],
            6,
            Frame::new(FrameOrigin::Opaque("CANONICAL".into()), FrameAxes::Unknown),
            UnitSystem::Unknown,
            trajectory_metadata_with_layout(StateLayout::Hamiltonian6),
            None,
        )
        .unwrap();

        let state = traj
            .state_at(0.5)
            .expect("hamiltonian midpoint should materialize");
        let (q, p) = state
            .hamiltonian_coordinates()
            .expect("hamiltonian state should preserve q/p coordinates");

        assert_eq!(state.state_layout(), StateLayout::Hamiltonian6);
        assert_eq!(state.time(), &TimeTag::EphemerisTime(0.5));
        assert_eq!(state.frame(), &FrameSpec::hamiltonian("CANONICAL"));
        assert_eq!(q, [4.0, 5.0, 6.0]);
        assert_eq!(p, [7.0, 8.0, 9.0]);
        assert_eq!(state.to_state_vector(), vec![4.0, 5.0, 6.0, 7.0, 8.0, 9.0]);
    }

    /// Two-knot coupled rigid-body trajectory (dim 13) with the given unit
    /// quaternions at t = 0 and t = 60 s.
    fn rigid_body_two_knot_trajectory(q0: [f64; 4], q1: [f64; 4]) -> Trajectory {
        let layout = RigidBodyLayout::new(true, false, 0, 0).expect("layout should build");
        #[rustfmt::skip]
        let states_flat = vec![
            // t = 0: r, v, q, omega
            7000.0, 0.0, 0.0, 0.0, 7.5, 0.0,
            q0[0], q0[1], q0[2], q0[3],
            0.0, 0.0, 1.0e-3,
            // t = 60: r, v, q, omega
            6990.0, 450.0, 0.0, -0.5, 7.48, 0.0,
            q1[0], q1[1], q1[2], q1[3],
            0.0, 0.0, 1.0e-3,
        ];
        Trajectory::new(
            vec![0.0, 60.0],
            states_flat,
            layout.dim(),
            sample_frame(),
            sample_units(),
            trajectory_metadata_with_layout(StateLayout::RigidBody(layout)),
            None,
        )
        .expect("rigid-body trajectory should build")
    }

    /// Rotation about +z by `angle_rad` as a scalar-first quaternion.
    fn quat_about_z(angle_rad: f64) -> [f64; 4] {
        [(angle_rad / 2.0).cos(), 0.0, 0.0, (angle_rad / 2.0).sin()]
    }

    #[test]
    fn state_at_renormalizes_interpolated_rigid_body_quaternions() {
        use crate::math::numerics::quaternion::quat_norm;

        // 0.06 rad of attitude change between knots: the element-wise linear
        // interpolant has norm cos(theta/4) ~ 1 - 1.1e-4, far outside the
        // strict 1e-9 unit-norm gate at the SpacecraftState boundary. The
        // materialization path must project it back onto the unit sphere.
        let theta = 0.06;
        let traj = rigid_body_two_knot_trajectory(quat_about_z(0.0), quat_about_z(theta));

        let mid = traj
            .state_at(30.0)
            .expect("mid-span rigid-body query with rotating attitude should succeed");
        let attitude = mid
            .attitude()
            .expect("materialized rigid-body state must carry an attitude quaternion");
        let norm_err = (quat_norm(attitude) - 1.0).abs();
        assert!(
            norm_err <= 1.0e-15,
            "interpolated quaternion must be renormalized (norm error {norm_err:e} > 1e-15)",
        );

        // At the exact midpoint the renormalized linear interpolant (nlerp)
        // coincides with the slerp midpoint: a rotation by theta/2 about +z.
        let expected = quat_about_z(theta / 2.0);
        for k in 0..4 {
            let err = (attitude[k] - expected[k]).abs();
            assert!(
                err <= 1.0e-12,
                "attitude[{k}] = {} differs from slerp midpoint {} by {err:e}",
                attitude[k],
                expected[k],
            );
        }

        // Knot queries keep reproducing the stored quaternions exactly.
        let knot = traj
            .typed_state_at_index(1)
            .expect("knot query should succeed");
        assert_eq!(knot.attitude(), Some(quat_about_z(theta)));
    }

    #[test]
    fn sample_at_emits_unit_norm_rigid_body_quaternion_knots() {
        use crate::math::numerics::quaternion::quat_norm;

        let theta = 0.06;
        let traj = rigid_body_two_knot_trajectory(quat_about_z(0.0), quat_about_z(theta));
        let layout = RigidBodyLayout::new(true, false, 0, 0).expect("layout should build");

        let resampled = traj
            .sample_at(&[0.0, 15.0, 30.0, 45.0, 60.0])
            .expect("rigid-body resampling should succeed");

        let offset = layout.quat_offset();
        for (row_index, row) in resampled
            .states_flat()
            .chunks_exact(layout.dim())
            .enumerate()
        {
            let q = [
                row[offset],
                row[offset + 1],
                row[offset + 2],
                row[offset + 3],
            ];
            let norm_err = (quat_norm(q) - 1.0).abs();
            assert!(
                norm_err <= 1.0e-15,
                "resampled knot {row_index} quaternion norm error {norm_err:e} > 1e-15",
            );
        }

        // Typed queries on the resampled trajectory must succeed (this is the
        // access StateProvider path: sample_at + typed_state_at_index).
        for index in 0..5 {
            resampled
                .typed_state_at_index(index)
                .unwrap_or_else(|err| panic!("resampled knot {index} must materialize: {err}"));
        }
    }

    #[test]
    fn rigid_body_interpolation_rejects_antipodal_quaternion_knots() {
        // q and -q encode the same rotation, but their element-wise midpoint
        // is the zero quaternion, which cannot be projected onto the unit
        // sphere. This must fail with a clear error, not a norm-gate panic.
        let traj = rigid_body_two_knot_trajectory([1.0, 0.0, 0.0, 0.0], [-1.0, 0.0, 0.0, 0.0]);

        let err = traj
            .state_at(30.0)
            .expect_err("antipodal quaternion knots must be rejected at interpolation");
        assert!(
            err.to_string().contains("antipodal"),
            "error should explain the antipodal-representation hazard, got: {err}",
        );
    }

    #[test]
    fn state_at_rejects_arbitrary_layout_without_supported_materializer() {
        let traj = Trajectory::new_internal(
            vec![0.0, 1.0],
            vec![
                7000.0, 0.0, 0.0, 0.0, 7.5, 0.0, 6990.0, 100.0, 0.0, -0.1, 7.49, 0.0,
            ],
            6,
            sample_frame(),
            sample_units(),
            trajectory_metadata_with_layout(StateLayout::Arbitrary),
            None,
        )
        .unwrap();

        let err = traj.state_at(0.5).unwrap_err().to_string();

        assert!(err.contains("Arbitrary"), "unexpected error: {err}");
    }

    #[test]
    fn public_constructor_rejects_internal_arbitrary_layout() {
        let err = Trajectory::new(
            vec![0.0, 1.0],
            vec![
                7000.0, 0.0, 0.0, 0.0, 7.5, 0.0, 6990.0, 100.0, 0.0, -0.1, 7.49, 0.0,
            ],
            6,
            sample_frame(),
            sample_units(),
            trajectory_metadata_with_layout(StateLayout::Arbitrary),
            None,
        )
        .expect_err("public trajectory construction should reject internal arbitrary layout");

        assert!(
            err.to_string().contains("internal-only"),
            "unexpected error: {err}"
        );
    }

    #[test]
    fn sample_at_preserves_hamiltonian6_layout_and_materialization() {
        let traj = Trajectory::new(
            vec![0.0, 1.0],
            vec![
                1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0, 10.0, 11.0, 12.0,
            ],
            6,
            sample_frame(),
            sample_units(),
            trajectory_metadata_with_layout(StateLayout::Hamiltonian6),
            None,
        )
        .unwrap();

        let result = traj.sample_at(&[0.5]).unwrap();
        let state = result
            .typed_state_at_index(0)
            .expect("resampled Hamiltonian trajectory should stay materializable");
        let (q, p) = state
            .hamiltonian_coordinates()
            .expect("resampled Hamiltonian state should preserve q/p coordinates");

        assert_eq!(result.metadata().state_layout, StateLayout::Hamiltonian6);
        assert_eq!(q, [4.0, 5.0, 6.0]);
        assert_eq!(p, [7.0, 8.0, 9.0]);
    }

    #[test]
    fn n_points_should_match_times_length() {
        let traj = sample_trajectory();
        assert_eq!(traj.n_points(), traj.times().len());
    }

    #[test]
    fn with_frame_should_preserve_data() {
        let traj = sample_trajectory();
        let original_times: Vec<f64> = traj.times().to_vec();
        let original_states: Vec<f64> = traj.states_flat().to_vec();

        let new_frame = Frame::cr3bp_synodic("earth", "moon");
        let new_units = UnitSystem::Nondimensional;

        let traj = traj.with_frame(new_frame.clone(), new_units);
        assert_eq!(traj.times(), original_times.as_slice());
        assert_eq!(traj.states_flat(), original_states.as_slice());
        assert_eq!(*traj.frame(), new_frame);
        assert_eq!(traj.units(), new_units);
    }

    #[test]
    fn with_states_should_reject_wrong_length() {
        let traj = sample_trajectory();
        let bad_states = vec![0.0; 10]; // != 3 * 6 = 18
        let result = traj.with_states(bad_states);
        assert!(result.is_err());
        let msg = result.unwrap_err().to_string();
        assert!(
            msg.contains("does not match"),
            "error should describe mismatch, got: {msg}"
        );
    }

    #[test]
    fn with_states_should_accept_correct_length() {
        let traj = sample_trajectory();
        let new_states = vec![99.0; 18];
        let traj = traj.with_states(new_states.clone()).unwrap();
        assert_eq!(traj.states_flat(), new_states.as_slice());
    }

    #[test]
    fn into_parts_should_return_all_components() {
        let traj = sample_trajectory();
        let (times, states, dim, frame, units, metadata) = traj.into_parts();
        assert_eq!(times.len(), 3);
        assert_eq!(states.len(), 18);
        assert_eq!(dim, 6);
        assert_eq!(frame, sample_frame());
        assert_eq!(units, sample_units());
        assert_eq!(metadata.accepted_steps, 100);
    }

    #[test]
    fn has_derivatives_returns_false_when_none() {
        let traj = sample_trajectory();
        assert!(!traj.has_derivatives());
        assert!(traj.derivatives_flat().is_none());
    }

    #[test]
    fn has_derivatives_returns_true_when_set() {
        let times = vec![0.0, 1.0];
        let states = vec![0.0; 4];
        let derivs = vec![1.0; 4];
        let traj = Trajectory::new_internal(
            times,
            states,
            2,
            sample_frame(),
            sample_units(),
            trajectory_metadata_with_layout(StateLayout::Arbitrary),
            Some(derivs.clone()),
        )
        .unwrap();
        assert!(traj.has_derivatives());
        assert_eq!(traj.derivatives_flat().unwrap(), derivs.as_slice());
    }

    #[test]
    fn with_derivatives_validates_length() {
        let traj = sample_trajectory(); // 3 points * dim 6 = 18
        let bad = vec![0.0; 5];
        assert!(traj.with_derivatives(Some(bad)).is_err());
    }

    #[test]
    fn with_derivatives_accepts_matching_length() {
        let traj = sample_trajectory();
        let derivs = vec![1.0; 18];

        let updated = traj.clone().with_derivatives(Some(derivs.clone())).unwrap();

        assert_eq!(updated.times(), traj.times());
        assert_eq!(updated.states_flat(), traj.states_flat());
        assert_eq!(updated.derivatives_flat().unwrap(), derivs.as_slice());
        assert_eq!(
            updated.metadata().accepted_steps,
            traj.metadata().accepted_steps
        );
        assert_eq!(
            updated.metadata().rejected_steps,
            traj.metadata().rejected_steps
        );
        assert_eq!(
            updated.metadata().state_layout,
            traj.metadata().state_layout
        );
    }

    #[test]
    fn with_states_clears_derivatives() {
        let times = vec![0.0, 1.0];
        let states = vec![0.0; 4];
        let derivs = vec![1.0; 4];
        let traj = Trajectory::new_internal(
            times,
            states,
            2,
            sample_frame(),
            sample_units(),
            trajectory_metadata_with_layout(StateLayout::Arbitrary),
            Some(derivs),
        )
        .unwrap();
        assert!(traj.has_derivatives());
        let traj = traj.with_states(vec![2.0; 4]).unwrap();
        assert!(!traj.has_derivatives());
    }

    #[test]
    fn sample_at_empty_times_returns_error() {
        let traj = sample_trajectory();
        assert!(traj.sample_at(&[]).is_err());
    }

    #[test]
    fn sample_at_linear_fallback() {
        let traj = sample_trajectory(); // no derivatives
        let result = traj.sample_at(&[0.5, 1.5]).unwrap();
        assert_eq!(result.n_points(), 2);
        assert!(!result.has_derivatives());
        // Linear midpoint between row 0 and row 1 (dim=6)
        let s0 = result.state_at_index(0).unwrap();
        for j in 0..6 {
            let expected = (j as f64 + (j + 6) as f64) / 2.0;
            assert!(
                (s0[j] - expected).abs() < 1e-14,
                "component {j}: got {} expected {expected}",
                s0[j]
            );
        }
    }

    #[test]
    fn sample_at_hermite_with_derivatives() {
        // Build trajectory for f(t) = t^3 on dim=1 over t=[0,1,2]
        let times = vec![0.0, 1.0, 2.0];
        let states = vec![0.0, 1.0, 8.0]; // t^3
        let derivs = vec![0.0, 3.0, 12.0]; // 3*t^2
        let traj = Trajectory::new_internal(
            times,
            states,
            1,
            sample_frame(),
            sample_units(),
            trajectory_metadata_with_layout(StateLayout::Arbitrary),
            Some(derivs),
        )
        .unwrap();

        // Sample at t=0.5 — cubic Hermite should reproduce t^3 exactly
        let result = traj.sample_at(&[0.5]).unwrap();
        let val = result.states_flat()[0];
        assert!(
            (val - 0.125).abs() < 1e-12,
            "Hermite at t=0.5: expected 0.125, got {val}"
        );
    }

    #[test]
    fn sample_at_preserves_metadata_and_frame_semantics() {
        let traj = sample_trajectory()
            .with_derivatives(Some(vec![0.5; 18]))
            .unwrap();

        let result = traj.sample_at(&[0.25, 1.25]).unwrap();

        assert_eq!(result.frame(), traj.frame());
        assert_eq!(result.units(), traj.units());
        assert_eq!(result.metadata().epoch_et, traj.metadata().epoch_et);
        assert_eq!(result.metadata().state_layout, traj.metadata().state_layout);
        assert_eq!(
            result.metadata().accepted_steps,
            traj.metadata().accepted_steps
        );
        assert_eq!(
            result.metadata().rejected_steps,
            traj.metadata().rejected_steps
        );
        assert!(!result.has_derivatives());
    }

    #[test]
    fn sample_at_at_knot_points_reproduces_original() {
        let times = vec![0.0, 1.0, 2.0];
        let states = vec![10.0, 20.0, 30.0];
        let derivs = vec![1.0, 2.0, 3.0];
        let traj = Trajectory::new_internal(
            times.clone(),
            states.clone(),
            1,
            sample_frame(),
            sample_units(),
            trajectory_metadata_with_layout(StateLayout::Arbitrary),
            Some(derivs),
        )
        .unwrap();

        let result = traj.sample_at(&times).unwrap();
        for (i, (&orig, &interp)) in states.iter().zip(result.states_flat().iter()).enumerate() {
            assert!(
                (orig - interp).abs() < 1e-14,
                "knot {i}: expected {orig}, got {interp}"
            );
        }
    }

    // -----------------------------------------------------------------
    // Keplerian orbit accuracy tests
    // -----------------------------------------------------------------

    /// Generate analytical circular orbit state and derivative at time `t`.
    ///
    /// Returns `(state[6], derivative[6])` where state = [x,y,z,vx,vy,vz]
    /// and derivative = [vx,vy,vz,ax,ay,az].
    fn circular_orbit_state(radius: f64, mu: f64, t: f64) -> ([f64; 6], [f64; 6]) {
        let n = (mu / (radius * radius * radius)).sqrt();
        let angle = n * t;
        let cos_a = angle.cos();
        let sin_a = angle.sin();
        let v_mag = radius * n;

        let state = [
            radius * cos_a,
            radius * sin_a,
            0.0,
            -v_mag * sin_a,
            v_mag * cos_a,
            0.0,
        ];
        let deriv = [
            -v_mag * sin_a,
            v_mag * cos_a,
            0.0,
            -radius * n * n * cos_a,
            -radius * n * n * sin_a,
            0.0,
        ];
        (state, deriv)
    }

    #[test]
    fn sample_at_circular_orbit_hermite_beats_linear() {
        // LEO circular orbit: R=7000 km, μ_Earth
        let radius: f64 = 7000.0;
        let mu: f64 = 398600.4418;
        let n = (mu / (radius * radius * radius)).sqrt();
        let period = 2.0 * std::f64::consts::PI / n;

        // 80 knot points over one orbit (~73s spacing → Hermite error O(h^4) ≈ sub-meter)
        let n_knots = 80;
        let dt_knot = period / n_knots as f64;

        let mut times = Vec::with_capacity(n_knots + 1);
        let mut states_flat = Vec::with_capacity((n_knots + 1) * 6);
        let mut derivs_flat = Vec::with_capacity((n_knots + 1) * 6);

        for i in 0..=n_knots {
            let t = i as f64 * dt_knot;
            let (state, deriv) = circular_orbit_state(radius, mu, t);
            times.push(t);
            states_flat.extend_from_slice(&state);
            derivs_flat.extend_from_slice(&deriv);
        }

        let traj_hermite = Trajectory::new(
            times.clone(),
            states_flat.clone(),
            6,
            sample_frame(),
            sample_units(),
            sample_metadata(),
            Some(derivs_flat),
        )
        .unwrap();

        let traj_linear = Trajectory::new(
            times,
            states_flat,
            6,
            sample_frame(),
            sample_units(),
            sample_metadata(),
            None,
        )
        .unwrap();

        // Sample at midpoints between knots (worst case for interpolation)
        let sample_times: Vec<f64> = (0..n_knots).map(|i| (i as f64 + 0.5) * dt_knot).collect();

        let hermite_result = traj_hermite.sample_at(&sample_times).unwrap();
        let linear_result = traj_linear.sample_at(&sample_times).unwrap();

        let mut hermite_max_pos_err = 0.0_f64;
        let mut linear_max_pos_err = 0.0_f64;

        for (idx, &t) in sample_times.iter().enumerate() {
            let (exact, _) = circular_orbit_state(radius, mu, t);
            let h = hermite_result.state_at_index(idx).unwrap();
            let l = linear_result.state_at_index(idx).unwrap();

            let h_err =
                ((h[0] - exact[0]).powi(2) + (h[1] - exact[1]).powi(2) + (h[2] - exact[2]).powi(2))
                    .sqrt();
            let l_err =
                ((l[0] - exact[0]).powi(2) + (l[1] - exact[1]).powi(2) + (l[2] - exact[2]).powi(2))
                    .sqrt();

            hermite_max_pos_err = hermite_max_pos_err.max(h_err);
            linear_max_pos_err = linear_max_pos_err.max(l_err);
        }

        // Hermite should be orders of magnitude more accurate than linear
        assert!(
            hermite_max_pos_err < linear_max_pos_err / 100.0,
            "Hermite ({hermite_max_pos_err:.6e} km) should be >100x better \
             than linear ({linear_max_pos_err:.6e} km)"
        );
        // With 80 knots (~73s spacing), Hermite error ~ O(h^4) ≈ sub-meter
        assert!(
            hermite_max_pos_err < 1e-3,
            "Hermite max position error {hermite_max_pos_err:.6e} km exceeds 1 meter"
        );
    }

    #[test]
    fn sample_at_elliptical_orbit_hermite_accuracy() {
        use crate::dynamics::transfers::kepler::propagate_keplerian_elements;

        // Elliptical orbit: a=8000 km, e=0.2, i=30°
        let a: f64 = 8000.0;
        let e_ecc: f64 = 0.2;
        let inc = 30.0_f64.to_radians();
        let raan = 0.0;
        let aop = 0.0;
        let ma0 = 0.0;
        let mu = 398600.4418;
        let period = 2.0 * std::f64::consts::PI * (a * a * a / mu).sqrt();

        // 80 knot points over one orbit
        let n_knots = 80;
        let dt_knot = period / n_knots as f64;

        let mut times = Vec::with_capacity(n_knots + 1);
        let mut states_flat = Vec::with_capacity((n_knots + 1) * 6);
        let mut derivs_flat = Vec::with_capacity((n_knots + 1) * 6);

        for i in 0..=n_knots {
            let t = i as f64 * dt_knot;
            let (r, v) =
                propagate_keplerian_elements(a, e_ecc, inc, raan, aop, ma0, t, mu).unwrap();
            times.push(t);
            states_flat.extend_from_slice(&r);
            states_flat.extend_from_slice(&v);

            // Two-body acceleration: a = -μ/|r|³ * r
            let r_mag = (r[0] * r[0] + r[1] * r[1] + r[2] * r[2]).sqrt();
            let mu_r3 = mu / (r_mag * r_mag * r_mag);
            derivs_flat.extend_from_slice(&v);
            derivs_flat.push(-mu_r3 * r[0]);
            derivs_flat.push(-mu_r3 * r[1]);
            derivs_flat.push(-mu_r3 * r[2]);
        }

        let traj = Trajectory::new(
            times.clone(),
            states_flat.clone(),
            6,
            sample_frame(),
            sample_units(),
            sample_metadata(),
            Some(derivs_flat),
        )
        .unwrap();

        // Sample at 1/3 offsets within each segment (avoid exact midpoints for variety)
        let sample_times: Vec<f64> = (0..n_knots)
            .map(|i| (i as f64 + 1.0 / 3.0) * dt_knot)
            .collect();

        let result = traj.sample_at(&sample_times).unwrap();

        let mut max_pos_err = 0.0_f64;
        let mut max_vel_err = 0.0_f64;

        for (idx, &t) in sample_times.iter().enumerate() {
            let (r_exact, v_exact) =
                propagate_keplerian_elements(a, e_ecc, inc, raan, aop, ma0, t, mu).unwrap();
            let s = result.state_at_index(idx).unwrap();

            let pos_err = ((s[0] - r_exact[0]).powi(2)
                + (s[1] - r_exact[1]).powi(2)
                + (s[2] - r_exact[2]).powi(2))
            .sqrt();
            let vel_err = ((s[3] - v_exact[0]).powi(2)
                + (s[4] - v_exact[1]).powi(2)
                + (s[5] - v_exact[2]).powi(2))
            .sqrt();

            max_pos_err = max_pos_err.max(pos_err);
            max_vel_err = max_vel_err.max(vel_err);
        }

        // With 80 knots + Hermite on an e=0.2 orbit, error is a few meters
        // (higher curvature near periapsis increases error vs circular case)
        assert!(
            max_pos_err < 5e-3,
            "Elliptical Hermite max position error {max_pos_err:.6e} km exceeds 5 meters"
        );
        assert!(
            max_vel_err < 1e-5,
            "Elliptical Hermite max velocity error {max_vel_err:.6e} km/s exceeds 10 mm/s"
        );
    }

    #[test]
    fn sample_at_clamps_before_first_knot_to_first_state() {
        let traj = sample_trajectory();
        let result = traj.sample_at(&[-1.0]).unwrap();

        assert_eq!(result.n_points(), 1);
        assert_eq!(
            result.state_at_index(0).unwrap(),
            traj.state_at_index(0).unwrap()
        );
    }

    #[test]
    fn sample_at_clamps_after_last_knot_to_last_state() {
        let traj = sample_trajectory();
        let result = traj.sample_at(&[3.0]).unwrap();

        assert_eq!(result.n_points(), 1);
        assert_eq!(
            result.state_at_index(0).unwrap(),
            traj.state_at_index(2).unwrap()
        );
    }

    #[test]
    fn sample_at_mixes_clamped_and_interpolated_queries() {
        let traj = sample_trajectory();
        let result = traj.sample_at(&[-1.0, 0.5, 3.0]).unwrap();

        assert_eq!(result.n_points(), 3);
        assert_eq!(
            result.state_at_index(0).unwrap(),
            traj.state_at_index(0).unwrap()
        );
        assert_eq!(
            result.state_at_index(1).unwrap(),
            &[3.0, 4.0, 5.0, 6.0, 7.0, 8.0]
        );
        assert_eq!(
            result.state_at_index(2).unwrap(),
            traj.state_at_index(2).unwrap()
        );
    }

    #[test]
    fn sample_at_single_point_trajectory() {
        let traj = Trajectory::new_internal(
            vec![5.0],
            vec![1.0, 2.0],
            2,
            sample_frame(),
            sample_units(),
            trajectory_metadata_with_layout(StateLayout::Arbitrary),
            None,
        )
        .unwrap();
        let result = traj.sample_at(&[4.0, 5.0, 6.0]).unwrap();
        // All queries on a single-point trajectory return that point
        for i in 0..3 {
            let s = result.state_at_index(i).unwrap();
            assert_eq!(s, &[1.0, 2.0], "point {i} should match sole knot");
        }
    }

    // -----------------------------------------------------------------
    // Frame conversion tests
    // -----------------------------------------------------------------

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
        fn validate_body_fixed_frame(&self, _body_name: &str) -> LeibnizResult<String> {
            Ok(String::new())
        }
        fn pxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 3]; 3]> {
            Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
        }
        fn sxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 6]; 6]> {
            let mut m = [[0.0; 6]; 6];
            for i in 0..6 {
                m[i][i] = 1.0;
            }
            Ok(m)
        }
        fn spkezr(
            &self,
            target: &str,
            _et: f64,
            _frame: &str,
            _abcorr: &str,
            observer: &str,
        ) -> LeibnizResult<[f64; 6]> {
            // Absolute states relative to SSB. The tree walk queries bodies
            // relative to SSB, so we need observer-aware subtraction.
            let state_of = |body: &str| -> [f64; 6] {
                match body.to_uppercase().as_str() {
                    "SSB" => [0.0; 6],
                    "SUN" => [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                    _ => [100.0, 200.0, 300.0, 0.0, 0.0, 0.0],
                }
            };
            let t = state_of(target);
            let o = state_of(observer);
            Ok([
                t[0] - o[0],
                t[1] - o[1],
                t[2] - o[2],
                t[3] - o[3],
                t[4] - o[4],
                t[5] - o[5],
            ])
        }
    }

    fn mock_ctx() -> (MockSpice, crate::environment::bodies::BodyRegistry) {
        (MockSpice, crate::environment::bodies::BodyRegistry::new())
    }

    fn cr3bp_nondim_frame() -> Frame {
        Frame::cr3bp_synodic("earth", "moon")
    }

    fn earth_moon_scaling() -> Cr3bpScaling {
        Cr3bpScaling {
            l_star: 384_400.0,
            t_star: 375_190.26,
        }
    }

    fn trajectory_metadata_with_layout(state_layout: StateLayout) -> TrajectoryMetadata {
        TrajectoryMetadata {
            epoch_et: Some(0.0),
            state_layout,
            accepted_steps: 10,
            rejected_steps: 0,
        }
    }

    #[test]
    fn trajectory_metadata_methods_reflect_layout_contract() {
        let translational = trajectory_metadata_with_layout(StateLayout::Translational6);
        assert!(!translational.is_variational());
        assert!(translational.supports_frame_conversion());
        assert_eq!(translational.state_layout.expected_dim(), Some(6));

        let translational_mass = trajectory_metadata_with_layout(StateLayout::TranslationalMass7);
        assert!(!translational_mass.is_variational());
        assert!(translational_mass.supports_frame_conversion());
        assert_eq!(translational_mass.state_layout.expected_dim(), Some(7));

        let variational = trajectory_metadata_with_layout(StateLayout::Variational42);
        assert!(variational.is_variational());
        assert!(!variational.supports_frame_conversion());
        assert_eq!(variational.state_layout.expected_dim(), Some(42));

        let hamiltonian = trajectory_metadata_with_layout(StateLayout::Hamiltonian6);
        assert!(!hamiltonian.is_variational());
        assert!(!hamiltonian.supports_frame_conversion());
        assert_eq!(hamiltonian.state_layout.expected_dim(), Some(6));

        let arbitrary = trajectory_metadata_with_layout(StateLayout::Arbitrary);
        assert!(!arbitrary.is_variational());
        assert!(!arbitrary.supports_frame_conversion());
        assert_eq!(arbitrary.state_layout.expected_dim(), None);
    }

    #[test]
    fn dimensionalize_should_scale_positions_by_l_star() {
        let scaling = earth_moon_scaling();

        let state = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0];
        let traj = Trajectory::new(
            vec![0.0],
            state.to_vec(),
            6,
            cr3bp_nondim_frame(),
            UnitSystem::Nondimensional,
            TrajectoryMetadata {
                epoch_et: None,
                state_layout: StateLayout::Translational6,
                accepted_steps: 10,
                rejected_steps: 0,
            },
            None,
        )
        .unwrap();

        let result = traj.dimensionalize(&scaling).unwrap();

        let v_star = scaling.l_star / scaling.t_star;
        let s = result.state_at_index(0).unwrap();
        assert!((s[0] - scaling.l_star).abs() < 1e-6, "x position: {}", s[0]);
        assert!(s[1].abs() < 1e-6, "y position: {}", s[1]);
        assert!(s[3].abs() < 1e-6, "vx: {}", s[3]);
        assert!((s[4] - 2.0 * v_star).abs() < 1e-6, "vy: {}", s[4]);

        assert_eq!(result.units(), UnitSystem::DimensionalKm);
        assert!(result.frame().is_inertial());
    }

    #[test]
    fn dimensionalize_synodic_should_scale_without_rotating_axes() {
        let scaling = earth_moon_scaling();
        let state = [1.0, 0.5, -0.25, 0.1, 0.2, -0.3];
        let traj = Trajectory::new(
            vec![1.0],
            state.to_vec(),
            6,
            cr3bp_nondim_frame(),
            UnitSystem::Nondimensional,
            TrajectoryMetadata {
                epoch_et: None,
                state_layout: StateLayout::Translational6,
                accepted_steps: 10,
                rejected_steps: 0,
            },
            None,
        )
        .unwrap();

        let result = traj.dimensionalize_synodic(&scaling).unwrap();

        let v_star = scaling.l_star / scaling.t_star;
        let s = result.state_at_index(0).unwrap();
        assert!((s[0] - scaling.l_star).abs() < 1e-6, "x position: {}", s[0]);
        assert!(
            (s[1] - 0.5 * scaling.l_star).abs() < 1e-6,
            "y position: {}",
            s[1]
        );
        assert!(
            (s[2] + 0.25 * scaling.l_star).abs() < 1e-6,
            "z position: {}",
            s[2]
        );
        assert!((s[3] - 0.1 * v_star).abs() < 1e-12, "vx: {}", s[3]);
        assert!((s[4] - 0.2 * v_star).abs() < 1e-12, "vy: {}", s[4]);
        assert!((s[5] + 0.3 * v_star).abs() < 1e-12, "vz: {}", s[5]);
        assert!((result.times()[0] - scaling.t_star).abs() < 1e-6);
        assert_eq!(*result.frame(), cr3bp_nondim_frame());
        assert_eq!(result.units(), UnitSystem::DimensionalKm);
    }

    #[test]
    fn dimensionalize_should_fail_for_dimensional_trajectory() {
        let scaling = earth_moon_scaling();
        let traj = Trajectory::new(
            vec![0.0],
            vec![0.0; 6],
            6,
            sample_frame(),
            UnitSystem::DimensionalKm,
            sample_metadata(),
            None,
        )
        .unwrap();

        let result = traj.dimensionalize(&scaling);
        assert!(result.is_err());
        assert!(result.unwrap_err().to_string().contains("nondimensional"));
    }

    #[test]
    fn dimensionalize_translational_mass7_preserves_mass_component() {
        let scaling = earth_moon_scaling();
        let traj = Trajectory::new(
            vec![0.0],
            vec![1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 500.0],
            7,
            cr3bp_nondim_frame(),
            UnitSystem::Nondimensional,
            TrajectoryMetadata {
                epoch_et: None,
                state_layout: StateLayout::TranslationalMass7,
                accepted_steps: 10,
                rejected_steps: 0,
            },
            None,
        )
        .unwrap();

        let result = traj.dimensionalize(&scaling).unwrap();

        let v_star = scaling.l_star / scaling.t_star;
        let s = result.state_at_index(0).unwrap();
        assert_eq!(result.dim(), 7);
        assert_eq!(
            result.metadata().state_layout,
            StateLayout::TranslationalMass7
        );
        assert!((s[0] - scaling.l_star).abs() < 1e-6, "x position: {}", s[0]);
        assert!((s[4] - 2.0 * v_star).abs() < 1e-6, "vy: {}", s[4]);
        assert_eq!(s[6], 500.0);
    }

    #[test]
    fn to_target_frame_should_skip_when_not_needed() {
        let mock = MockSpice;
        let bodies = crate::environment::bodies::BodyRegistry::new();
        let ctx = crate::runtime::context::Context::new(&mock, &bodies);
        let target = sample_frame(); // same as trajectory frame
        let traj = Trajectory::new(
            vec![0.0],
            vec![1.0, 2.0, 3.0, 4.0, 5.0, 6.0],
            6,
            sample_frame(),
            UnitSystem::DimensionalKm,
            sample_metadata(),
            None,
        )
        .unwrap();

        let result = traj.to_target_frame(&target, None, &ctx, None).unwrap();
        assert_eq!(result.states_flat(), traj.states_flat());
        assert_eq!(*result.frame(), sample_frame());
    }

    #[test]
    fn to_target_frame_should_dimensionalize_synodic_when_target_is_same_cr3bp_frame() {
        let mock = MockSpice;
        let bodies = crate::environment::bodies::BodyRegistry::new();
        let ctx = crate::runtime::context::Context::new(&mock, &bodies);
        let scaling = earth_moon_scaling();
        let target = cr3bp_nondim_frame();
        let state = [1.0, 0.5, 0.0, 0.0, 0.25, 0.0];
        let traj = Trajectory::new(
            vec![1.0],
            state.to_vec(),
            6,
            target.clone(),
            UnitSystem::Nondimensional,
            TrajectoryMetadata {
                epoch_et: None,
                state_layout: StateLayout::Translational6,
                accepted_steps: 10,
                rejected_steps: 0,
            },
            None,
        )
        .unwrap();

        let result = traj
            .to_target_frame(&target, Some(&scaling), &ctx, None)
            .unwrap();

        let s = result.state_at_index(0).unwrap();
        assert!((s[0] - scaling.l_star).abs() < 1e-6, "x position: {}", s[0]);
        assert!(
            (s[1] - 0.5 * scaling.l_star).abs() < 1e-6,
            "y position: {}",
            s[1]
        );
        assert_eq!(*result.frame(), target);
        assert_eq!(result.units(), UnitSystem::DimensionalKm);
    }

    #[test]
    fn transform_frame_inertial_to_inertial_preserves_metadata() {
        let mock = MockSpice;
        let bodies = crate::environment::bodies::BodyRegistry::new();
        let ctx = crate::runtime::context::Context::new(&mock, &bodies);
        let traj = sample_trajectory()
            .with_derivatives(Some(vec![1.0; 18]))
            .unwrap();
        let target = Frame::new(
            FrameOrigin::CentralBody("earth".into()),
            FrameAxes::Inertial(InertialAxes::EclipJ2000),
        );

        let result = traj.transform_frame(&target, &ctx, None).unwrap();

        assert_eq!(*result.frame(), target);
        assert_eq!(result.times(), traj.times());
        assert_eq!(result.units(), traj.units());
        assert_eq!(result.metadata().epoch_et, traj.metadata().epoch_et);
        assert_eq!(result.metadata().state_layout, traj.metadata().state_layout);
        assert_eq!(
            result.metadata().accepted_steps,
            traj.metadata().accepted_steps
        );
        assert_eq!(
            result.metadata().rejected_steps,
            traj.metadata().rejected_steps
        );
        assert!(!result.has_derivatives());
    }

    #[test]
    fn transform_frame_translational_mass7_preserves_mass_component() {
        let mock = MockSpice;
        let bodies = crate::environment::bodies::BodyRegistry::new();
        let ctx = crate::runtime::context::Context::new(&mock, &bodies);
        let target = Frame::new(
            FrameOrigin::CentralBody("earth".into()),
            FrameAxes::Inertial(InertialAxes::EclipJ2000),
        );
        let traj = Trajectory::new(
            vec![0.0, 1.0],
            vec![
                7000.0, 10.0, 20.0, 1.0, 7.5, 0.5, 500.0, 7100.0, 11.0, 21.0, 1.5, 7.0, 0.25, 499.0,
            ],
            7,
            sample_frame(),
            sample_units(),
            trajectory_metadata_with_layout(StateLayout::TranslationalMass7),
            None,
        )
        .unwrap();

        let result = traj.transform_frame(&target, &ctx, None).unwrap();

        assert_eq!(result.dim(), 7);
        assert_eq!(
            result.metadata().state_layout,
            StateLayout::TranslationalMass7
        );
        assert_eq!(result.state_at_index(0).unwrap()[6], 500.0);
        assert_eq!(result.state_at_index(1).unwrap()[6], 499.0);
    }

    #[test]
    fn transform_frame_rejects_variational42_layout_with_layout_specific_error() {
        let mock = MockSpice;
        let bodies = crate::environment::bodies::BodyRegistry::new();
        let ctx = crate::runtime::context::Context::new(&mock, &bodies);
        let target = Frame::new(
            FrameOrigin::CentralBody("earth".into()),
            FrameAxes::Inertial(InertialAxes::EclipJ2000),
        );
        let traj = Trajectory::new(
            vec![0.0],
            (0..42).map(|value| value as f64).collect(),
            42,
            sample_frame(),
            sample_units(),
            trajectory_metadata_with_layout(StateLayout::Variational42),
            None,
        )
        .unwrap();

        let err = traj
            .transform_frame(&target, &ctx, None)
            .unwrap_err()
            .to_string();

        assert!(err.contains("Variational42"), "unexpected error: {err}");
        assert!(!err.contains("dim="), "unexpected error: {err}");
    }

    #[test]
    fn transform_frame_rejects_hamiltonian6_layout_with_layout_specific_error() {
        let mock = MockSpice;
        let bodies = crate::environment::bodies::BodyRegistry::new();
        let ctx = crate::runtime::context::Context::new(&mock, &bodies);
        let target = Frame::new(
            FrameOrigin::CentralBody("earth".into()),
            FrameAxes::Inertial(InertialAxes::EclipJ2000),
        );
        let traj = Trajectory::new(
            vec![0.0],
            vec![1.0, 2.0, 3.0, 4.0, 5.0, 6.0],
            6,
            sample_frame(),
            sample_units(),
            trajectory_metadata_with_layout(StateLayout::Hamiltonian6),
            None,
        )
        .unwrap();

        let err = traj
            .transform_frame(&target, &ctx, None)
            .unwrap_err()
            .to_string();

        assert!(err.contains("Hamiltonian6"), "unexpected error: {err}");
        assert!(!err.contains("dim="), "unexpected error: {err}");
    }

    #[test]
    fn transform_frame_rejects_arbitrary_layout_even_with_six_state_dimension() {
        let mock = MockSpice;
        let bodies = crate::environment::bodies::BodyRegistry::new();
        let ctx = crate::runtime::context::Context::new(&mock, &bodies);
        let target = Frame::new(
            FrameOrigin::CentralBody("earth".into()),
            FrameAxes::Inertial(InertialAxes::EclipJ2000),
        );
        let traj = Trajectory::new_internal(
            vec![0.0, 1.0],
            vec![
                7000.0, 0.0, 0.0, 0.0, 7.5, 0.0, 6990.0, 100.0, 0.0, -0.1, 7.49, 0.0,
            ],
            6,
            sample_frame(),
            sample_units(),
            trajectory_metadata_with_layout(StateLayout::Arbitrary),
            None,
        )
        .unwrap();

        let err = traj
            .transform_frame(&target, &ctx, None)
            .unwrap_err()
            .to_string();

        assert!(err.contains("Arbitrary"), "unexpected error: {err}");
    }

    #[test]
    fn sample_at_succeeds_for_variational42_layout() {
        let times = vec![0.0, 1.0];
        let state0: Vec<f64> = (0..42).map(|value| value as f64).collect();
        let state1: Vec<f64> = (0..42).map(|value| value as f64 + 42.0).collect();
        let mut states_flat = state0.clone();
        states_flat.extend_from_slice(&state1);

        let traj = Trajectory::new(
            times,
            states_flat,
            42,
            sample_frame(),
            sample_units(),
            trajectory_metadata_with_layout(StateLayout::Variational42),
            None,
        )
        .unwrap();

        let result = traj.sample_at(&[0.5]).unwrap();
        let midpoint = result.state_at_index(0).unwrap();

        assert_eq!(result.metadata().state_layout, StateLayout::Variational42);
        assert_eq!(midpoint.len(), 42);
        assert_eq!(midpoint[0], 21.0);
        assert_eq!(midpoint[41], 62.0);
    }

    #[test]
    fn to_target_frame_should_chain_dimensionalize_and_heliocentric() {
        let mock = MockSpice;
        // The barycenter translation needs positive mu for earth/moon from the
        // registry, so use the hardcoded default catalog (no file I/O).
        let bodies = crate::environment::bodies::BodyRegistry::default_solar_system();
        let ctx = crate::runtime::context::Context::new(&mock, &bodies);
        let scaling = earth_moon_scaling();

        let state = [1.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let traj = Trajectory::new(
            vec![0.0],
            state.to_vec(),
            6,
            cr3bp_nondim_frame(),
            UnitSystem::Nondimensional,
            TrajectoryMetadata {
                epoch_et: Some(0.0),
                state_layout: StateLayout::Translational6,
                accepted_steps: 10,
                rejected_steps: 0,
            },
            None,
        )
        .unwrap();

        let target = Frame::sun_eclipj2000();
        let result = traj
            .to_target_frame(&target, Some(&scaling), &ctx, None)
            .unwrap();

        // After dimensionalize: x = 1.0 * 384400 = 384400 km (at t=0, rotating-to-inertial is identity)
        // After heliocentric: mock spkezr returns [100, 200, 300, 0, 0, 0] for each body,
        //   barycenter average = [100, 200, 300, 0, 0, 0], so x = 384400 + 100 = 384500 km.
        // (Mock sxform is identity, so ECLIPJ2000 rotation is a no-op.)
        let s = result.state_at_index(0).unwrap();
        assert!(
            (s[0] - (scaling.l_star + 100.0)).abs() < 1e-4,
            "expected x ~ {}, got {}",
            scaling.l_star + 100.0,
            s[0]
        );
        assert_eq!(result.frame().origin, FrameOrigin::Sun);
        assert_eq!(result.units(), UnitSystem::DimensionalKm);
    }

    // -----------------------------------------------------------------
    // Local orbital frame transform tests
    // -----------------------------------------------------------------

    /// Build a circular orbit trajectory for local orbital frame tests.
    ///
    /// Returns a trajectory with `n` points over one full period in
    /// Earth-centered J2000.
    fn circular_orbit_trajectory(n: usize) -> Trajectory {
        let radius: f64 = 7000.0;
        let mu: f64 = 398_600.4418;
        let v_circ = (mu / radius).sqrt();
        let period = 2.0 * std::f64::consts::PI * (radius.powi(3) / mu).sqrt();

        let mut times = Vec::with_capacity(n);
        let mut states_flat = Vec::with_capacity(n * 6);
        for i in 0..n {
            let t = (i as f64) / ((n - 1) as f64) * period;
            let theta = v_circ * t / radius;
            times.push(t);
            states_flat.extend_from_slice(&[
                radius * theta.cos(),
                radius * theta.sin(),
                0.0,
                -v_circ * theta.sin(),
                v_circ * theta.cos(),
                0.0,
            ]);
        }

        Trajectory::new(
            times,
            states_flat,
            6,
            Frame::body_j2000("earth"),
            UnitSystem::DimensionalKm,
            TrajectoryMetadata {
                epoch_et: Some(0.0),
                state_layout: StateLayout::Translational6,
                accepted_steps: n,
                rejected_steps: 0,
            },
            None,
        )
        .unwrap()
    }

    #[test]
    fn transform_to_lvlh_circular_orbit_position() {
        // In LVLH, the spacecraft's own position should be [|r|, 0, 0]
        // (radial direction) for a body-centered trajectory.
        let (mock, bodies) = mock_ctx();
        let ctx = crate::runtime::context::Context::new(&mock, &bodies);
        let traj = circular_orbit_trajectory(100);
        let target = Frame::lvlh("earth");
        let result = traj.transform_frame(&target, &ctx, None).unwrap();

        let radius = 7000.0;
        for i in 0..result.n_points() {
            let s = result.state_at_index(i).unwrap();
            // Position magnitude should equal orbital radius
            let pos_mag = (s[0] * s[0] + s[1] * s[1] + s[2] * s[2]).sqrt();
            assert!(
                (pos_mag - radius).abs() < 1.0,
                "point {i}: pos magnitude {pos_mag} should be ~{radius}",
            );
            // In LVLH (RSW), radial component is along +R (first axis)
            assert!(
                (s[0] - radius).abs() < 1.0,
                "point {i}: R component {} should be ~{radius}",
                s[0],
            );
            // S and W components should be ~0
            assert!(
                s[1].abs() < 1.0,
                "point {i}: S component {} should be ~0",
                s[1],
            );
            assert!(
                s[2].abs() < 1e-10,
                "point {i}: W component {} should be ~0",
                s[2],
            );
        }

        assert!(result.frame().is_local_orbital());
    }

    #[test]
    fn transform_to_lvlh_circular_orbit_velocity() {
        // For a circular orbit in LVLH, the spacecraft co-rotates with the
        // frame. The LVLH velocity v' = R_dot * r + R * v represents the
        // time derivative of the position in the rotating frame:
        //   d/dt([|r|, 0, 0]) = [0, 0, 0] for a circular orbit.
        //
        // R * v alone gives [0, v_circ, 0], but R_dot * r adds the
        // counter-rotating contribution that cancels it exactly.
        let (mock, bodies) = mock_ctx();
        let ctx = crate::runtime::context::Context::new(&mock, &bodies);
        let traj = circular_orbit_trajectory(200);
        let target = Frame::lvlh("earth");
        let result = traj.transform_frame(&target, &ctx, None).unwrap();

        // Skip first/last points (finite-difference edge effects)
        for i in 2..result.n_points() - 2 {
            let s = result.state_at_index(i).unwrap();
            // All velocity components should be ~0 in the co-rotating frame
            let v_mag = (s[3] * s[3] + s[4] * s[4] + s[5] * s[5]).sqrt();
            assert!(
                v_mag < 0.1,
                "point {i}: LVLH velocity magnitude {v_mag} should be ~0 (co-rotating)",
            );
        }
    }

    #[test]
    fn transform_to_vnb_position_and_velocity() {
        // In VNB: V=velocity dir, N=orbit normal (h-direction), B=V×N (radially outward).
        // For a prograde circular orbit in the x-y plane:
        //   position in VNB ≈ [0, 0, |r|] (along +B = radially outward)
        //   velocity in VNB ≈ [0, 0, 0] (frame co-rotates)
        let (mock, bodies) = mock_ctx();
        let ctx = crate::runtime::context::Context::new(&mock, &bodies);
        let traj = circular_orbit_trajectory(100);
        let target = Frame::vnb("earth");
        let result = traj.transform_frame(&target, &ctx, None).unwrap();

        let radius: f64 = 7000.0;

        for i in 2..result.n_points() - 2 {
            let s = result.state_at_index(i).unwrap();
            // Position magnitude should still be radius
            let pos_mag = (s[0] * s[0] + s[1] * s[1] + s[2] * s[2]).sqrt();
            assert!(
                (pos_mag - radius).abs() < 1.0,
                "point {i}: pos magnitude {pos_mag} should be ~{radius}",
            );
            // B component should be +radius (radially outward)
            assert!(
                (s[2] - radius).abs() < 1.0,
                "point {i}: B component {} should be ~{radius}",
                s[2],
            );
            // Velocity should be ~0 (co-rotating frame)
            let v_mag = (s[3] * s[3] + s[4] * s[4] + s[5] * s[5]).sqrt();
            assert!(
                v_mag < 0.1,
                "point {i}: VNB velocity magnitude {v_mag} should be ~0",
            );
        }
    }

    #[test]
    fn transform_to_local_orbital_same_frame_is_identity() {
        let target = Frame::lvlh("earth");
        let traj = Trajectory::new(
            vec![0.0],
            vec![7000.0, 0.0, 0.0, 0.0, 7.5, 0.0],
            6,
            target.clone(),
            UnitSystem::DimensionalKm,
            TrajectoryMetadata {
                epoch_et: Some(0.0),
                state_layout: StateLayout::Translational6,
                accepted_steps: 1,
                rejected_steps: 0,
            },
            None,
        )
        .unwrap();

        // Same frame → should return clone
        let (mock, bodies) = mock_ctx();
        let ctx = crate::runtime::context::Context::new(&mock, &bodies);
        let result = traj.transform_frame(&target, &ctx, None).unwrap();
        assert_eq!(result.states_flat(), traj.states_flat());
    }

    #[test]
    fn transform_to_rtn_matches_lvlh() {
        // RTN and LVLH use the same fallible `LocalOrbitalBasis::rsw` basis.
        let (mock, bodies) = mock_ctx();
        let ctx = crate::runtime::context::Context::new(&mock, &bodies);
        let traj = circular_orbit_trajectory(50);
        let lvlh_result = traj
            .transform_frame(&Frame::lvlh("earth"), &ctx, None)
            .unwrap();
        let rtn_result = traj
            .transform_frame(&Frame::rtn("earth"), &ctx, None)
            .unwrap();

        for i in 0..traj.n_points() {
            let l = lvlh_result.state_at_index(i).unwrap();
            let r = rtn_result.state_at_index(i).unwrap();
            for j in 0..6 {
                assert!(
                    (l[j] - r[j]).abs() < 1e-12,
                    "point {i} component {j}: LVLH={} RTN={}",
                    l[j],
                    r[j],
                );
            }
        }
    }

    fn coplanar_circular_orbit_trajectory(
        n: usize,
        radius_km: f64,
        time_span_s: f64,
    ) -> Trajectory {
        let mu: f64 = 398_600.4418;
        let v_circ = (mu / radius_km).sqrt();

        let mut times = Vec::with_capacity(n);
        let mut states_flat = Vec::with_capacity(n * 6);
        for i in 0..n {
            let t = (i as f64) / ((n - 1) as f64) * time_span_s;
            let theta = v_circ * t / radius_km;
            times.push(t);
            states_flat.extend_from_slice(&[
                radius_km * theta.cos(),
                radius_km * theta.sin(),
                0.0,
                -v_circ * theta.sin(),
                v_circ * theta.cos(),
                0.0,
            ]);
        }

        Trajectory::new(
            times,
            states_flat,
            6,
            Frame::body_j2000("earth"),
            UnitSystem::DimensionalKm,
            TrajectoryMetadata {
                epoch_et: Some(0.0),
                state_layout: StateLayout::Translational6,
                accepted_steps: n,
                rejected_steps: 0,
            },
            None,
        )
        .unwrap()
    }

    #[test]
    fn transform_to_lvlh_with_reference_centers_on_reference() {
        // Two co-planar circular orbits, sc_2 starts 100 km radially above
        // sc_1. In sc_1's LVLH frame:
        //   - sc_1 itself sits at the origin (it IS the reference).
        //   - sc_2 sits at [+100, 0, 0] at t=0 (radial offset).
        //   - W component stays ~0 (coplanar), independent of orbital drift.
        // Different orbital periods cause along-track drift, so the S
        // component is only tested at t=0 where the geometry is exact.
        let (mock, bodies) = mock_ctx();
        let ctx = crate::runtime::context::Context::new(&mock, &bodies);
        let sc1 = coplanar_circular_orbit_trajectory(50, 7000.0, 200.0);
        let sc2 = coplanar_circular_orbit_trajectory(50, 7100.0, 200.0);
        let target = Frame::lvlh("earth");

        let sc1_in_sc1 = sc1.transform_frame(&target, &ctx, Some(&sc1)).unwrap();
        let sc2_in_sc1 = sc2.transform_frame(&target, &ctx, Some(&sc1)).unwrap();

        for i in 1..sc1.n_points() - 1 {
            let s = sc1_in_sc1.state_at_index(i).unwrap();
            let mag = (s[0] * s[0] + s[1] * s[1] + s[2] * s[2]).sqrt();
            assert!(
                mag < 1e-9,
                "sc1 in own LVLH should be ~origin, got |r|={mag}"
            );
        }

        let s0 = sc2_in_sc1.state_at_index(0).unwrap();
        assert!(
            (s0[0] - 100.0).abs() < 1e-6,
            "sc2 t=0 R should be +100 km, got {}",
            s0[0],
        );
        assert!(s0[1].abs() < 1e-6, "sc2 t=0 S should be 0, got {}", s0[1]);
        assert!(s0[2].abs() < 1e-9, "sc2 t=0 W should be 0, got {}", s0[2]);

        for i in 0..sc2.n_points() {
            let s = sc2_in_sc1.state_at_index(i).unwrap();
            assert!(
                s[2].abs() < 1e-9,
                "point {i}: sc2 W should stay 0 (coplanar), got {}",
                s[2],
            );
            // Sanity: sc_2 must never collapse to sc_1's origin (the bug).
            let mag = (s[0] * s[0] + s[1] * s[1] + s[2] * s[2]).sqrt();
            assert!(
                mag > 50.0,
                "point {i}: sc2 should stay separated from sc1, got |r|={mag}",
            );
        }
    }

    #[test]
    fn transform_to_lvlh_rejects_mismatched_reference_time_grid() {
        let (mock, bodies) = mock_ctx();
        let ctx = crate::runtime::context::Context::new(&mock, &bodies);
        let sc1 = coplanar_circular_orbit_trajectory(50, 7000.0, 1000.0);
        let sc2 = coplanar_circular_orbit_trajectory(40, 7100.0, 1000.0);
        let err = sc2
            .transform_frame(&Frame::lvlh("earth"), &ctx, Some(&sc1))
            .unwrap_err()
            .to_string();
        assert!(
            err.contains("time grid"),
            "expected time-grid validation error, got: {err}",
        );
    }

    #[test]
    fn transform_frame_rejects_reference_for_non_local_orbital_target() {
        let (mock, bodies) = mock_ctx();
        let ctx = crate::runtime::context::Context::new(&mock, &bodies);
        let sc1 = coplanar_circular_orbit_trajectory(50, 7000.0, 1000.0);
        let sc2 = coplanar_circular_orbit_trajectory(50, 7100.0, 1000.0);
        // Pick a different inertial axis convention so the target frame
        // doesn't match self.frame and the transform is actually attempted.
        let target = Frame::new(
            sc1.frame.origin.clone(),
            FrameAxes::Inertial(InertialAxes::EclipJ2000),
        );
        let err = sc2
            .transform_frame(&target, &ctx, Some(&sc1))
            .unwrap_err()
            .to_string();
        assert!(
            err.contains("local orbital"),
            "expected local-orbital-only error, got: {err}",
        );
    }
}
