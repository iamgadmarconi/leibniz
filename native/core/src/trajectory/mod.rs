//! Trajectory storage and frame metadata for propagation results.
//!
//! A [`Trajectory`] holds a time-ordered sequence of states produced by a
//! propagator, together with the [`TrajectoryFrame`] that describes the
//! coordinate system and origin those states are expressed in.

pub mod transform;

use std::fmt;

use crate::dynamics::context::{StateFrame, StateLayout, UnitSystem};
use crate::errors::{LeibnizError, LeibnizResult};
use crate::interpolation::{hermite_resample_matrix, resample_matrix};

/// What the trajectory positions are measured relative to.
#[derive(Clone, Debug, PartialEq)]
#[non_exhaustive]
pub enum FrameOrigin {
    CentralBody(String),
    SystemBarycenter { primary: String, secondary: String },
    Sun,
}

impl FrameOrigin {
    /// Returns the primary body name, if one exists.
    ///
    /// - `CentralBody("earth")` -> `Some("earth")`
    /// - `SystemBarycenter { primary: "earth", .. }` -> `Some("earth")`
    /// - `Sun` -> `None`
    pub fn body_name(&self) -> Option<&str> {
        match self {
            Self::CentralBody(name) => Some(name),
            Self::SystemBarycenter { primary, .. } => Some(primary),
            Self::Sun => None,
        }
    }
}

/// Frame context attached to every trajectory. Immutable value type.
#[derive(Clone, Debug, PartialEq)]
pub struct TrajectoryFrame {
    pub state_frame: StateFrame,
    pub units: UnitSystem,
    pub origin: FrameOrigin,
}

impl fmt::Display for TrajectoryFrame {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let frame_str = match self.state_frame {
            StateFrame::InertialCartesian => "inertial_cartesian",
            StateFrame::Cr3bpRotating => "cr3bp_rotating",
            StateFrame::Unknown => "unknown",
        };
        let units_str = match self.units {
            UnitSystem::DimensionalKm => "dimensional_km",
            UnitSystem::Nondimensional => "nondimensional",
            UnitSystem::Unknown => "unknown",
        };
        write!(f, "{frame_str}/{units_str}/")?;
        match &self.origin {
            FrameOrigin::CentralBody(name) => write!(f, "{name}"),
            FrameOrigin::SystemBarycenter { primary, secondary } => {
                write!(f, "{primary}-{secondary}")
            }
            FrameOrigin::Sun => write!(f, "sun"),
        }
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

/// Time-ordered sequence of states from a propagation, with frame metadata.
///
/// Stores data in the propagation-native frame. Use `TrajectoryTransform` to
/// convert to other frames on demand.
#[derive(Clone, Debug)]
pub struct Trajectory {
    times: Vec<f64>,
    states_flat: Vec<f64>,
    derivatives_flat: Option<Vec<f64>>,
    dim: usize,
    frame: TrajectoryFrame,
    metadata: TrajectoryMetadata,
}

impl Trajectory {
    /// Create a new `Trajectory`, validating that the flat state buffer has the
    /// expected length `times.len() * dim`.
    ///
    /// # Errors
    ///
    /// Returns [`LeibnizError`] if `states_flat.len() != times.len() * dim`,
    /// or if `derivatives_flat` is `Some` with a mismatched length.
    pub fn new(
        times: Vec<f64>,
        states_flat: Vec<f64>,
        dim: usize,
        frame: TrajectoryFrame,
        metadata: TrajectoryMetadata,
        derivatives_flat: Option<Vec<f64>>,
    ) -> LeibnizResult<Self> {
        let expected_len = times.len() * dim;
        if states_flat.len() != expected_len {
            return Err(LeibnizError::validation(format!(
                "states_flat length {} does not match times.len() ({}) * dim ({}) = {}",
                states_flat.len(),
                times.len(),
                dim,
                expected_len,
            )));
        }
        if let Some(ref d) = derivatives_flat {
            if d.len() != expected_len {
                return Err(LeibnizError::validation(format!(
                    "derivatives_flat length {} does not match times.len() ({}) * dim ({}) = {}",
                    d.len(),
                    times.len(),
                    dim,
                    expected_len,
                )));
            }
        }
        Ok(Self {
            times,
            states_flat,
            derivatives_flat,
            dim,
            frame,
            metadata,
        })
    }

    /// Propagation-relative time values.
    pub fn times(&self) -> &[f64] {
        &self.times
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

    /// Frame context the data is expressed in.
    pub fn frame(&self) -> &TrajectoryFrame {
        &self.frame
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

    /// Consume the trajectory and return its owned parts.
    pub fn into_parts(
        self,
    ) -> (
        Vec<f64>,
        Vec<f64>,
        usize,
        TrajectoryFrame,
        TrajectoryMetadata,
    ) {
        (
            self.times,
            self.states_flat,
            self.dim,
            self.frame,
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

    /// Return a new trajectory with a different frame tag but the same data.
    pub fn with_frame(self, frame: TrajectoryFrame) -> Self {
        Self {
            frame,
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
        let expected_len = self.times.len() * self.dim;
        if new_states_flat.len() != expected_len {
            return Err(LeibnizError::validation(format!(
                "new states_flat length {} does not match expected {} (n_points={} * dim={})",
                new_states_flat.len(),
                expected_len,
                self.times.len(),
                self.dim,
            )));
        }
        Ok(Self {
            states_flat: new_states_flat,
            derivatives_flat: None,
            times: self.times,
            dim: self.dim,
            frame: self.frame,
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
        if let Some(ref d) = derivatives_flat {
            let expected = self.times.len() * self.dim;
            if d.len() != expected {
                return Err(LeibnizError::validation(format!(
                    "derivatives_flat length {} does not match expected {} (n_points={} * dim={})",
                    d.len(),
                    expected,
                    self.times.len(),
                    self.dim,
                )));
            }
        }
        Ok(Self {
            derivatives_flat,
            times: self.times,
            states_flat: self.states_flat,
            dim: self.dim,
            frame: self.frame,
            metadata: self.metadata,
        })
    }

    /// Interpolate the trajectory at arbitrary target times.
    ///
    /// Uses Hermite interpolation when derivative data is available on this
    /// trajectory, otherwise falls back to linear interpolation.
    ///
    /// The returned trajectory does **not** carry derivatives.
    ///
    /// # Errors
    ///
    /// Returns [`LeibnizError`] if `target_times` is empty.
    pub fn sample_at(&self, target_times: &[f64]) -> LeibnizResult<Trajectory> {
        if target_times.is_empty() {
            return Err(LeibnizError::validation(
                "target_times must be non-empty",
            ));
        }

        let new_flat = if let Some(ref derivs) = self.derivatives_flat {
            hermite_resample_matrix(
                &self.times,
                &self.states_flat,
                derivs,
                self.dim,
                target_times,
            )
        } else {
            resample_matrix(
                &self.times,
                &self.states_flat,
                self.dim,
                target_times,
            )
        };

        Trajectory::new(
            target_times.to_vec(),
            new_flat,
            self.dim,
            self.frame.clone(),
            self.metadata.clone(),
            None,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_frame() -> TrajectoryFrame {
        TrajectoryFrame {
            state_frame: StateFrame::InertialCartesian,
            units: UnitSystem::DimensionalKm,
            origin: FrameOrigin::CentralBody("earth".into()),
        }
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
        Trajectory::new(times, states_flat, 6, sample_frame(), sample_metadata(), None).unwrap()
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
    fn new_should_reject_mismatched_state_dimensions() {
        let times = vec![0.0, 1.0];
        let states_flat = vec![1.0, 2.0, 3.0]; // 3 != 2 * 6 = 12
        let result =
            Trajectory::new(times, states_flat, 6, sample_frame(), sample_metadata(), None);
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
            sample_metadata(),
            Some(bad_derivs),
        );
        assert!(result.is_err());
        assert!(result
            .unwrap_err()
            .to_string()
            .contains("derivatives_flat"));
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
    fn n_points_should_match_times_length() {
        let traj = sample_trajectory();
        assert_eq!(traj.n_points(), traj.times().len());
    }

    #[test]
    fn with_frame_should_preserve_data() {
        let traj = sample_trajectory();
        let original_times: Vec<f64> = traj.times().to_vec();
        let original_states: Vec<f64> = traj.states_flat().to_vec();

        let new_frame = TrajectoryFrame {
            state_frame: StateFrame::Cr3bpRotating,
            units: UnitSystem::Nondimensional,
            origin: FrameOrigin::SystemBarycenter {
                primary: "earth".into(),
                secondary: "moon".into(),
            },
        };

        let traj = traj.with_frame(new_frame.clone());
        assert_eq!(traj.times(), original_times.as_slice());
        assert_eq!(traj.states_flat(), original_states.as_slice());
        assert_eq!(*traj.frame(), new_frame);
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
    fn display_should_format_frame_correctly() {
        let frame = TrajectoryFrame {
            state_frame: StateFrame::InertialCartesian,
            units: UnitSystem::DimensionalKm,
            origin: FrameOrigin::CentralBody("earth".into()),
        };
        assert_eq!(frame.to_string(), "inertial_cartesian/dimensional_km/earth");

        let frame = TrajectoryFrame {
            state_frame: StateFrame::Cr3bpRotating,
            units: UnitSystem::Nondimensional,
            origin: FrameOrigin::SystemBarycenter {
                primary: "earth".into(),
                secondary: "moon".into(),
            },
        };
        assert_eq!(
            frame.to_string(),
            "cr3bp_rotating/nondimensional/earth-moon"
        );

        let frame = TrajectoryFrame {
            state_frame: StateFrame::Unknown,
            units: UnitSystem::Unknown,
            origin: FrameOrigin::Sun,
        };
        assert_eq!(frame.to_string(), "unknown/unknown/sun");
    }

    #[test]
    fn body_name_should_return_correct_value() {
        assert_eq!(
            FrameOrigin::CentralBody("earth".into()).body_name(),
            Some("earth")
        );
        assert_eq!(
            FrameOrigin::SystemBarycenter {
                primary: "earth".into(),
                secondary: "moon".into()
            }
            .body_name(),
            Some("earth")
        );
        assert_eq!(FrameOrigin::Sun.body_name(), None);
    }

    #[test]
    fn into_parts_should_return_all_components() {
        let traj = sample_trajectory();
        let (times, states, dim, frame, metadata) = traj.into_parts();
        assert_eq!(times.len(), 3);
        assert_eq!(states.len(), 18);
        assert_eq!(dim, 6);
        assert_eq!(frame, sample_frame());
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
        let traj = Trajectory::new(
            times,
            states,
            2,
            sample_frame(),
            sample_metadata(),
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
    fn with_states_clears_derivatives() {
        let times = vec![0.0, 1.0];
        let states = vec![0.0; 4];
        let derivs = vec![1.0; 4];
        let traj = Trajectory::new(
            times,
            states,
            2,
            sample_frame(),
            sample_metadata(),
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
        let traj = Trajectory::new(
            times,
            states,
            1,
            sample_frame(),
            sample_metadata(),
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
    fn sample_at_at_knot_points_reproduces_original() {
        let times = vec![0.0, 1.0, 2.0];
        let states = vec![10.0, 20.0, 30.0];
        let derivs = vec![1.0, 2.0, 3.0];
        let traj = Trajectory::new(
            times.clone(),
            states.clone(),
            1,
            sample_frame(),
            sample_metadata(),
            Some(derivs),
        )
        .unwrap();

        let result = traj.sample_at(&times).unwrap();
        for (i, (&orig, &interp)) in states
            .iter()
            .zip(result.states_flat().iter())
            .enumerate()
        {
            assert!(
                (orig - interp).abs() < 1e-14,
                "knot {i}: expected {orig}, got {interp}"
            );
        }
    }
}
