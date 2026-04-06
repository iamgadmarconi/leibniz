//! Facade for trajectory frame conversions.
//!
//! [`TrajectoryTransform`] replaces Python-side postprocessing by chaining
//! CR3BP dimensionalisation, SPICE frame rotation, and heliocentric origin
//! shifts entirely in Rust.

use crate::{
    coordinates::cr3bp::dimensionalize_trajectory,
    dynamics::context::{Cr3bpScaling, StateFrame, UnitSystem},
    errors::{LeibnizError, LeibnizResult},
    spice::SpiceBackend,
    trajectory::{FrameOrigin, Trajectory, TrajectoryFrame, TrajectoryMetadata},
};

/// Declarative spec for desired output frame.
pub struct OutputFrameSpec {
    /// Target SPICE frame name (`None` = keep current).
    pub spice_frame: Option<String>,
    /// Shift origin to Sun.
    pub heliocentric: bool,
    /// CR3BP scaling factors for dimensionalisation.
    pub scaling: Option<Cr3bpScaling>,
}

/// Facade for trajectory frame conversions.
pub struct TrajectoryTransform<'s> {
    spice: &'s dyn SpiceBackend,
}

impl<'s> TrajectoryTransform<'s> {
    /// Create a new transform service backed by the given SPICE implementation.
    pub fn new(spice: &'s dyn SpiceBackend) -> Self {
        Self { spice }
    }

    /// Convert a nondimensional CR3BP rotating-frame trajectory to dimensional
    /// barycentric inertial coordinates (km, km/s, seconds).
    ///
    /// Delegates to [`dimensionalize_trajectory`] for the actual math, then
    /// wraps the output in a new [`Trajectory`] with updated frame metadata.
    ///
    /// # Errors
    ///
    /// Returns an error if the trajectory is not nondimensional or not in the
    /// CR3BP rotating frame.
    pub fn dimensionalize(
        &self,
        traj: &Trajectory,
        scaling: &Cr3bpScaling,
    ) -> LeibnizResult<Trajectory> {
        if traj.frame().units != UnitSystem::Nondimensional {
            return Err(LeibnizError::validation(
                "dimensionalize requires a nondimensional trajectory",
            ));
        }
        if traj.frame().state_frame != StateFrame::Cr3bpRotating {
            return Err(LeibnizError::validation(
                "dimensionalize requires a CR3BP rotating-frame trajectory",
            ));
        }

        let states_6 = flat_to_states6(traj.states_flat(), traj.dim())?;
        let velocity_km_s = scaling.l_star / scaling.t_star;

        let (dim_states, dim_times) = dimensionalize_trajectory(
            &states_6,
            traj.times(),
            scaling.l_star,
            velocity_km_s,
            scaling.t_star,
        );

        let new_flat = states6_to_flat(&dim_states);
        let new_frame = TrajectoryFrame {
            state_frame: StateFrame::InertialCartesian,
            units: UnitSystem::DimensionalKm,
            origin: traj.frame().origin.clone(),
        };
        let new_metadata = TrajectoryMetadata {
            epoch_et: traj.metadata().epoch_et,
            state_layout: traj.metadata().state_layout,
            accepted_steps: traj.metadata().accepted_steps,
            rejected_steps: traj.metadata().rejected_steps,
        };

        Trajectory::new(dim_times, new_flat, 6, new_frame, new_metadata, None)
    }

    /// Rotate all states from their current SPICE frame to `target_spice_frame`
    /// using the 6x6 state transformation matrix.
    ///
    /// For time-independent rotations (e.g. J2000 to ECLIPJ2000) the matrix is
    /// computed once and reused for every state.
    ///
    /// # Errors
    ///
    /// Returns an error if the trajectory has no epoch (needed to compute
    /// absolute ephemeris times) or if `sxform` fails.
    pub fn rotate_frame(
        &self,
        traj: &Trajectory,
        from_spice_frame: &str,
        target_spice_frame: &str,
    ) -> LeibnizResult<Trajectory> {
        let epoch_et = traj.metadata().epoch_et.ok_or_else(|| {
            LeibnizError::validation(
                "rotate_frame requires epoch_et in trajectory metadata",
            )
        })?;

        let states_6 = flat_to_states6(traj.states_flat(), traj.dim())?;
        let times = traj.times();

        // Check if the rotation is time-independent by comparing matrices at
        // two different times.  If they match, compute once and reuse.
        let m0 = self
            .spice
            .sxform(from_spice_frame, target_spice_frame, epoch_et)?;

        let time_independent = if times.len() >= 2 {
            let et_last = epoch_et + times[times.len() - 1];
            let m1 = self
                .spice
                .sxform(from_spice_frame, target_spice_frame, et_last)?;
            matrices_equal(&m0, &m1, 1e-14)
        } else {
            true
        };

        let rotated = if time_independent {
            states_6
                .iter()
                .map(|s| apply_sxform(&m0, s))
                .collect::<Vec<_>>()
        } else {
            states_6
                .iter()
                .zip(times.iter())
                .map(|(s, &t)| {
                    let et = epoch_et + t;
                    let m = self
                        .spice
                        .sxform(from_spice_frame, target_spice_frame, et)?;
                    Ok(apply_sxform(&m, s))
                })
                .collect::<LeibnizResult<Vec<_>>>()?
        };

        let new_flat = states6_to_flat(&rotated);
        let new_frame = TrajectoryFrame {
            state_frame: traj.frame().state_frame,
            units: traj.frame().units,
            origin: traj.frame().origin.clone(),
        };
        let new_metadata = TrajectoryMetadata {
            epoch_et: traj.metadata().epoch_et,
            state_layout: traj.metadata().state_layout,
            accepted_steps: traj.metadata().accepted_steps,
            rejected_steps: traj.metadata().rejected_steps,
        };

        Trajectory::new(traj.times().to_vec(), new_flat, 6, new_frame, new_metadata, None)
    }

    /// Shift trajectory origin to the Sun by adding the central body's SPICE
    /// state at each epoch.
    ///
    /// For [`FrameOrigin::CentralBody`], the body's heliocentric state is
    /// queried and added to every trajectory point. For
    /// [`FrameOrigin::SystemBarycenter`], both primary and secondary body
    /// positions are queried and the barycenter is estimated as the primary
    /// body's position (a refined `(1-mu)*primary + mu*secondary` approach can
    /// be added later).
    ///
    /// # Errors
    ///
    /// Returns an error if the origin is already `Sun`, epoch is missing, or
    /// the trajectory is nondimensional.
    pub fn to_heliocentric(&self, traj: &Trajectory, spice_frame: &str) -> LeibnizResult<Trajectory> {
        if traj.frame().origin == FrameOrigin::Sun {
            return Err(LeibnizError::validation(
                "trajectory is already heliocentric",
            ));
        }
        if traj.frame().units == UnitSystem::Nondimensional {
            return Err(LeibnizError::validation(
                "to_heliocentric requires dimensional trajectory; dimensionalize first",
            ));
        }
        let epoch_et = traj.metadata().epoch_et.ok_or_else(|| {
            LeibnizError::validation(
                "to_heliocentric requires epoch_et in trajectory metadata",
            )
        })?;

        let states_6 = flat_to_states6(traj.states_flat(), traj.dim())?;
        let times = traj.times();

        let shifted = match &traj.frame().origin {
            FrameOrigin::CentralBody(body) => {
                self.offset_by_body(&states_6, times, epoch_et, body, spice_frame)?
            }
            FrameOrigin::SystemBarycenter { primary, secondary } => {
                // Query both bodies and use the primary as a simplified
                // barycenter estimate. A proper (1-mu)*p + mu*s weighting can
                // be added when mu is available in the metadata.
                self.offset_by_barycenter(
                    &states_6,
                    times,
                    epoch_et,
                    primary,
                    secondary,
                    spice_frame,
                )?
            }
            FrameOrigin::Sun => {
                // Already guarded above, but satisfy the match.
                return Err(LeibnizError::validation(
                    "trajectory is already heliocentric",
                ));
            }
        };

        let new_flat = states6_to_flat(&shifted);
        let new_frame = TrajectoryFrame {
            state_frame: traj.frame().state_frame,
            units: traj.frame().units,
            origin: FrameOrigin::Sun,
        };
        let new_metadata = TrajectoryMetadata {
            epoch_et: traj.metadata().epoch_et,
            state_layout: traj.metadata().state_layout,
            accepted_steps: traj.metadata().accepted_steps,
            rejected_steps: traj.metadata().rejected_steps,
        };

        Trajectory::new(traj.times().to_vec(), new_flat, 6, new_frame, new_metadata, None)
    }

    /// Apply a complete frame conversion pipeline driven by [`OutputFrameSpec`].
    ///
    /// Steps (in order, each skipped when not applicable):
    /// 1. Dimensionalise nondimensional CR3BP trajectories.
    /// 2. Rotate to the target SPICE frame.
    /// 3. Shift origin to the Sun.
    pub fn to_output_frame(
        &self,
        traj: &Trajectory,
        spec: &OutputFrameSpec,
    ) -> LeibnizResult<Trajectory> {
        // 1. Dimensionalise if nondimensional.
        let traj = if traj.frame().units == UnitSystem::Nondimensional {
            let scaling = spec.scaling.as_ref().ok_or_else(|| {
                LeibnizError::validation(
                    "OutputFrameSpec.scaling is required for nondimensional trajectories",
                )
            })?;
            self.dimensionalize(traj, scaling)?
        } else {
            traj.clone()
        };

        // 2. Rotate frame if requested.
        let traj = if let Some(ref target_frame) = spec.spice_frame {
            // Default source frame: J2000 (standard inertial frame after
            // dimensionalisation).
            self.rotate_frame(&traj, "J2000", target_frame)?
        } else {
            traj
        };

        // 3. Shift to heliocentric if requested.
        let traj = if spec.heliocentric {
            let spice_frame = spec
                .spice_frame
                .as_deref()
                .unwrap_or("J2000");
            self.to_heliocentric(&traj, spice_frame)?
        } else {
            traj
        };

        Ok(traj)
    }

    // ------------------------------------------------------------------
    // Private helpers
    // ------------------------------------------------------------------

    /// Add a single body's heliocentric SPICE state to each trajectory point.
    fn offset_by_body(
        &self,
        states: &[[f64; 6]],
        times: &[f64],
        epoch_et: f64,
        body: &str,
        spice_frame: &str,
    ) -> LeibnizResult<Vec<[f64; 6]>> {
        let mut out = Vec::with_capacity(states.len());
        for (s, &t) in states.iter().zip(times.iter()) {
            let et = epoch_et + t;
            let body_state =
                self.spice
                    .spkezr(body, et, spice_frame, "NONE", "SUN")?;
            out.push(add_states(s, &body_state));
        }
        Ok(out)
    }

    /// Simplified barycenter offset: query both primary and secondary bodies,
    /// average their positions (equal weighting), and add to each state.
    fn offset_by_barycenter(
        &self,
        states: &[[f64; 6]],
        times: &[f64],
        epoch_et: f64,
        primary: &str,
        secondary: &str,
        spice_frame: &str,
    ) -> LeibnizResult<Vec<[f64; 6]>> {
        let mut out = Vec::with_capacity(states.len());
        for (s, &t) in states.iter().zip(times.iter()) {
            let et = epoch_et + t;
            let p_state =
                self.spice
                    .spkezr(primary, et, spice_frame, "NONE", "SUN")?;
            let s_state =
                self.spice
                    .spkezr(secondary, et, spice_frame, "NONE", "SUN")?;
            // Simple average: (primary + secondary) / 2.
            let bary = [
                (p_state[0] + s_state[0]) * 0.5,
                (p_state[1] + s_state[1]) * 0.5,
                (p_state[2] + s_state[2]) * 0.5,
                (p_state[3] + s_state[3]) * 0.5,
                (p_state[4] + s_state[4]) * 0.5,
                (p_state[5] + s_state[5]) * 0.5,
            ];
            out.push(add_states(s, &bary));
        }
        Ok(out)
    }
}

// ---------------------------------------------------------------------------
// Free helper functions
// ---------------------------------------------------------------------------

/// Interpret a flat state buffer as a slice of 6-element state vectors.
///
/// Returns an error if the state dimension is not 6.
fn flat_to_states6(flat: &[f64], dim: usize) -> LeibnizResult<Vec<[f64; 6]>> {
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

/// Flatten a slice of 6-element states into a contiguous `Vec<f64>`.
fn states6_to_flat(states: &[[f64; 6]]) -> Vec<f64> {
    let mut out = Vec::with_capacity(states.len() * 6);
    for s in states {
        out.extend_from_slice(s);
    }
    out
}

/// Apply a 6x6 state transformation matrix to a single 6-element state.
fn apply_sxform(m: &[[f64; 6]; 6], s: &[f64; 6]) -> [f64; 6] {
    let mut r = [0.0_f64; 6];
    for i in 0..6 {
        for j in 0..6 {
            r[i] += m[i][j] * s[j];
        }
    }
    r
}

/// Element-wise addition of two 6-element state vectors.
fn add_states(a: &[f64; 6], b: &[f64; 6]) -> [f64; 6] {
    [
        a[0] + b[0],
        a[1] + b[1],
        a[2] + b[2],
        a[3] + b[3],
        a[4] + b[4],
        a[5] + b[5],
    ]
}

/// Check whether two 6x6 matrices are equal within a tolerance.
fn matrices_equal(a: &[[f64; 6]; 6], b: &[[f64; 6]; 6], tol: f64) -> bool {
    for i in 0..6 {
        for j in 0..6 {
            if (a[i][j] - b[i][j]).abs() > tol {
                return false;
            }
        }
    }
    true
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dynamics::context::StateLayout;

    // A simple mock SPICE backend for unit tests.
    struct MockSpice;

    impl SpiceBackend for MockSpice {
        fn load_kernels(&self) -> LeibnizResult<()> {
            Ok(())
        }

        fn validate_body_fixed_frame(&self, _body_name: &str) -> LeibnizResult<String> {
            Ok(String::new())
        }

        fn pxform(
            &self,
            _from: &str,
            _to: &str,
            _et: f64,
        ) -> LeibnizResult<[[f64; 3]; 3]> {
            Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
        }

        fn sxform(
            &self,
            _from: &str,
            _to: &str,
            _et: f64,
        ) -> LeibnizResult<[[f64; 6]; 6]> {
            let mut m = [[0.0; 6]; 6];
            for i in 0..6 {
                m[i][i] = 1.0;
            }
            Ok(m)
        }

        fn spkezr(
            &self,
            _target: &str,
            _et: f64,
            _frame: &str,
            _abcorr: &str,
            _observer: &str,
        ) -> LeibnizResult<[f64; 6]> {
            Ok([100.0, 200.0, 300.0, 0.0, 0.0, 0.0])
        }
    }

    fn cr3bp_nondim_frame() -> TrajectoryFrame {
        TrajectoryFrame {
            state_frame: StateFrame::Cr3bpRotating,
            units: UnitSystem::Nondimensional,
            origin: FrameOrigin::SystemBarycenter {
                primary: "earth".into(),
                secondary: "moon".into(),
            },
        }
    }

    fn dimensional_inertial_frame() -> TrajectoryFrame {
        TrajectoryFrame {
            state_frame: StateFrame::InertialCartesian,
            units: UnitSystem::DimensionalKm,
            origin: FrameOrigin::CentralBody("earth".into()),
        }
    }

    fn sample_metadata(epoch_et: Option<f64>) -> TrajectoryMetadata {
        TrajectoryMetadata {
            epoch_et,
            state_layout: StateLayout::Translational6,
            accepted_steps: 10,
            rejected_steps: 0,
        }
    }

    fn earth_moon_scaling() -> Cr3bpScaling {
        // Approximate Earth-Moon system
        Cr3bpScaling {
            l_star: 384_400.0,  // km
            t_star: 375_190.26, // seconds (~ 1/n)
        }
    }

    #[test]
    fn dimensionalize_should_scale_positions_by_l_star() {
        let mock = MockSpice;
        let transform = TrajectoryTransform::new(&mock);
        let scaling = earth_moon_scaling();

        // A single point at t=0 in the rotating frame.
        // At t=0 rotating_to_inertial is identity (cos0=1, sin0=0), so the
        // output positions should simply be state * l_star and velocities
        // state * (l_star / t_star).
        let state = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0];
        let times = vec![0.0];
        let flat: Vec<f64> = state.to_vec();
        let traj = Trajectory::new(
            times,
            flat,
            6,
            cr3bp_nondim_frame(),
            sample_metadata(None),
            None,
        )
        .unwrap();

        let result = transform.dimensionalize(&traj, &scaling).unwrap();

        // At t=0 the rotating-to-inertial rotation is identity, so:
        //   positions: [1,0,0] * l_star = [384400, 0, 0]
        //   velocities: rotating_to_inertial adds Omega x r = [-y, x, 0] = [0, 1, 0]
        //     then v_inertial = [0+0, 1+1, 0] = [0, 2, 0] * v_star
        let v_star = scaling.l_star / scaling.t_star;
        let s = result.state_at_index(0).unwrap();
        assert!((s[0] - scaling.l_star).abs() < 1e-6, "x position: {}", s[0]);
        assert!(s[1].abs() < 1e-6, "y position: {}", s[1]);
        assert!(s[2].abs() < 1e-6, "z position: {}", s[2]);
        assert!(s[3].abs() < 1e-6, "vx: {}", s[3]);
        assert!((s[4] - 2.0 * v_star).abs() < 1e-6, "vy: {}", s[4]);
        assert!(s[5].abs() < 1e-6, "vz: {}", s[5]);

        // Frame metadata should be updated.
        assert_eq!(result.frame().units, UnitSystem::DimensionalKm);
        assert_eq!(result.frame().state_frame, StateFrame::InertialCartesian);

        // Time should be scaled.
        assert!(
            (result.times()[0]).abs() < 1e-6,
            "time at t=0 should remain 0"
        );
    }

    #[test]
    fn dimensionalize_should_fail_for_dimensional_trajectory() {
        let mock = MockSpice;
        let transform = TrajectoryTransform::new(&mock);
        let scaling = earth_moon_scaling();

        let flat = vec![0.0; 6];
        let traj = Trajectory::new(
            vec![0.0],
            flat,
            6,
            dimensional_inertial_frame(),
            sample_metadata(None),
            None,
        )
        .unwrap();

        let result = transform.dimensionalize(&traj, &scaling);
        assert!(result.is_err());
        let msg = result.unwrap_err().to_string();
        assert!(
            msg.contains("nondimensional"),
            "error should mention nondimensional, got: {msg}"
        );
    }

    #[test]
    fn to_output_frame_should_skip_steps_when_not_needed() {
        let mock = MockSpice;
        let transform = TrajectoryTransform::new(&mock);

        // Dimensional inertial trajectory with heliocentric=false and no
        // frame rotation requested => should be returned as-is.
        let flat = vec![1.0, 2.0, 3.0, 4.0, 5.0, 6.0];
        let traj = Trajectory::new(
            vec![0.0],
            flat.clone(),
            6,
            dimensional_inertial_frame(),
            sample_metadata(Some(0.0)),
            None,
        )
        .unwrap();

        let spec = OutputFrameSpec {
            spice_frame: None,
            heliocentric: false,
            scaling: None,
        };

        let result = transform.to_output_frame(&traj, &spec).unwrap();
        assert_eq!(result.states_flat(), flat.as_slice());
        assert_eq!(*result.frame(), dimensional_inertial_frame());
    }

    #[test]
    fn to_output_frame_should_chain_dimensionalize_and_heliocentric() {
        let mock = MockSpice;
        let transform = TrajectoryTransform::new(&mock);
        let scaling = earth_moon_scaling();

        // Start with a nondimensional CR3BP trajectory.
        let state = [1.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let flat: Vec<f64> = state.to_vec();
        let traj = Trajectory::new(
            vec![0.0],
            flat,
            6,
            cr3bp_nondim_frame(),
            sample_metadata(Some(0.0)),
            None,
        )
        .unwrap();

        let spec = OutputFrameSpec {
            spice_frame: None,
            heliocentric: true,
            scaling: Some(scaling),
        };

        let result = transform.to_output_frame(&traj, &spec).unwrap();

        // After dimensionalize: position x = 1.0 * 384400 = 384400 km.
        // After heliocentric: mock returns [100, 200, 300, 0, 0, 0] for
        //   each body, barycenter average = [100, 200, 300, 0, 0, 0],
        //   so x = 384400 + 100 = 384500 km.
        let s = result.state_at_index(0).unwrap();
        assert!(
            (s[0] - (scaling.l_star + 100.0)).abs() < 1e-4,
            "expected x ~ {}, got {}",
            scaling.l_star + 100.0,
            s[0]
        );
        assert_eq!(result.frame().origin, FrameOrigin::Sun);
        assert_eq!(result.frame().units, UnitSystem::DimensionalKm);
    }
}
