//! Frame basis vectors (XYZ axes) and satellite LVLH frame.
//!
//! All math is computed in Rust. Returns unit vectors expressed in the
//! ecliptic J2000 (ECLIPJ2000) inertial frame.

use std::collections::HashMap;

use crate::errors::{LeibnizError, LeibnizResult};
use crate::frames::{FrameContext, FrameParamValue, FrameSpec, resolve_body_positions};
use crate::math::{cross3, norm3, scale3};
use crate::spice::SpiceBackend;

// ---------------------------------------------------------------------------
// Types
// ---------------------------------------------------------------------------

/// 3×3 matrix of unit vectors: rows are x, y, z axes in inertial frame.
pub type Basis3 = [[f64; 3]; 3];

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
/// expressed in ECLIPJ2000 inertial coordinates.
pub fn frame_xyz_basis(
    spice: Option<&dyn SpiceBackend>,
    frame_type: &str,
    reference_body: &str,
    frame_params: &HashMap<String, FrameParamValue>,
    ctx: &FrameContext<'_>,
) -> LeibnizResult<FrameVectorsResult> {
    let spec = FrameSpec::parse(frame_type, reference_body, frame_params.clone())?;
    let n_points = ctx
        .body_ephemeris
        .bodies()
        .first()
        .map(|b| b.positions.len())
        .unwrap_or(0);

    if n_points == 0 {
        return Ok(FrameVectorsResult {
            frame_type: frame_type.to_string(),
            basis: vec![],
        });
    }

    let sample_times = ctx.sample_times_et.map_or_else(
        || (0..n_points).map(|i| i as f64).collect::<Vec<_>>(),
        |t| t.to_vec(),
    );
    if sample_times.len() != n_points {
        return Err(LeibnizError::ValueError(format!(
            "sample_times_et length {} does not match ephemeris length {}",
            sample_times.len(),
            n_points
        )));
    }

    let basis = match &spec {
        FrameSpec::SunInertial => sun_inertial_basis(n_points),
        FrameSpec::BodyInertial { .. } => body_inertial_basis(n_points),
        FrameSpec::BodyOrbitalRotating { .. } => {
            let ref_positions = resolve_body_positions(ctx.body_ephemeris, reference_body)
                .ok_or_else(|| {
                    LeibnizError::ValueError(format!(
                        "reference body '{}' not in ephemeris",
                        reference_body
                    ))
                })?;
            body_orbital_rotating_basis(ref_positions)
        }
        FrameSpec::BodyFixedRotating { .. } => {
            let spice = spice.ok_or_else(|| {
                LeibnizError::Runtime("body_fixed_rotating requires SPICE backend".into())
            })?;
            spice.load_kernels()?;
            let fixed_frame = spice.validate_body_fixed_frame(reference_body)?;
            let ref_positions = resolve_body_positions(ctx.body_ephemeris, reference_body)
                .ok_or_else(|| {
                    LeibnizError::ValueError(format!(
                        "reference body '{}' not in ephemeris",
                        reference_body
                    ))
                })?;
            body_fixed_rotating_basis(spice, &fixed_frame, ref_positions, &sample_times)?
        }
        FrameSpec::Cr3bpRotating { .. } => {
            let (primary, secondary) = spec.cr3bp_bodies().ok_or_else(|| {
                LeibnizError::ValueError(
                    "cr3bp_rotating requires primary_body and secondary_body".into(),
                )
            })?;
            let primary_pos = resolve_body_positions(ctx.body_ephemeris, primary)
                .ok_or_else(|| LeibnizError::ValueError("missing primary body ephemeris".into()))?;
            let secondary_pos =
                resolve_body_positions(ctx.body_ephemeris, secondary).ok_or_else(|| {
                    LeibnizError::ValueError("missing secondary body ephemeris".into())
                })?;
            if primary_pos.len() != n_points || secondary_pos.len() != n_points {
                return Err(LeibnizError::ValueError(
                    "primary/secondary ephemeris length mismatch".into(),
                ));
            }
            cr3bp_rotating_basis(primary_pos, secondary_pos)
        }
        FrameSpec::Lvlh { .. } => {
            let ref_positions = resolve_body_positions(ctx.body_ephemeris, reference_body)
                .ok_or_else(|| {
                    LeibnizError::ValueError(format!(
                        "reference body '{}' not in ephemeris",
                        reference_body
                    ))
                })?;
            let ref_vel = crate::frames::finite_difference_velocity(ref_positions, &sample_times);
            if let Some(states) = ctx.trajectory_states {
                let traj_times = ctx
                    .trajectory_times_et
                    .map_or_else(|| sample_times.clone(), |t| t.to_vec());
                let brackets =
                    crate::interpolation::precompute_brackets(&traj_times, &sample_times);
                let n_traj = states.len();
                let mut basis = Vec::with_capacity(n_points);
                for (i, &(lo, f)) in brackets.iter().enumerate() {
                    let hi = (lo + 1).min(n_traj.saturating_sub(1));
                    let pos_lo = [states[lo][0], states[lo][1], states[lo][2]];
                    let pos_hi = [states[hi][0], states[hi][1], states[hi][2]];
                    let traj_pos = crate::interpolation::lerp_vec3(&pos_lo, &pos_hi, f);
                    let has_vel = states[lo].len() >= 6 && states[hi].len() >= 6;
                    let traj_vel = if has_vel {
                        let vel_lo = [states[lo][3], states[lo][4], states[lo][5]];
                        let vel_hi = [states[hi][3], states[hi][4], states[hi][5]];
                        crate::interpolation::lerp_vec3(&vel_lo, &vel_hi, f)
                    } else {
                        [0.0, 0.0, 0.0]
                    };
                    let rel_pos = crate::math::sub3(traj_pos, ref_positions[i]);
                    let rel_vel = crate::math::sub3(traj_vel, ref_vel[i]);
                    let r_mag = crate::math::norm3(rel_pos);
                    if r_mag < 1e-15 {
                        basis.push([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]);
                        continue;
                    }
                    let r_hat = crate::math::scale3(rel_pos, 1.0 / r_mag);
                    let h = crate::math::cross3(rel_pos, rel_vel);
                    let h_mag = crate::math::norm3(h);
                    if h_mag < 1e-15 {
                        basis.push([r_hat, [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]);
                        continue;
                    }
                    let w_hat = crate::math::scale3(h, 1.0 / h_mag);
                    let s_hat = crate::math::cross3(w_hat, r_hat);
                    basis.push([r_hat, s_hat, w_hat]);
                }
                basis
            } else {
                vec![[[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]; n_points]
            }
        }
    };

    Ok(FrameVectorsResult {
        frame_type: frame_type.to_string(),
        basis,
    })
}

fn sun_inertial_basis(n_points: usize) -> Vec<Basis3> {
    let identity: Basis3 = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    vec![identity; n_points]
}

fn body_inertial_basis(n_points: usize) -> Vec<Basis3> {
    sun_inertial_basis(n_points)
}

fn body_orbital_rotating_basis(ref_positions: &[[f64; 3]]) -> Vec<Basis3> {
    ref_positions
        .iter()
        .map(|ref_pos| {
            let theta = ref_pos[1].atan2(ref_pos[0]);
            let (s, c) = theta.sin_cos();
            [[c, s, 0.0], [-s, c, 0.0], [0.0, 0.0, 1.0]]
        })
        .collect()
}

fn body_fixed_rotating_basis(
    spice: &dyn SpiceBackend,
    fixed_frame: &str,
    _ref_positions: &[[f64; 3]],
    sample_times: &[f64],
) -> LeibnizResult<Vec<Basis3>> {
    sample_times
        .iter()
        .map(|&et| {
            let m = spice.pxform("ECLIPJ2000", fixed_frame, et)?;
            Ok(m)
        })
        .collect()
}

fn cr3bp_rotating_basis(
    primary_positions: &[[f64; 3]],
    secondary_positions: &[[f64; 3]],
) -> Vec<Basis3> {
    primary_positions
        .iter()
        .zip(secondary_positions.iter())
        .map(|(p, s)| {
            let dx = s[0] - p[0];
            let dy = s[1] - p[1];
            let theta = dy.atan2(dx);
            let (s, c) = theta.sin_cos();
            [[c, s, 0.0], [-s, c, 0.0], [0.0, 0.0, 1.0]]
        })
        .collect()
}

// ---------------------------------------------------------------------------
// LVLH (Local Vertical Local Horizontal)
// ---------------------------------------------------------------------------

/// Compute LVLH (RSW) basis at satellite from position and velocity.
///
/// - R (radial): along position vector
/// - W (cross-track): along angular momentum (r × v)
/// - S (along-track): W × R
///
/// All vectors in ECLIPJ2000. Degenerate states (r=0 or r∥v) yield identity.
/// If `ref_positions`/`ref_velocities` are provided, r and v are made relative first.
pub fn lvlh_basis(
    trajectory_states: &[Vec<f64>],
    trajectory_times_et: Option<&[f64]>,
    ref_positions: Option<&[[f64; 3]]>,
    ref_velocities: Option<&[[f64; 3]]>,
    sample_times_et: Option<&[f64]>,
) -> LeibnizResult<LvlhResult> {
    let n = trajectory_states.len();
    if n == 0 {
        return Ok(LvlhResult { basis: vec![] });
    }

    let traj_times = trajectory_times_et.unwrap_or(&[]);
    let sample_times = sample_times_et.unwrap_or(&[]);

    let mut basis = Vec::with_capacity(n);
    for (i, state) in trajectory_states.iter().enumerate() {
        if state.len() < 6 {
            basis.push(identity_basis());
            continue;
        }

        let mut r = [state[0], state[1], state[2]];
        let mut v = [state[3], state[4], state[5]];

        if let (Some(ref_pos), Some(ref_vel)) = (ref_positions, ref_velocities) {
            let et = traj_times.get(i).copied().unwrap_or_else(|| i as f64);
            let rp = crate::frames::interp_vector_at(ref_pos, sample_times, et);
            let rv = crate::frames::interp_vector_at(ref_vel, sample_times, et);
            r = [r[0] - rp[0], r[1] - rp[1], r[2] - rp[2]];
            v = [v[0] - rv[0], v[1] - rv[1], v[2] - rv[2]];
        }

        let b = lvlh_basis_single(r, v)?;
        basis.push(b);
    }

    Ok(LvlhResult { basis })
}

fn lvlh_basis_single(r: [f64; 3], v: [f64; 3]) -> LeibnizResult<Basis3> {
    let r_mag = norm3(r);
    if r_mag < 1e-15 || !r_mag.is_finite() {
        return Ok(identity_basis());
    }
    let r_hat = scale3(r, 1.0 / r_mag);

    let h = cross3(r, v);
    let h_mag = norm3(h);
    if h_mag < 1e-15 || !h_mag.is_finite() {
        return Ok([r_hat, [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]);
    }
    let w_hat = scale3(h, 1.0 / h_mag);

    let s_hat = cross3(w_hat, r_hat);
    let s_mag = norm3(s_hat);
    let s_hat = if s_mag < 1e-15 || !s_mag.is_finite() {
        [0.0, 1.0, 0.0]
    } else {
        scale3(s_hat, 1.0 / s_mag)
    };

    Ok([r_hat, s_hat, w_hat])
}

fn identity_basis() -> Basis3 {
    [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
}

// ---------------------------------------------------------------------------
// Convenience: compute both frame XYZ and LVLH in one call
// ---------------------------------------------------------------------------

/// Combined request for frame vectors.
#[derive(Clone, Debug)]
pub struct FrameVectorsRequest {
    pub body_ephemeris: crate::frames::FrameBundle,
    pub trajectory_states: Option<Vec<Vec<f64>>>,
    pub sample_times_et: Option<Vec<f64>>,
    pub trajectory_times_et: Option<Vec<f64>>,
}

/// Combined result with frame XYZ and LVLH.
#[derive(Clone, Debug)]
pub struct FrameVectorsBundle {
    pub frame_xyz: FrameVectorsResult,
    pub lvlh: Option<LvlhResult>,
}

impl FrameVectorsRequest {
    /// Compute frame XYZ basis and optionally LVLH.
    pub fn compute(
        self,
        spice: Option<&dyn SpiceBackend>,
        frame_type: &str,
        reference_body: &str,
        frame_params: HashMap<String, FrameParamValue>,
    ) -> LeibnizResult<FrameVectorsBundle> {
        let ctx = crate::frames::FrameContext {
            body_ephemeris: &self.body_ephemeris,
            trajectory_states: self.trajectory_states.as_deref(),
            sample_times_et: self.sample_times_et.as_deref(),
            trajectory_times_et: self.trajectory_times_et.as_deref(),
        };

        let frame_xyz = frame_xyz_basis(spice, frame_type, reference_body, &frame_params, &ctx)?;

        let lvlh = if let Some(ref states) = self.trajectory_states {
            let ref_pos = resolve_body_positions(&self.body_ephemeris, reference_body);
            let ref_vel = ref_pos.and_then(|positions| {
                let times = self.sample_times_et.as_deref()?;
                if times.len() != positions.len() {
                    return None;
                }
                Some(crate::frames::finite_difference_velocity(positions, times))
            });
            Some(lvlh_basis(
                states,
                self.trajectory_times_et.as_deref(),
                ref_pos,
                ref_vel.as_deref(),
                self.sample_times_et.as_deref(),
            )?)
        } else {
            None
        };

        Ok(FrameVectorsBundle { frame_xyz, lvlh })
    }
}
