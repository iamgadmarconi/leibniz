pub use crate::math::numerics::math::mul_mat3_vec3;
use crate::{
    math::numerics::math::{cross3, norm3, scale3},
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Validate an explicit epoch axis for a frame sample series.
///
/// A one-sample series is valid for direct lookup. Derivative consumers must
/// additionally require two or more samples before calling a finite-difference
/// helper.
pub(crate) fn validate_frame_epochs(
    label: &str,
    times: &[f64],
    expected_len: usize,
) -> LeibnizResult<()> {
    if times.len() != expected_len {
        return Err(LeibnizError::ValueError(format!(
            "{label} length {} does not match sample count {expected_len}",
            times.len()
        )));
    }
    if times.is_empty() {
        return Err(LeibnizError::ValueError(format!(
            "{label} must contain at least one epoch"
        )));
    }
    if times.iter().any(|time| !time.is_finite()) {
        return Err(LeibnizError::ValueError(format!(
            "{label} must contain only finite epochs"
        )));
    }
    if times.windows(2).any(|window| window[1] <= window[0]) {
        return Err(LeibnizError::ValueError(format!(
            "{label} must be strictly increasing"
        )));
    }
    Ok(())
}

fn validate_vec3_samples(label: &str, samples: &[[f64; 3]]) -> LeibnizResult<()> {
    if let Some((index, sample)) = samples
        .iter()
        .enumerate()
        .find(|(_, sample)| sample.iter().any(|component| !component.is_finite()))
    {
        return Err(LeibnizError::ValueError(format!(
            "{label}[{index}] must contain only finite values, got {sample:?}"
        )));
    }
    Ok(())
}

/// Sample a vector series only inside its closed, explicit epoch interval.
///
/// The source and query axes are both validated. No endpoint clamp, index
/// stretching, singleton repetition, or empty-series zero value is defined.
pub(crate) fn sample_vec3_series(
    label: &str,
    values: &[[f64; 3]],
    source_times: &[f64],
    query_times: &[f64],
) -> LeibnizResult<Vec<[f64; 3]>> {
    validate_frame_epochs(&format!("{label} epochs"), source_times, values.len())?;
    validate_frame_epochs("frame query epochs", query_times, query_times.len())?;
    validate_vec3_samples(label, values)?;

    if query_times.is_empty() {
        return Ok(Vec::new());
    }
    let first = source_times.first().copied().ok_or_else(|| {
        LeibnizError::ValueError(format!("{label} must contain at least one sample"))
    })?;
    let last = source_times.last().copied().ok_or_else(|| {
        LeibnizError::ValueError(format!("{label} must contain at least one sample"))
    })?;

    query_times
        .iter()
        .copied()
        .map(|time| {
            if time < first || time > last {
                return Err(LeibnizError::ValueError(format!(
                    "frame query epoch {time} lies outside closed {label} interval [{first}, {last}]"
                )));
            }
            match source_times.binary_search_by(|epoch| epoch.total_cmp(&time)) {
                Ok(index) => Ok(values[index]),
                Err(upper) => {
                    let lower = upper.checked_sub(1).ok_or_else(|| {
                        LeibnizError::Runtime(format!(
                            "validated {label} interpolation lost its lower bracket"
                        ))
                    })?;
                    let fraction =
                        (time - source_times[lower]) / (source_times[upper] - source_times[lower]);
                    let sample = std::array::from_fn(|component| {
                        values[lower][component] * (1.0 - fraction)
                            + values[upper][component] * fraction
                    });
                    if sample.iter().any(|component| !component.is_finite()) {
                        return Err(LeibnizError::Runtime(format!(
                            "{label} interpolation produced a non-finite value"
                        )));
                    }
                    Ok(sample)
                }
            }
        })
        .collect()
}

/// Compute rotation rate matrices via central finite differences.
/// Returns dR/dt at each sample point.
pub fn finite_difference_rotation_rate(
    rotations: &[[[f64; 3]; 3]],
    times: &[f64],
) -> LeibnizResult<Vec<[[f64; 3]; 3]>> {
    let n = rotations.len();
    validate_frame_epochs("rotation finite-difference epochs", times, n)?;
    if n < 2 {
        return Err(LeibnizError::ValueError(
            "rotation finite differences require at least two aligned samples".into(),
        ));
    }
    if rotations
        .iter()
        .flatten()
        .flatten()
        .any(|component| !component.is_finite())
    {
        return Err(LeibnizError::ValueError(
            "rotation finite-difference samples must be finite".into(),
        ));
    }
    let mut out = vec![[[0.0; 3]; 3]; n];
    for i in 0..n {
        let i0 = i.saturating_sub(1);
        let i1 = (i + 1).min(n.saturating_sub(1));
        let dt = times[i1] - times[i0];
        let inv_dt = 1.0 / dt;
        for r in 0..3 {
            for c in 0..3 {
                out[i][r][c] = (rotations[i1][r][c] - rotations[i0][r][c]) * inv_dt;
            }
        }
    }
    Ok(out)
}

/// Resolve an explicit epoch axis for `n_traj` trajectory states.
///
/// Epochs are semantic data and cannot be reconstructed from cardinality or
/// endpoint positions. Missing, mismatched, non-finite, or unordered axes are
/// rejected.
pub fn resolve_trajectory_times(
    n_traj: usize,
    trajectory_times: Option<&[f64]>,
) -> LeibnizResult<Vec<f64>> {
    let times = trajectory_times.ok_or_else(|| {
        LeibnizError::ValueError(
            "trajectory_times must be supplied explicitly with trajectory_states".into(),
        )
    })?;
    validate_frame_epochs("trajectory_times", times, n_traj)?;
    Ok(times.to_vec())
}

/// Extract the visual spin angle from an ECLIPJ2000→body-fixed rotation matrix.
///
/// Returns the angle (radians) from the vernal-equinox reference direction
/// (projected onto the body's equatorial plane) to the prime meridian,
/// measured around the pole via the right-hand rule.  This matches the
/// `theta` parameter in the frontend's `orientBodyQuaternion`.
pub fn spin_angle_from_pxform(rot: &[[f64; 3]; 3]) -> f64 {
    // Body-fixed X (prime meridian) in ECLIPJ2000 = first row of R.
    let pm = rot[0];
    // Body-fixed Z (pole) in ECLIPJ2000 = third row of R.
    let pole = rot[2];

    // Project vernal equinox (1,0,0) onto the equatorial plane (⊥ pole).
    let dot_vp = pole[0]; // dot([1,0,0], pole)
    let mut ref_dir = [1.0 - dot_vp * pole[0], -dot_vp * pole[1], -dot_vp * pole[2]];
    let ref_len =
        (ref_dir[0] * ref_dir[0] + ref_dir[1] * ref_dir[1] + ref_dir[2] * ref_dir[2]).sqrt();
    if ref_len < 1e-12 {
        return 0.0;
    }
    let inv = 1.0 / ref_len;
    ref_dir[0] *= inv;
    ref_dir[1] *= inv;
    ref_dir[2] *= inv;

    // Project prime-meridian direction onto equatorial plane.
    let dot_pm = pm[0] * pole[0] + pm[1] * pole[1] + pm[2] * pole[2];
    let mut pp = [
        pm[0] - dot_pm * pole[0],
        pm[1] - dot_pm * pole[1],
        pm[2] - dot_pm * pole[2],
    ];
    let pp_len = (pp[0] * pp[0] + pp[1] * pp[1] + pp[2] * pp[2]).sqrt();
    if pp_len < 1e-12 {
        return 0.0;
    }
    let inv = 1.0 / pp_len;
    pp[0] *= inv;
    pp[1] *= inv;
    pp[2] *= inv;

    // Signed angle from ref_dir to pp around pole.
    let cross = [
        ref_dir[1] * pp[2] - ref_dir[2] * pp[1],
        ref_dir[2] * pp[0] - ref_dir[0] * pp[2],
        ref_dir[0] * pp[1] - ref_dir[1] * pp[0],
    ];
    let sin_a = cross[0] * pole[0] + cross[1] * pole[1] + cross[2] * pole[2];
    let cos_a = ref_dir[0] * pp[0] + ref_dir[1] * pp[1] + ref_dir[2] * pp[2];
    sin_a.atan2(cos_a)
}

const MIN_LOCAL_ORBITAL_NORM: f64 = 1.0e-15;

/// A finite orthonormal local-orbital basis.
///
/// Rows are the local axes expressed in the source axes. Construction is
/// fallible because a local-orbital frame does not exist for a zero defining
/// vector or rectilinear position/velocity geometry.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct LocalOrbitalBasis {
    rows: [[f64; 3]; 3],
}

impl LocalOrbitalBasis {
    /// Build the RSW/LVLH basis: radial, along-track, cross-track.
    pub(crate) fn rsw(r: [f64; 3], v: [f64; 3]) -> LeibnizResult<Self> {
        let r_hat = require_direction(r, "RSW radial position")?;
        let h = cross3(r, v);
        let w_hat = require_direction(h, "RSW angular momentum")?;
        let s_hat = cross3(w_hat, r_hat);
        Ok(Self {
            rows: [r_hat, s_hat, w_hat],
        })
    }

    /// Build the VNB/TNW basis: velocity, orbit-normal, binormal.
    pub(crate) fn vnb(r: [f64; 3], v: [f64; 3]) -> LeibnizResult<Self> {
        let v_hat = require_direction(v, "VNB velocity")?;
        let h = cross3(r, v);
        let n_hat = require_direction(h, "VNB angular momentum")?;
        let b_hat = cross3(v_hat, n_hat);
        Ok(Self {
            rows: [v_hat, n_hat, b_hat],
        })
    }

    /// Return the inertial/source-to-local rotation rows.
    pub(crate) const fn rows(self) -> [[f64; 3]; 3] {
        self.rows
    }

    /// Express a source-frame vector in this local frame.
    pub(crate) fn source_to_local(self, vector: [f64; 3]) -> [f64; 3] {
        mul_mat3_vec3(self.rows, vector)
    }

    /// Express a local-frame vector in the source frame.
    pub(crate) fn local_to_source(self, vector: [f64; 3]) -> [f64; 3] {
        let [x, y, z] = vector;
        [
            x * self.rows[0][0] + y * self.rows[1][0] + z * self.rows[2][0],
            x * self.rows[0][1] + y * self.rows[1][1] + z * self.rows[2][1],
            x * self.rows[0][2] + y * self.rows[1][2] + z * self.rows[2][2],
        ]
    }
}

fn require_direction(vector: [f64; 3], label: &str) -> LeibnizResult<[f64; 3]> {
    if vector.iter().any(|component| !component.is_finite()) {
        return Err(LeibnizError::validation(format!(
            "{label} must be finite, got {vector:?}"
        )));
    }
    let magnitude = norm3(vector);
    if magnitude <= MIN_LOCAL_ORBITAL_NORM {
        return Err(LeibnizError::validation(format!(
            "{label} norm {magnitude} is too small to define a local-orbital axis"
        )));
    }
    Ok(scale3(vector, 1.0 / magnitude))
}

/// Build a 3D rotation matrix that maps the synodic frame axes to inertial.
///
/// - e_x = unit(secondary - primary)        (along the line of bodies)
/// - e_z = unit(separation x velocity_diff)  (normal to the orbital plane)
/// - e_y = e_z x e_x                        (completes the triad)
///
/// Returns `R` such that `r_rotating = R^T * r_inertial`.  The rows of
/// `R` are e_x, e_y, e_z, so `R^T * v` projects `v` onto the synodic axes.
pub(crate) fn synodic_rotation_matrix(
    p_pos: [f64; 3],
    s_pos: [f64; 3],
    p_vel: [f64; 3],
    s_vel: [f64; 3],
) -> LeibnizResult<[[f64; 3]; 3]> {
    let sep = [
        s_pos[0] - p_pos[0],
        s_pos[1] - p_pos[1],
        s_pos[2] - p_pos[2],
    ];
    let vel_diff = [
        s_vel[0] - p_vel[0],
        s_vel[1] - p_vel[1],
        s_vel[2] - p_vel[2],
    ];
    let ex = require_direction(sep, "synodic primary-secondary separation")?;

    let h = cross3(sep, vel_diff);
    let ez = require_direction(h, "synodic orbital-plane normal")?;

    let ey = cross3(ez, ex);

    // Rows of R: projection onto synodic axes  ->  R^T * v_inertial = v_rotating
    Ok([ex, ey, ez])
}

#[cfg(test)]
mod local_orbital_tests {
    use super::{
        LocalOrbitalBasis, finite_difference_rotation_rate, resolve_trajectory_times,
        sample_vec3_series,
    };

    #[test]
    fn frame_transforms_require_explicit_aligned_trajectory_epochs() {
        assert!(resolve_trajectory_times(2, None).is_err());
        assert!(resolve_trajectory_times(2, Some(&[0.0])).is_err());
        assert!(resolve_trajectory_times(2, Some(&[0.0, 0.0])).is_err());
        assert!(resolve_trajectory_times(2, Some(&[0.0, f64::NAN])).is_err());
        assert_eq!(
            resolve_trajectory_times(2, Some(&[0.0, 2.0])).unwrap(),
            vec![0.0, 2.0]
        );

        let positions = [[0.0, 0.0, 0.0], [2.0, 0.0, 0.0]];
        assert!(sample_vec3_series("positions", &positions, &[0.0, 2.0], &[-0.1]).is_err());
        assert!(sample_vec3_series("positions", &positions, &[0.0, 2.0], &[2.1]).is_err());
        assert_eq!(
            sample_vec3_series("positions", &positions, &[0.0, 2.0], &[1.0]).unwrap(),
            vec![[1.0, 0.0, 0.0]]
        );
    }

    #[test]
    fn frame_derivatives_reject_missing_or_duplicate_epoch_geometry() {
        let rotations = [
            [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            [[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]],
        ];
        assert!(finite_difference_rotation_rate(&rotations, &[0.0]).is_err());
        assert!(finite_difference_rotation_rate(&rotations, &[0.0, 0.0]).is_err());

        assert!(super::synodic_rotation_matrix([0.0; 3], [0.0; 3], [0.0; 3], [0.0; 3]).is_err());
        assert!(
            super::synodic_rotation_matrix([0.0; 3], [1.0, 0.0, 0.0], [0.0; 3], [1.0, 0.0, 0.0],)
                .is_err()
        );
    }

    #[test]
    fn local_orbital_basis_rejects_every_degenerate_defining_state() {
        for (position, velocity) in [
            ([0.0; 3], [0.0, 7.5, 0.0]),
            ([7_000.0, 0.0, 0.0], [0.0; 3]),
            ([7_000.0, 0.0, 0.0], [7.5, 0.0, 0.0]),
            ([f64::NAN, 0.0, 0.0], [0.0, 7.5, 0.0]),
        ] {
            assert!(LocalOrbitalBasis::rsw(position, velocity).is_err());
            assert!(LocalOrbitalBasis::vnb(position, velocity).is_err());
        }
    }

    #[test]
    fn local_orbital_basis_round_trips_vectors() {
        let basis = LocalOrbitalBasis::rsw([7_000.0, 100.0, -50.0], [-0.1, 7.5, 0.3])
            .expect("nondegenerate orbit should define RSW");
        let source = [1.25, -2.5, 4.0];
        let round_trip = basis.local_to_source(basis.source_to_local(source));
        for axis in 0..3 {
            assert!((round_trip[axis] - source[axis]).abs() <= 1.0e-12);
        }
    }
}
