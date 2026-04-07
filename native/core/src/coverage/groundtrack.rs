//! Independent spacecraft ground track computation.
//!
//! Computes the geographic latitude, longitude, and radial distance of a
//! spacecraft projected onto a reference body's surface.  All outputs are
//! body-fixed regardless of the display frame.
//!
//! This module has **no dependency on `frames::FrameSpec`** — it takes a
//! `reference_body` name directly and uses SPICE to rotate from ECLIPJ2000
//! to the body-fixed (IAU) frame when needed.

use rayon::prelude::*;

use crate::{
    frames::{FrameBundle, resolve_body_positions, resolve_trajectory_times},
    numerics::{
        interpolation::{lerp_mat3, lerp_vec3, precompute_brackets},
        math::{mul_mat3, mul_mat3_vec3, position, sub3, transpose3},
    },
    spice::SpiceBackend,
};

// ── Public types ─────────────────────────────────────────────────────

/// Spacecraft ground track: geographic lat/lon/radius per trajectory point.
/// All coordinates are body-fixed regardless of the display frame.
#[derive(Clone, Debug)]
pub struct GroundTrack {
    /// Geographic latitude per trajectory point \[deg\].
    pub sc_lat: Vec<f64>,
    /// Geographic longitude per trajectory point \[deg\].
    pub sc_lon: Vec<f64>,
    /// Radial distance from body center per trajectory point \[km\].
    pub sc_r: Vec<f64>,
}

// ── Service ──────────────────────────────────────────────────────────

pub struct GroundTrackService;

impl GroundTrackService {
    /// Compute ground track from ECLIPJ2000 states via SPICE rotation.
    pub fn compute(
        spice: Option<&dyn SpiceBackend>,
        reference_body: &str,
        body_ephemeris: &FrameBundle,
        states: Option<&[Vec<f64>]>,
        sample_times: Option<&[f64]>,
        trajectory_times: Option<&[f64]>,
    ) -> Option<GroundTrack> {
        let (rotations, ref_positions, sample_times_arr, n_samples) =
            body_fixed_rotations(spice, reference_body, body_ephemeris, sample_times)?;

        let states = match states {
            Some(s) if !s.is_empty() => s,
            _ => {
                return Some(GroundTrack {
                    sc_lat: Vec::new(),
                    sc_lon: Vec::new(),
                    sc_r: Vec::new(),
                });
            }
        };

        let n_traj = states.len();
        let traj_times =
            resolve_trajectory_times(n_samples, n_traj, sample_times_arr, trajectory_times).ok()?;
        let brackets = precompute_brackets(sample_times_arr, &traj_times);

        let mut bf_states = Vec::with_capacity(n_traj);
        for (i, state) in states.iter().enumerate() {
            if state.len() < 3 {
                bf_states.push(state.clone());
                continue;
            }
            let (lo, f) = brackets[i];
            let hi = (lo + 1).min(n_samples - 1);
            let ref_pos = lerp_vec3(&ref_positions[lo], &ref_positions[hi], f);
            let rel_pos = sub3(position(state), ref_pos);
            let r = lerp_mat3(&rotations[lo], &rotations[hi], f);
            let out_pos = mul_mat3_vec3(r, rel_pos);
            bf_states.push(vec![out_pos[0], out_pos[1], out_pos[2]]);
        }

        let (sc_lat, sc_lon, sc_r) = positions_to_ground_track(&bf_states);
        Some(GroundTrack {
            sc_lat,
            sc_lon,
            sc_r,
        })
    }

    /// Fast path: compute ground track when states are already in a body-fixed
    /// frame.  No SPICE call needed.
    pub fn from_body_fixed(states: Option<&[Vec<f64>]>) -> Option<GroundTrack> {
        let states = states?;
        if states.is_empty() {
            return None;
        }
        let (sc_lat, sc_lon, sc_r) = positions_to_ground_track(states);
        Some(GroundTrack {
            sc_lat,
            sc_lon,
            sc_r,
        })
    }

    /// Batch: compute ground tracks for N trajectories in parallel.
    pub fn compute_batch(
        spice: Option<&dyn SpiceBackend>,
        reference_body: &str,
        body_ephemeris: &FrameBundle,
        items: &[(&[Vec<f64>], Option<&[f64]>)],
        sample_times: &[f64],
    ) -> Vec<Option<GroundTrack>> {
        items
            .par_iter()
            .map(|(states, traj_times)| {
                Self::compute(
                    spice,
                    reference_body,
                    body_ephemeris,
                    Some(*states),
                    Some(sample_times),
                    *traj_times,
                )
            })
            .collect()
    }
}

// ── Shared helper: ECLIPJ2000 → body-fixed rotation matrices ─────────

/// Acquire batch SPICE rotation matrices (ECLIPJ2000 → IAU_<body>) and the
/// reference body's positions.  Used by both ground track and terminator
/// modules.
pub fn body_fixed_rotations<'a>(
    spice: Option<&dyn SpiceBackend>,
    reference_body: &str,
    body_ephemeris: &'a FrameBundle,
    sample_times: Option<&'a [f64]>,
) -> Option<(Vec<[[f64; 3]; 3]>, &'a [[f64; 3]], &'a [f64], usize)> {
    let spice = spice?;
    let sample_times = match sample_times {
        Some(t) if !t.is_empty() => t,
        _ => return None,
    };
    let ref_positions = resolve_body_positions(body_ephemeris, reference_body)?;
    let n_samples = ref_positions.len();
    if n_samples != sample_times.len() {
        return None;
    }
    // Get body_fixed→J2000 rotations via orientation module (uses pxform_batch internally)
    let axes = crate::frames::frame::FrameAxes::BodyFixed(reference_body.to_string());
    let bf_to_j2000 = crate::frames::orientation::axes_rotation_to_j2000_batch(
        &axes,
        sample_times,
        Some(spice),
        None,
    )
    .ok()?;

    // Ground track needs ECLIPJ2000→body_fixed rotations.
    // Compose: ECLIPJ2000→J2000 (constant obliquity), then J2000→body_fixed (transpose of bf→j2000)
    let eclip_to_j2000 = spice.pxform("ECLIPJ2000", "J2000", 0.0).ok()?;
    let rotations = bf_to_j2000
        .into_iter()
        .map(|r| {
            let j2000_to_bf = transpose3(r);
            mul_mat3(j2000_to_bf, eclip_to_j2000)
        })
        .collect();

    Some((rotations, ref_positions, sample_times, n_samples))
}

/// Linearly resample an array of 3D positions to a target length.
pub fn resample_positions(positions: &[[f64; 3]], out_len: usize) -> Vec<[f64; 3]> {
    let in_len = positions.len();
    if out_len == 0 {
        return Vec::new();
    }
    if in_len == out_len {
        return positions.to_vec();
    }
    if in_len == 0 {
        return vec![[0.0, 0.0, 0.0]; out_len];
    }
    if in_len == 1 {
        return vec![positions[0]; out_len];
    }

    let mut out = vec![[0.0, 0.0, 0.0]; out_len];
    let denom = (out_len - 1).max(1) as f64;
    let src_span = (in_len - 1) as f64;
    for (i, slot) in out.iter_mut().enumerate() {
        let frac = (i as f64) * src_span / denom;
        let lo = frac.floor() as usize;
        let lo = lo.min(in_len - 2);
        let hi = lo + 1;
        let f = frac - (lo as f64);
        slot[0] = positions[lo][0] * (1.0 - f) + positions[hi][0] * f;
        slot[1] = positions[lo][1] * (1.0 - f) + positions[hi][1] * f;
        slot[2] = positions[lo][2] * (1.0 - f) + positions[hi][2] * f;
    }
    out
}

// ── Private helpers ──────────────────────────────────────────────────

fn clamp_lon_deg(angle: f64) -> f64 {
    ((angle + 180.0).rem_euclid(360.0)) - 180.0
}

/// Convert body-fixed Cartesian states to geographic lat/lon/r.
fn positions_to_ground_track(states: &[Vec<f64>]) -> (Vec<f64>, Vec<f64>, Vec<f64>) {
    let mut lats = Vec::with_capacity(states.len());
    let mut lons = Vec::with_capacity(states.len());
    let mut radii = Vec::with_capacity(states.len());
    for state in states {
        if state.len() < 3 {
            lats.push(0.0);
            lons.push(0.0);
            radii.push(0.0);
            continue;
        }
        let (x, y, z) = (state[0], state[1], state[2]);
        let rho = (x * x + y * y).sqrt();
        lats.push(z.atan2(rho).to_degrees());
        lons.push(clamp_lon_deg(y.atan2(x).to_degrees()));
        radii.push((x * x + y * y + z * z).sqrt());
    }
    (lats, lons, radii)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::frames::{FrameBody, FrameBundle};

    #[test]
    fn from_body_fixed_converts_cartesian_to_latlon() {
        let states = vec![vec![1.0, 0.0, 0.0, 0.0, 0.0, 0.0]];
        let gt = GroundTrackService::from_body_fixed(Some(&states)).unwrap();
        assert!((gt.sc_lat[0]).abs() < 1e-10);
        assert!((gt.sc_lon[0]).abs() < 1e-10);
        assert!((gt.sc_r[0] - 1.0).abs() < 1e-10);
    }

    #[test]
    fn from_body_fixed_returns_none_for_empty() {
        assert!(GroundTrackService::from_body_fixed(Some(&[])).is_none());
        assert!(GroundTrackService::from_body_fixed(None).is_none());
    }

    #[test]
    fn compute_returns_empty_without_states() {
        let ephem = FrameBundle::new(vec![FrameBody {
            name: "earth".into(),
            positions: vec![[1.0, 0.0, 0.0]],
            velocities: None,
        }])
        .unwrap();
        let gt = GroundTrackService::compute(None, "earth", &ephem, None, Some(&[0.0]), None);
        // No SPICE → None
        assert!(gt.is_none());
    }

    #[test]
    fn resample_preserves_identity() {
        let pts = vec![[1.0, 0.0, 0.0], [0.0, 1.0, 0.0]];
        let out = resample_positions(&pts, 2);
        assert_eq!(out, pts);
    }

    #[test]
    fn resample_interpolates() {
        let pts = vec![[0.0, 0.0, 0.0], [2.0, 0.0, 0.0]];
        let out = resample_positions(&pts, 3);
        assert!((out[1][0] - 1.0).abs() < 1e-10);
    }
}
