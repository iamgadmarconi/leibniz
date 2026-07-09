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
    environment::frames::{FrameBundle, resolve_body_positions, resolve_trajectory_times},
    math::numerics::{
        interpolation::{lerp_mat3, lerp_vec3, precompute_brackets},
        math::{mul_mat3_vec3, position, sub3},
    },
    runtime::{context::Context, errors::LeibnizResult},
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
    pub(crate) fn compute(
        ctx: &Context<'_>,
        reference_body: &str,
        body_ephemeris: &FrameBundle,
        states: Option<&[Vec<f64>]>,
        sample_times: Option<&[f64]>,
        trajectory_times: Option<&[f64]>,
    ) -> Option<GroundTrack> {
        let (rotations, ref_positions, sample_times_arr, n_samples) =
            body_fixed_rotations(ctx, reference_body, body_ephemeris, sample_times)?;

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
    pub(crate) fn from_body_fixed(states: Option<&[Vec<f64>]>) -> Option<GroundTrack> {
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
    pub(crate) fn compute_batch(
        ctx: &Context<'_>,
        reference_body: &str,
        body_ephemeris: &FrameBundle,
        items: &[(&[Vec<f64>], Option<&[f64]>)],
        sample_times: &[f64],
    ) -> Vec<Option<GroundTrack>> {
        items
            .par_iter()
            .map(|(states, traj_times)| {
                Self::compute(
                    ctx,
                    reference_body,
                    body_ephemeris,
                    Some(*states),
                    Some(sample_times),
                    *traj_times,
                )
            })
            .collect()
    }

    pub(crate) fn compute_batch_from_context(
        ctx: &Context<'_>,
        reference_body: &str,
        items: &[(&[Vec<f64>], Option<&[f64]>)],
        sample_times: &[f64],
    ) -> LeibnizResult<Vec<Option<GroundTrack>>> {
        let ephem = ctx
            .bodies()
            .build_frame_bundle(&[reference_body], sample_times, ctx)?;
        Ok(Self::compute_batch(
            ctx,
            reference_body,
            &ephem,
            items,
            sample_times,
        ))
    }
}

// ── Shared helper: ECLIPJ2000 → body-fixed rotation matrices ─────────

/// Acquire batch SPICE rotation matrices (ECLIPJ2000 → IAU_<body>) and the
/// reference body's positions.  Used by both ground track and terminator
/// modules.
pub(crate) fn body_fixed_rotations<'a>(
    ctx: &Context<'_>,
    reference_body: &str,
    body_ephemeris: &'a FrameBundle,
    sample_times: Option<&'a [f64]>,
) -> Option<(Vec<[[f64; 3]; 3]>, &'a [[f64; 3]], &'a [f64], usize)> {
    let sample_times = match sample_times {
        Some(t) if !t.is_empty() => t,
        _ => return None,
    };
    let ref_positions = resolve_body_positions(body_ephemeris, reference_body)?;
    let n_samples = ref_positions.len();
    if n_samples != sample_times.len() {
        return None;
    }

    // ECLIPJ2000 → body-fixed rotations via rotation_between_batch.
    // Frame-audit note: correct — this helper serves the FrameBundle batch
    // pipeline whose documented contract is ECLIPJ2000 input states (see
    // `BodyRegistry::build_frame_bundle`); the bundle's sun-relative
    // ECLIPJ2000 reference positions and these rotations are consistent.
    let source_axes = crate::environment::frames::frame::FrameAxes::Inertial(
        crate::environment::frames::frame::InertialAxes::EclipJ2000,
    );
    let target_axes =
        crate::environment::frames::frame::FrameAxes::BodyFixed(reference_body.to_string());
    let rotations = crate::environment::frames::orientation::rotation_between_batch(
        &source_axes,
        &target_axes,
        sample_times,
        ctx,
        None,
    )
    .ok()?;

    Some((rotations, ref_positions, sample_times, n_samples))
}

/// Linearly resample an array of 3D positions to a target length.
pub(crate) fn resample_positions(positions: &[[f64; 3]], out_len: usize) -> Vec<[f64; 3]> {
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
    use crate::{
        environment::{
            bodies::BodyRegistry,
            frames::{FrameBody, FrameBundle},
            spice::SpiceBackend,
        },
        runtime::context::Context,
    };

    #[derive(Clone, Copy)]
    struct MockSpice;

    impl SpiceBackend for MockSpice {
        fn load_kernels(&self) -> crate::runtime::errors::LeibnizResult<()> {
            Ok(())
        }

        fn validate_body_fixed_frame(
            &self,
            body_name: &str,
        ) -> crate::runtime::errors::LeibnizResult<String> {
            Ok(format!("IAU_{}", body_name.to_ascii_uppercase()))
        }

        fn pxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> crate::runtime::errors::LeibnizResult<[[f64; 3]; 3]> {
            Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
        }

        fn sxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> crate::runtime::errors::LeibnizResult<[[f64; 6]; 6]> {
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
            _target: &str,
            _et: f64,
            _frame: &str,
            _abcorr: &str,
            _observer: &str,
        ) -> crate::runtime::errors::LeibnizResult<[f64; 6]> {
            Ok([0.0; 6])
        }
    }

    fn context() -> Context<'static> {
        let spice: &'static MockSpice = Box::leak(Box::new(MockSpice));
        let bodies: &'static BodyRegistry = Box::leak(Box::new(BodyRegistry::new()));
        Context::new(spice, bodies)
    }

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
        let ctx = context();
        let ephem = FrameBundle::new(vec![FrameBody {
            name: "earth".into(),
            positions: vec![[1.0, 0.0, 0.0]],
            velocities: None,
        }])
        .unwrap();
        let gt = GroundTrackService::compute(&ctx, "earth", &ephem, None, Some(&[0.0]), None);
        assert!(gt.is_some());
        let gt = gt.unwrap();
        assert!(gt.sc_lat.is_empty());
        assert!(gt.sc_lon.is_empty());
        assert!(gt.sc_r.is_empty());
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
