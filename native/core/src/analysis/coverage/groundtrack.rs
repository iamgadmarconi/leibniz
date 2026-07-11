//! Independent spacecraft ground track computation.
//!
//! Computes the geographic latitude, longitude, and radial distance of a
//! spacecraft projected onto a reference body's surface.  All outputs are
//! body-fixed regardless of the display frame.
//!
//! Environment resolution and frame transformation happen in the coverage
//! service. This module owns only the body-fixed Cartesian-to-geographic
//! projection.

use crate::runtime::errors::LeibnizResult;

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
    /// Compute a ground track from states already resolved into the reference
    /// body's fixed frame.
    pub(crate) fn from_body_fixed(
        states: Option<&[Vec<f64>]>,
    ) -> LeibnizResult<Option<GroundTrack>> {
        let Some(states) = states else {
            return Ok(None);
        };
        if states.is_empty() {
            return Ok(None);
        }
        let (sc_lat, sc_lon, sc_r) = positions_to_ground_track(states)?;
        Ok(Some(GroundTrack {
            sc_lat,
            sc_lon,
            sc_r,
        }))
    }
}

// ── Private helpers ──────────────────────────────────────────────────

fn clamp_lon_deg(angle: f64) -> f64 {
    ((angle + 180.0).rem_euclid(360.0)) - 180.0
}

/// Convert body-fixed Cartesian states to geographic lat/lon/r.
fn positions_to_ground_track(states: &[Vec<f64>]) -> LeibnizResult<(Vec<f64>, Vec<f64>, Vec<f64>)> {
    let mut lats = Vec::with_capacity(states.len());
    let mut lons = Vec::with_capacity(states.len());
    let mut radii = Vec::with_capacity(states.len());
    for (index, state) in states.iter().enumerate() {
        if state.len() < 3 {
            return Err(crate::runtime::errors::LeibnizError::validation(format!(
                "ground-track states[{index}] requires at least three position components"
            )));
        }
        let (x, y, z) = (state[0], state[1], state[2]);
        if !x.is_finite() || !y.is_finite() || !z.is_finite() {
            return Err(crate::runtime::errors::LeibnizError::validation(format!(
                "ground-track states[{index}] position must be finite"
            )));
        }
        let rho = (x * x + y * y).sqrt();
        lats.push(z.atan2(rho).to_degrees());
        lons.push(clamp_lon_deg(y.atan2(x).to_degrees()));
        radii.push((x * x + y * y + z * z).sqrt());
    }
    Ok((lats, lons, radii))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn from_body_fixed_converts_cartesian_to_latlon() {
        let states = vec![vec![1.0, 0.0, 0.0, 0.0, 0.0, 0.0]];
        let gt = GroundTrackService::from_body_fixed(Some(&states))
            .unwrap()
            .unwrap();
        assert!((gt.sc_lat[0]).abs() < 1e-10);
        assert!((gt.sc_lon[0]).abs() < 1e-10);
        assert!((gt.sc_r[0] - 1.0).abs() < 1e-10);
    }

    #[test]
    fn from_body_fixed_returns_none_for_empty() {
        assert!(
            GroundTrackService::from_body_fixed(Some(&[]))
                .unwrap()
                .is_none()
        );
        assert!(GroundTrackService::from_body_fixed(None).unwrap().is_none());
    }

    #[test]
    fn ground_track_rejects_malformed_body_fixed_states() {
        let states = vec![vec![7_000.0, 0.0]];
        assert!(GroundTrackService::from_body_fixed(Some(&states)).is_err());
    }
}
