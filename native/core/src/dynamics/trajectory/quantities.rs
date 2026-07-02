//! Batch computation of derived orbital quantities from trajectory state arrays.

use crate::math::numerics::math::{cross3, norm3};

/// Batch-computed derived quantities from an n × 6 trajectory state matrix.
pub struct TrajectoryQuantities {
    /// (n,) orbital radius magnitude in km.
    pub radius: Vec<f64>,
    /// (n,) speed magnitude in km/s.
    pub speed: Vec<f64>,
    /// (n,) specific orbital energy in km²/s² (present only when μ is provided).
    pub specific_energy: Option<Vec<f64>>,
    /// (n × 3,) angular momentum vectors, flat row-major [hx₀, hy₀, hz₀, hx₁, …].
    pub angular_momentum_flat: Vec<f64>,
    /// (n,) angular momentum magnitude in km²/s.
    pub angular_momentum_magnitude: Vec<f64>,
}

/// Compute derived orbital quantities for every state in the trajectory.
///
/// `states_flat` is row-major n × 6: `[x₀, y₀, z₀, vx₀, vy₀, vz₀, x₁, …]`.
/// `mu` is optional — if `None`, `specific_energy` is not computed.
///
/// # Panics
///
/// This function does not panic on a short `states_flat`. It iterates whole
/// 6-element rows via `chunks_exact(6)` and processes at most `n_states` of
/// them, so a trailing partial row or a `states_flat` shorter than
/// `n_states * 6` simply yields fewer output rows instead of an out-of-bounds
/// index. Callers that require exactly `n_states` rows must ensure
/// `states_flat.len() >= n_states * 6`.
pub fn compute_trajectory_quantities(
    states_flat: &[f64],
    n_states: usize,
    mu: Option<f64>,
) -> TrajectoryQuantities {
    let mut radius = Vec::with_capacity(n_states);
    let mut speed = Vec::with_capacity(n_states);
    let mut energy = mu.map(|_| Vec::with_capacity(n_states));
    let mut h_flat = Vec::with_capacity(n_states * 3);
    let mut h_mag = Vec::with_capacity(n_states);

    for row in states_flat.chunks_exact(6).take(n_states) {
        let r = [row[0], row[1], row[2]];
        let v = [row[3], row[4], row[5]];

        let r_mag = norm3(r);
        let v_mag = norm3(v);
        radius.push(r_mag);
        speed.push(v_mag);

        if let (Some(e), Some(mu)) = (energy.as_mut(), mu) {
            e.push(0.5 * v_mag * v_mag - mu / r_mag);
        }

        let h = cross3(r, v);
        h_flat.extend_from_slice(&h);
        h_mag.push(norm3(h));
    }

    TrajectoryQuantities {
        radius,
        speed,
        specific_energy: energy,
        angular_momentum_flat: h_flat,
        angular_momentum_magnitude: h_mag,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn circular_orbit_quantities() {
        let mu: f64 = 398600.4418; // Earth
        let r: f64 = 7000.0; // km
        let v = (mu / r).sqrt(); // circular velocity

        let states = vec![r, 0.0, 0.0, 0.0, v, 0.0];
        let result = compute_trajectory_quantities(&states, 1, Some(mu));

        assert!((result.radius[0] - r).abs() < 1e-10);
        assert!((result.speed[0] - v).abs() < 1e-10);

        // Specific energy for circular orbit: -mu / (2r)
        let expected_energy = -mu / (2.0 * r);
        let actual_energy = result.specific_energy.as_ref().unwrap()[0];
        assert!((actual_energy - expected_energy).abs() < 1e-10);

        // Angular momentum for circular orbit: r * v, pointing +Z
        assert!((result.angular_momentum_flat[0]).abs() < 1e-10);
        assert!((result.angular_momentum_flat[1]).abs() < 1e-10);
        assert!((result.angular_momentum_flat[2] - r * v).abs() < 1e-10);
        assert!((result.angular_momentum_magnitude[0] - r * v).abs() < 1e-10);
    }

    #[test]
    fn no_mu_skips_energy() {
        let states = vec![7000.0, 0.0, 0.0, 0.0, 7.5, 0.0];
        let result = compute_trajectory_quantities(&states, 1, None);
        assert!(result.specific_energy.is_none());
        assert_eq!(result.radius.len(), 1);
    }

    #[test]
    fn multiple_states() {
        let states = vec![
            7000.0, 0.0, 0.0, 0.0, 7.5, 0.0, // state 0
            0.0, 7000.0, 0.0, -7.5, 0.0, 0.0, // state 1
        ];
        let result = compute_trajectory_quantities(&states, 2, None);
        assert_eq!(result.radius.len(), 2);
        assert!((result.radius[0] - 7000.0).abs() < 1e-10);
        assert!((result.radius[1] - 7000.0).abs() < 1e-10);
        assert!((result.speed[0] - 7.5).abs() < 1e-10);
        assert!((result.speed[1] - 7.5).abs() < 1e-10);
        assert_eq!(result.angular_momentum_flat.len(), 6);
    }
}
