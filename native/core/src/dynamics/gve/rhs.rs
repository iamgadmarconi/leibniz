/// Composable GVE right-hand side for element rate computation.
///
/// Combines Keplerian drift with perturbation accelerations through the B matrix:
///   dœ/dt = f(œ) + B(œ) · Σ u_i
use super::kernel::{ElementSet, gve_matrix, keplerian_drift};
use super::perturbation::Perturbation;

/// Compute element rates under Keplerian drift + perturbations.
///
///   dœ/dt = f(œ) + B(œ) · Σ u_i
///
/// Returns `None` if the B matrix cannot be computed (e.g., hyperbolic COE).
pub fn gve_rhs(
    state: &[f64; 6],
    t: f64,
    mu: f64,
    set: ElementSet,
    perturbations: &[&dyn Perturbation],
) -> Option<[f64; 6]> {
    let b = gve_matrix(state, mu, set)?;
    let drift = keplerian_drift(state, mu, set);

    // Sum perturbation accelerations
    let mut u_total = [0.0; 3];
    for p in perturbations {
        let u = p.acceleration_rtn(state, t, mu);
        u_total[0] += u[0];
        u_total[1] += u[1];
        u_total[2] += u[2];
    }

    // dœ/dt = drift + B · u_total
    let mut rates = drift;
    for i in 0..6 {
        for j in 0..3 {
            rates[i] += b[i][j] * u_total[j];
        }
    }

    Some(rates)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dynamics::gve::perturbation::ImpulsiveDv;

    const MU_EARTH: f64 = 398_600.4418;

    #[test]
    fn zero_perturbation_equals_drift() {
        let state = [7000.0, 0.1, 0.5, 1.0, 0.5, 0.3];
        let drift = keplerian_drift(&state, MU_EARTH, ElementSet::COE);
        let rhs = gve_rhs(&state, 0.0, MU_EARTH, ElementSet::COE, &[]).unwrap();
        for i in 0..6 {
            assert!(
                (rhs[i] - drift[i]).abs() < 1e-15,
                "rhs[{i}] = {} != drift[{i}] = {}",
                rhs[i],
                drift[i]
            );
        }
    }

    #[test]
    fn perturbation_affects_rates() {
        let state = [7000.0, 0.1, 0.5, 1.0, 0.5, 0.3];
        let drift = keplerian_drift(&state, MU_EARTH, ElementSet::COE);
        let dv = ImpulsiveDv {
            dv_rtn: [0.0, 0.1, 0.0],
        };
        let rhs = gve_rhs(
            &state,
            0.0,
            MU_EARTH,
            ElementSet::COE,
            &[&dv as &dyn Perturbation],
        )
        .unwrap();
        // Tangential perturbation should change da/dt
        assert!((rhs[0] - drift[0]).abs() > 1e-10);
    }
}
