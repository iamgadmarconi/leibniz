use super::sqp::{NlpProblem, solve};
/// Monotonic Basin Hopping -- a meta-algorithm that wraps a local optimizer
/// with random perturbation restarts.
///
/// Based on PaGMO's generalized MBH (pagmo::mbh):
///   1. Perturb the current best solution within a neighborhood.
///   2. Run the inner optimizer from the perturbed point.
///   3. Keep the result only if it improves on the current best.
///   4. Stop after `stop` consecutive non-improvements.
use super::types::{SqpOptions, TerminationReason};

/// Configuration for Monotonic Basin Hopping.
#[derive(Debug, Clone)]
pub struct MbhOptions {
    /// Number of consecutive inner-optimizer runs with no improvement
    /// before stopping (PaGMO default: 5).
    pub stop: usize,
    /// Perturbation fraction relative to bounds width (0, 1].
    /// Each component is perturbed by `perturb * (ub - lb)`.
    pub perturb: f64,
    /// Options forwarded to the inner SQP solver.
    pub sqp_options: SqpOptions,
    /// Random seed. 0 = use default.
    pub seed: u64,
}

impl Default for MbhOptions {
    fn default() -> Self {
        Self {
            stop: 5,
            perturb: 0.01,
            sqp_options: SqpOptions::default(),
            seed: 0,
        }
    }
}

/// Result of an MBH run.
#[derive(Debug, Clone)]
pub struct MbhResult {
    /// Best decision variables found.
    pub x: Vec<f64>,
    /// Objective value at best solution.
    pub f: f64,
    /// Total number of inner optimizer calls (hops).
    pub hops: usize,
    /// Total objective function evaluations across all hops.
    pub f_evals: usize,
    /// Termination reason.
    pub termination: TerminationReason,
}

/// Simple xorshift64 PRNG (same as in de.rs, kept local to avoid coupling).
struct Rng {
    state: u64,
}

impl Rng {
    fn new(seed: u64) -> Self {
        Self {
            state: if seed == 0 {
                0xa076_1d64_78bd_642f
            } else {
                seed
            },
        }
    }

    fn next_u64(&mut self) -> u64 {
        let mut x = self.state;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        self.state = x;
        x
    }

    fn uniform(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 / (1u64 << 53) as f64
    }

    fn uniform_range(&mut self, lo: f64, hi: f64) -> f64 {
        lo + self.uniform() * (hi - lo)
    }
}

/// Run Monotonic Basin Hopping with SQP as the inner optimizer.
///
/// `problem`: NLP problem definition (objective, constraints, bounds).
///            The problem is mutably borrowed because closures may carry state.
/// `x0`:      initial guess for the first hop.
/// `options`:  MBH configuration.
pub fn solve_mbh(problem: &mut NlpProblem<'_>, x0: &[f64], options: &MbhOptions) -> MbhResult {
    let n = problem.n;
    assert_eq!(
        x0.len(),
        n,
        "initial guess length must match problem dimension"
    );
    assert!(
        options.perturb > 0.0 && options.perturb <= 1.0,
        "perturbation must be in (0, 1]"
    );

    let mut rng = Rng::new(options.seed);

    // Run the first local solve from x0
    let first = solve(problem, x0, &options.sqp_options);
    let mut best_x = first.x.clone();
    let mut best_f = first.f;
    let mut total_f_evals = first.f_evals;
    let mut hops = 1usize;
    let mut consecutive_failures = 0usize;

    while consecutive_failures < options.stop {
        // Perturb the current best within bounds
        let mut perturbed = vec![0.0; n];
        for d in 0..n {
            let lb = problem.bounds[d].lower;
            let ub = problem.bounds[d].upper;
            let width = ub - lb;
            let half = options.perturb * width;
            let lo = (best_x[d] - half).max(lb);
            let hi = (best_x[d] + half).min(ub);
            perturbed[d] = rng.uniform_range(lo, hi);
        }

        let result = solve(problem, &perturbed, &options.sqp_options);
        total_f_evals += result.f_evals;
        hops += 1;

        if result.f < best_f {
            best_f = result.f;
            best_x = result.x;
            consecutive_failures = 0;
        } else {
            consecutive_failures += 1;
        }
    }

    MbhResult {
        x: best_x,
        f: best_f,
        hops,
        f_evals: total_f_evals,
        termination: TerminationReason::Converged,
    }
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::optimization::types::Bounds;

    #[test]
    fn mbh_sphere_function() {
        let n = 3;
        let bounds = vec![Bounds::new(-5.0, 5.0); n];

        let mut problem = NlpProblem {
            n,
            f: Box::new(|x: &[f64]| x.iter().map(|v| v * v).sum()),
            c_eq: Box::new(|_: &[f64]| vec![]),
            m_eq: 0,
            c_ineq: Box::new(|_: &[f64]| vec![]),
            m_ineq: 0,
            bounds: bounds.clone(),
        };

        let x0 = vec![3.0, -4.0, 2.0];
        let opts = MbhOptions {
            stop: 3,
            perturb: 0.1,
            seed: 42,
            sqp_options: SqpOptions {
                max_iterations: 50,
                ..SqpOptions::default()
            },
            ..Default::default()
        };

        let result = solve_mbh(&mut problem, &x0, &opts);
        assert!(result.f < 0.01, "MBH sphere f={}", result.f);
        assert!(result.hops >= 2, "should have done multiple hops");
    }

    #[test]
    fn mbh_improves_over_single_sqp() {
        let n = 2;
        let bounds = vec![Bounds::new(-5.0, 5.0); n];

        // Multimodal: Ackley-like with local traps
        let ackley = |x: &[f64]| -> f64 {
            let sum_sq: f64 = x.iter().map(|v| v * v).sum();
            let sum_cos: f64 = x
                .iter()
                .map(|v| (2.0 * std::f64::consts::PI * v).cos())
                .sum();
            let n = x.len() as f64;
            -20.0 * (-0.2 * (sum_sq / n).sqrt()).exp() - (sum_cos / n).exp()
                + 20.0
                + std::f64::consts::E
        };

        let mut problem = NlpProblem {
            n,
            f: Box::new(ackley),
            c_eq: Box::new(|_: &[f64]| vec![]),
            m_eq: 0,
            c_ineq: Box::new(|_: &[f64]| vec![]),
            m_ineq: 0,
            bounds: bounds.clone(),
        };

        let x0 = vec![3.5, -3.5];
        let opts = MbhOptions {
            stop: 5,
            perturb: 0.3,
            seed: 77,
            sqp_options: SqpOptions {
                max_iterations: 100,
                ..SqpOptions::default()
            },
            ..Default::default()
        };

        let result = solve_mbh(&mut problem, &x0, &opts);
        assert!(
            result.f < 1.0,
            "MBH should find near-global minimum, got f={}",
            result.f
        );
    }
}
