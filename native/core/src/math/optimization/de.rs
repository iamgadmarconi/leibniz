/// Differential Evolution optimizer with jDE self-adaptive parameter control.
///
/// Implements DE/rand/1/bin (variant 7) and 9 other mutation strategies from the
/// original Storn & Price paper, following the PaGMO reference implementation.
///
/// Reference: Brest et al. "Self-Adapting Control Parameters in Differential
/// Evolution" (IEEE TEC, 2006) for the jDE adaptation rules.
use super::types::{Bounds, TerminationReason};

/// Configuration for the Differential Evolution solver.
#[derive(Debug, Clone)]
pub struct DeOptions {
    /// Maximum number of generations.
    pub generations: usize,
    /// Population size. 0 = automatic (15 * n_vars, minimum 5).
    pub population_size: usize,
    /// Scale factor F (used when jDE is disabled).
    pub f: f64,
    /// Crossover probability CR (used when jDE is disabled).
    pub cr: f64,
    /// Mutation variant (1-10). Default 7 = rand/1/bin.
    ///   1: best/1/exp    2: rand/1/exp    3: rand-to-best/1/exp
    ///   4: best/2/exp    5: rand/2/exp    6: best/1/bin
    ///   7: rand/1/bin    8: rand-to-best/1/bin
    ///   9: best/2/bin   10: rand/2/bin
    pub variant: u8,
    /// Convergence tolerance on population spread in decision space.
    pub xtol: f64,
    /// Convergence tolerance on population spread in objective space.
    pub ftol: f64,
    /// Enable jDE self-adaptive F and CR.
    pub self_adaptive: bool,
    /// jDE: probability of adapting F.
    pub tau1: f64,
    /// jDE: probability of adapting CR.
    pub tau2: f64,
    /// jDE: lower bound for F.
    pub f_lower: f64,
    /// jDE: upper bound for F.
    pub f_upper: f64,
    /// Random seed. 0 = use default.
    pub seed: u64,
}

impl Default for DeOptions {
    fn default() -> Self {
        Self {
            generations: 1000,
            population_size: 0,
            f: 0.8,
            cr: 0.9,
            variant: 7,
            xtol: 1.0e-6,
            ftol: 1.0e-6,
            self_adaptive: true,
            tau1: 0.1,
            tau2: 0.1,
            f_lower: 0.1,
            f_upper: 0.9,
            seed: 0,
        }
    }
}

/// Result of a Differential Evolution run.
#[derive(Debug, Clone)]
pub struct DeResult {
    /// Best decision variables found.
    pub x: Vec<f64>,
    /// Objective value at best solution.
    pub f: f64,
    /// Number of generations completed.
    pub generations: usize,
    /// Total objective function evaluations.
    pub f_evals: usize,
    /// Termination reason.
    pub termination: TerminationReason,
    /// All final population fitness values (sorted ascending by fitness).
    pub population_fitness: Vec<f64>,
    /// Final population vectors, sorted ascending by fitness (same order as
    /// `population_fitness`). Enables top-K extraction for refinement.
    pub population: Vec<Vec<f64>>,
}

/// Minimum number of distinct donor vectors required by each mutation variant.
fn variant_donor_count(variant: u8) -> usize {
    match variant {
        1 | 6 => 3,  // best/1: r1, r2 (r0 unused but picked)
        2 | 7 => 3,  // rand/1: r0, r1, r2
        3 | 8 => 2,  // rand-to-best/1: r0, r1
        4 | 9 => 4,  // best/2: r0, r1, r2, r3
        5 | 10 => 5, // rand/2: r0, r1, r2, r3, r4
        _ => 3,
    }
}

/// Simple xorshift64 PRNG for reproducibility without external deps.
struct Rng {
    state: u64,
}

impl Rng {
    fn new(seed: u64) -> Self {
        Self {
            state: if seed == 0 {
                0x853c_49e6_748f_ea9b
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

    /// Uniform f64 in [0, 1).
    fn uniform(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 / (1u64 << 53) as f64
    }

    /// Uniform f64 in [lo, hi).
    fn uniform_range(&mut self, lo: f64, hi: f64) -> f64 {
        lo + self.uniform() * (hi - lo)
    }

    /// Random usize in [0, n).
    fn index(&mut self, n: usize) -> usize {
        (self.next_u64() % n as u64) as usize
    }
}

/// Pick `count` distinct random indices from [0, n), all different from `exclude`.
fn pick_random_indices(rng: &mut Rng, n: usize, exclude: usize, count: usize) -> Vec<usize> {
    let mut indices: Vec<usize> = (0..n).collect();
    indices.swap(exclude, n - 1);
    let pool = n - 1;

    let mut result = Vec::with_capacity(count);
    for j in 0..count {
        let idx = rng.index(pool - j);
        result.push(indices[idx]);
        indices.swap(idx, pool - 1 - j);
    }
    result
}

/// Solve a box-constrained optimization problem using Differential Evolution.
///
/// `f`: objective function (minimized)
/// `bounds`: box bounds for each decision variable
/// `options`: DE configuration
pub fn solve_de<F>(mut f: F, bounds: &[Bounds], options: &DeOptions) -> DeResult
where
    F: FnMut(&[f64]) -> f64,
{
    let n = bounds.len();
    assert!(n > 0, "DE requires at least one decision variable");
    assert!(
        options.variant >= 1 && options.variant <= 10,
        "DE variant must be in [1, 10]"
    );

    let min_pop = variant_donor_count(options.variant) + 1; // +1 for the target individual
    let np = if options.population_size == 0 {
        (15 * n).max(min_pop)
    } else {
        options.population_size.max(min_pop)
    };

    let mut rng = Rng::new(options.seed);

    // Initialize population uniformly within bounds
    let mut pop: Vec<Vec<f64>> = (0..np)
        .map(|_| {
            (0..n)
                .map(|d| rng.uniform_range(bounds[d].lower, bounds[d].upper))
                .collect()
        })
        .collect();

    let mut fit: Vec<f64> = pop.iter().map(|x| f(x)).collect();
    let mut f_evals = np;

    // Per-individual jDE parameters
    let mut ind_f: Vec<f64> = vec![options.f; np];
    let mut ind_cr: Vec<f64> = vec![options.cr; np];

    // Track global best
    let mut best_idx = 0usize;
    for i in 1..np {
        if fit[i] < fit[best_idx] {
            best_idx = i;
        }
    }
    let mut gb_x = pop[best_idx].clone();
    let mut gb_fit = fit[best_idx];

    let mut pop_new = pop.clone();
    let mut termination = TerminationReason::MaxIterations;
    let mut gen_completed = 0usize;

    for _gen in 0..options.generations {
        // Best of current generation (for best/* variants)
        let gb_iter = gb_x.clone();

        for i in 0..np {
            // jDE self-adaptation
            let fi = if options.self_adaptive {
                if rng.uniform() < options.tau1 {
                    options.f_lower + rng.uniform() * (options.f_upper - options.f_lower)
                } else {
                    ind_f[i]
                }
            } else {
                options.f
            };
            let cri = if options.self_adaptive {
                if rng.uniform() < options.tau2 {
                    rng.uniform()
                } else {
                    ind_cr[i]
                }
            } else {
                options.cr
            };

            let n_donors = variant_donor_count(options.variant);
            let r = pick_random_indices(&mut rng, np, i, n_donors);
            let mut tmp = pop[i].clone();
            let j_rand = rng.index(n);

            match options.variant {
                // --- Exponential crossover variants ---
                1 => {
                    // best/1/exp
                    let mut k = j_rand;
                    let mut l = 0usize;
                    loop {
                        tmp[k] = gb_iter[k] + fi * (pop[r[1]][k] - pop[r[2]][k]);
                        k = (k + 1) % n;
                        l += 1;
                        if !(rng.uniform() < cri && l < n) {
                            break;
                        }
                    }
                }
                2 => {
                    // rand/1/exp
                    let mut k = j_rand;
                    let mut l = 0usize;
                    loop {
                        tmp[k] = pop[r[0]][k] + fi * (pop[r[1]][k] - pop[r[2]][k]);
                        k = (k + 1) % n;
                        l += 1;
                        if !(rng.uniform() < cri && l < n) {
                            break;
                        }
                    }
                }
                3 => {
                    // rand-to-best/1/exp
                    let mut k = j_rand;
                    let mut l = 0usize;
                    loop {
                        tmp[k] = tmp[k]
                            + fi * (gb_iter[k] - tmp[k])
                            + fi * (pop[r[0]][k] - pop[r[1]][k]);
                        k = (k + 1) % n;
                        l += 1;
                        if !(rng.uniform() < cri && l < n) {
                            break;
                        }
                    }
                }
                4 => {
                    // best/2/exp
                    let mut k = j_rand;
                    let mut l = 0usize;
                    loop {
                        tmp[k] = gb_iter[k]
                            + fi * (pop[r[0]][k] + pop[r[1]][k] - pop[r[2]][k] - pop[r[3]][k]);
                        k = (k + 1) % n;
                        l += 1;
                        if !(rng.uniform() < cri && l < n) {
                            break;
                        }
                    }
                }
                5 => {
                    // rand/2/exp
                    let mut k = j_rand;
                    let mut l = 0usize;
                    loop {
                        tmp[k] = pop[r[4]][k]
                            + fi * (pop[r[0]][k] + pop[r[1]][k] - pop[r[2]][k] - pop[r[3]][k]);
                        k = (k + 1) % n;
                        l += 1;
                        if !(rng.uniform() < cri && l < n) {
                            break;
                        }
                    }
                }
                // --- Binomial crossover variants ---
                6 => {
                    // best/1/bin
                    for l in 0..n {
                        if rng.uniform() < cri || l == 0 {
                            let k = (j_rand + l) % n;
                            tmp[k] = gb_iter[k] + fi * (pop[r[1]][k] - pop[r[2]][k]);
                        }
                    }
                }
                7 => {
                    // rand/1/bin (default)
                    for l in 0..n {
                        if rng.uniform() < cri || l == 0 {
                            let k = (j_rand + l) % n;
                            tmp[k] = pop[r[0]][k] + fi * (pop[r[1]][k] - pop[r[2]][k]);
                        }
                    }
                }
                8 => {
                    // rand-to-best/1/bin
                    for l in 0..n {
                        if rng.uniform() < cri || l == 0 {
                            let k = (j_rand + l) % n;
                            tmp[k] = tmp[k]
                                + fi * (gb_iter[k] - tmp[k])
                                + fi * (pop[r[0]][k] - pop[r[1]][k]);
                        }
                    }
                }
                9 => {
                    // best/2/bin
                    for l in 0..n {
                        if rng.uniform() < cri || l == 0 {
                            let k = (j_rand + l) % n;
                            tmp[k] = gb_iter[k]
                                + fi * (pop[r[0]][k] + pop[r[1]][k] - pop[r[2]][k] - pop[r[3]][k]);
                        }
                    }
                }
                10 => {
                    // rand/2/bin
                    for l in 0..n {
                        if rng.uniform() < cri || l == 0 {
                            let k = (j_rand + l) % n;
                            tmp[k] = pop[r[4]][k]
                                + fi * (pop[r[0]][k] + pop[r[1]][k] - pop[r[2]][k] - pop[r[3]][k]);
                        }
                    }
                }
                _ => unreachable!(),
            }

            // Box-constraint enforcement: random resampling (per PaGMO)
            for d in 0..n {
                if tmp[d] < bounds[d].lower || tmp[d] > bounds[d].upper {
                    tmp[d] = rng.uniform_range(bounds[d].lower, bounds[d].upper);
                }
            }

            // Evaluate and greedy selection
            let new_fit = f(&tmp);
            f_evals += 1;

            if new_fit <= fit[i] {
                pop_new[i] = tmp;
                fit[i] = new_fit;
                ind_f[i] = fi;
                ind_cr[i] = cri;

                if new_fit < gb_fit {
                    gb_fit = new_fit;
                    gb_x = pop_new[i].clone();
                }
            } else {
                pop_new[i] = pop[i].clone();
            }
        }

        // Swap generations
        std::mem::swap(&mut pop, &mut pop_new);
        gen_completed = _gen + 1;

        // Convergence checks
        best_idx = 0;
        let mut worst_idx = 0usize;
        for i in 1..np {
            if fit[i] < fit[best_idx] {
                best_idx = i;
            }
            if fit[i] > fit[worst_idx] {
                worst_idx = i;
            }
        }

        let dx: f64 = (0..n)
            .map(|d| (pop[worst_idx][d] - pop[best_idx][d]).abs())
            .sum();
        if dx < options.xtol {
            termination = TerminationReason::Converged;
            break;
        }

        let df = (fit[worst_idx] - fit[best_idx]).abs();
        if df < options.ftol {
            termination = TerminationReason::Converged;
            break;
        }
    }

    // Sort population by fitness for top-K extraction
    let mut order: Vec<usize> = (0..np).collect();
    order.sort_by(|&a, &b| {
        fit[a]
            .partial_cmp(&fit[b])
            .unwrap_or(std::cmp::Ordering::Equal)
    });

    let sorted_fit: Vec<f64> = order.iter().map(|&i| fit[i]).collect();
    let sorted_pop: Vec<Vec<f64>> = order.iter().map(|&i| pop[i].clone()).collect();

    DeResult {
        x: gb_x,
        f: gb_fit,
        generations: gen_completed,
        f_evals,
        termination,
        population_fitness: sorted_fit,
        population: sorted_pop,
    }
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sphere_function_converges() {
        let bounds = vec![Bounds::new(-5.0, 5.0); 5];
        let opts = DeOptions {
            generations: 500,
            population_size: 30,
            seed: 42,
            ..Default::default()
        };
        let result = solve_de(|x| x.iter().map(|v| v * v).sum(), &bounds, &opts);
        assert!(result.f < 1.0e-6, "sphere f={} should be near 0", result.f);
        for v in &result.x {
            assert!(v.abs() < 0.01, "x component {v} should be near 0");
        }
    }

    #[test]
    fn rosenbrock_2d() {
        let bounds = vec![Bounds::new(-5.0, 10.0); 2];
        let opts = DeOptions {
            generations: 2000,
            population_size: 40,
            seed: 123,
            ..Default::default()
        };
        let result = solve_de(
            |x| {
                let a = 1.0 - x[0];
                let b = x[1] - x[0] * x[0];
                a * a + 100.0 * b * b
            },
            &bounds,
            &opts,
        );
        assert!(result.f < 1.0e-4, "rosenbrock f={}", result.f);
        assert!(
            (result.x[0] - 1.0).abs() < 0.05,
            "x[0]={} should be ~1",
            result.x[0]
        );
        assert!(
            (result.x[1] - 1.0).abs() < 0.05,
            "x[1]={} should be ~1",
            result.x[1]
        );
    }

    #[test]
    fn rastrigin_finds_global_minimum() {
        let n = 3;
        let bounds = vec![Bounds::new(-5.12, 5.12); n];
        let opts = DeOptions {
            generations: 1000,
            population_size: 50,
            seed: 7,
            ..Default::default()
        };
        let result = solve_de(
            |x| {
                let a = 10.0;
                a * n as f64
                    + x.iter()
                        .map(|v| v * v - a * (2.0 * std::f64::consts::PI * v).cos())
                        .sum::<f64>()
            },
            &bounds,
            &opts,
        );
        assert!(result.f < 1.0, "rastrigin f={} should be near 0", result.f);
    }

    #[test]
    fn all_variants_run() {
        let bounds = vec![Bounds::new(-5.0, 5.0); 3];
        for variant in 1..=10u8 {
            let opts = DeOptions {
                generations: 50,
                population_size: 10,
                variant,
                seed: 99,
                self_adaptive: false,
                ..Default::default()
            };
            let result = solve_de(|x| x.iter().map(|v| v * v).sum(), &bounds, &opts);
            assert!(result.f.is_finite(), "variant {variant} produced NaN/Inf");
        }
    }

    #[test]
    fn respects_bounds() {
        let bounds = vec![
            Bounds::new(1.0, 3.0),
            Bounds::new(-1.0, 1.0),
            Bounds::new(0.0, 10.0),
        ];
        let opts = DeOptions {
            generations: 100,
            population_size: 20,
            seed: 55,
            ..Default::default()
        };
        let result = solve_de(|x| x.iter().map(|v| v * v).sum(), &bounds, &opts);
        for (i, v) in result.x.iter().enumerate() {
            assert!(
                *v >= bounds[i].lower && *v <= bounds[i].upper,
                "x[{i}]={v} out of bounds [{}, {}]",
                bounds[i].lower,
                bounds[i].upper
            );
        }
    }

    #[test]
    fn jde_adapts_parameters() {
        let bounds = vec![Bounds::new(-5.0, 5.0); 5];
        let opts = DeOptions {
            generations: 200,
            population_size: 30,
            self_adaptive: true,
            seed: 42,
            ..Default::default()
        };
        let result = solve_de(|x| x.iter().map(|v| v * v).sum(), &bounds, &opts);
        assert!(result.f < 0.01, "jDE sphere f={}", result.f);
    }

    #[test]
    fn variant_5_and_10_with_small_population() {
        let bounds = vec![Bounds::new(-5.0, 5.0); 3];
        for variant in [5u8, 10] {
            let opts = DeOptions {
                generations: 20,
                population_size: 6,
                variant,
                seed: 42,
                self_adaptive: false,
                ..Default::default()
            };
            let result = solve_de(|x| x.iter().map(|v| v * v).sum(), &bounds, &opts);
            assert!(
                result.f.is_finite(),
                "variant {variant} with np=6 panicked or NaN"
            );
        }
    }

    #[test]
    fn population_vectors_returned() {
        let bounds = vec![Bounds::new(-5.0, 5.0); 2];
        let opts = DeOptions {
            generations: 10,
            population_size: 10,
            seed: 42,
            ..Default::default()
        };
        let result = solve_de(|x| x.iter().map(|v| v * v).sum(), &bounds, &opts);
        assert_eq!(result.population.len(), 10);
        assert_eq!(result.population_fitness.len(), 10);
        assert_eq!(result.population[0].len(), 2);
        // Sorted ascending: first should be the best
        assert!(
            (result.population_fitness[0] - result.f).abs() < 1e-12,
            "first population entry should match best fitness"
        );
        for i in 1..result.population_fitness.len() {
            assert!(
                result.population_fitness[i] >= result.population_fitness[i - 1],
                "population_fitness not sorted"
            );
        }
    }
}
