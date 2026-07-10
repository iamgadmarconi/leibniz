/// Differential Evolution optimizer with jDE self-adaptive parameter control.
///
/// Implements DE/rand/1/bin (variant 7) and 9 other mutation strategies from the
/// original Storn & Price paper, following the PaGMO reference implementation.
///
/// Reference: Brest et al. "Self-Adapting Control Parameters in Differential
/// Evolution" (IEEE TEC, 2006) for the jDE adaptation rules.
use super::rng::Rng;
use super::{
    budget::OptimizationWorkBudget,
    types::{Bounds, TerminationReason},
};
use crate::runtime::errors::{LeibnizError, LeibnizResult};

/// Default xorshift64 seed used when `DeOptions::seed == 0`.
const DE_DEFAULT_SEED: u64 = 0x853c_49e6_748f_ea9b;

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

impl DeOptions {
    pub(crate) fn validated_population_size(&self, bounds: &[Bounds]) -> LeibnizResult<usize> {
        let population_size = self.validated_population_size_for_dimension(bounds.len())?;
        for (index, bound) in bounds.iter().copied().enumerate() {
            if !bound.lower.is_finite() || !bound.upper.is_finite() {
                return Err(LeibnizError::validation(format!(
                    "differential evolution bound {index} must be finite"
                )));
            }
            if bound.lower > bound.upper {
                return Err(LeibnizError::validation(format!(
                    "differential evolution bound {index} has lower {} above upper {}",
                    bound.lower, bound.upper
                )));
            }
            if !(bound.upper - bound.lower).is_finite() {
                return Err(LeibnizError::validation(format!(
                    "differential evolution bound {index} width must be finite"
                )));
            }
        }
        Ok(population_size)
    }

    pub(crate) fn validated_population_size_for_dimension(
        &self,
        dimension: usize,
    ) -> LeibnizResult<usize> {
        if dimension == 0 {
            return Err(LeibnizError::validation(
                "differential evolution requires at least one decision variable",
            ));
        }
        if self.generations == 0 {
            return Err(LeibnizError::validation(
                "differential evolution generations must be positive",
            ));
        }
        if !(1..=10).contains(&self.variant) {
            return Err(LeibnizError::validation(format!(
                "differential evolution variant must be in 1..=10, got {}",
                self.variant
            )));
        }
        validate_probability("differential evolution crossover probability", self.cr)?;
        validate_probability("differential evolution tau1", self.tau1)?;
        validate_probability("differential evolution tau2", self.tau2)?;
        validate_positive_finite("differential evolution scale factor", self.f)?;
        validate_positive_finite("differential evolution lower scale factor", self.f_lower)?;
        validate_positive_finite("differential evolution upper scale factor", self.f_upper)?;
        if self.f_lower > self.f_upper {
            return Err(LeibnizError::validation(format!(
                "differential evolution lower scale factor {} exceeds upper scale factor {}",
                self.f_lower, self.f_upper
            )));
        }
        validate_nonnegative_finite("differential evolution decision tolerance", self.xtol)?;
        validate_nonnegative_finite("differential evolution objective tolerance", self.ftol)?;

        let minimum_population = variant_donor_count(self.variant) + 1;
        let population_size = if self.population_size == 0 {
            dimension
                .checked_mul(15)
                .ok_or_else(|| {
                    LeibnizError::validation(
                        "differential evolution automatic population size overflows",
                    )
                })?
                .max(minimum_population)
        } else {
            if self.population_size < minimum_population {
                return Err(LeibnizError::validation(format!(
                    "differential evolution variant {} requires population_size >= \
                     {minimum_population}, got {}",
                    self.variant, self.population_size
                )));
            }
            self.population_size
        };
        OptimizationWorkBudget.validate_de(dimension, population_size, self.generations)?;
        Ok(population_size)
    }
}

fn validate_probability(label: &str, value: f64) -> LeibnizResult<()> {
    if !value.is_finite() || !(0.0..=1.0).contains(&value) {
        return Err(LeibnizError::validation(format!(
            "{label} must be finite and in [0, 1], got {value}"
        )));
    }
    Ok(())
}

fn validate_positive_finite(label: &str, value: f64) -> LeibnizResult<()> {
    if !value.is_finite() || value <= 0.0 {
        return Err(LeibnizError::validation(format!(
            "{label} must be finite and positive, got {value}"
        )));
    }
    Ok(())
}

fn validate_nonnegative_finite(label: &str, value: f64) -> LeibnizResult<()> {
    if !value.is_finite() || value < 0.0 {
        return Err(LeibnizError::validation(format!(
            "{label} must be finite and nonnegative, got {value}"
        )));
    }
    Ok(())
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

/// Donor-vector (mutation) strategy, orthogonal to the crossover scheme.
///
/// Each DE variant is one of these five mutations combined with either
/// exponential or binomial crossover.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Mutation {
    /// best/1: `best + F*(r1 - r2)`.
    Best1,
    /// rand/1: `r0 + F*(r1 - r2)`.
    Rand1,
    /// rand-to-best/1: `x + F*(best - x) + F*(r0 - r1)`.
    RandToBest1,
    /// best/2: `best + F*(r0 + r1 - r2 - r3)`.
    Best2,
    /// rand/2: `r4 + F*(r0 + r1 - r2 - r3)`.
    Rand2,
}

/// Map a variant tag (1-10) to its mutation strategy. Variants 1-5 (exp) and
/// 6-10 (bin) share the same five mutations in the same order.
fn mutation_strategy(variant: u8) -> Mutation {
    match variant {
        1 | 6 => Mutation::Best1,
        2 | 7 => Mutation::Rand1,
        3 | 8 => Mutation::RandToBest1,
        4 | 9 => Mutation::Best2,
        5 | 10 => Mutation::Rand2,
        _ => Mutation::Rand1,
    }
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
pub fn solve_de<F>(mut f: F, bounds: &[Bounds], options: &DeOptions) -> LeibnizResult<DeResult>
where
    F: FnMut(&[f64]) -> f64,
{
    let n = bounds.len();
    let variant = options.variant;
    let np = options.validated_population_size(bounds)?;

    let mut rng = Rng::new_with_default(options.seed, DE_DEFAULT_SEED);

    // Initialize population uniformly within bounds
    let mut pop: Vec<Vec<f64>> = (0..np)
        .map(|_| {
            (0..n)
                .map(|d| rng.uniform_range(bounds[d].lower, bounds[d].upper))
                .collect()
        })
        .collect();

    let mut fit = Vec::with_capacity(np);
    for (index, candidate) in pop.iter().enumerate() {
        let value = f(candidate);
        if !value.is_finite() {
            return Err(LeibnizError::runtime(format!(
                "differential evolution objective returned non-finite value {value} for initial \
                 candidate {index}"
            )));
        }
        fit.push(value);
    }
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

            let n_donors = variant_donor_count(variant);
            let r = pick_random_indices(&mut rng, np, i, n_donors);
            let mut tmp = pop[i].clone();
            let j_rand = rng.index(n);

            // Two orthogonal axes:
            //   * `mutation` selects the donor-vector formula (best/1, rand/1,
            //     rand-to-best/1, best/2, rand/2).
            //   * `use_exp` selects exponential vs binomial crossover.
            // Variants 1-5 are the exp forms; 6-10 are the bin forms of the
            // same five mutations, in the same order.
            let mutation = mutation_strategy(variant);
            let use_exp = variant <= 5;

            // Donor value for coordinate `k`. `cur` is the current value of
            // `tmp[k]`, needed by the rand-to-best mutation (which blends the
            // existing trial vector toward the generation best). The arithmetic
            // is written identically to the original per-variant formulas so
            // the floating-point result is bit-for-bit unchanged.
            let donor = |k: usize, cur: f64| -> f64 {
                match mutation {
                    Mutation::Best1 => gb_iter[k] + fi * (pop[r[1]][k] - pop[r[2]][k]),
                    Mutation::Rand1 => pop[r[0]][k] + fi * (pop[r[1]][k] - pop[r[2]][k]),
                    Mutation::RandToBest1 => {
                        cur + fi * (gb_iter[k] - cur) + fi * (pop[r[0]][k] - pop[r[1]][k])
                    }
                    Mutation::Best2 => {
                        gb_iter[k]
                            + fi * (pop[r[0]][k] + pop[r[1]][k] - pop[r[2]][k] - pop[r[3]][k])
                    }
                    Mutation::Rand2 => {
                        pop[r[4]][k]
                            + fi * (pop[r[0]][k] + pop[r[1]][k] - pop[r[2]][k] - pop[r[3]][k])
                    }
                }
            };

            if use_exp {
                // Exponential crossover: contiguous (mod n) run of mutated
                // coordinates starting at `j_rand`, extended while `rng.uniform()
                // < cri` and fewer than `n` coordinates have been touched.
                let mut k = j_rand;
                let mut l = 0usize;
                loop {
                    tmp[k] = donor(k, tmp[k]);
                    k = (k + 1) % n;
                    l += 1;
                    if !(rng.uniform() < cri && l < n) {
                        break;
                    }
                }
            } else {
                // Binomial crossover: each coordinate is mutated independently
                // with probability `cri`, plus the guaranteed `l == 0` slot.
                for l in 0..n {
                    if rng.uniform() < cri || l == 0 {
                        let k = (j_rand + l) % n;
                        tmp[k] = donor(k, tmp[k]);
                    }
                }
            }

            // Box-constraint enforcement: random resampling (per PaGMO)
            for d in 0..n {
                if !tmp[d].is_finite() {
                    return Err(LeibnizError::runtime(format!(
                        "differential evolution mutation produced a non-finite decision at \
                         coordinate {d}"
                    )));
                }
                if tmp[d] < bounds[d].lower || tmp[d] > bounds[d].upper {
                    tmp[d] = rng.uniform_range(bounds[d].lower, bounds[d].upper);
                }
            }

            // Evaluate and greedy selection
            let new_fit = f(&tmp);
            f_evals += 1;
            if !new_fit.is_finite() {
                return Err(LeibnizError::runtime(format!(
                    "differential evolution objective returned non-finite value {new_fit} at \
                     generation {} candidate {i}",
                    _gen + 1
                )));
            }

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
        if !dx.is_finite() {
            return Err(LeibnizError::runtime(
                "differential evolution decision-space spread became non-finite",
            ));
        }
        if dx < options.xtol {
            termination = TerminationReason::Converged;
            break;
        }

        let df = (fit[worst_idx] - fit[best_idx]).abs();
        if !df.is_finite() {
            return Err(LeibnizError::runtime(
                "differential evolution objective-space spread became non-finite",
            ));
        }
        if df < options.ftol {
            termination = TerminationReason::Converged;
            break;
        }
    }

    // Sort population by fitness for top-K extraction
    let mut order: Vec<usize> = (0..np).collect();
    order.sort_by(|&a, &b| fit[a].total_cmp(&fit[b]));

    let sorted_fit: Vec<f64> = order.iter().map(|&i| fit[i]).collect();
    let sorted_pop: Vec<Vec<f64>> = order.iter().map(|&i| pop[i].clone()).collect();

    let result = DeResult {
        x: gb_x,
        f: gb_fit,
        generations: gen_completed,
        f_evals,
        termination,
        population_fitness: sorted_fit,
        population: sorted_pop,
    };
    validate_result(&result, n, np)?;
    Ok(result)
}

fn validate_result(
    result: &DeResult,
    dimension: usize,
    population_size: usize,
) -> LeibnizResult<()> {
    if result.x.len() != dimension {
        return Err(LeibnizError::dimension_mismatch(
            "differential evolution best decision vector",
            dimension,
            result.x.len(),
        ));
    }
    if result.population.len() != population_size
        || result.population_fitness.len() != population_size
    {
        return Err(LeibnizError::runtime(
            "differential evolution returned inconsistent population cardinality",
        ));
    }
    if !result.f.is_finite()
        || result.x.iter().any(|value| !value.is_finite())
        || result
            .population_fitness
            .iter()
            .any(|value| !value.is_finite())
    {
        return Err(LeibnizError::runtime(
            "differential evolution returned non-finite best or population values",
        ));
    }
    if let Some((index, candidate)) = result.population.iter().enumerate().find(|(_, candidate)| {
        candidate.len() != dimension || candidate.iter().any(|value| !value.is_finite())
    }) {
        return Err(LeibnizError::runtime(format!(
            "differential evolution population candidate {index} has invalid dimension {} or \
             non-finite decisions",
            candidate.len()
        )));
    }
    Ok(())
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
        let result = solve_de(|x| x.iter().map(|v| v * v).sum(), &bounds, &opts)
            .expect("valid DE problem should solve");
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
        )
        .expect("valid DE problem should solve");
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
        )
        .expect("valid DE problem should solve");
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
            let result = solve_de(|x| x.iter().map(|v| v * v).sum(), &bounds, &opts)
                .expect("valid DE problem should solve");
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
        let result = solve_de(|x| x.iter().map(|v| v * v).sum(), &bounds, &opts)
            .expect("valid DE problem should solve");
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
        let result = solve_de(|x| x.iter().map(|v| v * v).sum(), &bounds, &opts)
            .expect("valid DE problem should solve");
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
            let result = solve_de(|x| x.iter().map(|v| v * v).sum(), &bounds, &opts)
                .expect("valid DE problem should solve");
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
        let result = solve_de(|x| x.iter().map(|v| v * v).sum(), &bounds, &opts)
            .expect("valid DE problem should solve");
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

    #[test]
    fn h070_rejects_invalid_options_without_silently_rewriting_them() {
        let bounds = vec![Bounds::new(-1.0, 1.0)];
        for options in [
            DeOptions {
                variant: 0,
                ..Default::default()
            },
            DeOptions {
                variant: 10,
                population_size: 5,
                ..Default::default()
            },
            DeOptions {
                generations: 0,
                ..Default::default()
            },
            DeOptions {
                cr: f64::NAN,
                ..Default::default()
            },
            DeOptions {
                f_lower: 0.9,
                f_upper: 0.1,
                ..Default::default()
            },
        ] {
            assert!(
                solve_de(|x| x[0] * x[0], &bounds, &options).is_err(),
                "invalid DE options must be rejected"
            );
        }

        let automatic = DeOptions {
            generations: 1,
            population_size: 0,
            seed: 1,
            ..Default::default()
        };
        let result = solve_de(|x| x[0] * x[0], &bounds, &automatic)
            .expect("automatic population sizing is an explicit supported mode");
        assert_eq!(automatic.population_size, 0);
        assert_eq!(result.population.len(), 15);
    }

    #[test]
    fn h070_rejects_invalid_bounds_and_nonfinite_objective_values() {
        let options = DeOptions {
            generations: 2,
            population_size: 6,
            seed: 7,
            ..Default::default()
        };
        for bounds in [
            vec![],
            vec![Bounds::new(f64::NAN, 1.0)],
            vec![Bounds::new(2.0, 1.0)],
            vec![Bounds::new(-f64::MAX, f64::MAX)],
        ] {
            assert!(solve_de(|_| 0.0, &bounds, &options).is_err());
        }

        assert!(
            solve_de(|_| f64::NAN, &[Bounds::new(-1.0, 1.0)], &options).is_err(),
            "non-finite initial fitness must not enter population ordering"
        );

        let mut evaluations = 0usize;
        let error = solve_de(
            |_| {
                evaluations += 1;
                if evaluations > options.population_size {
                    f64::INFINITY
                } else {
                    0.0
                }
            },
            &[Bounds::new(-1.0, 1.0)],
            &options,
        )
        .expect_err("non-finite trial fitness must fail the run atomically");
        assert!(error.to_string().contains("non-finite"));
    }

    #[test]
    fn differential_evolution_rejects_aggregate_work_above_shared_budget() {
        let options = DeOptions {
            generations: crate::math::optimization::budget::MAX_OPTIMIZATION_EVALUATIONS,
            population_size: 6,
            ..Default::default()
        };

        let error = solve_de(|x| x[0] * x[0], &[Bounds::new(-1.0, 1.0)], &options)
            .expect_err("aggregate DE evaluations must be rejected before population allocation");

        assert!(error.to_string().contains("evaluation work"));
    }
}
