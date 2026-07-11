use super::types::{CenterEnergySolveOptions, CenterSectionCoord, CenterStepMethod};
use crate::{
    dynamics::integrators::{
        fixed::advance_fixed_step,
        symplectic::{SymplecticOrder, integrate_symplectic},
    },
    math::{
        numerics::{
            interpolation::hermite_scalar,
            rootfinding::{brent, expand_bracket},
        },
        polynomial::{
            IndexTables, PolynomialSystem,
            algebra::C64,
            ops::{self, Poly},
        },
    },
    runtime::errors::{LeibnizError, LeibnizResult},
};

// Architecture decision: bundle 10+ parameter lists into context structs
// per target architecture (cr3bp.md section 3, cleanup.md section 2).

/// Context for solving an energy constraint on a single variable in the
/// 6D Hamiltonian state, holding the variable index, the remaining fixed
/// coordinates as a dense slice, the target energy, polynomial Hamiltonian,
/// and root-finding configuration.
pub(crate) struct EnergySolveContext<'a> {
    pub variable_index: usize,
    pub fixed_values: &'a [f64],
    pub h0: f64,
    pub poly_h: &'a Poly,
    pub tables: &'a IndexTables,
    pub initial_guess: f64,
    pub expand_factor: f64,
    pub max_expand: usize,
    pub symmetric: bool,
    pub xtol: f64,
}

/// Context for lifting a 2D Poincare section plane point into a 4D
/// reduced center-manifold state by solving for the missing coordinate via
/// the energy constraint.
pub(crate) struct LiftContext<'a> {
    pub plane: &'a [f64],
    pub section_coord: CenterSectionCoord,
    pub h0: f64,
    pub poly_h: &'a Poly,
    pub tables: &'a IndexTables,
    pub initial_guess: f64,
    pub expand_factor: f64,
    pub max_expand: usize,
    pub symmetric: bool,
    pub xtol: f64,
}

#[inline]
pub fn hamiltonian_rhs(state: &[f64; 6], sys: &PolynomialSystem) -> LeibnizResult<[f64; 6]> {
    let (dh_dq, dh_dp) = sys.eval_gradient(state)?;
    Ok([
        dh_dp[0], dh_dp[1], dh_dp[2], -dh_dq[0], -dh_dq[1], -dh_dq[2],
    ])
}

#[inline]
pub fn detect_crossing(
    section_coord: CenterSectionCoord,
    state_old: &[f64; 6],
    state_new: &[f64; 6],
    rhs_new: &[f64; 6],
) -> Option<f64> {
    let idx = section_coord.section_index();
    let f_old = state_old[idx];
    let f_new = state_new[idx];
    if f_old * f_new >= 0.0 {
        return None;
    }

    let good_dir = rhs_new[section_coord.orientation_index()] > 0.0;
    if !good_dir {
        return None;
    }

    let denom = f_old - f_new;
    Some(if denom == 0.0 { 0.5 } else { f_old / denom })
}

fn reduced_to_full_state(seed: [f64; 4]) -> [f64; 6] {
    [0.0, seed[0], seed[2], 0.0, seed[1], seed[3]]
}

fn full_to_reduced_state(state: &[f64; 6]) -> [f64; 4] {
    [state[1], state[4], state[2], state[5]]
}

fn fixed_values_excluding(state: &[f64; 6], variable_index: usize) -> [f64; 5] {
    let mut fixed = [0.0; 5];
    let mut fixed_index = 0;
    for (index, value) in state.iter().copied().enumerate() {
        if index == variable_index {
            continue;
        }
        fixed[fixed_index] = value;
        fixed_index += 1;
    }
    fixed
}

fn state_from_fixed_values(variable_index: usize, fixed_values: &[f64], variable: f64) -> [f64; 6] {
    debug_assert_eq!(fixed_values.len(), 5);
    let mut state = [0.0; 6];
    let mut fixed_iter = fixed_values.iter().copied();
    for index in 0..6 {
        if index == variable_index {
            state[index] = variable;
        } else {
            state[index] = fixed_iter
                .next()
                .expect("fixed_values must contain five coordinates");
        }
    }
    state
}

/// Scratch buffers reused across fixed-step integrator calls to avoid
/// repeated allocation inside the Poincare map loop.
struct FixedStepScratch {
    k_flat: Vec<f64>,
    y_stage: Vec<f64>,
    y_out: Vec<f64>,
}

impl FixedStepScratch {
    fn new() -> Self {
        Self {
            k_flat: vec![0.0; 13 * 6],
            y_stage: vec![0.0; 6],
            y_out: vec![0.0; 6],
        }
    }
}

fn propagate_one_fixed_step(
    state: &[f64; 6],
    dt: f64,
    order: u8,
    sys: &PolynomialSystem,
    scratch: &mut FixedStepScratch,
) -> LeibnizResult<[f64; 6]> {
    let mut rhs = |_: f64, y: &[f64], out: &mut [f64]| {
        let point: &[f64; 6] = y
            .try_into()
            .map_err(|_| LeibnizError::integration("fixed-step CM state must be 6D"))?;
        out.copy_from_slice(&hamiltonian_rhs(point, sys)?);
        Ok(())
    };

    advance_fixed_step(
        &mut rhs,
        0.0,
        state,
        dt,
        order,
        &mut scratch.k_flat,
        &mut scratch.y_stage,
        &mut scratch.y_out,
    )?;
    let mut out = [0.0; 6];
    out.copy_from_slice(&scratch.y_out);
    Ok(out)
}

fn propagate_one_symplectic_step(
    state: &[f64; 6],
    dt: f64,
    order: usize,
    c_omega: f64,
    sys: &PolynomialSystem,
) -> LeibnizResult<[f64; 6]> {
    let result = integrate_symplectic(state, &[0.0, dt], sys, order, c_omega)?;
    let n = result.states_flat.len();
    let tail = &result.states_flat[n - 6..n];
    let mut out = [0.0; 6];
    out.copy_from_slice(tail);
    Ok(out)
}

pub fn poincare_step(
    seed: [f64; 4],
    dt: f64,
    sys: &PolynomialSystem,
    method: CenterStepMethod,
    max_steps: usize,
    section_coord: CenterSectionCoord,
) -> LeibnizResult<Option<([f64; 4], f64)>> {
    if let CenterStepMethod::Symplectic { order, c_omega } = method {
        let order = SymplecticOrder::new(order)?;
        order.checked_stage_work(max_steps)?;
        order.validate_frequency(dt, c_omega)?;
    }
    let mut state_old = reduced_to_full_state(seed);
    let mut rhs_old = hamiltonian_rhs(&state_old, sys)?;
    let mut elapsed = 0.0;
    let mut scratch = FixedStepScratch::new();

    for _ in 0..max_steps {
        let state_new = match method {
            CenterStepMethod::Rk4 | CenterStepMethod::Rk6 | CenterStepMethod::Rk8 => {
                propagate_one_fixed_step(
                    &state_old,
                    dt,
                    method
                        .fixed_order()
                        .expect("BUG: Rk4/Rk6/Rk8 matched but fixed_order() returned None"),
                    sys,
                    &mut scratch,
                )?
            }
            CenterStepMethod::Symplectic { order, c_omega } => {
                propagate_one_symplectic_step(&state_old, dt, order, c_omega, sys)?
            }
        };

        let rhs_new = hamiltonian_rhs(&state_new, sys)?;
        if let Some(alpha) = detect_crossing(section_coord, &state_old, &state_new, &rhs_new) {
            let q2 = hermite_scalar(
                alpha,
                state_old[1],
                state_new[1],
                rhs_old[1],
                rhs_new[1],
                dt,
            );
            let p2 = hermite_scalar(
                alpha,
                state_old[4],
                state_new[4],
                rhs_old[4],
                rhs_new[4],
                dt,
            );
            let q3 = hermite_scalar(
                alpha,
                state_old[2],
                state_new[2],
                rhs_old[2],
                rhs_new[2],
                dt,
            );
            let p3 = hermite_scalar(
                alpha,
                state_old[5],
                state_new[5],
                rhs_old[5],
                rhs_new[5],
                dt,
            );
            let crossing_state = [0.0, q2, q3, 0.0, p2, p3];
            return Ok(Some((
                full_to_reduced_state(&crossing_state),
                elapsed + alpha * dt,
            )));
        }

        state_old = state_new;
        rhs_old = rhs_new;
        elapsed += dt;
    }

    Ok(None)
}

pub fn poincare_map(
    seeds: &[[f64; 4]],
    dt: f64,
    sys: &PolynomialSystem,
    method: CenterStepMethod,
    max_steps: usize,
    section_coord: CenterSectionCoord,
) -> LeibnizResult<Vec<Option<([f64; 4], f64)>>> {
    seeds
        .iter()
        .copied()
        .map(|seed| poincare_step(seed, dt, sys, method, max_steps, section_coord))
        .collect()
}

pub fn evaluate_energy(poly_h: &Poly, state: &[f64; 6], tables: &IndexTables) -> f64 {
    let point = [
        C64::new(state[0], 0.0),
        C64::new(state[1], 0.0),
        C64::new(state[2], 0.0),
        C64::new(state[3], 0.0),
        C64::new(state[4], 0.0),
        C64::new(state[5], 0.0),
    ];
    ops::evaluate(poly_h, &point, tables).re
}

pub(crate) fn solve_energy_constraint(ctx: &EnergySolveContext<'_>) -> Option<f64> {
    let mut residual = |x: f64| {
        let state = state_from_fixed_values(ctx.variable_index, ctx.fixed_values, x);
        evaluate_energy(ctx.poly_h, &state, ctx.tables) - ctx.h0
    };

    if residual(0.0) > 0.0 {
        return None;
    }

    let positive_bracket = expand_bracket(
        &mut residual,
        0.0,
        ctx.initial_guess,
        ctx.expand_factor,
        ctx.max_expand,
        |fa, fb| fa <= 0.0 && fb > 0.0,
        false,
    );
    if let Some((a, b)) = positive_bracket {
        return brent(&mut residual, a, b, ctx.xtol, 200);
    }

    if ctx.symmetric {
        let symmetric_bracket = expand_bracket(
            &mut residual,
            0.0,
            ctx.initial_guess,
            ctx.expand_factor,
            ctx.max_expand,
            |fa, fb| fa <= 0.0 && fb > 0.0,
            true,
        );
        if let Some((a, b)) = symmetric_bracket {
            return brent(&mut residual, a, b, ctx.xtol, 200);
        }
    }

    None
}

pub(crate) fn find_turning_point(
    coord: CenterSectionCoord,
    h0: f64,
    poly_h: &Poly,
    tables: &IndexTables,
    solve_opts: &CenterEnergySolveOptions,
) -> Option<f64> {
    let reduced_idx = coord.index();
    let full_index = CenterSectionCoord::full_index_from_reduced(reduced_idx);
    let fixed_values = fixed_values_excluding(&[0.0; 6], full_index);

    solve_energy_constraint(&EnergySolveContext {
        variable_index: full_index,
        fixed_values: &fixed_values,
        h0,
        poly_h,
        tables,
        initial_guess: solve_opts.initial_guess,
        expand_factor: solve_opts.expand_factor,
        max_expand: solve_opts.max_expand,
        symmetric: solve_opts.symmetric,
        xtol: solve_opts.xtol,
    })
}

pub(crate) fn lift_plane_to_center_manifold(ctx: &LiftContext<'_>) -> Option<[f64; 4]> {
    debug_assert_eq!(ctx.plane.len(), 2);
    let (i0, i1) = ctx.section_coord.plane_coords();
    let missing_reduced = ctx.section_coord.missing_reduced_index();

    let mut reduced = [0.0; 4];
    reduced[i0] = ctx.plane[0];
    reduced[i1] = ctx.plane[1];

    let full_state = [0.0, reduced[0], reduced[2], 0.0, reduced[1], reduced[3]];
    let fixed_values = fixed_values_excluding(
        &full_state,
        CenterSectionCoord::full_index_from_reduced(missing_reduced),
    );

    let missing_value = solve_energy_constraint(&EnergySolveContext {
        variable_index: CenterSectionCoord::full_index_from_reduced(missing_reduced),
        fixed_values: &fixed_values,
        h0: ctx.h0,
        poly_h: ctx.poly_h,
        tables: ctx.tables,
        initial_guess: ctx.initial_guess,
        expand_factor: ctx.expand_factor,
        max_expand: ctx.max_expand,
        symmetric: ctx.symmetric,
        xtol: ctx.xtol,
    })?;
    reduced[missing_reduced] = missing_value;
    Some(reduced)
}

pub fn plane_points_from_states(
    states: &[[f64; 4]],
    section_coord: CenterSectionCoord,
) -> Vec<[f64; 2]> {
    let (i0, i1) = section_coord.plane_coords();
    states.iter().map(|state| [state[i0], state[i1]]).collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::polynomial::{base::IndexTables, ops};

    fn harmonic_hamiltonian(max_deg: usize, tables: &IndexTables) -> Poly {
        let vars: Vec<Poly> = (0..6)
            .map(|i| ops::poly_variable(i, max_deg, tables))
            .collect();
        let mut h = ops::zero_list(max_deg, tables);
        for &idx in &[1usize, 2, 4, 5] {
            let sq = ops::multiply(&vars[idx], &vars[idx], max_deg, tables);
            ops::add_inplace(&mut h, &sq, C64::new(0.5, 0.0), None);
        }
        h
    }

    #[test]
    fn detect_crossing_uses_orientation_rule() {
        let old = [0.0, 0.1, 0.0, 0.0, -1.0, 0.0];
        let new = [0.0, -0.1, 0.0, 0.0, 1.0, 0.0];
        let rhs = [0.0, -2.0, 0.0, 0.0, 0.0, 0.0];
        assert!(detect_crossing(CenterSectionCoord::P2, &old, &new, &rhs).is_none());
    }

    #[test]
    fn solve_energy_constraint_finds_quadratic_root() {
        let tables = IndexTables::new(4);
        let h = harmonic_hamiltonian(4, &tables);
        let fixed_values = [0.0; 5];
        let ctx = EnergySolveContext {
            variable_index: 1,
            fixed_values: &fixed_values,
            h0: 0.5,
            poly_h: &h,
            tables: &tables,
            initial_guess: 1.0e-3,
            expand_factor: 2.0,
            max_expand: 40,
            symmetric: false,
            xtol: 1.0e-12,
        };
        let root = solve_energy_constraint(&ctx).unwrap();
        assert!((root - 1.0).abs() < 1.0e-10, "expected 1, got {root}");
    }
}
