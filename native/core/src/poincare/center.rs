use crate::errors::{LeibnizError, LeibnizResult};
use crate::integrators::fixed::advance_fixed_step;
use crate::integrators::symplectic::integrate_symplectic;
use crate::interpolation::hermite_scalar;
use crate::polynomial::algebra::C64;
use crate::polynomial::ops::{self, Poly};
use crate::polynomial::{IndexTables, PolynomialSystem};
use crate::rootfinding::{brent, expand_bracket};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SectionCoord {
    Q2,
    P2,
    Q3,
    P3,
}

impl SectionCoord {
    fn section_index(self) -> usize {
        match self {
            Self::Q2 => 1,
            Self::P2 => 4,
            Self::Q3 => 2,
            Self::P3 => 5,
        }
    }

    fn orientation_index(self) -> usize {
        match self {
            Self::Q2 => 4, // p2
            Self::P2 => 1, // dq2/dt
            Self::Q3 => 5, // p3
            Self::P3 => 2, // dq3/dt
        }
    }

    fn plane_coords(self) -> (usize, usize) {
        match self {
            Self::Q3 | Self::P3 => (0, 1), // (q2, p2)
            Self::Q2 | Self::P2 => (2, 3), // (q3, p3)
        }
    }

    fn missing_reduced_index(self) -> usize {
        match self {
            Self::Q3 => 3, // solve p3
            Self::P3 => 2, // solve q3
            Self::Q2 => 1, // solve p2
            Self::P2 => 0, // solve q2
        }
    }

    fn full_index_from_reduced(reduced_index: usize) -> usize {
        match reduced_index {
            0 => 1, // q2
            1 => 4, // p2
            2 => 2, // q3
            3 => 5, // p3
            _ => unreachable!("reduced CM index must be in 0..4"),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum CenterStepMethod {
    Rk4,
    Rk6,
    Rk8,
    Symplectic { order: usize, c_omega: f64 },
}

impl CenterStepMethod {
    fn fixed_order(self) -> Option<u8> {
        match self {
            Self::Rk4 => Some(4),
            Self::Rk6 => Some(6),
            Self::Rk8 => Some(8),
            Self::Symplectic { .. } => None,
        }
    }
}

#[inline]
pub fn hamiltonian_rhs(state: &[f64; 6], sys: &PolynomialSystem) -> [f64; 6] {
    let (dh_dq, dh_dp) = sys.eval_gradient(state);
    [
        dh_dp[0], dh_dp[1], dh_dp[2], -dh_dq[0], -dh_dq[1], -dh_dq[2],
    ]
}

#[inline]
pub fn detect_cm_crossing(
    section_coord: SectionCoord,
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

fn propagate_one_fixed_step(
    state: &[f64; 6],
    dt: f64,
    order: u8,
    sys: &PolynomialSystem,
    k_flat: &mut [f64],
    y_stage: &mut [f64],
    y_out: &mut [f64],
) -> LeibnizResult<[f64; 6]> {
    let mut rhs = |_: f64, y: &[f64], out: &mut [f64]| {
        let point: &[f64; 6] = y
            .try_into()
            .map_err(|_| LeibnizError::integration("fixed-step CM state must be 6D"))?;
        out.copy_from_slice(&hamiltonian_rhs(point, sys));
        Ok(())
    };

    advance_fixed_step(&mut rhs, 0.0, state, dt, order, k_flat, y_stage, y_out)?;
    let mut out = [0.0; 6];
    out.copy_from_slice(y_out);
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
    section_coord: SectionCoord,
) -> LeibnizResult<Option<([f64; 4], f64)>> {
    let mut state_old = reduced_to_full_state(seed);
    let mut rhs_old = hamiltonian_rhs(&state_old, sys);
    let mut elapsed = 0.0;

    let mut k_flat = vec![0.0; 13 * 6];
    let mut y_stage = vec![0.0; 6];
    let mut y_out = vec![0.0; 6];

    for _ in 0..max_steps {
        let state_new = match method {
            CenterStepMethod::Rk4 | CenterStepMethod::Rk6 | CenterStepMethod::Rk8 => {
                propagate_one_fixed_step(
                    &state_old,
                    dt,
                    method.fixed_order().unwrap(),
                    sys,
                    &mut k_flat,
                    &mut y_stage,
                    &mut y_out,
                )?
            }
            CenterStepMethod::Symplectic { order, c_omega } => {
                propagate_one_symplectic_step(&state_old, dt, order, c_omega, sys)?
            }
        };

        let rhs_new = hamiltonian_rhs(&state_new, sys);
        if let Some(alpha) = detect_cm_crossing(section_coord, &state_old, &state_new, &rhs_new) {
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
            return Ok(Some(([q2, p2, q3, p3], elapsed + alpha * dt)));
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
    section_coord: SectionCoord,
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

pub fn solve_energy_constraint(
    variable_index: usize,
    fixed_values: &[Option<f64>; 6],
    h0: f64,
    poly_h: &Poly,
    tables: &IndexTables,
    initial_guess: f64,
    expand_factor: f64,
    max_expand: usize,
    symmetric: bool,
    xtol: f64,
) -> Option<f64> {
    let mut residual = |x: f64| {
        let mut state = [0.0; 6];
        for i in 0..6 {
            if let Some(v) = fixed_values[i] {
                state[i] = v;
            }
        }
        state[variable_index] = x;
        evaluate_energy(poly_h, &state, tables) - h0
    };

    if residual(0.0) > 0.0 {
        return None;
    }

    let positive_bracket = expand_bracket(
        &mut residual,
        0.0,
        initial_guess,
        expand_factor,
        max_expand,
        |fa, fb| fa <= 0.0 && fb > 0.0,
        false,
    );
    if let Some((a, b)) = positive_bracket {
        return brent(&mut residual, a, b, xtol, 200);
    }

    if symmetric {
        let symmetric_bracket = expand_bracket(
            &mut residual,
            0.0,
            initial_guess,
            expand_factor,
            max_expand,
            |fa, fb| fa <= 0.0 && fb > 0.0,
            true,
        );
        if let Some((a, b)) = symmetric_bracket {
            return brent(&mut residual, a, b, xtol, 200);
        }
    }

    None
}

pub fn find_turning_point(
    coord: SectionCoord,
    h0: f64,
    poly_h: &Poly,
    tables: &IndexTables,
    initial_guess: f64,
    expand_factor: f64,
    max_expand: usize,
    symmetric: bool,
    xtol: f64,
) -> Option<f64> {
    let reduced_idx = match coord {
        SectionCoord::Q2 => 0,
        SectionCoord::P2 => 1,
        SectionCoord::Q3 => 2,
        SectionCoord::P3 => 3,
    };
    let full_index = SectionCoord::full_index_from_reduced(reduced_idx);
    let mut fixed = [None; 6];
    fixed[0] = Some(0.0);
    fixed[3] = Some(0.0);
    for reduced in 0..4 {
        if reduced != reduced_idx {
            fixed[SectionCoord::full_index_from_reduced(reduced)] = Some(0.0);
        }
    }

    solve_energy_constraint(
        full_index,
        &fixed,
        h0,
        poly_h,
        tables,
        initial_guess,
        expand_factor,
        max_expand,
        symmetric,
        xtol,
    )
}

pub fn lift_plane_to_center_manifold(
    plane: [f64; 2],
    section_coord: SectionCoord,
    h0: f64,
    poly_h: &Poly,
    tables: &IndexTables,
    initial_guess: f64,
    expand_factor: f64,
    max_expand: usize,
    symmetric: bool,
    xtol: f64,
) -> Option<[f64; 4]> {
    let (i0, i1) = section_coord.plane_coords();
    let missing_reduced = section_coord.missing_reduced_index();

    let mut reduced = [0.0; 4];
    reduced[i0] = plane[0];
    reduced[i1] = plane[1];
    // section coordinate is fixed to zero by construction

    let mut fixed = [None; 6];
    fixed[0] = Some(0.0);
    fixed[3] = Some(0.0);
    for reduced_idx in 0..4 {
        let full_idx = SectionCoord::full_index_from_reduced(reduced_idx);
        if reduced_idx == missing_reduced {
            fixed[full_idx] = None;
        } else {
            fixed[full_idx] = Some(reduced[reduced_idx]);
        }
    }

    let missing_value = solve_energy_constraint(
        SectionCoord::full_index_from_reduced(missing_reduced),
        &fixed,
        h0,
        poly_h,
        tables,
        initial_guess,
        expand_factor,
        max_expand,
        symmetric,
        xtol,
    )?;
    reduced[missing_reduced] = missing_value;
    Some(reduced)
}

pub fn plane_points_from_states(states: &[[f64; 4]], section_coord: SectionCoord) -> Vec<[f64; 2]> {
    let (i0, i1) = section_coord.plane_coords();
    states.iter().map(|state| [state[i0], state[i1]]).collect()
}

#[allow(dead_code)]
pub fn reduced_state_from_full(state: &[f64; 6]) -> [f64; 4] {
    full_to_reduced_state(state)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::polynomial::base::IndexTables;
    use crate::polynomial::ops;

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
        assert!(detect_cm_crossing(SectionCoord::P2, &old, &new, &rhs).is_none());
    }

    #[test]
    fn solve_energy_constraint_finds_quadratic_root() {
        let tables = IndexTables::new(4);
        let h = harmonic_hamiltonian(4, &tables);
        let mut fixed = [Some(0.0); 6];
        fixed[1] = None; // solve q2
        let root =
            solve_energy_constraint(1, &fixed, 0.5, &h, &tables, 1.0e-3, 2.0, 40, false, 1.0e-12)
                .unwrap();
        assert!((root - 1.0).abs() < 1.0e-10, "expected 1, got {root}");
    }
}
