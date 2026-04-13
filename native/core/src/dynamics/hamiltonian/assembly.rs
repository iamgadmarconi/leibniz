/// Hamiltonian assembly from polynomial building blocks.
///
/// Combines kinetic energy, gravitational potential, and Coriolis rotation
/// terms into the complete CR3BP rotating-frame Hamiltonian for both
/// collinear (L1-L3) and triangular (L4-L5) libration points.
use super::point::{CollinearPointData, LibrationPoint, TriangularPointData};
use super::recurrences::{build_a_recurrence, build_r_recurrence, build_t_recurrence};
use crate::math::polynomial::{
    algebra::C64,
    base::IndexTables,
    ops::{self, Poly},
};

fn build_canonical_basis(max_degree: usize, tables: &IndexTables) -> ([Poly; 3], [Poly; 3]) {
    let position = std::array::from_fn(|axis| ops::poly_variable(axis, max_degree, tables));
    let momentum = std::array::from_fn(|axis| ops::poly_variable(axis + 3, max_degree, tables));
    (position, momentum)
}

// ---------------------------------------------------------------------------
// Kinetic and rotational terms
// ---------------------------------------------------------------------------

/// T = (1/2)(px^2 + py^2 + pz^2)
pub(super) fn build_kinetic_hamiltonian(max_degree: usize, tables: &IndexTables) -> Poly {
    let half = C64::new(0.5, 0.0);
    let (_, momentum) = build_canonical_basis(max_degree, tables);
    let mut ke = ops::zero_list(max_degree, tables);
    for p in &momentum {
        let sq = ops::multiply(p, p, max_degree, tables);
        ops::add_inplace(&mut ke, &sq, half, None);
    }
    ke
}

/// Coriolis: C = y*px - x*py
pub(super) fn build_rotational_terms(max_degree: usize, tables: &IndexTables) -> Poly {
    let one = C64::new(1.0, 0.0);
    let (position, momentum) = build_canonical_basis(max_degree, tables);
    let mut rot = ops::zero_list(max_degree, tables);
    let ypx = ops::multiply(&position[1], &momentum[0], max_degree, tables);
    ops::add_inplace(&mut rot, &ypx, one, None);
    let xpy = ops::multiply(&position[0], &momentum[1], max_degree, tables);
    ops::add_inplace(&mut rot, &xpy, -one, None);
    rot
}

// ---------------------------------------------------------------------------
// Gravitational potential for collinear points
// ---------------------------------------------------------------------------

/// U = -sum_{n>=2} c_n T_n
fn build_collinear_potential_hamiltonian(
    point: &CollinearPointData,
    max_degree: usize,
    tables: &IndexTables,
) -> Poly {
    let poly_t = build_t_recurrence(max_degree, tables);
    let mut poly_u = ops::zero_list(max_degree, tables);
    for n in 2..=max_degree {
        if n < poly_t.len() {
            let cn = point.cn(n);
            ops::add_inplace(&mut poly_u, &poly_t[n], C64::new(-cn, 0.0), None);
        }
    }
    poly_u
}

fn build_triangular_potential_hamiltonian(
    point: &TriangularPointData,
    max_degree: usize,
    tables: &IndexTables,
) -> Poly {
    let (position, _) = build_canonical_basis(max_degree, tables);
    let mu = point.mu;
    let sgn = point.sign;

    let mut potential = ops::zero_list(max_degree, tables);
    ops::add_inplace(&mut potential, &position[0], C64::new(0.5 - mu, 0.0), None);
    ops::add_inplace(
        &mut potential,
        &position[1],
        C64::new(-sgn * (3.0_f64).sqrt() / 2.0, 0.0),
        None,
    );

    let sqrt3_half = (3.0_f64).sqrt() / 2.0;
    let inv_r_s = build_a_recurrence((0.5, sgn * sqrt3_half), max_degree, tables);
    let inv_r_j = build_a_recurrence((-0.5, sgn * sqrt3_half), max_degree, tables);

    for term in inv_r_s.iter().take(max_degree + 1) {
        ops::add_inplace(&mut potential, term, C64::new(-(1.0 - mu), 0.0), None);
    }
    for term in inv_r_j.iter().take(max_degree + 1) {
        ops::add_inplace(&mut potential, term, C64::new(-mu, 0.0), None);
    }
    potential
}

pub(super) fn build_potential_hamiltonian(
    point: &LibrationPoint,
    max_degree: usize,
    tables: &IndexTables,
) -> Poly {
    match point {
        LibrationPoint::Collinear(data) => {
            build_collinear_potential_hamiltonian(data, max_degree, tables)
        }
        LibrationPoint::Triangular(data) => {
            build_triangular_potential_hamiltonian(data, max_degree, tables)
        }
    }
}

// ---------------------------------------------------------------------------
// Complete Hamiltonian assembly
// ---------------------------------------------------------------------------
fn assemble_components(
    kinetic: &Poly,
    potential: &Poly,
    rotation: &Poly,
    max_degree: usize,
    tables: &IndexTables,
) -> Poly {
    let one = C64::new(1.0, 0.0);

    let mut h = ops::zero_list(max_degree, tables);
    ops::add_inplace(&mut h, kinetic, one, None);
    ops::add_inplace(&mut h, rotation, one, None);
    ops::add_inplace(&mut h, potential, one, None);

    if !h[0].is_empty() {
        h[0][0] = C64::new(0.0, 0.0);
    }
    h
}

/// Unified CR3BP Hamiltonian assembly dispatching on point type.
///
/// This is the single public entry point for callers outside the module.
pub fn assemble_cr3bp_hamiltonian(point: &LibrationPoint, max_degree: usize) -> Poly {
    let tables = IndexTables::new(max_degree);
    let kinetic = build_kinetic_hamiltonian(max_degree, &tables);
    let rotation = build_rotational_terms(max_degree, &tables);
    let potential = build_potential_hamiltonian(point, max_degree, &tables);
    assemble_components(&kinetic, &potential, &rotation, max_degree, &tables)
}

// ---------------------------------------------------------------------------
// Lindstedt-Poincare RHS polynomials
// ---------------------------------------------------------------------------

/// Compute the LP right-hand side polynomials (rhs_x, rhs_y, rhs_z).
pub(super) fn build_lindstedt_poincare_rhs(
    point: &CollinearPointData,
    max_degree: usize,
) -> (Poly, Poly, Poly) {
    let tables = IndexTables::new(max_degree);
    let (position, _) = build_canonical_basis(max_degree, &tables);
    let ts = build_t_recurrence(max_degree, &tables);
    let rs = build_r_recurrence(max_degree, &tables);

    let mut rhs_x = ops::zero_list(max_degree, &tables);
    let mut sum_yz = ops::zero_list(max_degree, &tables);

    for n in 2..=max_degree {
        let cn1 = point.cn(n + 1);
        let coeff = cn1 * (n + 1) as f64;
        if n < ts.len() {
            ops::add_inplace(&mut rhs_x, &ts[n], C64::new(coeff, 0.0), None);
        }
        if n >= 1 && (n - 1) < rs.len() {
            ops::add_inplace(&mut sum_yz, &rs[n - 1], C64::new(cn1, 0.0), None);
        }
    }

    let rhs_y = ops::multiply(&position[1], &sum_yz, max_degree, &tables);
    let rhs_z = ops::multiply(&position[2], &sum_yz, max_degree, &tables);

    (rhs_x, rhs_y, rhs_z)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dynamics::hamiltonian::COEFF_ZERO_TOL;

    fn sample_collinear_point() -> LibrationPoint {
        LibrationPoint::Collinear(CollinearPointData {
            mu: 0.01215,
            gamma: 0.15,
            sign: 1.0,
            a: -0.8,
            cn_coeffs: vec![0.0, 0.0, 1.25, -0.5, 0.2],
            linear_modes: (0.0, 0.0, 0.0),
            nf_transform: [[C64::new(0.0, 0.0); 6]; 6],
            nf_transform_inv: [[C64::new(0.0, 0.0); 6]; 6],
        })
    }

    #[test]
    fn kinetic_hamiltonian_has_half_weight_on_squared_momenta() {
        let tables = IndexTables::new(2);
        let kinetic = build_kinetic_hamiltonian(2, &tables);
        let point = [
            C64::new(0.0, 0.0),
            C64::new(0.0, 0.0),
            C64::new(0.0, 0.0),
            C64::new(2.0, 0.0),
            C64::new(-4.0, 0.0),
            C64::new(1.0, 0.0),
        ];
        let value = ops::evaluate(&kinetic, &point, &tables);
        assert!((value - C64::new(10.5, 0.0)).norm() < COEFF_ZERO_TOL);
    }

    #[test]
    fn rotational_terms_match_coriolis_form() {
        let tables = IndexTables::new(2);
        let rotation = build_rotational_terms(2, &tables);
        let point = [
            C64::new(3.0, 0.0),
            C64::new(-2.0, 0.0),
            C64::new(0.0, 0.0),
            C64::new(5.0, 0.0),
            C64::new(7.0, 0.0),
            C64::new(0.0, 0.0),
        ];
        let value = ops::evaluate(&rotation, &point, &tables);
        assert!((value - C64::new(-31.0, 0.0)).norm() < COEFF_ZERO_TOL);
    }

    #[test]
    fn assembled_hamiltonian_clears_equilibrium_constant() {
        let point = sample_collinear_point();
        let h = assemble_cr3bp_hamiltonian(&point, 4);
        assert!(h[0][0].norm() < COEFF_ZERO_TOL);
    }
}
