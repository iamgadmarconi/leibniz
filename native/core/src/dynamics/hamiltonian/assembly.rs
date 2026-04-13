/// Hamiltonian assembly from polynomial building blocks.
///
/// Combines kinetic energy, gravitational potential, and Coriolis rotation
/// terms into the complete CR3BP rotating-frame Hamiltonian for both
/// collinear (L1-L3) and triangular (L4-L5) libration points.
use super::point::{CollinearPointData, TriangularPointData};
use super::recurrences::{build_a_recurrence, build_r_recurrence, build_t_recurrence};
use crate::math::polynomial::algebra::C64;
use crate::math::polynomial::base::IndexTables;
use crate::math::polynomial::ops::{self, Poly};

// ---------------------------------------------------------------------------
// Kinetic and rotational terms
// ---------------------------------------------------------------------------

/// T = (1/2)(px^2 + py^2 + pz^2)
pub(super) fn build_kinetic_hamiltonian(
    poly_px: &Poly,
    poly_py: &Poly,
    poly_pz: &Poly,
    max_degree: usize,
    tables: &IndexTables,
) -> Poly {
    let half = C64::new(0.5, 0.0);
    let mut ke = ops::zero_list(max_degree, tables);
    for p in &[poly_px, poly_py, poly_pz] {
        let sq = ops::multiply(p, p, max_degree, tables);
        ops::add_inplace(&mut ke, &sq, half, None);
    }
    ke
}

/// Coriolis: C = y*px - x*py
pub(super) fn build_rotational_terms(
    poly_x: &Poly,
    poly_y: &Poly,
    poly_px: &Poly,
    poly_py: &Poly,
    max_degree: usize,
    tables: &IndexTables,
) -> Poly {
    let one = C64::new(1.0, 0.0);
    let mut rot = ops::zero_list(max_degree, tables);
    let ypx = ops::multiply(poly_y, poly_px, max_degree, tables);
    ops::add_inplace(&mut rot, &ypx, one, None);
    let xpy = ops::multiply(poly_x, poly_py, max_degree, tables);
    ops::add_inplace(&mut rot, &xpy, -one, None);
    rot
}

// ---------------------------------------------------------------------------
// Gravitational potential for collinear points
// ---------------------------------------------------------------------------

/// U = -sum_{n>=2} c_n T_n
pub(super) fn build_potential_hamiltonian(
    poly_t: &[Poly],
    point: &CollinearPointData,
    max_degree: usize,
    tables: &IndexTables,
) -> Poly {
    let mut poly_u = ops::zero_list(max_degree, tables);
    for n in 2..=max_degree {
        if n < poly_t.len() {
            let cn = point.cn(n);
            ops::add_inplace(&mut poly_u, &poly_t[n], C64::new(-cn, 0.0), None);
        }
    }
    poly_u
}

// ---------------------------------------------------------------------------
// Complete Hamiltonian assembly
// ---------------------------------------------------------------------------

/// Build H = T + U + C for a collinear libration point, truncated to `max_degree`.
///
/// For triangular points, call with `TriangularPointData` which uses the
/// Legendre A_n expansion instead of Chebyshev T_n.
pub(super) fn assemble_cr3bp_hamiltonian_collinear(
    point: &CollinearPointData,
    max_degree: usize,
) -> Poly {
    let tables = IndexTables::new(max_degree);
    let one = C64::new(1.0, 0.0);

    let vars: Vec<Poly> = (0..6)
        .map(|i| ops::poly_variable(i, max_degree, &tables))
        .collect();
    let (poly_x, poly_y, poly_z) = (&vars[0], &vars[1], &vars[2]);
    let (poly_px, poly_py, poly_pz) = (&vars[3], &vars[4], &vars[5]);

    let mut h = ops::zero_list(max_degree, &tables);

    let ke = build_kinetic_hamiltonian(poly_px, poly_py, poly_pz, max_degree, &tables);
    ops::add_inplace(&mut h, &ke, one, None);

    let rot = build_rotational_terms(poly_x, poly_y, poly_px, poly_py, max_degree, &tables);
    ops::add_inplace(&mut h, &rot, one, None);

    let ts = build_t_recurrence(poly_x, poly_y, poly_z, max_degree, &tables);
    let u = build_potential_hamiltonian(&ts, point, max_degree, &tables);
    ops::add_inplace(&mut h, &u, one, None);

    // Remove constant term (equilibrium energy)
    if !h[0].is_empty() {
        h[0][0] = C64::new(0.0, 0.0);
    }
    h
}

/// Build H for a triangular libration point (L4 or L5), truncated to `max_degree`.
pub(super) fn assemble_cr3bp_hamiltonian_triangular(
    point: &TriangularPointData,
    max_degree: usize,
) -> Poly {
    let tables = IndexTables::new(max_degree);
    let one = C64::new(1.0, 0.0);
    let mu = point.mu;
    let sgn = point.sign;

    let vars: Vec<Poly> = (0..6)
        .map(|i| ops::poly_variable(i, max_degree, &tables))
        .collect();
    let (poly_x, poly_y, poly_z) = (&vars[0], &vars[1], &vars[2]);
    let (poly_px, poly_py, poly_pz) = (&vars[3], &vars[4], &vars[5]);

    let mut h = ops::zero_list(max_degree, &tables);

    // Kinetic energy
    let ke = build_kinetic_hamiltonian(poly_px, poly_py, poly_pz, max_degree, &tables);
    ops::add_inplace(&mut h, &ke, one, None);

    // Coriolis
    let rot = build_rotational_terms(poly_x, poly_y, poly_px, poly_py, max_degree, &tables);
    ops::add_inplace(&mut h, &rot, one, None);

    // Linear terms: (1/2 - mu)*x - sgn*sqrt(3)/2 * y
    let mut lin = ops::zero_list(max_degree, &tables);
    ops::add_inplace(&mut lin, poly_x, C64::new(0.5 - mu, 0.0), None);
    ops::add_inplace(
        &mut lin,
        poly_y,
        C64::new(-sgn * (3.0_f64).sqrt() / 2.0, 0.0),
        None,
    );
    ops::add_inplace(&mut h, &lin, one, None);

    // Inverse distance expansions
    let sqrt3_half = (3.0_f64).sqrt() / 2.0;
    let (d_sx, d_sy) = (0.5, sgn * sqrt3_half);
    let (d_jx, d_jy) = (-0.5, sgn * sqrt3_half);

    let poly_a_s =
        build_a_recurrence(poly_x, poly_y, poly_z, d_sx, d_sy, max_degree, &tables);
    let poly_a_j =
        build_a_recurrence(poly_x, poly_y, poly_z, d_jx, d_jy, max_degree, &tables);

    let mut inv_r_s = ops::zero_list(max_degree, &tables);
    let mut inv_r_j = ops::zero_list(max_degree, &tables);
    for n in 0..poly_a_s.len().min(max_degree + 1) {
        ops::add_inplace(&mut inv_r_s, &poly_a_s[n], one, None);
    }
    for n in 0..poly_a_j.len().min(max_degree + 1) {
        ops::add_inplace(&mut inv_r_j, &poly_a_j[n], one, None);
    }

    // Potential: -(1-mu)/r_S - mu/r_J
    let mut u = ops::zero_list(max_degree, &tables);
    ops::add_inplace(&mut u, &inv_r_s, C64::new(-(1.0 - mu), 0.0), None);
    ops::add_inplace(&mut u, &inv_r_j, C64::new(-mu, 0.0), None);
    ops::add_inplace(&mut h, &u, one, None);

    // Remove constant term
    if !h[0].is_empty() {
        h[0][0] = C64::new(0.0, 0.0);
    }
    h
}

/// Unified CR3BP Hamiltonian assembly dispatching on point type.
///
/// This is the single public entry point for callers outside the module.
pub fn assemble_cr3bp_hamiltonian(
    point: &super::point::LibrationPoint,
    max_degree: usize,
) -> Poly {
    match point {
        super::point::LibrationPoint::Collinear(data) => {
            assemble_cr3bp_hamiltonian_collinear(data, max_degree)
        }
        super::point::LibrationPoint::Triangular(data) => {
            assemble_cr3bp_hamiltonian_triangular(data, max_degree)
        }
    }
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

    let vars: Vec<Poly> = (0..3)
        .map(|i| ops::poly_variable(i, max_degree, &tables))
        .collect();
    let (poly_x, poly_y, poly_z) = (&vars[0], &vars[1], &vars[2]);

    let ts = build_t_recurrence(poly_x, poly_y, poly_z, max_degree, &tables);
    let rs = build_r_recurrence(poly_x, poly_y, poly_z, &ts, max_degree, &tables);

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

    let rhs_y = ops::multiply(poly_y, &sum_yz, max_degree, &tables);
    let rhs_z = ops::multiply(poly_z, &sum_yz, max_degree, &tables);

    (rhs_x, rhs_y, rhs_z)
}
