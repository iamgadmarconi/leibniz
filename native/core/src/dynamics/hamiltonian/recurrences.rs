/// Polynomial recurrence builders for CR3BP Hamiltonian assembly.
///
/// Owns the T (Chebyshev), R (Lindstedt-Poincare auxiliary), and A (Legendre)
/// polynomial families built via classical three-term recurrences. These are
/// the building blocks consumed by `assembly.rs` to form the full Hamiltonian.
use crate::math::polynomial::algebra::C64;
use crate::math::polynomial::{
    base::IndexTables,
    ops::{self, Poly},
};

fn build_position_basis(max_degree: usize, tables: &IndexTables) -> [Poly; 3] {
    std::array::from_fn(|axis| ops::poly_variable(axis, max_degree, tables))
}

/// rho^2 = x^2 + y^2 + z^2, used by all three recurrence families.
fn build_rho_squared(position: &[Poly; 3], max_degree: usize, tables: &IndexTables) -> Poly {
    let one = C64::new(1.0, 0.0);
    let x2 = ops::multiply(&position[0], &position[0], max_degree, tables);
    let y2 = ops::multiply(&position[1], &position[1], max_degree, tables);
    let z2 = ops::multiply(&position[2], &position[2], max_degree, tables);
    let mut r = ops::zero_list(max_degree, tables);
    ops::add_inplace(&mut r, &x2, one, None);
    ops::add_inplace(&mut r, &y2, one, None);
    ops::add_inplace(&mut r, &z2, one, None);
    r
}

// ---------------------------------------------------------------------------
// Chebyshev T_n for collinear inverse-distance expansions
// ---------------------------------------------------------------------------

/// Compute Chebyshev polynomials T_0 .. T_{max_degree} via the recurrence
///   T_0 = 1,  T_1 = x,
///   T_n = ((2n-1)/n) x T_{n-1} - ((n-1)/n) rho^2 T_{n-2}
/// where rho^2 = x^2 + y^2 + z^2.
fn build_t_recurrence_with_basis(
    position: &[Poly; 3],
    max_degree: usize,
    tables: &IndexTables,
) -> Vec<Poly> {
    let one = C64::new(1.0, 0.0);
    let mut ts: Vec<Poly> = Vec::with_capacity(max_degree + 1);

    // T_0 = 1
    let mut t0 = ops::zero_list(max_degree, tables);
    if !t0[0].is_empty() {
        t0[0][0] = one;
    }
    ts.push(t0);

    if max_degree == 0 {
        return ts;
    }

    // T_1 = x
    ts.push(position[0].clone());

    if max_degree < 2 {
        return ts;
    }

    let rho2 = build_rho_squared(position, max_degree, tables);

    for n in 2..=max_degree {
        let nf = n as f64;
        let a = C64::new((2.0 * nf - 1.0) / nf, 0.0);
        let b = C64::new((nf - 1.0) / nf, 0.0);

        let x_tn1 = ops::multiply(&position[0], &ts[n - 1], max_degree, tables);
        let rho2_tn2 = ops::multiply(&rho2, &ts[n - 2], max_degree, tables);

        let mut tn = ops::zero_list(max_degree, tables);
        ops::add_inplace(&mut tn, &x_tn1, a, None);
        ops::add_inplace(&mut tn, &rho2_tn2, -b, None);
        ts.push(tn);
    }
    ts
}

pub(super) fn build_t_recurrence(max_degree: usize, tables: &IndexTables) -> Vec<Poly> {
    let position = build_position_basis(max_degree, tables);
    build_t_recurrence_with_basis(&position, max_degree, tables)
}

// ---------------------------------------------------------------------------
// Auxiliary R_n for Lindstedt-Poincare
// ---------------------------------------------------------------------------

/// R_n polynomials with recurrence
///   R_0 = -1,  R_1 = -3x,
///   R_n = ((2n+3)/(n+2)) x R_{n-1} - ((2n+2)/(n+2)) T_n - ((n+1)/(n+2)) rho^2 R_{n-2}
fn build_r_recurrence_with_basis(
    position: &[Poly; 3],
    poly_t: &[Poly],
    max_degree: usize,
    tables: &IndexTables,
) -> Vec<Poly> {
    let mut rs: Vec<Poly> = Vec::with_capacity(max_degree + 1);

    // R_0 = -1
    let mut r0 = ops::zero_list(max_degree, tables);
    if !r0[0].is_empty() {
        r0[0][0] = C64::new(-1.0, 0.0);
    }
    rs.push(r0);

    if max_degree == 0 {
        return rs;
    }

    // R_1 = -3x
    let mut r1 = ops::zero_list(max_degree, tables);
    ops::add_inplace(&mut r1, &position[0], C64::new(-3.0, 0.0), None);
    rs.push(r1);

    if max_degree < 2 {
        return rs;
    }

    let rho2 = build_rho_squared(position, max_degree, tables);

    for n in 2..=max_degree {
        let nf = n as f64;
        let c1 = C64::new((2.0 * nf + 3.0) / (nf + 2.0), 0.0);
        let c2 = C64::new((2.0 * nf + 2.0) / (nf + 2.0), 0.0);
        let c3 = C64::new((nf + 1.0) / (nf + 2.0), 0.0);

        let x_rn1 = ops::multiply(&position[0], &rs[n - 1], max_degree, tables);
        let rho2_rn2 = ops::multiply(&rho2, &rs[n - 2], max_degree, tables);

        let mut rn = ops::zero_list(max_degree, tables);
        ops::add_inplace(&mut rn, &x_rn1, c1, None);
        ops::add_inplace(&mut rn, &poly_t[n], -c2, None);
        ops::add_inplace(&mut rn, &rho2_rn2, -c3, None);
        rs.push(rn);
    }
    rs
}

pub(super) fn build_r_recurrence(max_degree: usize, tables: &IndexTables) -> Vec<Poly> {
    let position = build_position_basis(max_degree, tables);
    let poly_t = build_t_recurrence_with_basis(&position, max_degree, tables);
    build_r_recurrence_with_basis(&position, &poly_t, max_degree, tables)
}

// ---------------------------------------------------------------------------
// Legendre-type A_n for triangular points
// ---------------------------------------------------------------------------

/// Legendre-type polynomials A_n for inverse-distance expansions around L4/L5.
///   A_0 = 1,  A_1 = d_x*x + d_y*y,
///   A_{n+1} = ((2n+1)/(n+1)) dot*A_n - (n/(n+1)) rho^2*A_{n-1}
fn build_a_recurrence_with_basis(
    position: &[Poly; 3],
    direction: (f64, f64),
    max_degree: usize,
    tables: &IndexTables,
) -> Vec<Poly> {
    let (d_x, d_y) = direction;
    let one = C64::new(1.0, 0.0);
    let mut as_: Vec<Poly> = Vec::with_capacity(max_degree + 1);

    // A_0 = 1
    let mut a0 = ops::zero_list(max_degree, tables);
    if !a0[0].is_empty() {
        a0[0][0] = one;
    }
    as_.push(a0);

    if max_degree == 0 {
        return as_;
    }

    // A_1 = d_x*x + d_y*y
    let mut a1 = ops::zero_list(max_degree, tables);
    if d_x != 0.0 {
        ops::add_inplace(&mut a1, &position[0], C64::new(d_x, 0.0), None);
    }
    if d_y != 0.0 {
        ops::add_inplace(&mut a1, &position[1], C64::new(d_y, 0.0), None);
    }
    as_.push(a1);

    if max_degree < 2 {
        return as_;
    }

    // dot product polynomial = d_x*x + d_y*y
    let mut dot = ops::zero_list(max_degree, tables);
    if d_x != 0.0 {
        ops::add_inplace(&mut dot, &position[0], C64::new(d_x, 0.0), None);
    }
    if d_y != 0.0 {
        ops::add_inplace(&mut dot, &position[1], C64::new(d_y, 0.0), None);
    }

    let rho2 = build_rho_squared(position, max_degree, tables);

    for n in 1..max_degree {
        let nf = n as f64;
        let c1 = C64::new((2.0 * nf + 1.0) / (nf + 1.0), 0.0);
        let c2 = C64::new(nf / (nf + 1.0), 0.0);

        let dot_an = ops::multiply(&dot, &as_[n], max_degree, tables);
        let rho2_an1 = ops::multiply(&rho2, &as_[n - 1], max_degree, tables);

        let mut an1 = ops::zero_list(max_degree, tables);
        ops::add_inplace(&mut an1, &dot_an, c1, None);
        ops::add_inplace(&mut an1, &rho2_an1, -c2, None);
        as_.push(an1);
    }

    as_
}

pub(super) fn build_a_recurrence(
    direction: (f64, f64),
    max_degree: usize,
    tables: &IndexTables,
) -> Vec<Poly> {
    let position = build_position_basis(max_degree, tables);
    build_a_recurrence_with_basis(&position, direction, max_degree, tables)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{dynamics::hamiltonian::COEFF_ZERO_TOL, math::polynomial::base::encode_multiindex};

    #[test]
    fn t_recurrence_builds_identity_seed_terms() {
        let tables = IndexTables::new(3);
        let ts = build_t_recurrence(3, &tables);

        assert!((ts[0][0][0] - C64::new(1.0, 0.0)).norm() < COEFF_ZERO_TOL);

        let x = [1, 0, 0, 0, 0, 0];
        let idx = encode_multiindex(&x, 1, &tables).unwrap();
        assert!((ts[1][1][idx] - C64::new(1.0, 0.0)).norm() < COEFF_ZERO_TOL);
    }

    #[test]
    fn r_recurrence_builds_expected_linear_seed() {
        let tables = IndexTables::new(2);
        let rs = build_r_recurrence(2, &tables);

        assert!((rs[0][0][0] - C64::new(-1.0, 0.0)).norm() < COEFF_ZERO_TOL);

        let x = [1, 0, 0, 0, 0, 0];
        let idx = encode_multiindex(&x, 1, &tables).unwrap();
        assert!((rs[1][1][idx] - C64::new(-3.0, 0.0)).norm() < COEFF_ZERO_TOL);
    }

    #[test]
    fn a_recurrence_builds_directional_linear_seed() {
        let tables = IndexTables::new(2);
        let as_ = build_a_recurrence((0.5, -0.25), 2, &tables);

        let x = [1, 0, 0, 0, 0, 0];
        let y = [0, 1, 0, 0, 0, 0];
        let x_idx = encode_multiindex(&x, 1, &tables).unwrap();
        let y_idx = encode_multiindex(&y, 1, &tables).unwrap();

        assert!((as_[1][1][x_idx] - C64::new(0.5, 0.0)).norm() < COEFF_ZERO_TOL);
        assert!((as_[1][1][y_idx] - C64::new(-0.25, 0.0)).norm() < COEFF_ZERO_TOL);
    }
}
