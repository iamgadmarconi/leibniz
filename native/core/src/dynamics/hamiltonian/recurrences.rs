/// Polynomial recurrence builders for CR3BP Hamiltonian construction.
///
/// Owns the T (Chebyshev), R (Lindstedt-Poincare auxiliary), and A (Legendre)
/// polynomial families built via classical three-term recurrences. These are
/// the building blocks consumed by `assembly.rs` to form the full Hamiltonian.
use crate::math::polynomial::algebra::C64;
use crate::math::polynomial::ops::{self, Poly};
use crate::math::polynomial::base::IndexTables;

/// rho^2 = x^2 + y^2 + z^2, used by all three recurrence families.
fn build_rho_squared(
    poly_x: &Poly,
    poly_y: &Poly,
    poly_z: &Poly,
    max_degree: usize,
    tables: &IndexTables,
) -> Poly {
    let one = C64::new(1.0, 0.0);
    let x2 = ops::multiply(poly_x, poly_x, max_degree, tables);
    let y2 = ops::multiply(poly_y, poly_y, max_degree, tables);
    let z2 = ops::multiply(poly_z, poly_z, max_degree, tables);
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
pub(super) fn build_t_recurrence(
    poly_x: &Poly,
    poly_y: &Poly,
    poly_z: &Poly,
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
    ts.push(poly_x.clone());

    if max_degree < 2 {
        return ts;
    }

    let rho2 = build_rho_squared(poly_x, poly_y, poly_z, max_degree, tables);

    for n in 2..=max_degree {
        let nf = n as f64;
        let a = C64::new((2.0 * nf - 1.0) / nf, 0.0);
        let b = C64::new((nf - 1.0) / nf, 0.0);

        let x_tn1 = ops::multiply(poly_x, &ts[n - 1], max_degree, tables);
        let rho2_tn2 = ops::multiply(&rho2, &ts[n - 2], max_degree, tables);

        let mut tn = ops::zero_list(max_degree, tables);
        ops::add_inplace(&mut tn, &x_tn1, a, None);
        ops::add_inplace(&mut tn, &rho2_tn2, -b, None);
        ts.push(tn);
    }
    ts
}

// ---------------------------------------------------------------------------
// Auxiliary R_n for Lindstedt-Poincare
// ---------------------------------------------------------------------------

/// R_n polynomials with recurrence
///   R_0 = -1,  R_1 = -3x,
///   R_n = ((2n+3)/(n+2)) x R_{n-1} - ((2n+2)/(n+2)) T_n - ((n+1)/(n+2)) rho^2 R_{n-2}
pub(super) fn build_r_recurrence(
    poly_x: &Poly,
    poly_y: &Poly,
    poly_z: &Poly,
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
    ops::add_inplace(&mut r1, poly_x, C64::new(-3.0, 0.0), None);
    rs.push(r1);

    if max_degree < 2 {
        return rs;
    }

    let rho2 = build_rho_squared(poly_x, poly_y, poly_z, max_degree, tables);

    for n in 2..=max_degree {
        let nf = n as f64;
        let c1 = C64::new((2.0 * nf + 3.0) / (nf + 2.0), 0.0);
        let c2 = C64::new((2.0 * nf + 2.0) / (nf + 2.0), 0.0);
        let c3 = C64::new((nf + 1.0) / (nf + 2.0), 0.0);

        let x_rn1 = ops::multiply(poly_x, &rs[n - 1], max_degree, tables);
        let rho2_rn2 = ops::multiply(&rho2, &rs[n - 2], max_degree, tables);

        let mut rn = ops::zero_list(max_degree, tables);
        ops::add_inplace(&mut rn, &x_rn1, c1, None);
        ops::add_inplace(&mut rn, &poly_t[n], -c2, None);
        ops::add_inplace(&mut rn, &rho2_rn2, -c3, None);
        rs.push(rn);
    }
    rs
}

// ---------------------------------------------------------------------------
// Legendre-type A_n for triangular points
// ---------------------------------------------------------------------------

/// Legendre-type polynomials A_n for inverse-distance expansions around L4/L5.
///   A_0 = 1,  A_1 = d_x*x + d_y*y,
///   A_{n+1} = ((2n+1)/(n+1)) dot*A_n - (n/(n+1)) rho^2*A_{n-1}
pub(super) fn build_a_recurrence(
    poly_x: &Poly,
    poly_y: &Poly,
    poly_z: &Poly,
    d_x: f64,
    d_y: f64,
    max_degree: usize,
    tables: &IndexTables,
) -> Vec<Poly> {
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
        ops::add_inplace(&mut a1, poly_x, C64::new(d_x, 0.0), None);
    }
    if d_y != 0.0 {
        ops::add_inplace(&mut a1, poly_y, C64::new(d_y, 0.0), None);
    }
    as_.push(a1);

    if max_degree < 2 {
        return as_;
    }

    // dot product polynomial = d_x*x + d_y*y
    let mut dot = ops::zero_list(max_degree, tables);
    if d_x != 0.0 {
        ops::add_inplace(&mut dot, poly_x, C64::new(d_x, 0.0), None);
    }
    if d_y != 0.0 {
        ops::add_inplace(&mut dot, poly_y, C64::new(d_y, 0.0), None);
    }

    let rho2 = build_rho_squared(poly_x, poly_y, poly_z, max_degree, tables);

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
