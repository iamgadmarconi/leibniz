use super::point::{CollinearPointData, TriangularPointData};
/// Polynomial Hamiltonian construction for CR3BP equilibrium points.
///
/// Ports `hiten.algorithms.hamiltonian.hamiltonian` — Chebyshev/Legendre
/// recurrences, kinetic, rotational, and potential terms assembled into
/// the full rotating-frame Hamiltonian for collinear (L1-L3) and
/// triangular (L4-L5) libration points.
use crate::math::polynomial::algebra::C64;
use crate::math::polynomial::{
    base::IndexTables,
    ops::{self, Poly},
};

// ---------------------------------------------------------------------------
// Chebyshev T_n for collinear inverse-distance expansions
// ---------------------------------------------------------------------------

/// Compute Chebyshev polynomials T_0 .. T_{max_deg} via the recurrence
///   T_0 = 1,  T_1 = x,
///   T_n = ((2n-1)/n) x T_{n-1} - ((n-1)/n) rho^2 T_{n-2}
/// where rho^2 = x^2 + y^2 + z^2.
pub fn build_t_polynomials(
    poly_x: &Poly,
    poly_y: &Poly,
    poly_z: &Poly,
    max_deg: usize,
    tables: &IndexTables,
) -> Vec<Poly> {
    let one = C64::new(1.0, 0.0);
    let mut ts: Vec<Poly> = Vec::with_capacity(max_deg + 1);

    // T_0 = 1
    let mut t0 = ops::zero_list(max_deg, tables);
    if !t0[0].is_empty() {
        t0[0][0] = one;
    }
    ts.push(t0);

    if max_deg == 0 {
        return ts;
    }

    // T_1 = x
    ts.push(poly_x.clone());

    if max_deg < 2 {
        return ts;
    }

    let rho2 = {
        let x2 = ops::multiply(poly_x, poly_x, max_deg, tables);
        let y2 = ops::multiply(poly_y, poly_y, max_deg, tables);
        let z2 = ops::multiply(poly_z, poly_z, max_deg, tables);
        let mut r = ops::zero_list(max_deg, tables);
        ops::add_inplace(&mut r, &x2, one, None);
        ops::add_inplace(&mut r, &y2, one, None);
        ops::add_inplace(&mut r, &z2, one, None);
        r
    };

    for n in 2..=max_deg {
        let nf = n as f64;
        let a = C64::new((2.0 * nf - 1.0) / nf, 0.0);
        let b = C64::new((nf - 1.0) / nf, 0.0);

        let x_tn1 = ops::multiply(poly_x, &ts[n - 1], max_deg, tables);
        let rho2_tn2 = ops::multiply(&rho2, &ts[n - 2], max_deg, tables);

        let mut tn = ops::zero_list(max_deg, tables);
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
pub fn build_r_polynomials(
    poly_x: &Poly,
    poly_y: &Poly,
    poly_z: &Poly,
    poly_t: &[Poly],
    max_deg: usize,
    tables: &IndexTables,
) -> Vec<Poly> {
    let one = C64::new(1.0, 0.0);
    let mut rs: Vec<Poly> = Vec::with_capacity(max_deg + 1);

    // R_0 = -1
    let mut r0 = ops::zero_list(max_deg, tables);
    if !r0[0].is_empty() {
        r0[0][0] = C64::new(-1.0, 0.0);
    }
    rs.push(r0);

    if max_deg == 0 {
        return rs;
    }

    // R_1 = -3x
    let mut r1 = ops::zero_list(max_deg, tables);
    ops::add_inplace(&mut r1, poly_x, C64::new(-3.0, 0.0), None);
    rs.push(r1);

    if max_deg < 2 {
        return rs;
    }

    let rho2 = {
        let x2 = ops::multiply(poly_x, poly_x, max_deg, tables);
        let y2 = ops::multiply(poly_y, poly_y, max_deg, tables);
        let z2 = ops::multiply(poly_z, poly_z, max_deg, tables);
        let mut r = ops::zero_list(max_deg, tables);
        ops::add_inplace(&mut r, &x2, one, None);
        ops::add_inplace(&mut r, &y2, one, None);
        ops::add_inplace(&mut r, &z2, one, None);
        r
    };

    for n in 2..=max_deg {
        let nf = n as f64;
        let c1 = C64::new((2.0 * nf + 3.0) / (nf + 2.0), 0.0);
        let c2 = C64::new((2.0 * nf + 2.0) / (nf + 2.0), 0.0);
        let c3 = C64::new((nf + 1.0) / (nf + 2.0), 0.0);

        let x_rn1 = ops::multiply(poly_x, &rs[n - 1], max_deg, tables);
        let rho2_rn2 = ops::multiply(&rho2, &rs[n - 2], max_deg, tables);

        let mut rn = ops::zero_list(max_deg, tables);
        ops::add_inplace(&mut rn, &x_rn1, c1, None);
        ops::add_inplace(&mut rn, &poly_t[n], -c2, None);
        ops::add_inplace(&mut rn, &rho2_rn2, -c3, None);
        rs.push(rn);
    }
    rs
}

// ---------------------------------------------------------------------------
// Gravitational potential for collinear points
// ---------------------------------------------------------------------------

/// U = -sum_{n>=2} c_n T_n
pub fn build_potential_u(
    poly_t: &[Poly],
    point: &CollinearPointData,
    max_deg: usize,
    tables: &IndexTables,
) -> Poly {
    let mut poly_u = ops::zero_list(max_deg, tables);
    for n in 2..=max_deg {
        if n < poly_t.len() {
            let cn = point.cn(n);
            ops::add_inplace(&mut poly_u, &poly_t[n], C64::new(-cn, 0.0), None);
        }
    }
    poly_u
}

// ---------------------------------------------------------------------------
// Kinetic and rotational terms
// ---------------------------------------------------------------------------

/// T = (1/2)(px^2 + py^2 + pz^2)
pub fn build_kinetic_energy(
    poly_px: &Poly,
    poly_py: &Poly,
    poly_pz: &Poly,
    max_deg: usize,
    tables: &IndexTables,
) -> Poly {
    let half = C64::new(0.5, 0.0);
    let one = C64::new(1.0, 0.0);
    let mut ke = ops::zero_list(max_deg, tables);
    for p in &[poly_px, poly_py, poly_pz] {
        let sq = ops::multiply(p, p, max_deg, tables);
        ops::add_inplace(&mut ke, &sq, half, None);
    }
    let _ = one;
    ke
}

/// Coriolis: C = y*px - x*py
pub fn build_rotational_terms(
    poly_x: &Poly,
    poly_y: &Poly,
    poly_px: &Poly,
    poly_py: &Poly,
    max_deg: usize,
    tables: &IndexTables,
) -> Poly {
    let one = C64::new(1.0, 0.0);
    let mut rot = ops::zero_list(max_deg, tables);
    let ypx = ops::multiply(poly_y, poly_px, max_deg, tables);
    ops::add_inplace(&mut rot, &ypx, one, None);
    let xpy = ops::multiply(poly_x, poly_py, max_deg, tables);
    ops::add_inplace(&mut rot, &xpy, -one, None);
    rot
}

// ---------------------------------------------------------------------------
// Complete Hamiltonian — collinear
// ---------------------------------------------------------------------------

/// Build H = T + U + C for a collinear libration point, truncated to `max_deg`.
pub fn build_hamiltonian_collinear(point: &CollinearPointData, max_deg: usize) -> Poly {
    let tables = IndexTables::new(max_deg);
    let one = C64::new(1.0, 0.0);

    let vars: Vec<Poly> = (0..6)
        .map(|i| ops::poly_variable(i, max_deg, &tables))
        .collect();
    let (poly_x, poly_y, poly_z) = (&vars[0], &vars[1], &vars[2]);
    let (poly_px, poly_py, poly_pz) = (&vars[3], &vars[4], &vars[5]);

    let mut h = ops::zero_list(max_deg, &tables);

    let ke = build_kinetic_energy(poly_px, poly_py, poly_pz, max_deg, &tables);
    ops::add_inplace(&mut h, &ke, one, None);

    let rot = build_rotational_terms(poly_x, poly_y, poly_px, poly_py, max_deg, &tables);
    ops::add_inplace(&mut h, &rot, one, None);

    let ts = build_t_polynomials(poly_x, poly_y, poly_z, max_deg, &tables);
    let u = build_potential_u(&ts, point, max_deg, &tables);
    ops::add_inplace(&mut h, &u, one, None);

    // Remove constant term (equilibrium energy)
    if !h[0].is_empty() {
        h[0][0] = C64::new(0.0, 0.0);
    }
    h
}

// ---------------------------------------------------------------------------
// Legendre-type A_n for triangular points
// ---------------------------------------------------------------------------

/// Legendre-type polynomials A_n for inverse-distance expansions around L4/L5.
///   A_0 = 1,  A_1 = d_x*x + d_y*y,
///   A_{n+1} = ((2n+1)/(n+1)) dot*A_n - (n/(n+1)) rho^2*A_{n-1}
pub fn build_a_polynomials(
    poly_x: &Poly,
    poly_y: &Poly,
    poly_z: &Poly,
    d_x: f64,
    d_y: f64,
    max_deg: usize,
    tables: &IndexTables,
) -> Vec<Poly> {
    let one = C64::new(1.0, 0.0);
    let zero = C64::new(0.0, 0.0);
    let mut as_: Vec<Poly> = Vec::with_capacity(max_deg + 1);

    // A_0 = 1
    let mut a0 = ops::zero_list(max_deg, tables);
    if !a0[0].is_empty() {
        a0[0][0] = one;
    }
    as_.push(a0);

    if max_deg == 0 {
        return as_;
    }

    // A_1 = d_x*x + d_y*y
    let mut a1 = ops::zero_list(max_deg, tables);
    if d_x != 0.0 {
        ops::add_inplace(&mut a1, poly_x, C64::new(d_x, 0.0), None);
    }
    if d_y != 0.0 {
        ops::add_inplace(&mut a1, poly_y, C64::new(d_y, 0.0), None);
    }
    as_.push(a1);

    if max_deg < 2 {
        return as_;
    }

    // dot product polynomial = d_x*x + d_y*y
    let mut dot = ops::zero_list(max_deg, tables);
    if d_x != 0.0 {
        ops::add_inplace(&mut dot, poly_x, C64::new(d_x, 0.0), None);
    }
    if d_y != 0.0 {
        ops::add_inplace(&mut dot, poly_y, C64::new(d_y, 0.0), None);
    }

    let rho2 = {
        let x2 = ops::multiply(poly_x, poly_x, max_deg, tables);
        let y2 = ops::multiply(poly_y, poly_y, max_deg, tables);
        let z2 = ops::multiply(poly_z, poly_z, max_deg, tables);
        let mut r = ops::zero_list(max_deg, tables);
        ops::add_inplace(&mut r, &x2, one, None);
        ops::add_inplace(&mut r, &y2, one, None);
        ops::add_inplace(&mut r, &z2, one, None);
        r
    };

    for n in 1..max_deg {
        let nf = n as f64;
        let c1 = C64::new((2.0 * nf + 1.0) / (nf + 1.0), 0.0);
        let c2 = C64::new(nf / (nf + 1.0), 0.0);

        let dot_an = ops::multiply(&dot, &as_[n], max_deg, tables);
        let rho2_an1 = ops::multiply(&rho2, &as_[n - 1], max_deg, tables);

        let mut an1 = ops::zero_list(max_deg, tables);
        ops::add_inplace(&mut an1, &dot_an, c1, None);
        ops::add_inplace(&mut an1, &rho2_an1, -c2, None);
        as_.push(an1);
    }

    let _ = zero;
    as_
}

// ---------------------------------------------------------------------------
// Complete Hamiltonian — triangular
// ---------------------------------------------------------------------------

/// Build H for a triangular libration point (L4 or L5), truncated to `max_deg`.
pub fn build_hamiltonian_triangular(point: &TriangularPointData, max_deg: usize) -> Poly {
    let tables = IndexTables::new(max_deg);
    let one = C64::new(1.0, 0.0);
    let mu = point.mu;
    let sgn = point.sign;

    let vars: Vec<Poly> = (0..6)
        .map(|i| ops::poly_variable(i, max_deg, &tables))
        .collect();
    let (poly_x, poly_y, poly_z) = (&vars[0], &vars[1], &vars[2]);
    let (poly_px, poly_py, poly_pz) = (&vars[3], &vars[4], &vars[5]);

    let mut h = ops::zero_list(max_deg, &tables);

    // Kinetic energy
    let ke = build_kinetic_energy(poly_px, poly_py, poly_pz, max_deg, &tables);
    ops::add_inplace(&mut h, &ke, one, None);

    // Coriolis
    let rot = build_rotational_terms(poly_x, poly_y, poly_px, poly_py, max_deg, &tables);
    ops::add_inplace(&mut h, &rot, one, None);

    // Linear terms: (1/2 - mu)*x - sgn*sqrt(3)/2 * y
    let mut lin = ops::zero_list(max_deg, &tables);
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

    let poly_a_s = build_a_polynomials(poly_x, poly_y, poly_z, d_sx, d_sy, max_deg, &tables);
    let poly_a_j = build_a_polynomials(poly_x, poly_y, poly_z, d_jx, d_jy, max_deg, &tables);

    let mut inv_r_s = ops::zero_list(max_deg, &tables);
    let mut inv_r_j = ops::zero_list(max_deg, &tables);
    for n in 0..poly_a_s.len().min(max_deg + 1) {
        ops::add_inplace(&mut inv_r_s, &poly_a_s[n], one, None);
    }
    for n in 0..poly_a_j.len().min(max_deg + 1) {
        ops::add_inplace(&mut inv_r_j, &poly_a_j[n], one, None);
    }

    // Potential: -(1-mu)/r_S - mu/r_J
    let mut u = ops::zero_list(max_deg, &tables);
    ops::add_inplace(&mut u, &inv_r_s, C64::new(-(1.0 - mu), 0.0), None);
    ops::add_inplace(&mut u, &inv_r_j, C64::new(-mu, 0.0), None);
    ops::add_inplace(&mut h, &u, one, None);

    // Remove constant term
    if !h[0].is_empty() {
        h[0][0] = C64::new(0.0, 0.0);
    }
    h
}

// ---------------------------------------------------------------------------
// Lindstedt-Poincare RHS polynomials
// ---------------------------------------------------------------------------

/// Compute the LP right-hand side polynomials (rhs_x, rhs_y, rhs_z).
pub fn build_lindstedt_poincare_rhs(
    point: &CollinearPointData,
    max_deg: usize,
) -> (Poly, Poly, Poly) {
    let tables = IndexTables::new(max_deg);
    let one = C64::new(1.0, 0.0);

    let vars: Vec<Poly> = (0..3)
        .map(|i| ops::poly_variable(i, max_deg, &tables))
        .collect();
    let (poly_x, poly_y, poly_z) = (&vars[0], &vars[1], &vars[2]);

    let ts = build_t_polynomials(poly_x, poly_y, poly_z, max_deg, &tables);
    let rs = build_r_polynomials(poly_x, poly_y, poly_z, &ts, max_deg, &tables);

    let mut rhs_x = ops::zero_list(max_deg, &tables);
    let mut sum_yz = ops::zero_list(max_deg, &tables);

    for n in 2..=max_deg {
        let cn1 = point.cn(n + 1);
        let coeff = cn1 * (n + 1) as f64;
        if n < ts.len() {
            ops::add_inplace(&mut rhs_x, &ts[n], C64::new(coeff, 0.0), None);
        }
        if n >= 1 && (n - 1) < rs.len() {
            ops::add_inplace(&mut sum_yz, &rs[n - 1], C64::new(cn1, 0.0), None);
        }
    }

    let rhs_y = ops::multiply(poly_y, &sum_yz, max_deg, &tables);
    let rhs_z = ops::multiply(poly_z, &sum_yz, max_deg, &tables);

    let _ = one;
    (rhs_x, rhs_y, rhs_z)
}
