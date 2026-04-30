use super::point::{CollinearPointData, LibrationPoint, TriangularPointData};
/// Coordinate transformations for CR3BP normal-form computations.
///
/// Ports `hiten.algorithms.hamiltonian.transforms` — complexification
/// matrices, real/complex polynomial substitution, local/modal/synodic
/// coordinate transforms, and center-manifold polynomial restriction.
use crate::math::polynomial::algebra::C64;
use crate::math::polynomial::{
    base::{IndexTables, decode_multiindex},
    ops::{self, Poly},
};

// ---------------------------------------------------------------------------
// Complexification matrices
// ---------------------------------------------------------------------------

/// Build the 6x6 complexification matrix M for the given canonical pair indices.
///
/// For each pair index j in `mix_indices`:
///   q_j(complex) = (q_j(real) + i*p_j(real)) / sqrt(2)
///   p_j(complex) = (i*q_j(real) + p_j(real)) / sqrt(2)
///
/// Unmixed pairs are left as identity.
pub fn complexification_matrix(mix_indices: &[usize]) -> [[C64; 6]; 6] {
    let half = C64::new(1.0 / 2.0_f64.sqrt(), 0.0);
    let i_half = C64::new(0.0, 1.0 / 2.0_f64.sqrt());

    let mut m = [[C64::new(0.0, 0.0); 6]; 6];
    for i in 0..6 {
        m[i][i] = C64::new(1.0, 0.0);
    }

    for &j in mix_indices {
        let q_idx = j;
        let p_idx = 3 + j;

        // Zero the rows we overwrite
        for c in 0..6 {
            m[q_idx][c] = C64::new(0.0, 0.0);
            m[p_idx][c] = C64::new(0.0, 0.0);
        }

        m[q_idx][q_idx] = half;
        m[q_idx][p_idx] = i_half;
        m[p_idx][q_idx] = i_half;
        m[p_idx][p_idx] = half;
    }
    m
}

/// M matrix for the default collinear pairs (1, 2).
pub fn m_matrix(mix_pairs: &[usize]) -> [[C64; 6]; 6] {
    complexification_matrix(mix_pairs)
}

/// M^{-1} = M^H (conjugate transpose, since M is unitary).
pub fn m_inv_matrix(mix_pairs: &[usize]) -> [[C64; 6]; 6] {
    let m = m_matrix(mix_pairs);
    let mut m_inv = [[C64::new(0.0, 0.0); 6]; 6];
    for r in 0..6 {
        for c in 0..6 {
            m_inv[r][c] = m[c][r].conj();
        }
    }
    m_inv
}

// ---------------------------------------------------------------------------
// Polynomial real <-> complex substitution
// ---------------------------------------------------------------------------

/// Transform polynomial from real to complex coordinates using M.
pub fn substitute_complex(
    poly: &Poly,
    max_deg: usize,
    tol: f64,
    mix_pairs: &[usize],
    tables: &IndexTables,
) -> Poly {
    let m = m_matrix(mix_pairs);
    ops::substitute_linear(poly, &m, max_deg, tol, tables)
}

/// Transform polynomial from complex to real coordinates using M^{-1}.
pub fn substitute_real(
    poly: &Poly,
    max_deg: usize,
    tol: f64,
    mix_pairs: &[usize],
    tables: &IndexTables,
) -> Poly {
    let m_inv = m_inv_matrix(mix_pairs);
    ops::substitute_linear(poly, &m_inv, max_deg, tol, tables)
}

// ---------------------------------------------------------------------------
// Local <-> real-modal polynomial transforms
// ---------------------------------------------------------------------------

/// Polynomial: local -> real-modal via linear substitution with C.
pub fn poly_local_to_real_modal(
    point: &LibrationPoint,
    poly_local: &Poly,
    max_deg: usize,
    tol: f64,
    tables: &IndexTables,
) -> Poly {
    ops::substitute_linear(poly_local, point.nf_transform(), max_deg, tol, tables)
}

/// Polynomial: real-modal -> local via linear substitution with C^{-1}.
pub fn poly_real_modal_to_local(
    point: &LibrationPoint,
    poly_modal: &Poly,
    max_deg: usize,
    tol: f64,
    tables: &IndexTables,
) -> Poly {
    ops::substitute_linear(poly_modal, point.nf_transform_inv(), max_deg, tol, tables)
}

// ---------------------------------------------------------------------------
// Coordinate-vector transforms (6-vectors)
// ---------------------------------------------------------------------------

fn clean_coords(c: &mut [C64; 6], tol: f64) {
    for z in c.iter_mut() {
        if z.re.abs() < tol {
            z.re = 0.0;
        }
        if z.im.abs() < tol {
            z.im = 0.0;
        }
    }
}

fn mat_vec_mul(m: &[[C64; 6]; 6], v: &[C64; 6]) -> [C64; 6] {
    let mut out = [C64::new(0.0, 0.0); 6];
    for r in 0..6 {
        for c in 0..6 {
            out[r] += m[r][c] * v[c];
        }
    }
    out
}

/// Real coordinates -> complex coordinates via M^{-1}.
pub fn coords_to_complex(real_coords: &[C64; 6], tol: f64, mix_pairs: &[usize]) -> [C64; 6] {
    let m_inv = m_inv_matrix(mix_pairs);
    let mut result = mat_vec_mul(&m_inv, real_coords);
    clean_coords(&mut result, tol);
    result
}

/// Complex coordinates -> real coordinates via M.
pub fn coords_to_real(complex_coords: &[C64; 6], tol: f64, mix_pairs: &[usize]) -> [C64; 6] {
    let m = m_matrix(mix_pairs);
    let mut result = mat_vec_mul(&m, complex_coords);
    clean_coords(&mut result, tol);
    result
}

/// Modal -> local coordinates: C * modal_coords.
pub fn coords_modal_to_local(
    point: &LibrationPoint,
    modal_coords: &[C64; 6],
    tol: f64,
) -> [C64; 6] {
    let mut result = mat_vec_mul(point.nf_transform(), modal_coords);
    clean_coords(&mut result, tol);
    result
}

/// Local -> modal coordinates: C^{-1} * local_coords.
pub fn coords_local_to_modal(
    point: &LibrationPoint,
    local_coords: &[C64; 6],
    tol: f64,
) -> [C64; 6] {
    let mut result = mat_vec_mul(point.nf_transform_inv(), local_coords);
    clean_coords(&mut result, tol);
    result
}

// ---------------------------------------------------------------------------
// Local <-> synodic for collinear points
// ---------------------------------------------------------------------------

/// Local -> synodic frame for collinear equilibria.
///
/// Position:  X = sgn*gamma*x + mu + a,  Y = sgn*gamma*y,  Z = gamma*z
/// Velocity:  Vx = gamma*(px + y),  Vy = gamma*(py - x),  Vz = gamma*pz
/// Then flip X, Vx by -1 (NASA/Szebehely convention).
pub fn local_to_synodic_collinear(point: &CollinearPointData, local: &[f64; 6]) -> [f64; 6] {
    let (gamma, mu, sgn, a) = (point.gamma, point.mu, point.sign, point.a);

    let mut syn = [0.0_f64; 6];
    syn[0] = sgn * gamma * local[0] + mu + a;
    syn[1] = sgn * gamma * local[1];
    syn[2] = gamma * local[2];

    let vx = local[3] + local[1];
    let vy = local[4] - local[0];
    let vz = local[5];
    syn[3] = gamma * vx;
    syn[4] = gamma * vy;
    syn[5] = gamma * vz;

    syn[0] *= -1.0;
    syn[3] *= -1.0;
    syn
}

/// Synodic -> local frame for collinear equilibria (exact inverse).
pub fn synodic_to_local_collinear(point: &CollinearPointData, syn: &[f64; 6]) -> [f64; 6] {
    let (gamma, mu, sgn, a) = (point.gamma, point.mu, point.sign, point.a);

    let mut local = [0.0_f64; 6];
    local[0] = (-syn[0] - mu - a) / (sgn * gamma);
    local[1] = syn[1] / (sgn * gamma);
    local[2] = syn[2] / gamma;

    local[3] = -syn[3] / gamma - local[1];
    local[4] = syn[4] / gamma + local[0];
    local[5] = syn[5] / gamma;
    local
}

// ---------------------------------------------------------------------------
// Local <-> synodic for triangular points
// ---------------------------------------------------------------------------

/// Local -> synodic frame for triangular equilibria (L4/L5).
pub fn local_to_synodic_triangular(point: &TriangularPointData, local: &[f64; 6]) -> [f64; 6] {
    let (mu, sgn) = (point.mu, point.sign);
    let sqrt3_half = (3.0_f64).sqrt() / 2.0;

    let mut syn = [0.0_f64; 6];
    syn[0] = local[0] - mu + 0.5;
    syn[1] = local[1] + sgn * sqrt3_half;
    syn[2] = local[2];

    syn[3] = local[3] - sgn * sqrt3_half;
    syn[4] = local[4] - mu + 0.5;
    syn[5] = local[5];

    syn[0] *= -1.0;
    syn[3] *= -1.0;
    syn
}

/// Synodic -> local frame for triangular equilibria (exact inverse).
pub fn synodic_to_local_triangular(point: &TriangularPointData, syn: &[f64; 6]) -> [f64; 6] {
    let (mu, sgn) = (point.mu, point.sign);
    let sqrt3_half = (3.0_f64).sqrt() / 2.0;

    let mut local = [0.0_f64; 6];
    local[0] = mu - 0.5 - syn[0];
    local[1] = syn[1] - sgn * sqrt3_half;
    local[2] = syn[2];

    local[3] = sgn * sqrt3_half - syn[3];
    local[4] = syn[4] + mu - 0.5;
    local[5] = syn[5];
    local
}

// ---------------------------------------------------------------------------
// Center-manifold restriction
// ---------------------------------------------------------------------------

/// Restrict a polynomial Hamiltonian to the center manifold by zeroing all
/// terms that depend on the hyperbolic variables q1 or p1 (indices 0 and 3).
///
/// For triangular points all directions are elliptic, so the polynomial is
/// returned unchanged (as a clone).
pub fn restrict_to_center_manifold(
    point: &LibrationPoint,
    poly_h: &Poly,
    tol: f64,
    tables: &IndexTables,
) -> Poly {
    if point.is_triangular() {
        return poly_h.to_vec();
    }

    let mut restricted: Poly = poly_h.to_vec();
    for (deg, coeffs) in restricted.iter_mut().enumerate() {
        if coeffs.is_empty() || deg > tables.max_deg {
            continue;
        }
        for (pos, c) in coeffs.iter_mut().enumerate() {
            if c.norm() <= tol {
                *c = C64::new(0.0, 0.0);
                continue;
            }
            if deg < tables.clmo.len() && pos < tables.clmo[deg].len() {
                let k = decode_multiindex(tables.clmo[deg][pos], deg);
                if k[0] != 0 || k[3] != 0 {
                    *c = C64::new(0.0, 0.0);
                }
            }
        }
    }
    restricted
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dynamics::hamiltonian::{COEFF_ZERO_TOL, SMALL_DIVISOR_TOL};

    /// Tolerance for complex-real coordinate roundtrip (slightly looser
    /// because the complexification path accumulates floating-point error).
    const COMPLEX_ROUNDTRIP_TOL: f64 = 1e-12;

    #[test]
    fn complexification_matrix_is_unitary() {
        let m = m_matrix(&[1, 2]);
        let m_inv = m_inv_matrix(&[1, 2]);

        // M * M^{-1} should be identity
        for r in 0..6 {
            for c in 0..6 {
                let mut s = C64::new(0.0, 0.0);
                for k in 0..6 {
                    s += m[r][k] * m_inv[k][c];
                }
                let expected = if r == c { 1.0 } else { 0.0 };
                assert!(
                    (s - C64::new(expected, 0.0)).norm() < COEFF_ZERO_TOL,
                    "M*M_inv [{r}][{c}] = {s}, expected {expected}"
                );
            }
        }
    }

    #[test]
    fn synodic_collinear_roundtrip() {
        let point = CollinearPointData {
            mu: 0.01215,
            gamma: 0.15,
            sign: 1.0,
            a: -1.0 + 0.01215,
            cn_coeffs: vec![],
            linear_modes: (0.0, 0.0, 0.0),
            nf_transform: [[C64::new(0.0, 0.0); 6]; 6],
            nf_transform_inv: [[C64::new(0.0, 0.0); 6]; 6],
        };

        let local = [0.1, -0.05, 0.02, 0.03, -0.01, 0.005];
        let syn = local_to_synodic_collinear(&point, &local);
        let back = synodic_to_local_collinear(&point, &syn);

        for i in 0..6 {
            assert!(
                (back[i] - local[i]).abs() < COEFF_ZERO_TOL,
                "roundtrip failed at [{i}]: {} vs {}",
                back[i],
                local[i]
            );
        }
    }

    #[test]
    fn synodic_triangular_roundtrip() {
        let point = TriangularPointData {
            mu: 0.01215,
            sign: 1.0,
            linear_modes: (0.0, 0.0, 0.0),
            nf_transform: [[C64::new(0.0, 0.0); 6]; 6],
            nf_transform_inv: [[C64::new(0.0, 0.0); 6]; 6],
        };

        let local = [0.1, -0.05, 0.02, 0.03, -0.01, 0.005];
        let syn = local_to_synodic_triangular(&point, &local);
        let back = synodic_to_local_triangular(&point, &syn);

        for i in 0..6 {
            assert!(
                (back[i] - local[i]).abs() < COEFF_ZERO_TOL,
                "roundtrip failed at [{i}]: {} vs {}",
                back[i],
                local[i]
            );
        }
    }

    #[test]
    fn complex_real_coord_roundtrip() {
        let pairs = &[1usize, 2];
        let original = [
            C64::new(1.0, 0.0),
            C64::new(2.0, 0.0),
            C64::new(3.0, 0.0),
            C64::new(0.5, 0.0),
            C64::new(-0.3, 0.0),
            C64::new(0.1, 0.0),
        ];
        let complex = coords_to_complex(&original, SMALL_DIVISOR_TOL, pairs);
        let back = coords_to_real(&complex, SMALL_DIVISOR_TOL, pairs);

        for i in 0..6 {
            assert!(
                (back[i] - original[i]).norm() < COMPLEX_ROUNDTRIP_TOL,
                "roundtrip failed at [{i}]: {} vs {}",
                back[i],
                original[i]
            );
        }
    }
}
