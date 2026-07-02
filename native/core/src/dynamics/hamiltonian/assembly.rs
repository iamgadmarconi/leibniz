/// Hamiltonian assembly from polynomial building blocks.
///
/// Combines kinetic energy, gravitational potential, and Coriolis rotation
/// terms into the complete CR3BP rotating-frame Hamiltonian for both
/// collinear (L1-L3) and triangular (L4-L5) libration points.
use super::point::{CollinearPointData, LibrationPoint, TriangularPointData};
use super::recurrences::{
    CollinearRecurrences, TriangularRecurrences, build_collinear_recurrences,
    build_triangular_recurrences,
};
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
    recurrences: &CollinearRecurrences,
    max_degree: usize,
    tables: &IndexTables,
) -> Poly {
    let mut poly_u = ops::zero_list(max_degree, tables);
    for n in 2..=max_degree {
        if n < recurrences.t.len() {
            let cn = point.cn(n);
            ops::add_inplace(&mut poly_u, &recurrences.t[n], C64::new(-cn, 0.0), None);
        }
    }
    poly_u
}

fn build_triangular_potential_hamiltonian(
    point: &TriangularPointData,
    recurrences: &TriangularRecurrences,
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

    for term in recurrences.positive_x.iter().take(max_degree + 1) {
        ops::add_inplace(&mut potential, term, C64::new(-(1.0 - mu), 0.0), None);
    }
    for term in recurrences.negative_x.iter().take(max_degree + 1) {
        ops::add_inplace(&mut potential, term, C64::new(-mu, 0.0), None);
    }
    potential
}

/// Builds the gravitational potential Hamiltonian for `point`.
///
/// The recurrence set is derived from `point` in the same dispatch so the
/// point family and its recurrences are guaranteed to agree, making a
/// mismatched pair unrepresentable (previously guarded by an `unreachable!`).
pub(super) fn build_potential_hamiltonian(
    point: &LibrationPoint,
    max_degree: usize,
    tables: &IndexTables,
) -> Poly {
    match point {
        LibrationPoint::Collinear(data) => {
            let recurrences = build_collinear_recurrences(max_degree, tables);
            build_collinear_potential_hamiltonian(data, &recurrences, max_degree, tables)
        }
        LibrationPoint::Triangular(data) => {
            let recurrences = build_triangular_recurrences(data.sign, max_degree, tables);
            build_triangular_potential_hamiltonian(data, &recurrences, max_degree, tables)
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

pub(super) fn build_lindstedt_poincare_rhs_from_recurrences(
    point: &CollinearPointData,
    recurrences: &CollinearRecurrences,
    max_degree: usize,
    tables: &IndexTables,
) -> (Poly, Poly, Poly) {
    let (position, _) = build_canonical_basis(max_degree, tables);
    let mut rhs_x = ops::zero_list(max_degree, tables);
    let mut sum_yz = ops::zero_list(max_degree, tables);

    for n in 2..=max_degree {
        let cn1 = point.cn(n + 1);
        let coeff = cn1 * (n + 1) as f64;
        if n < recurrences.t.len() {
            ops::add_inplace(&mut rhs_x, &recurrences.t[n], C64::new(coeff, 0.0), None);
        }
        if (n - 1) < recurrences.r.len() {
            ops::add_inplace(&mut sum_yz, &recurrences.r[n - 1], C64::new(cn1, 0.0), None);
        }
    }

    let rhs_y = ops::multiply(&position[1], &sum_yz, max_degree, tables);
    let rhs_z = ops::multiply(&position[2], &sum_yz, max_degree, tables);
    (rhs_x, rhs_y, rhs_z)
}

/// Compute the LP right-hand side polynomials (rhs_x, rhs_y, rhs_z).
pub(super) fn build_lindstedt_poincare_rhs(
    point: &CollinearPointData,
    max_degree: usize,
) -> (Poly, Poly, Poly) {
    let tables = IndexTables::new(max_degree);
    let recurrences = build_collinear_recurrences(max_degree, &tables);
    build_lindstedt_poincare_rhs_from_recurrences(point, &recurrences, max_degree, &tables)
}

#[cfg(test)]
mod tests {
    use super::{
        super::{
            COEFF_ZERO_TOL,
            point::{CollinearPointData, LibrationPoint},
            recurrences::build_collinear_recurrences,
        },
        *,
    };
    use crate::math::polynomial::{algebra::C64, base::IndexTables, ops};

    fn sample_collinear_data() -> CollinearPointData {
        CollinearPointData {
            mu: 0.01215,
            gamma: 0.15,
            sign: 1.0,
            a: -0.8,
            cn_coeffs: vec![0.0, 0.0, 1.25, -0.5, 0.2],
            linear_modes: (0.0, 0.0, 0.0),
            nf_transform: [[C64::new(0.0, 0.0); 6]; 6],
            nf_transform_inv: [[C64::new(0.0, 0.0); 6]; 6],
        }
    }

    fn sample_collinear_point() -> LibrationPoint {
        LibrationPoint::Collinear(sample_collinear_data())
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

    #[test]
    fn lindstedt_poincare_rhs_matches_recurrence_backed_builder() {
        let point = sample_collinear_data();
        let tables = IndexTables::new(4);
        let recurrences = build_collinear_recurrences(4, &tables);
        let expected =
            build_lindstedt_poincare_rhs_from_recurrences(&point, &recurrences, 4, &tables);
        let actual = build_lindstedt_poincare_rhs(&point, 4);
        let sample = [
            C64::new(0.1, 0.0),
            C64::new(-0.2, 0.0),
            C64::new(0.3, 0.0),
            C64::new(0.0, 0.0),
            C64::new(0.0, 0.0),
            C64::new(0.0, 0.0),
        ];

        assert!(
            (ops::evaluate(&actual.0, &sample, &tables)
                - ops::evaluate(&expected.0, &sample, &tables))
            .norm()
                < COEFF_ZERO_TOL
        );
        assert!(
            (ops::evaluate(&actual.1, &sample, &tables)
                - ops::evaluate(&expected.1, &sample, &tables))
            .norm()
                < COEFF_ZERO_TOL
        );
        assert!(
            (ops::evaluate(&actual.2, &sample, &tables)
                - ops::evaluate(&expected.2, &sample, &tables))
            .norm()
                < COEFF_ZERO_TOL
        );
    }
}
