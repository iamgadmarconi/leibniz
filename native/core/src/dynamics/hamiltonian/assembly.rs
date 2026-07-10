/// Hamiltonian assembly from polynomial building blocks.
///
/// Combines kinetic energy, gravitational potential, and Coriolis rotation
/// terms into the complete CR3BP rotating-frame Hamiltonian for both
/// collinear (L1-L3) and triangular (L4-L5) libration points.
use super::point::{CollinearPointData, LibrationPoint, TriangularPointData};
use super::recurrences::{TriangularRecurrences, build_t_recurrence, build_triangular_recurrences};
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
    t_recurrence: &[Poly],
    max_degree: usize,
    tables: &IndexTables,
) -> Poly {
    let mut poly_u = ops::zero_list(max_degree, tables);
    for n in 2..=max_degree {
        if n < t_recurrence.len() {
            let cn = point.cn(n);
            ops::add_inplace(&mut poly_u, &t_recurrence[n], C64::new(-cn, 0.0), None);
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
            let t_recurrence = build_t_recurrence(max_degree, tables);
            build_collinear_potential_hamiltonian(data, &t_recurrence, max_degree, tables)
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

/// Unified CR3BP Hamiltonian assembly for the validated normal-form pipeline.
pub(crate) fn assemble_cr3bp_hamiltonian(point: &LibrationPoint, max_degree: usize) -> Poly {
    let tables = IndexTables::new(max_degree);
    let kinetic = build_kinetic_hamiltonian(max_degree, &tables);
    let rotation = build_rotational_terms(max_degree, &tables);
    let potential = build_potential_hamiltonian(point, max_degree, &tables);
    assemble_components(&kinetic, &potential, &rotation, max_degree, &tables)
}

#[cfg(test)]
mod tests {
    use super::{
        super::{
            COEFF_ZERO_TOL,
            point::{CollinearPointData, LibrationPoint},
        },
        *,
    };
    use crate::math::polynomial::{
        algebra::C64,
        base::{IndexTables, encode_multiindex},
        ops::{self, Poly},
    };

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

    fn coefficient_bit_fingerprint(poly: &Poly) -> u64 {
        let mut fingerprint = 0xcbf2_9ce4_8422_2325_u64;
        for coefficient in poly.iter().flatten() {
            for bits in [coefficient.re.to_bits(), coefficient.im.to_bits()] {
                for byte in bits.to_le_bytes() {
                    fingerprint ^= u64::from(byte);
                    fingerprint = fingerprint.wrapping_mul(0x0000_0100_0000_01b3);
                }
            }
        }
        fingerprint
    }

    fn coefficient(poly: &Poly, degree: usize, powers: [usize; 6], tables: &IndexTables) -> C64 {
        let index = encode_multiindex(&powers, degree, tables).expect("coefficient should exist");
        poly[degree][index]
    }

    #[test]
    fn cr3bp_hamiltonian_assembly_builds_only_recurrences_consumed_by_normal_form() {
        let recurrence_source = include_str!("recurrences.rs")
            .split("#[cfg(test)]")
            .next()
            .expect("production recurrence source");
        let assembly_source = include_str!("assembly.rs")
            .split("#[cfg(test)]")
            .next()
            .expect("production assembly source");

        assert!(assembly_source.contains("build_t_recurrence(max_degree, tables)"));
        assert!(!recurrence_source.contains(&["build_", "r_recurrence"].concat()));
        assert!(!recurrence_source.contains(&["Collinear", "Recurrences"].concat()));
        assert!(!assembly_source.contains(&["lindstedt", "_poincare"].concat()));
    }

    #[test]
    fn collinear_hamiltonian_coefficients_remain_bit_exact_after_recurrence_pruning() {
        let h = assemble_cr3bp_hamiltonian(&sample_collinear_point(), 4);
        let tables = IndexTables::new(4);

        assert_eq!(coefficient_bit_fingerprint(&h), 0x60bf_d839_78d0_27e2);
        assert_eq!(
            coefficient(&h, 2, [2, 0, 0, 0, 0, 0], &tables).re.to_bits(),
            0xbff4_0000_0000_0000
        );
        assert_eq!(
            coefficient(&h, 2, [0, 2, 0, 0, 0, 0], &tables).re.to_bits(),
            0x3fe4_0000_0000_0000
        );
        assert_eq!(
            coefficient(&h, 2, [0, 0, 0, 2, 0, 0], &tables).re.to_bits(),
            0x3fe0_0000_0000_0000
        );
        assert_eq!(
            coefficient(&h, 2, [0, 1, 0, 1, 0, 0], &tables).re.to_bits(),
            0x3ff0_0000_0000_0000
        );
        assert_eq!(
            coefficient(&h, 2, [1, 0, 0, 0, 1, 0], &tables).re.to_bits(),
            0xbff0_0000_0000_0000
        );
    }
}
