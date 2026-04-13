/// Polynomial recurrence builders for CR3BP Hamiltonian assembly.
use super::point::LibrationPoint;
use crate::math::polynomial::{
    algebra::C64,
    base::IndexTables,
    ops::{self, Poly},
};

pub(super) struct CollinearRecurrences {
    pub t: Vec<Poly>,
    pub r: Vec<Poly>,
}

pub(super) struct TriangularRecurrences {
    pub positive_x: Vec<Poly>,
    pub negative_x: Vec<Poly>,
}

pub(super) enum RecurrenceSet {
    Collinear(CollinearRecurrences),
    Triangular(TriangularRecurrences),
}

fn build_position_basis(max_degree: usize, tables: &IndexTables) -> [Poly; 3] {
    std::array::from_fn(|axis| ops::poly_variable(axis, max_degree, tables))
}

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

fn build_t_recurrence_with_basis(
    position: &[Poly; 3],
    max_degree: usize,
    tables: &IndexTables,
) -> Vec<Poly> {
    let one = C64::new(1.0, 0.0);
    let mut ts: Vec<Poly> = Vec::with_capacity(max_degree + 1);

    let mut t0 = ops::zero_list(max_degree, tables);
    if !t0[0].is_empty() {
        t0[0][0] = one;
    }
    ts.push(t0);

    if max_degree == 0 {
        return ts;
    }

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

fn build_r_recurrence_with_basis(
    position: &[Poly; 3],
    poly_t: &[Poly],
    max_degree: usize,
    tables: &IndexTables,
) -> Vec<Poly> {
    let mut rs: Vec<Poly> = Vec::with_capacity(max_degree + 1);

    let mut r0 = ops::zero_list(max_degree, tables);
    if !r0[0].is_empty() {
        r0[0][0] = C64::new(-1.0, 0.0);
    }
    rs.push(r0);

    if max_degree == 0 {
        return rs;
    }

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

fn build_a_recurrence_with_basis(
    position: &[Poly; 3],
    direction: (f64, f64),
    max_degree: usize,
    tables: &IndexTables,
) -> Vec<Poly> {
    let (d_x, d_y) = direction;
    let one = C64::new(1.0, 0.0);
    let mut as_: Vec<Poly> = Vec::with_capacity(max_degree + 1);

    let mut a0 = ops::zero_list(max_degree, tables);
    if !a0[0].is_empty() {
        a0[0][0] = one;
    }
    as_.push(a0);

    if max_degree == 0 {
        return as_;
    }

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

pub(super) fn build_collinear_recurrences(
    max_degree: usize,
    tables: &IndexTables,
) -> CollinearRecurrences {
    let position = build_position_basis(max_degree, tables);
    let t = build_t_recurrence_with_basis(&position, max_degree, tables);
    let r = build_r_recurrence_with_basis(&position, &t, max_degree, tables);
    CollinearRecurrences { t, r }
}

pub(super) fn build_triangular_recurrences(
    sign: f64,
    max_degree: usize,
    tables: &IndexTables,
) -> TriangularRecurrences {
    let position = build_position_basis(max_degree, tables);
    let sqrt3_half = (3.0_f64).sqrt() / 2.0;
    TriangularRecurrences {
        positive_x: build_a_recurrence_with_basis(
            &position,
            (0.5, sign * sqrt3_half),
            max_degree,
            tables,
        ),
        negative_x: build_a_recurrence_with_basis(
            &position,
            (-0.5, sign * sqrt3_half),
            max_degree,
            tables,
        ),
    }
}

pub(super) fn build_recurrence_set(
    point: &LibrationPoint,
    max_degree: usize,
    tables: &IndexTables,
) -> RecurrenceSet {
    match point {
        LibrationPoint::Collinear(_) => {
            RecurrenceSet::Collinear(build_collinear_recurrences(max_degree, tables))
        }
        LibrationPoint::Triangular(data) => {
            RecurrenceSet::Triangular(build_triangular_recurrences(data.sign, max_degree, tables))
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{
        super::{
            COEFF_ZERO_TOL,
            point::{CollinearPointData, LibrationPoint, TriangularPointData},
        },
        *,
    };
    use crate::math::polynomial::{
        algebra::C64,
        base::{IndexTables, encode_multiindex},
    };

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

    fn sample_triangular_point() -> LibrationPoint {
        LibrationPoint::Triangular(TriangularPointData {
            mu: 0.01215,
            sign: 1.0,
            linear_modes: (0.0, 0.0, 0.0),
            nf_transform: [[C64::new(0.0, 0.0); 6]; 6],
            nf_transform_inv: [[C64::new(0.0, 0.0); 6]; 6],
        })
    }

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

    #[test]
    fn recurrence_set_dispatch_builds_collinear_t_and_r_families() {
        let tables = IndexTables::new(2);
        let recurrences = build_recurrence_set(&sample_collinear_point(), 2, &tables);
        let RecurrenceSet::Collinear(collinear) = recurrences else {
            panic!("expected collinear recurrence set");
        };

        assert_eq!(collinear.t.len(), 3);
        assert_eq!(collinear.r.len(), 3);
    }

    #[test]
    fn recurrence_set_dispatch_builds_triangular_inverse_distance_families() {
        let tables = IndexTables::new(2);
        let recurrences = build_recurrence_set(&sample_triangular_point(), 2, &tables);
        let RecurrenceSet::Triangular(triangular) = recurrences else {
            panic!("expected triangular recurrence set");
        };

        assert_eq!(triangular.positive_x.len(), 3);
        assert_eq!(triangular.negative_x.len(), 3);
    }
}
