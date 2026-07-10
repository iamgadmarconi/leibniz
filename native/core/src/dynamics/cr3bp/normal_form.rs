use super::equilibria::{Cr3bpLibrationPointId, point_data};
use crate::{
    dynamics::{
        center_manifold::runtime::PreparedCenterManifold,
        hamiltonian::{
            assembly::assemble_cr3bp_hamiltonian,
            center::{lie_expansion, lie_transform_center},
            transforms::{
                poly_local_to_real_modal, restrict_to_center_manifold, substitute_complex,
                substitute_real,
            },
        },
    },
    math::polynomial::{IndexTables, Poly},
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Lowest polynomial degree that contains the quadratic Hamiltonian required
/// by the normal-form construction.
pub const MIN_NORMAL_FORM_DEGREE: usize = 2;
/// Highest normal-form degree supported by the bounded six-variable runtime.
pub const MAX_NORMAL_FORM_DEGREE: usize = 12;
/// Maximum total number of homogeneous monomials through the supported degree.
pub const MAX_NORMAL_FORM_MONOMIALS: usize = 20_000;
/// Conservative quadratic coefficient-work ceiling for one normalization.
pub const MAX_NORMAL_FORM_MONOMIAL_WORK: usize = 400_000_000;

/// Validated normal-form truncation degree.
///
/// Construction checks both the degree range and the six-variable
/// combinatorial coefficient work. Downstream code therefore cannot reach an
/// [`IndexTables`] allocation with an unchecked caller-sized degree.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub struct NormalFormDegree {
    value: usize,
    monomial_count: usize,
    monomial_work: usize,
}

impl NormalFormDegree {
    pub fn new(value: usize) -> LeibnizResult<Self> {
        if !(MIN_NORMAL_FORM_DEGREE..=MAX_NORMAL_FORM_DEGREE).contains(&value) {
            return Err(LeibnizError::validation(format!(
                "normal-form degree must be in {MIN_NORMAL_FORM_DEGREE}..={MAX_NORMAL_FORM_DEGREE}, got {value}"
            )));
        }
        let n = value
            .checked_add(crate::math::polynomial::base::N_VARS)
            .ok_or_else(|| {
                LeibnizError::validation("normal-form monomial-count arithmetic overflow")
            })?;
        // Hockey-stick identity: sum_{d=0}^{D} C(d+5, 5) = C(D+6, 6).
        let monomial_count = checked_binomial(n, crate::math::polynomial::base::N_VARS)?;
        if monomial_count > MAX_NORMAL_FORM_MONOMIALS {
            return Err(LeibnizError::validation(format!(
                "normal-form coefficient count {monomial_count} exceeds the supported limit of {MAX_NORMAL_FORM_MONOMIALS}"
            )));
        }
        let monomial_work = monomial_count.checked_mul(monomial_count).ok_or_else(|| {
            LeibnizError::validation("normal-form monomial-work arithmetic overflow")
        })?;
        if monomial_work > MAX_NORMAL_FORM_MONOMIAL_WORK {
            return Err(LeibnizError::validation(format!(
                "normal-form monomial work {monomial_work} exceeds the supported limit of {MAX_NORMAL_FORM_MONOMIAL_WORK}"
            )));
        }
        Ok(Self {
            value,
            monomial_count,
            monomial_work,
        })
    }

    pub const fn get(self) -> usize {
        self.value
    }

    pub const fn monomial_count(self) -> usize {
        self.monomial_count
    }

    pub const fn monomial_work(self) -> usize {
        self.monomial_work
    }
}

impl TryFrom<usize> for NormalFormDegree {
    type Error = LeibnizError;

    fn try_from(value: usize) -> Result<Self, Self::Error> {
        Self::new(value)
    }
}

fn checked_binomial(n: usize, k: usize) -> LeibnizResult<usize> {
    if k > n {
        return Ok(0);
    }
    let k = k.min(n - k);
    let mut result = 1usize;
    for divisor in 1..=k {
        let factor = n - k + divisor;
        result = result.checked_mul(factor).ok_or_else(|| {
            LeibnizError::validation("normal-form monomial-count arithmetic overflow")
        })? / divisor;
    }
    Ok(result)
}

#[derive(Debug, Clone)]
pub struct PreparedCr3bpCenterManifold {
    pub runtime: PreparedCenterManifold,
    pub energy_polynomial: Poly,
    pub generating_functions: Vec<Poly>,
}

pub(crate) fn prepare_center_manifold_runtime(
    mu: f64,
    libration_point: Cr3bpLibrationPointId,
    degree: NormalFormDegree,
) -> LeibnizResult<PreparedCr3bpCenterManifold> {
    let degree = degree.get();
    let point = point_data(mu, libration_point, degree)?;
    let tables = IndexTables::new(degree);
    let tol = 1.0e-12;
    let local = assemble_cr3bp_hamiltonian(&point, degree);
    let real_modal = poly_local_to_real_modal(&point, &local, degree, tol, &tables);
    let complex_modal = substitute_complex(&real_modal, degree, tol, point.mix_pairs(), &tables);
    let (complex_partial, generating_poly, _) =
        lie_transform_center(&point, &complex_modal, degree, tol, &tables);
    let complex_center = restrict_to_center_manifold(&point, &complex_partial, tol, &tables);
    let real_center = substitute_real(&complex_center, degree, tol, point.mix_pairs(), &tables);
    let runtime = PreparedCenterManifold::from_poly(real_center.clone(), tables, tol)?;
    let generating_functions =
        lie_expansion(&generating_poly, degree, false, true, tol, runtime.tables());
    Ok(PreparedCr3bpCenterManifold {
        runtime,
        energy_polynomial: real_center,
        generating_functions,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    const MU: f64 = 0.012150585609624;

    #[test]
    fn center_manifold_runtime_builds_for_earth_moon_l1() {
        let prepared = prepare_center_manifold_runtime(
            MU,
            Cr3bpLibrationPointId::L1,
            NormalFormDegree::new(4).unwrap(),
        )
        .unwrap();
        assert_eq!(prepared.runtime.tables().max_deg, 4);
    }

    #[test]
    fn normal_form_degree_rejects_combinatorial_work_before_index_allocation() {
        let maximum = NormalFormDegree::new(MAX_NORMAL_FORM_DEGREE)
            .expect("the documented maximum degree must remain supported");
        assert_eq!(maximum.get(), MAX_NORMAL_FORM_DEGREE);
        assert!(maximum.monomial_count() <= MAX_NORMAL_FORM_MONOMIALS);
        assert!(maximum.monomial_work() <= MAX_NORMAL_FORM_MONOMIAL_WORK);

        let above_maximum = MAX_NORMAL_FORM_DEGREE
            .checked_add(1)
            .expect("small documented maximum must be incrementable");
        assert!(
            NormalFormDegree::new(above_maximum)
                .expect_err("max+1 must fail before IndexTables allocation")
                .to_string()
                .contains("normal-form degree")
        );
        assert!(
            NormalFormDegree::new(usize::MAX)
                .expect_err("usize::MAX must fail before degree+variable arithmetic")
                .to_string()
                .contains("normal-form degree")
        );
    }
}
