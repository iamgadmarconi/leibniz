use std::sync::Arc;

use crate::{
    math::polynomial::{IndexTables, Poly, PolynomialSystem},
    runtime::errors::LeibnizResult,
};

#[derive(Debug, Clone)]
pub struct PreparedCenterManifold {
    system: PolynomialSystem,
    energy_polynomial: Arc<Poly>,
    tables: Arc<IndexTables>,
}

impl PreparedCenterManifold {
    pub fn new(system: PolynomialSystem, energy_polynomial: Poly, tables: IndexTables) -> Self {
        Self {
            system,
            energy_polynomial: Arc::new(energy_polynomial),
            tables: Arc::new(tables),
        }
    }

    pub fn from_poly(poly_h: Poly, tables: IndexTables, imag_tol: f64) -> LeibnizResult<Self> {
        let system = PolynomialSystem::from_poly(&poly_h, &tables, imag_tol)?;
        Ok(Self::new(system, poly_h, tables))
    }

    pub fn from_runtime_parts(
        jac_h: Vec<Vec<Vec<f64>>>,
        clmo: Vec<Vec<u32>>,
        energy_polynomial: Poly,
        tables: IndexTables,
    ) -> LeibnizResult<Self> {
        let system = PolynomialSystem::from_runtime_parts(jac_h, clmo)?;
        Ok(Self::new(system, energy_polynomial, tables))
    }

    pub fn system(&self) -> &PolynomialSystem {
        &self.system
    }

    pub fn energy_polynomial(&self) -> &Poly {
        self.energy_polynomial.as_ref()
    }

    pub fn tables(&self) -> &IndexTables {
        self.tables.as_ref()
    }
}

#[cfg(test)]
mod tests {
    use super::PreparedCenterManifold;
    use crate::math::polynomial::{IndexTables, PolynomialSystem, algebra::C64, ops};

    fn harmonic_polynomial() -> (crate::math::polynomial::Poly, IndexTables, PolynomialSystem) {
        let tables = IndexTables::new(2);
        let q0 = ops::poly_variable(0, 2, &tables);
        let p0 = ops::poly_variable(3, 2, &tables);
        let q0_sq = ops::power(&q0, 2, 2, &tables);
        let p0_sq = ops::power(&p0, 2, 2, &tables);

        let mut h = ops::zero_list(2, &tables);
        ops::add_inplace(&mut h, &q0_sq, C64::new(0.5, 0.0), Some(2));
        ops::add_inplace(&mut h, &p0_sq, C64::new(0.5, 0.0), Some(2));

        let system = PolynomialSystem::from_poly(&h, &tables, 1.0e-12)
            .expect("harmonic Hamiltonian should build");
        (h, tables, system)
    }

    #[test]
    fn prepared_center_manifold_owns_polynomial_system_directly() {
        let (energy_polynomial, tables, system) = harmonic_polynomial();
        let expected_clmo = tables.clmo.clone();
        let prepared =
            PreparedCenterManifold::new(system.clone(), energy_polynomial.clone(), tables);

        assert_eq!(
            prepared.system().jacobian_coefficients(),
            system.jacobian_coefficients()
        );
        assert_eq!(
            prepared.system().coefficient_layout(),
            system.coefficient_layout()
        );
        assert_eq!(prepared.energy_polynomial(), &energy_polynomial);
        assert_eq!(prepared.tables().clmo, expected_clmo);
        assert_eq!(prepared.tables().max_deg, 2);
    }
}
