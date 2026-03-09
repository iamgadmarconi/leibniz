use std::sync::Arc;

use crate::dynamics::HamiltonianModel;
use crate::errors::LeibnizResult;
use crate::polynomial::{IndexTables, Poly, PolynomialSystem};

#[derive(Debug, Clone)]
pub struct PreparedCenterManifold {
    model: HamiltonianModel,
    energy_polynomial: Arc<Poly>,
    tables: Arc<IndexTables>,
}

impl PreparedCenterManifold {
    pub fn new(model: HamiltonianModel, energy_polynomial: Poly, tables: IndexTables) -> Self {
        Self {
            model,
            energy_polynomial: Arc::new(energy_polynomial),
            tables: Arc::new(tables),
        }
    }

    pub fn from_poly(poly_h: Poly, tables: IndexTables, imag_tol: f64) -> LeibnizResult<Self> {
        let model = HamiltonianModel::from_poly(&poly_h, &tables, imag_tol)?;
        Ok(Self::new(model, poly_h, tables))
    }

    pub fn from_runtime_parts(
        jac_h: Vec<Vec<Vec<f64>>>,
        clmo: Vec<Vec<u32>>,
        energy_polynomial: Poly,
        tables: IndexTables,
    ) -> LeibnizResult<Self> {
        let model = HamiltonianModel::from_runtime_parts(jac_h, clmo)?;
        Ok(Self::new(model, energy_polynomial, tables))
    }

    pub fn model(&self) -> &HamiltonianModel {
        &self.model
    }

    pub fn system(&self) -> &PolynomialSystem {
        self.model.as_polynomial_system()
    }

    pub fn energy_polynomial(&self) -> &Poly {
        self.energy_polynomial.as_ref()
    }

    pub fn tables(&self) -> &IndexTables {
        self.tables.as_ref()
    }
}
