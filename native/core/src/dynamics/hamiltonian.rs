use std::collections::HashMap;

use super::catalog::{ModelDescriptor, ModelId, ModelInputKind, ModelSpec};
use super::{AccelDiagnosticsProvider, DynamicsContext, DynamicsModel, PropagationDynamics};
use crate::errors::{LeibnizError, LeibnizResult};
use crate::polynomial::{IndexTables, Poly, PolynomialSystem};

const N_DOF: usize = 3;
const STATE_DIM: usize = 2 * N_DOF;
const MODEL_NAME: &str = "hamiltonian";

pub(crate) const fn descriptor() -> ModelDescriptor {
    ModelDescriptor {
        id: ModelId::Hamiltonian,
        display_name: "Polynomial Hamiltonian",
        dim: STATE_DIM,
        param_names: &["jac_h", "clmo"],
        state_names: &["q0", "q1", "q2", "p0", "p1", "p2"],
        description: "Fixed 6D canonical Hamiltonian dynamics built from typed polynomial gradient data.",
        input_kind: ModelInputKind::HamiltonianPolynomial,
        parse_scalar_params,
        build,
    }
}

fn parse_scalar_params(_params: &HashMap<String, f64>) -> LeibnizResult<ModelSpec> {
    Err(LeibnizError::model_config(
        "hamiltonian requires typed polynomial Jacobian inputs and cannot be constructed from scalar params",
    ))
}

pub(crate) fn build_spec(
    jac_h: Vec<Vec<Vec<f64>>>,
    clmo: Vec<Vec<u32>>,
) -> LeibnizResult<ModelSpec> {
    PolynomialSystem::validate_runtime_data(&jac_h, &clmo)?;
    Ok(ModelSpec::Hamiltonian { jac_h, clmo })
}

fn build(spec: &ModelSpec) -> LeibnizResult<Box<dyn PropagationDynamics>> {
    let ModelSpec::Hamiltonian { jac_h, clmo } = spec else {
        unreachable!("hamiltonian descriptor received non-hamiltonian spec")
    };
    Ok(Box::new(HamiltonianModel::from_runtime_refs(jac_h, clmo)?))
}

/// Runtime adapter for canonical polynomial Hamiltonian systems.
///
/// This mirrors the role of hiten's `HamiltonianSystem`: it owns precomputed
/// gradient data and exposes the canonical equations
/// `[dH/dp, -dH/dq]` through `DynamicsModel`.
///
/// Variational / STM propagation is intentionally left as a follow-up once the
/// base runtime model is integrated and validated.
#[derive(Debug, Clone)]
pub struct HamiltonianModel {
    system: PolynomialSystem,
    label: String,
}

impl HamiltonianModel {
    pub fn new(system: PolynomialSystem) -> Self {
        Self::with_label(system, MODEL_NAME)
    }

    pub fn with_label(system: PolynomialSystem, label: impl Into<String>) -> Self {
        Self {
            system,
            label: label.into(),
        }
    }

    pub fn from_polynomial_system(system: PolynomialSystem) -> Self {
        Self::new(system)
    }

    pub fn from_runtime_parts(
        jac_h: Vec<Vec<Vec<f64>>>,
        clmo: Vec<Vec<u32>>,
    ) -> LeibnizResult<Self> {
        Ok(Self::new(PolynomialSystem::from_runtime_parts(
            jac_h, clmo,
        )?))
    }

    /// Like [`from_runtime_parts`](Self::from_runtime_parts) but borrows the
    /// data, cloning internally. Used by the model factory where the spec is
    /// borrowed and cannot be consumed.
    pub fn from_runtime_refs(jac_h: &[Vec<Vec<f64>>], clmo: &[Vec<u32>]) -> LeibnizResult<Self> {
        Self::from_runtime_parts(jac_h.to_vec(), clmo.to_vec())
    }

    pub fn from_poly(poly_h: &Poly, tables: &IndexTables, imag_tol: f64) -> LeibnizResult<Self> {
        let system = PolynomialSystem::from_poly(poly_h, tables, imag_tol)?;
        Ok(Self::new(system))
    }

    pub const fn n_dof(&self) -> usize {
        N_DOF
    }

    pub const fn state_dim(&self) -> usize {
        STATE_DIM
    }

    pub fn label(&self) -> &str {
        &self.label
    }

    pub fn as_polynomial_system(&self) -> &PolynomialSystem {
        &self.system
    }

    pub fn into_polynomial_system(self) -> PolynomialSystem {
        self.system
    }

    pub fn eval_gradient(&self, state: &[f64; STATE_DIM]) -> ([f64; N_DOF], [f64; N_DOF]) {
        self.system.eval_gradient(state)
    }

    pub fn d_h_dq(&self, q: &[f64; N_DOF], p: &[f64; N_DOF]) -> [f64; N_DOF] {
        let point = [q[0], q[1], q[2], p[0], p[1], p[2]];
        self.system.eval_gradient(&point).0
    }

    pub fn d_h_dp(&self, q: &[f64; N_DOF], p: &[f64; N_DOF]) -> [f64; N_DOF] {
        let point = [q[0], q[1], q[2], p[0], p[1], p[2]];
        self.system.eval_gradient(&point).1
    }

    #[inline]
    pub fn canonical_rhs(&self, state: &[f64; STATE_DIM]) -> [f64; STATE_DIM] {
        let (dh_dq, dh_dp) = self.eval_gradient(state);
        [
            dh_dp[0], dh_dp[1], dh_dp[2], -dh_dq[0], -dh_dq[1], -dh_dq[2],
        ]
    }
}

impl DynamicsModel for HamiltonianModel {
    fn name(&self) -> &'static str {
        MODEL_NAME
    }

    fn dim(&self) -> usize {
        STATE_DIM
    }

    fn rhs(&self, _t: f64, y: &[f64], dy: &mut [f64]) -> LeibnizResult<()> {
        let state: &[f64; STATE_DIM] = y.try_into().map_err(|_| {
            LeibnizError::integration("HamiltonianModel expects a 6D canonical state [q, p]")
        })?;
        if dy.len() < STATE_DIM {
            return Err(LeibnizError::integration(
                "HamiltonianModel output buffer must have length >= 6",
            ));
        }
        let rhs = self.canonical_rhs(state);
        dy[..STATE_DIM].copy_from_slice(&rhs);
        Ok(())
    }

    fn context(&self) -> DynamicsContext {
        DynamicsContext::arbitrary()
    }
}

impl AccelDiagnosticsProvider for HamiltonianModel {}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::polynomial::algebra::C64;
    use crate::polynomial::ops;

    fn harmonic_oscillator_model() -> HamiltonianModel {
        let tables = IndexTables::new(2);
        let q0 = ops::poly_variable(0, 2, &tables);
        let p0 = ops::poly_variable(3, 2, &tables);
        let q0_sq = ops::power(&q0, 2, 2, &tables);
        let p0_sq = ops::power(&p0, 2, 2, &tables);

        let mut h = ops::zero_list(2, &tables);
        ops::add_inplace(&mut h, &q0_sq, C64::new(0.5, 0.0), Some(2));
        ops::add_inplace(&mut h, &p0_sq, C64::new(0.5, 0.0), Some(2));

        HamiltonianModel::from_poly(&h, &tables, 1e-12).expect("hamiltonian model should build")
    }

    #[test]
    fn evaluates_canonical_rhs() {
        let model = harmonic_oscillator_model();
        let rhs = model.canonical_rhs(&[1.0, 0.0, 0.0, 2.0, 0.0, 0.0]);

        assert!((rhs[0] - 2.0).abs() < 1e-12);
        assert!((rhs[3] + 1.0).abs() < 1e-12);
        assert!(rhs[1].abs() < 1e-12);
        assert!(rhs[4].abs() < 1e-12);
    }

    #[test]
    fn exposes_backing_polynomial_system() {
        let model = harmonic_oscillator_model();
        let (dh_dq, dh_dp) = model
            .as_polynomial_system()
            .eval_gradient(&[0.5, 0.0, 0.0, -1.25, 0.0, 0.0]);

        assert!((dh_dq[0] - 0.5).abs() < 1e-12);
        assert!((dh_dp[0] + 1.25).abs() < 1e-12);
    }

    #[test]
    fn rejects_scalar_param_descriptor_builds() {
        let err =
            parse_scalar_params(&HashMap::new()).expect_err("scalar construction should fail");
        assert!(err.to_string().contains("typed polynomial Jacobian inputs"));
    }
}
