use super::{
    AccelDiagnosticsProvider, DynamicsContext, DynamicsModel, TypedDynamics,
    catalog::{ModelDescriptor, ModelId, ModelInputKind, ModelSpec},
    context::{PerturbationTransform, StateFrame, UnitSystem},
    state::HamiltonianState6,
};
use crate::{
    math::polynomial::{IndexTables, Poly, PolynomialSystem},
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        state_layout::StateLayout,
    },
};

const N_DOF: usize = 3;
const STATE_DIM: usize = 2 * N_DOF;
const MODEL_NAME: &str = "hamiltonian";

pub(crate) const fn descriptor() -> ModelDescriptor {
    ModelDescriptor {
        id: ModelId::Hamiltonian,
        display_name: "Polynomial Hamiltonian",
        dim: STATE_DIM,
        param_names: &["jac_h", "clmo"],
        state_names: &["q1", "q2", "q3", "p1", "p2", "p3"],
        description: "6D canonical [q, p] Hamiltonian dynamics built from typed polynomial gradient data.",
        input_kind: ModelInputKind::HamiltonianPolynomial,
    }
}

pub(crate) fn build_spec(
    jac_h: Vec<Vec<Vec<f64>>>,
    clmo: Vec<Vec<u32>>,
) -> LeibnizResult<ModelSpec> {
    PolynomialSystem::validate_runtime_data(&jac_h, &clmo)?;
    Ok(ModelSpec::Hamiltonian { jac_h, clmo })
}

pub(crate) fn from_spec(spec: &ModelSpec) -> LeibnizResult<HamiltonianModel> {
    debug_assert!(matches!(spec, ModelSpec::Hamiltonian { .. }));
    let ModelSpec::Hamiltonian { jac_h, clmo } = spec else {
        return Err(LeibnizError::integration(
            "hamiltonian descriptor received non-hamiltonian spec",
        ));
    };
    HamiltonianModel::from_runtime_refs(jac_h, clmo)
}

/// Typed dynamics implementation for canonical polynomial Hamiltonian systems.
///
/// This mirrors the role of hiten's `HamiltonianSystem`: it owns precomputed
/// gradient data and exposes the canonical equations
/// `[dH/dp, -dH/dq]` through the typed dynamics pipeline.
///
/// Variational / STM propagation is intentionally left as a follow-up once the
/// base runtime model is integrated and validated.
#[derive(Debug, Clone)]
pub(crate) struct HamiltonianModel {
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

    pub(crate) fn inherent_model_spec(&self) -> ModelSpec {
        ModelSpec::Hamiltonian {
            jac_h: self.system.jac_h.clone(),
            clmo: self.system.clmo.clone(),
        }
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

impl TypedDynamics for HamiltonianModel {
    type State = HamiltonianState6;

    fn name(&self) -> &'static str {
        MODEL_NAME
    }

    fn rhs_typed(&self, _t: f64, state: &Self::State, dy: &mut [f64]) -> LeibnizResult<()> {
        let rhs = self.canonical_rhs(&[
            state.q[0], state.q[1], state.q[2], state.p[0], state.p[1], state.p[2],
        ]);
        dy[..STATE_DIM].copy_from_slice(&rhs);
        Ok(())
    }

    fn context(&self) -> DynamicsContext {
        DynamicsContext {
            frame: StateFrame::Unknown,
            units: UnitSystem::Unknown,
            state_layout: StateLayout::Hamiltonian6,
            perturbation_transform: PerturbationTransform::Unsupported {
                reason: "hamiltonian dynamics does not support translational perturbation composition",
            },
        }
    }
}

impl DynamicsModel for HamiltonianModel {
    fn as_any(&self) -> &dyn std::any::Any {
        self
    }

    fn as_any_mut(&mut self) -> &mut dyn std::any::Any {
        self
    }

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
        <Self as TypedDynamics>::context(self)
    }

    fn model_spec(&self) -> Option<ModelSpec> {
        Some(self.inherent_model_spec())
    }
}

impl AccelDiagnosticsProvider for HamiltonianModel {}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::polynomial::{algebra::C64, ops};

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
}
