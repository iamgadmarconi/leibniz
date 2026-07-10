use super::{
    AccelDiagnosticsProvider, DynamicsContext, DynamicsModel, TypedDynamics,
    catalog::{ModelDescriptor, ModelId, ModelInputKind, ModelSpec},
    context::{PerturbationTransform, StateFrame, UnitSystem},
    state::HamiltonianState6,
};
use crate::{
    math::polynomial::PolynomialSystem,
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
    Ok(HamiltonianModel {
        system: PolynomialSystem::from_runtime_parts(jac_h.clone(), clmo.clone())?,
    })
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
}

impl HamiltonianModel {
    pub(crate) fn inherent_model_spec(&self) -> ModelSpec {
        let (jac_h, clmo) = self.system.clone_runtime_parts();
        ModelSpec::Hamiltonian { jac_h, clmo }
    }

    #[inline]
    pub fn canonical_rhs(&self, state: &[f64; STATE_DIM]) -> LeibnizResult<[f64; STATE_DIM]> {
        let (dh_dq, dh_dp) = self.system.eval_gradient(state)?;
        Ok([
            dh_dp[0], dh_dp[1], dh_dp[2], -dh_dq[0], -dh_dq[1], -dh_dq[2],
        ])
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
        ])?;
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
        let rhs = self.canonical_rhs(state)?;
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
    use crate::math::polynomial::{IndexTables, algebra::C64, ops};

    fn harmonic_oscillator_fixture() -> (HamiltonianModel, ModelSpec) {
        let tables = IndexTables::new(2);
        let q0 = ops::poly_variable(0, 2, &tables);
        let p0 = ops::poly_variable(3, 2, &tables);
        let q0_sq = ops::power(&q0, 2, 2, &tables);
        let p0_sq = ops::power(&p0, 2, 2, &tables);

        let mut h = ops::zero_list(2, &tables);
        ops::add_inplace(&mut h, &q0_sq, C64::new(0.5, 0.0), Some(2));
        ops::add_inplace(&mut h, &p0_sq, C64::new(0.5, 0.0), Some(2));

        let system = PolynomialSystem::from_poly(&h, &tables, 1e-12)
            .expect("harmonic oscillator coefficients should be valid");
        let (jac_h, clmo) = system.into_runtime_parts();
        let spec =
            build_spec(jac_h, clmo).expect("harmonic oscillator runtime data should be valid");
        let model =
            from_spec(&spec).expect("hamiltonian model should build through the factory path");
        (model, spec)
    }

    #[test]
    fn hamiltonian_runtime_has_one_static_identity_and_preserves_rhs_bits() {
        let (model, source_spec) = harmonic_oscillator_fixture();
        assert_eq!(
            <HamiltonianModel as TypedDynamics>::name(&model),
            MODEL_NAME
        );
        assert_eq!(
            <HamiltonianModel as DynamicsModel>::name(&model),
            MODEL_NAME
        );

        let mut rhs = [f64::NAN; STATE_DIM];
        <HamiltonianModel as DynamicsModel>::rhs(
            &model,
            0.0,
            &[1.25, 0.0, 0.0, -2.5, 0.0, 0.0],
            &mut rhs,
        )
        .expect("validated Hamiltonian runtime state should evaluate");
        assert_eq!(
            rhs.map(f64::to_bits),
            [
                (-2.5_f64).to_bits(),
                0.0_f64.to_bits(),
                0.0_f64.to_bits(),
                (-1.25_f64).to_bits(),
                (-0.0_f64).to_bits(),
                (-0.0_f64).to_bits(),
            ]
        );

        let ModelSpec::Hamiltonian {
            jac_h: source_jac_h,
            clmo: source_clmo,
        } = source_spec
        else {
            panic!("Hamiltonian fixture must contain Hamiltonian runtime data");
        };
        let ModelSpec::Hamiltonian { jac_h, clmo } = model.inherent_model_spec() else {
            panic!("Hamiltonian model must retain Hamiltonian runtime data");
        };
        assert_eq!(clmo, source_clmo);
        let coefficient_bits = |coefficients: &[Vec<Vec<f64>>]| {
            coefficients
                .iter()
                .map(|variable| {
                    variable
                        .iter()
                        .map(|degree| {
                            degree
                                .iter()
                                .map(|value| value.to_bits())
                                .collect::<Vec<_>>()
                        })
                        .collect::<Vec<_>>()
                })
                .collect::<Vec<_>>()
        };
        assert_eq!(coefficient_bits(&jac_h), coefficient_bits(&source_jac_h));
    }
}
