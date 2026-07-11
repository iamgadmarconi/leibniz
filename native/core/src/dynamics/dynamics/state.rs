use super::{AccelDiagnosticsProvider, DynamicsContext, DynamicsModel, StateLayout};
use crate::runtime::errors::{LeibnizError, LeibnizResult};

#[derive(Debug, Clone, PartialEq)]
pub struct TranslationalState6 {
    pub position: [f64; 3],
    pub velocity: [f64; 3],
}

#[derive(Debug, Clone, PartialEq)]
pub struct TranslationalMassState7 {
    pub translational: TranslationalState6,
    pub mass_kg: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct VariationalState42 {
    pub base: TranslationalState6,
    pub stm_flat: [f64; 36],
}

#[derive(Debug, Clone, PartialEq)]
pub struct HamiltonianState6 {
    pub q: [f64; 3],
    pub p: [f64; 3],
}

pub trait DynamicsState: Clone + Send + Sync + 'static {
    const DIM: usize;

    fn layout() -> StateLayout;
    fn decode(values: &[f64]) -> LeibnizResult<Self>;
    fn encode(&self) -> Vec<f64>;
}

impl DynamicsState for TranslationalState6 {
    const DIM: usize = 6;

    fn layout() -> StateLayout {
        StateLayout::Translational6
    }

    fn decode(values: &[f64]) -> LeibnizResult<Self> {
        validate_state_len("translational state", values.len(), Self::DIM)?;
        Ok(Self {
            position: [values[0], values[1], values[2]],
            velocity: [values[3], values[4], values[5]],
        })
    }

    fn encode(&self) -> Vec<f64> {
        vec![
            self.position[0],
            self.position[1],
            self.position[2],
            self.velocity[0],
            self.velocity[1],
            self.velocity[2],
        ]
    }
}

impl DynamicsState for TranslationalMassState7 {
    const DIM: usize = 7;

    fn layout() -> StateLayout {
        StateLayout::TranslationalMass7
    }

    fn decode(values: &[f64]) -> LeibnizResult<Self> {
        validate_state_len("translational mass state", values.len(), Self::DIM)?;
        Ok(Self {
            translational: TranslationalState6 {
                position: [values[0], values[1], values[2]],
                velocity: [values[3], values[4], values[5]],
            },
            mass_kg: values[6],
        })
    }

    fn encode(&self) -> Vec<f64> {
        vec![
            self.translational.position[0],
            self.translational.position[1],
            self.translational.position[2],
            self.translational.velocity[0],
            self.translational.velocity[1],
            self.translational.velocity[2],
            self.mass_kg,
        ]
    }
}

impl DynamicsState for VariationalState42 {
    const DIM: usize = 42;

    fn layout() -> StateLayout {
        StateLayout::Variational42
    }

    fn decode(values: &[f64]) -> LeibnizResult<Self> {
        validate_state_len("variational state", values.len(), Self::DIM)?;
        let mut stm_flat = [0.0; 36];
        stm_flat.copy_from_slice(&values[..36]);
        Ok(Self {
            base: TranslationalState6 {
                position: [values[36], values[37], values[38]],
                velocity: [values[39], values[40], values[41]],
            },
            stm_flat,
        })
    }

    fn encode(&self) -> Vec<f64> {
        let mut values = Vec::with_capacity(Self::DIM);
        values.extend_from_slice(&self.stm_flat);
        values.extend_from_slice(&self.base.encode());
        values
    }
}

impl DynamicsState for HamiltonianState6 {
    const DIM: usize = 6;

    fn layout() -> StateLayout {
        StateLayout::Hamiltonian6
    }

    fn decode(values: &[f64]) -> LeibnizResult<Self> {
        validate_state_len("hamiltonian state", values.len(), Self::DIM)?;
        Ok(Self {
            q: [values[0], values[1], values[2]],
            p: [values[3], values[4], values[5]],
        })
    }

    fn encode(&self) -> Vec<f64> {
        vec![
            self.q[0], self.q[1], self.q[2], self.p[0], self.p[1], self.p[2],
        ]
    }
}

impl VariationalState42 {
    pub fn with_identity_stm(base: TranslationalState6) -> Self {
        let mut stm_flat = [0.0; 36];
        for i in 0..6 {
            stm_flat[i * 6 + i] = 1.0;
        }
        Self { base, stm_flat }
    }

    pub fn split(&self) -> (&TranslationalState6, &[f64; 36]) {
        (&self.base, &self.stm_flat)
    }
}

pub trait TypedDynamics: Send {
    type State: DynamicsState;

    fn name(&self) -> &'static str;
    fn rhs_typed(&self, t: f64, state: &Self::State, dy: &mut [f64]) -> LeibnizResult<()>;
    fn context(&self) -> DynamicsContext;
}

pub struct TypedDynamicsAdapter<T: TypedDynamics> {
    inner: T,
}

impl<T: TypedDynamics> TypedDynamicsAdapter<T> {
    pub fn new(inner: T) -> Self {
        Self { inner }
    }
}

impl<T: TypedDynamics + DynamicsModel + 'static> DynamicsModel for TypedDynamicsAdapter<T> {
    fn as_any(&self) -> &dyn std::any::Any {
        self
    }

    fn as_any_mut(&mut self) -> &mut dyn std::any::Any {
        self
    }

    fn name(&self) -> &'static str {
        TypedDynamics::name(&self.inner)
    }

    fn dim(&self) -> usize {
        T::State::DIM
    }

    fn rhs(&self, t: f64, y: &[f64], dy: &mut [f64]) -> LeibnizResult<()> {
        validate_state_len("typed dynamics input state", y.len(), T::State::DIM)?;
        validate_state_len("typed dynamics derivative buffer", dy.len(), T::State::DIM)?;
        dy.fill(0.0);
        let state = T::State::decode(y)?;
        TypedDynamics::rhs_typed(&self.inner, t, &state, dy)
    }

    fn context(&self) -> DynamicsContext {
        let mut context = TypedDynamics::context(&self.inner);
        debug_assert_eq!(context.state_layout, T::State::layout());
        context.state_layout = T::State::layout();
        context
    }

    fn model_spec(&self) -> Option<super::ModelSpec> {
        DynamicsModel::model_spec(&self.inner)
    }
}

impl<T> AccelDiagnosticsProvider for TypedDynamicsAdapter<T>
where
    T: TypedDynamics + AccelDiagnosticsProvider + 'static,
{
    fn declared_accel_terms(&self) -> LeibnizResult<Vec<String>> {
        self.inner.declared_accel_terms()
    }

    fn accel_terms(
        &self,
        t: f64,
        y: &[f64],
    ) -> LeibnizResult<Vec<super::perturbations::AccelTermSample>> {
        self.inner.accel_terms(t, y)
    }
}

fn validate_state_len(label: &str, actual: usize, expected: usize) -> LeibnizResult<()> {
    if actual != expected {
        return Err(LeibnizError::validation(format!(
            "{label} must have length {expected}, got {actual}",
        )));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use super::{
        DynamicsState, HamiltonianState6, StateLayout, TranslationalMassState7,
        TranslationalState6, TypedDynamicsAdapter, VariationalState42,
    };
    use crate::{
        dynamics::dynamics::{DynamicsModel, cr3bp::Cr3bp, n_body::NBody, two_body::TwoBody},
        runtime::units::{Cr3bpMassRatio, GravitationalParameterKm3S2},
    };

    fn rhs(model: &dyn DynamicsModel, t: f64, state: &[f64]) -> Vec<f64> {
        let mut dy = vec![0.0; model.dim()];
        model.rhs(t, state, &mut dy).expect("rhs should succeed");
        dy
    }

    #[test]
    fn translational_state6_round_trips_through_flat_state() {
        let state = TranslationalState6 {
            position: [7000.0, -120.0, 35.0],
            velocity: [0.5, 7.4, -1.2],
        };

        let encoded = state.encode();
        let decoded = TranslationalState6::decode(&encoded).expect("state should decode");

        assert_eq!(TranslationalState6::DIM, 6);
        assert_eq!(TranslationalState6::layout(), StateLayout::Translational6);
        assert_eq!(decoded, state);
        assert_eq!(decoded.encode(), encoded);
    }

    #[test]
    fn variational_state42_round_trips_through_flat_state() {
        let state = VariationalState42 {
            base: TranslationalState6 {
                position: [0.8, -0.02, 0.1],
                velocity: [0.01, 0.22, -0.03],
            },
            stm_flat: std::array::from_fn(|index| index as f64 / 10.0),
        };

        let encoded = state.encode();
        let decoded = VariationalState42::decode(&encoded).expect("state should decode");

        assert_eq!(VariationalState42::DIM, 42);
        assert_eq!(VariationalState42::layout(), StateLayout::Variational42);
        assert_eq!(decoded, state);
        assert_eq!(decoded.encode(), encoded);
    }

    #[test]
    fn translational_mass_state7_round_trips_through_flat_state() {
        let state = TranslationalMassState7 {
            translational: TranslationalState6 {
                position: [7000.0, -120.0, 35.0],
                velocity: [0.5, 7.4, -1.2],
            },
            mass_kg: 523.5,
        };

        let encoded = state.encode();
        let decoded = TranslationalMassState7::decode(&encoded).expect("state should decode");

        assert_eq!(TranslationalMassState7::DIM, 7);
        assert_eq!(
            TranslationalMassState7::layout(),
            StateLayout::TranslationalMass7
        );
        assert_eq!(decoded, state);
        assert_eq!(decoded.encode(), encoded);
    }

    #[test]
    fn hamiltonian_state6_round_trips_through_flat_state() {
        let state = HamiltonianState6 {
            q: [0.5, -0.25, 1.5],
            p: [2.0, -1.0, 0.75],
        };

        let encoded = state.encode();
        let decoded = HamiltonianState6::decode(&encoded).expect("state should decode");

        assert_eq!(HamiltonianState6::DIM, 6);
        assert_eq!(HamiltonianState6::layout(), StateLayout::Hamiltonian6);
        assert_eq!(decoded, state);
        assert_eq!(decoded.encode(), encoded);
    }

    #[test]
    fn typed_adapter_preserves_builtin_model_rhs() {
        let two_body = TwoBody::new(
            GravitationalParameterKm3S2::new(398600.4418)
                .expect("test gravitational parameter should be valid"),
        );
        let two_body_adapter = TypedDynamicsAdapter::new(two_body.clone());
        let two_body_state = [7000.0, 120.0, 20.0, -0.1, 7.5, 1.0];
        assert_eq!(
            rhs(&two_body_adapter, 0.0, &two_body_state),
            rhs(&two_body, 0.0, &two_body_state)
        );

        let cr3bp = Cr3bp::new(
            Cr3bpMassRatio::new(0.0121505856).expect("test CR3BP mass ratio should be valid"),
            Some(crate::dynamics::dynamics::Cr3bpScaling {
                l_star: 384400.0,
                t_star: 375200.0,
            }),
        )
        .expect("test CR3BP model should build");
        let cr3bp_adapter = TypedDynamicsAdapter::new(cr3bp.clone());
        let cr3bp_state = [0.8, 0.01, 0.05, -0.02, 0.2, 0.01];
        assert_eq!(
            rhs(&cr3bp_adapter, 0.25, &cr3bp_state),
            rhs(&cr3bp, 0.25, &cr3bp_state)
        );

        let n_body = NBody::new(
            398600.4418,
            &[4902.800066],
            Arc::<[f64]>::from(vec![384400.0, 0.0, 0.0, 384405.0, 10.0, -2.0]),
            Arc::<[f64]>::from(vec![
                5.0 / 60.0,
                10.0 / 60.0,
                -2.0 / 60.0,
                5.0 / 60.0,
                10.0 / 60.0,
                -2.0 / 60.0,
            ]),
            Arc::<[f64]>::from(vec![0.0, 60.0]),
        )
        .expect("n-body model should construct");
        let n_body_adapter = TypedDynamicsAdapter::new(n_body.clone());
        let n_body_state = [6678.0, 15.0, -5.0, -0.05, 7.7, 0.1];
        assert_eq!(
            rhs(&n_body_adapter, 10.0, &n_body_state),
            rhs(&n_body, 10.0, &n_body_state)
        );
    }
}
