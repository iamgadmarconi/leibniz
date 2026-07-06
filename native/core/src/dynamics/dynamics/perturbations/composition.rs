use super::{
    AccelTermSample, Perturbation, PerturbationStepContext, transforms::synodic_to_inertial,
};
use crate::{
    dynamics::dynamics::{
        AccelDiagnosticsProvider, Cr3bpScaling, DynamicsContext, DynamicsModel,
        PerturbationTransform, PropagationDynamics, StateLayout,
        state::{DynamicsState, TranslationalMassState7, TranslationalState6},
    },
    runtime::errors::{LeibnizError, LeibnizResult},
};

#[derive(Debug, Clone, Copy, PartialEq)]
enum CompatibilityTransform {
    Identity,
    Cr3bpSynodic { scaling: Cr3bpScaling },
}

/// Wraps a perturbation-compatible `DynamicsModel` and layers additional
/// accelerations on top after the compatibility contract has been validated.
pub struct CompatibleDynamics {
    base: Box<dyn PropagationDynamics>,
    perturbations: Vec<Box<dyn Perturbation>>,
    transform: CompatibilityTransform,
    state_layout: StateLayout,
}

impl CompatibleDynamics {
    fn new(
        base: Box<dyn PropagationDynamics>,
        perturbations: Vec<Box<dyn Perturbation>>,
        transform: CompatibilityTransform,
        state_layout: StateLayout,
    ) -> Self {
        Self {
            base,
            perturbations,
            transform,
            state_layout,
        }
    }

    fn write_translational_state<'a>(
        &self,
        y: &[f64],
        out: &'a mut [f64; 7],
    ) -> LeibnizResult<&'a [f64]> {
        match self.state_layout {
            StateLayout::Translational6 => {
                let state = TranslationalState6::decode(y)?;
                out[..3].copy_from_slice(&state.position);
                out[3..6].copy_from_slice(&state.velocity);
                Ok(&out[..6])
            }
            StateLayout::TranslationalMass7 => {
                let state = TranslationalMassState7::decode(y)?;
                out[..3].copy_from_slice(&state.translational.position);
                out[3..6].copy_from_slice(&state.translational.velocity);
                out[6] = state.mass_kg;
                Ok(&out[..7])
            }
            _ => Err(LeibnizError::validation(
                "compatible dynamics requires an explicit translational state layout",
            )),
        }
    }

    fn write_inertial_state<'a>(
        &self,
        y: &[f64],
        t: f64,
        scaling: Cr3bpScaling,
        out: &'a mut [f64; 7],
    ) -> LeibnizResult<&'a [f64]> {
        match self.state_layout {
            StateLayout::Translational6 => {
                let state = TranslationalState6::decode(y)?;
                let translational = [
                    state.position[0],
                    state.position[1],
                    state.position[2],
                    state.velocity[0],
                    state.velocity[1],
                    state.velocity[2],
                ];
                let (r_in, v_in) =
                    synodic_to_inertial(&translational, t, scaling.l_star, scaling.t_star);
                out[..3].copy_from_slice(&r_in);
                out[3..6].copy_from_slice(&v_in);
                Ok(&out[..6])
            }
            StateLayout::TranslationalMass7 => {
                let state = TranslationalMassState7::decode(y)?;
                let translational = [
                    state.translational.position[0],
                    state.translational.position[1],
                    state.translational.position[2],
                    state.translational.velocity[0],
                    state.translational.velocity[1],
                    state.translational.velocity[2],
                ];
                let (r_in, v_in) =
                    synodic_to_inertial(&translational, t, scaling.l_star, scaling.t_star);
                out[..3].copy_from_slice(&r_in);
                out[3..6].copy_from_slice(&v_in);
                out[6] = state.mass_kg;
                Ok(&out[..7])
            }
            _ => Err(LeibnizError::validation(
                "compatible dynamics requires an explicit translational state layout",
            )),
        }
    }
}

pub(crate) fn compose_dynamics(
    base: Box<dyn PropagationDynamics>,
    perturbations: Vec<Box<dyn Perturbation>>,
) -> LeibnizResult<Box<dyn PropagationDynamics>> {
    if perturbations.is_empty() {
        return Ok(base);
    }

    let ctx = base.context();
    let state_layout = ctx.state_layout;
    let transform = match compatible_transform(ctx)? {
        Some(transform) => transform,
        None => return Ok(base),
    };

    Ok(Box::new(CompatibleDynamics::new(
        base,
        perturbations,
        transform,
        state_layout,
    )))
}

fn compatible_transform(ctx: DynamicsContext) -> LeibnizResult<Option<CompatibilityTransform>> {
    if !matches!(
        ctx.state_layout,
        StateLayout::Translational6 | StateLayout::TranslationalMass7
    ) {
        return Err(LeibnizError::ValueError(
            "perturbations require a translational 6-state or translational-mass 7-state model"
                .into(),
        ));
    }

    match ctx.perturbation_transform {
        PerturbationTransform::Identity => Ok(Some(CompatibilityTransform::Identity)),
        PerturbationTransform::Cr3bpSynodicToInertial { scaling } => {
            Ok(Some(CompatibilityTransform::Cr3bpSynodic { scaling }))
        }
        PerturbationTransform::Unsupported { reason } => {
            Err(LeibnizError::ValueError(reason.into()))
        }
    }
}

impl DynamicsModel for CompatibleDynamics {
    fn as_any(&self) -> &dyn std::any::Any {
        self
    }

    fn as_any_mut(&mut self) -> &mut dyn std::any::Any {
        self
    }

    fn name(&self) -> &'static str {
        "compatible"
    }

    fn dim(&self) -> usize {
        self.base.dim()
    }

    fn context(&self) -> DynamicsContext {
        self.base.context()
    }

    fn rhs(&self, t: f64, y: &[f64], dy: &mut [f64]) -> LeibnizResult<()> {
        self.base.rhs(t, y, dy)?;

        if self.perturbations.is_empty() {
            return Ok(());
        }

        let mut state_buffer = [0.0; 7];
        let (state, perturbation_time, mass_scale, acceleration_scale, rotate_back) =
            match self.transform {
                CompatibilityTransform::Identity => (
                    self.write_translational_state(y, &mut state_buffer)?,
                    t,
                    1.0,
                    1.0,
                    false,
                ),
                CompatibilityTransform::Cr3bpSynodic { scaling } => (
                    self.write_inertial_state(y, t, scaling, &mut state_buffer)?,
                    t * scaling.t_star,
                    scaling.t_star,
                    scaling.t_star * scaling.t_star / scaling.l_star,
                    true,
                ),
            };

        let mut a_pert = [0.0; 3];
        let mut dm_dt = 0.0;
        let mut step = PerturbationStepContext::default();
        for p in &self.perturbations {
            p.acceleration_for_state_with_context(perturbation_time, state, &mut step, &mut a_pert);
            if self.state_layout == StateLayout::TranslationalMass7 {
                dm_dt +=
                    p.mass_derivative_for_state_with_context(perturbation_time, state, &mut step);
            }
        }

        if rotate_back {
            let cos_t = t.cos();
            let sin_t = t.sin();
            dy[3] += (cos_t * a_pert[0] + sin_t * a_pert[1]) * acceleration_scale;
            dy[4] += (-sin_t * a_pert[0] + cos_t * a_pert[1]) * acceleration_scale;
            dy[5] += a_pert[2] * acceleration_scale;
        } else {
            dy[3] += a_pert[0];
            dy[4] += a_pert[1];
            dy[5] += a_pert[2];
        }

        if self.state_layout == StateLayout::TranslationalMass7 {
            dy[6] += dm_dt * mass_scale;
        }
        Ok(())
    }
}

impl AccelDiagnosticsProvider for CompatibleDynamics {
    fn declare_accel_terms(&self, out: &mut Vec<String>) {
        self.base.declare_accel_terms(out);
        for (idx, p) in self.perturbations.iter().enumerate() {
            out.push(format!("pert.{}.{}", p.term_id(), idx));
        }
    }

    fn accel_terms(&self, t: f64, y: &[f64], out: &mut Vec<AccelTermSample>) {
        self.base.accel_terms(t, y, out);

        if y.len() < 6 {
            return;
        }

        let mut state_buffer = [0.0; 7];
        let (state, perturbation_time, acceleration_scale, rotate_back) = match self.transform {
            CompatibilityTransform::Identity => (
                match self.write_translational_state(y, &mut state_buffer) {
                    Ok(state) => state,
                    Err(_) => return,
                },
                t,
                1.0,
                false,
            ),
            CompatibilityTransform::Cr3bpSynodic { scaling } => (
                match self.write_inertial_state(y, t, scaling, &mut state_buffer) {
                    Ok(state) => state,
                    Err(_) => return,
                },
                t * scaling.t_star,
                scaling.t_star * scaling.t_star / scaling.l_star,
                true,
            ),
        };

        let mut step = PerturbationStepContext::default();
        for (idx, p) in self.perturbations.iter().enumerate() {
            let mut a = [0.0; 3];
            p.acceleration_for_state_with_context(perturbation_time, state, &mut step, &mut a);
            if rotate_back {
                let cos_t = t.cos();
                let sin_t = t.sin();
                a = [
                    (cos_t * a[0] + sin_t * a[1]) * acceleration_scale,
                    (-sin_t * a[0] + cos_t * a[1]) * acceleration_scale,
                    a[2] * acceleration_scale,
                ];
            }
            out.push(AccelTermSample::new(
                format!("pert.{}.{}", p.term_id(), idx),
                a,
            ));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dynamics::dynamics::{AccelDiagnosticsProvider, DynamicsContext, DynamicsModel};

    struct DummyBase {
        context: DynamicsContext,
    }

    impl DynamicsModel for DummyBase {
        fn as_any(&self) -> &dyn std::any::Any {
            self
        }

        fn as_any_mut(&mut self) -> &mut dyn std::any::Any {
            self
        }

        fn name(&self) -> &'static str {
            "dummy"
        }

        fn dim(&self) -> usize {
            6
        }

        fn context(&self) -> DynamicsContext {
            self.context
        }

        fn rhs(&self, _t: f64, y: &[f64], dy: &mut [f64]) -> LeibnizResult<()> {
            dy.fill(0.0);
            dy[0] = y[3];
            dy[1] = y[4];
            dy[2] = y[5];
            Ok(())
        }
    }

    impl AccelDiagnosticsProvider for DummyBase {
        fn declare_accel_terms(&self, _out: &mut Vec<String>) {}
        fn accel_terms(&self, _t: f64, _y: &[f64], _out: &mut Vec<AccelTermSample>) {}
    }

    struct ConstantPerturbation {
        id: &'static str,
        accel: [f64; 3],
    }

    impl Perturbation for ConstantPerturbation {
        fn term_id(&self) -> &'static str {
            self.id
        }

        fn acceleration(&self, _t: f64, _r: &[f64; 3], _v: &[f64; 3], a_out: &mut [f64; 3]) {
            a_out[0] += self.accel[0];
            a_out[1] += self.accel[1];
            a_out[2] += self.accel[2];
        }
    }

    #[test]
    fn compose_inertial_model_adds_perturbation_acceleration() {
        let model = compose_dynamics(
            Box::new(DummyBase {
                context: DynamicsContext::inertial_translational(),
            }),
            vec![Box::new(ConstantPerturbation {
                id: "test",
                accel: [0.1, 0.2, 0.3],
            })],
        )
        .expect("composition should succeed");

        let mut dy = vec![0.0; 6];
        model
            .rhs(0.0, &[1.0, 0.0, 0.0, 4.0, 5.0, 6.0], &mut dy)
            .expect("rhs should succeed");
        assert_eq!(dy[0], 4.0);
        assert_eq!(dy[1], 5.0);
        assert_eq!(dy[2], 6.0);
        assert!((dy[3] - 0.1).abs() < 1e-12);
        assert!((dy[4] - 0.2).abs() < 1e-12);
        assert!((dy[5] - 0.3).abs() < 1e-12);
    }

    #[test]
    fn cr3bp_perturbations_require_explicit_scaling() {
        let err = compose_dynamics(
            Box::new(DummyBase {
                context: DynamicsContext::cr3bp_rotating(None),
            }),
            vec![Box::new(ConstantPerturbation {
                id: "test",
                accel: [1.0, 0.0, 0.0],
            })],
        )
        .err()
        .expect("composition should fail without scaling");
        assert!(err.to_string().contains("explicit dimensional scaling"));
    }

    #[test]
    fn cr3bp_scaling_enables_perturbation_transform() {
        let model = compose_dynamics(
            Box::new(DummyBase {
                context: DynamicsContext::cr3bp_rotating(Some(
                    crate::dynamics::dynamics::Cr3bpScaling {
                        l_star: 4.0,
                        t_star: 2.0,
                    },
                )),
            }),
            vec![Box::new(ConstantPerturbation {
                id: "test",
                accel: [2.0, 0.0, 0.0],
            })],
        )
        .expect("composition should succeed");

        let mut dy = vec![0.0; 6];
        model
            .rhs(0.0, &[1.0, 0.0, 0.0, 0.0, 0.0, 0.0], &mut dy)
            .expect("rhs should succeed");
        assert!((dy[3] - 2.0).abs() < 1e-12);
    }
}
