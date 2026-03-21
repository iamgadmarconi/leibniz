use super::{
    AccelTermSample, Perturbation, PerturbationStepContext, transforms::synodic_to_inertial,
};
use crate::{
    dynamics::{
        AccelDiagnosticsProvider, Cr3bpScaling, DynamicsContext, DynamicsModel,
        PerturbationTransform, PropagationDynamics, StateLayout,
    },
    errors::{LeibnizError, LeibnizResult},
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
}

impl CompatibleDynamics {
    fn new(
        base: Box<dyn PropagationDynamics>,
        perturbations: Vec<Box<dyn Perturbation>>,
        transform: CompatibilityTransform,
    ) -> Self {
        Self {
            base,
            perturbations,
            transform,
        }
    }
}

pub fn compose_dynamics(
    base: Box<dyn PropagationDynamics>,
    perturbations: Vec<Box<dyn Perturbation>>,
) -> LeibnizResult<Box<dyn PropagationDynamics>> {
    if perturbations.is_empty() {
        return Ok(base);
    }

    let ctx = base.context();
    let transform = match compatible_transform(ctx)? {
        Some(transform) => transform,
        None => return Ok(base),
    };

    Ok(Box::new(CompatibleDynamics::new(
        base,
        perturbations,
        transform,
    )))
}

fn compatible_transform(ctx: DynamicsContext) -> LeibnizResult<Option<CompatibilityTransform>> {
    if ctx.state_layout != StateLayout::Translational6 {
        return Err(LeibnizError::ValueError(
            "perturbations require a translational 6-state model".into(),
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

        if let CompatibilityTransform::Cr3bpSynodic { scaling } = self.transform {
            let (r_in, v_in) = synodic_to_inertial(y, t, scaling.l_star, scaling.t_star);
            let mut a_pert = [0.0; 3];
            let mut step = PerturbationStepContext::default();
            for p in &self.perturbations {
                p.acceleration_with_context(
                    t * scaling.t_star,
                    &r_in,
                    &v_in,
                    &mut step,
                    &mut a_pert,
                );
            }
            let scale = scaling.t_star * scaling.t_star / scaling.l_star;
            let cos_t = t.cos();
            let sin_t = t.sin();
            dy[3] += (cos_t * a_pert[0] + sin_t * a_pert[1]) * scale;
            dy[4] += (-sin_t * a_pert[0] + cos_t * a_pert[1]) * scale;
            dy[5] += a_pert[2] * scale;
        } else {
            let r = [y[0], y[1], y[2]];
            let v = [y[3], y[4], y[5]];
            let mut a_pert = [0.0; 3];
            let mut step = PerturbationStepContext::default();
            for p in &self.perturbations {
                p.acceleration_with_context(t, &r, &v, &mut step, &mut a_pert);
            }
            dy[3] += a_pert[0];
            dy[4] += a_pert[1];
            dy[5] += a_pert[2];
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

        if let CompatibilityTransform::Cr3bpSynodic { scaling } = self.transform {
            // CR3BP rotating non-dimensional -> inertial dimensional
            let (r_in, v_in) = synodic_to_inertial(y, t, scaling.l_star, scaling.t_star);
            let scale = scaling.t_star * scaling.t_star / scaling.l_star;
            let cos_t = t.cos();
            let sin_t = t.sin();
            let mut step = PerturbationStepContext::default();
            for (idx, p) in self.perturbations.iter().enumerate() {
                let mut a_dim = [0.0; 3];
                p.acceleration_with_context(
                    t * scaling.t_star,
                    &r_in,
                    &v_in,
                    &mut step,
                    &mut a_dim,
                );
                let ax = (cos_t * a_dim[0] + sin_t * a_dim[1]) * scale;
                let ay = (-sin_t * a_dim[0] + cos_t * a_dim[1]) * scale;
                let az = a_dim[2] * scale;
                out.push(AccelTermSample::new(
                    format!("pert.{}.{}", p.term_id(), idx),
                    [ax, ay, az],
                ));
            }
            return;
        }

        let r = [y[0], y[1], y[2]];
        let v = [y[3], y[4], y[5]];
        let mut step = PerturbationStepContext::default();
        for (idx, p) in self.perturbations.iter().enumerate() {
            let mut a = [0.0; 3];
            p.acceleration_with_context(t, &r, &v, &mut step, &mut a);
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
    use crate::dynamics::{AccelDiagnosticsProvider, DynamicsContext, DynamicsModel};

    struct DummyBase {
        context: DynamicsContext,
    }

    impl DynamicsModel for DummyBase {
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
                context: DynamicsContext::cr3bp_rotating(Some(crate::dynamics::Cr3bpScaling {
                    l_star: 4.0,
                    t_star: 2.0,
                })),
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
