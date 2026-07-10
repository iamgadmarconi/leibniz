#[cfg(test)]
use super::PerturbationEvaluation;
use super::{
    AccelTermSample, Perturbation, PerturbationStateRequirement, PerturbationStepContext,
    transforms::synodic_to_inertial,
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
    let expected_dim = state_layout.expected_dim().ok_or_else(|| {
        LeibnizError::validation("perturbation-compatible state layout has no fixed dimension")
    })?;
    if base.dim() != expected_dim {
        return Err(LeibnizError::dimension_mismatch(
            "perturbation base dynamics",
            expected_dim,
            base.dim(),
        ));
    }

    for perturbation in &perturbations {
        if perturbation.required_state_layout() == PerturbationStateRequirement::TranslationalMass
            && state_layout != StateLayout::TranslationalMass7
        {
            return Err(LeibnizError::validation(format!(
                "perturbation '{}' requires a translational-mass 7-state dynamics model",
                perturbation.term_id()
            )));
        }
    }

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
            Ok(Some(CompatibilityTransform::Cr3bpSynodic {
                scaling: scaling.validate()?,
            }))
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
        if !t.is_finite() {
            return Err(LeibnizError::validation(format!(
                "perturbation composition time must be finite, got {t}"
            )));
        }
        let expected_dim = self.state_layout.expected_dim().ok_or_else(|| {
            LeibnizError::validation("perturbation state layout has no dimension")
        })?;
        if y.len() != expected_dim {
            return Err(LeibnizError::dimension_mismatch(
                "perturbation state",
                expected_dim,
                y.len(),
            ));
        }
        if dy.len() != expected_dim {
            return Err(LeibnizError::dimension_mismatch(
                "perturbation derivative",
                expected_dim,
                dy.len(),
            ));
        }
        if let Some((index, value)) = y
            .iter()
            .copied()
            .enumerate()
            .find(|(_, value)| !value.is_finite())
        {
            return Err(LeibnizError::validation(format!(
                "perturbation state[{index}] must be finite, got {value}"
            )));
        }

        // The base derivative and every perturbation contribution are built
        // in scratch storage. The caller's derivative is committed only once
        // the complete RHS has been validated.
        let mut derivative_buffer = [0.0; 7];
        let candidate_derivative = &mut derivative_buffer[..expected_dim];
        self.base.rhs(t, y, candidate_derivative)?;
        if let Some((index, value)) = candidate_derivative
            .iter()
            .copied()
            .enumerate()
            .find(|(_, value)| !value.is_finite())
        {
            return Err(LeibnizError::runtime(format!(
                "base dynamics produced non-finite derivative[{index}]={value}"
            )));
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
            let sample = p.sample_for_state_with_context(
                perturbation_time,
                state,
                self.state_layout == StateLayout::TranslationalMass7,
                &mut step,
            )?;
            for (index, contribution) in sample.acceleration_km_s2().into_iter().enumerate() {
                let sum = a_pert[index] + contribution;
                if !sum.is_finite() {
                    return Err(LeibnizError::runtime(format!(
                        "perturbation acceleration accumulation became non-finite at component {index}"
                    )));
                }
                a_pert[index] = sum;
            }
            let mass_sum = dm_dt + sample.mass_derivative_kg_s();
            if !mass_sum.is_finite() {
                return Err(LeibnizError::runtime(
                    "perturbation mass-derivative accumulation became non-finite",
                ));
            }
            dm_dt = mass_sum;
        }

        let acceleration_contribution = if rotate_back {
            let cos_t = t.cos();
            let sin_t = t.sin();
            [
                (cos_t * a_pert[0] + sin_t * a_pert[1]) * acceleration_scale,
                (-sin_t * a_pert[0] + cos_t * a_pert[1]) * acceleration_scale,
                a_pert[2] * acceleration_scale,
            ]
        } else {
            a_pert
        };
        for (axis, contribution) in acceleration_contribution.into_iter().enumerate() {
            let index = axis + 3;
            let value = candidate_derivative[index] + contribution;
            if !value.is_finite() {
                return Err(LeibnizError::runtime(format!(
                    "composed acceleration derivative[{index}] became non-finite"
                )));
            }
            candidate_derivative[index] = value;
        }

        if self.state_layout == StateLayout::TranslationalMass7 {
            let value = candidate_derivative[6] + dm_dt * mass_scale;
            if !value.is_finite() {
                return Err(LeibnizError::runtime(
                    "composed mass derivative became non-finite",
                ));
            }
            candidate_derivative[6] = value;
        }
        dy.copy_from_slice(candidate_derivative);
        Ok(())
    }
}

impl AccelDiagnosticsProvider for CompatibleDynamics {
    fn declared_accel_terms(&self) -> LeibnizResult<Vec<String>> {
        let mut terms = self.base.declared_accel_terms()?;
        terms.reserve(self.perturbations.len());
        for (idx, p) in self.perturbations.iter().enumerate() {
            terms.push(format!("pert.{}.{}", p.term_id(), idx));
        }
        Ok(terms)
    }

    fn accel_terms(&self, t: f64, y: &[f64]) -> LeibnizResult<Vec<AccelTermSample>> {
        super::diagnostics::validate_diagnostic_query("composed acceleration", t, y, self.dim())?;
        let mut terms = self.base.accel_terms(t, y)?;
        terms.reserve(self.perturbations.len());

        let mut state_buffer = [0.0; 7];
        let (state, perturbation_time, acceleration_scale, rotate_back) = match self.transform {
            CompatibilityTransform::Identity => (
                self.write_translational_state(y, &mut state_buffer)?,
                t,
                1.0,
                false,
            ),
            CompatibilityTransform::Cr3bpSynodic { scaling } => (
                self.write_inertial_state(y, t, scaling, &mut state_buffer)?,
                t * scaling.t_star,
                scaling.t_star * scaling.t_star / scaling.l_star,
                true,
            ),
        };

        let mut step = PerturbationStepContext::default();
        for (idx, p) in self.perturbations.iter().enumerate() {
            let term_id = format!("pert.{}.{}", p.term_id(), idx);
            let mut a = [0.0; 3];
            let evaluation = p
                .acceleration_for_state_with_context(
                    perturbation_time,
                    state,
                    &mut step,
                    &mut a,
                )
                .map_err(|error| {
                    LeibnizError::runtime(format!(
                        "acceleration diagnostic term '{term_id}' failed at time {t} (perturbation time {perturbation_time}): {error}"
                    ))
                })?;
            if rotate_back {
                let cos_t = t.cos();
                let sin_t = t.sin();
                a = [
                    (cos_t * a[0] + sin_t * a[1]) * acceleration_scale,
                    (-sin_t * a[0] + cos_t * a[1]) * acceleration_scale,
                    a[2] * acceleration_scale,
                ];
            }
            super::diagnostics::validate_diagnostic_vector("acceleration", &term_id, t, a)?;
            terms.push(
                AccelTermSample::new(term_id, a)
                    .with_density_provenance(evaluation.density_provenance),
            );
        }
        Ok(terms)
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
            self.context.state_layout.expected_dim().unwrap_or(6)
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
        fn declared_accel_terms(&self) -> LeibnizResult<Vec<String>> {
            Ok(Vec::new())
        }

        fn accel_terms(&self, _t: f64, _y: &[f64]) -> LeibnizResult<Vec<AccelTermSample>> {
            Ok(Vec::new())
        }
    }

    struct ConstantPerturbation {
        id: &'static str,
        accel: [f64; 3],
    }

    struct FailingPerturbation;

    struct NonFinitePerturbation;

    struct NonFiniteMassDerivativePerturbation;

    struct MassRequiredPerturbation;

    struct MassHookRejectingPerturbation;

    impl Perturbation for FailingPerturbation {
        fn term_id(&self) -> &'static str {
            "failing"
        }

        fn acceleration(
            &self,
            _t: f64,
            _r: &[f64; 3],
            _v: &[f64; 3],
            _a_out: &mut [f64; 3],
        ) -> LeibnizResult<PerturbationEvaluation> {
            Err(LeibnizError::runtime("perturbation provider failed"))
        }
    }

    impl Perturbation for NonFinitePerturbation {
        fn term_id(&self) -> &'static str {
            "nonfinite"
        }

        fn acceleration(
            &self,
            _t: f64,
            _r: &[f64; 3],
            _v: &[f64; 3],
            a_out: &mut [f64; 3],
        ) -> LeibnizResult<PerturbationEvaluation> {
            a_out[0] = f64::NAN;
            Ok(PerturbationEvaluation::default())
        }
    }

    impl Perturbation for NonFiniteMassDerivativePerturbation {
        fn term_id(&self) -> &'static str {
            "nonfinite_mass_derivative"
        }

        fn acceleration(
            &self,
            _t: f64,
            _r: &[f64; 3],
            _v: &[f64; 3],
            _a_out: &mut [f64; 3],
        ) -> LeibnizResult<PerturbationEvaluation> {
            Ok(PerturbationEvaluation::default())
        }

        fn mass_derivative_for_state(&self, _t: f64, _state: &[f64]) -> LeibnizResult<f64> {
            Ok(f64::NEG_INFINITY)
        }
    }

    impl Perturbation for MassRequiredPerturbation {
        fn term_id(&self) -> &'static str {
            "mass_required"
        }

        fn required_state_layout(&self) -> PerturbationStateRequirement {
            PerturbationStateRequirement::TranslationalMass
        }

        fn acceleration(
            &self,
            _t: f64,
            _r: &[f64; 3],
            _v: &[f64; 3],
            _a_out: &mut [f64; 3],
        ) -> LeibnizResult<PerturbationEvaluation> {
            Ok(PerturbationEvaluation::default())
        }
    }

    impl Perturbation for MassHookRejectingPerturbation {
        fn term_id(&self) -> &'static str {
            "mass_hook_rejecting"
        }

        fn acceleration(
            &self,
            _t: f64,
            _r: &[f64; 3],
            _v: &[f64; 3],
            a_out: &mut [f64; 3],
        ) -> LeibnizResult<PerturbationEvaluation> {
            a_out[0] += 0.25;
            Ok(PerturbationEvaluation::default())
        }

        fn mass_derivative_for_state(&self, _t: f64, _state: &[f64]) -> LeibnizResult<f64> {
            Err(LeibnizError::runtime(
                "mass derivative requires a mass-bearing state",
            ))
        }
    }

    impl Perturbation for ConstantPerturbation {
        fn term_id(&self) -> &'static str {
            self.id
        }

        fn acceleration(
            &self,
            _t: f64,
            _r: &[f64; 3],
            _v: &[f64; 3],
            a_out: &mut [f64; 3],
        ) -> LeibnizResult<PerturbationEvaluation> {
            a_out[0] += self.accel[0];
            a_out[1] += self.accel[1];
            a_out[2] += self.accel[2];
            Ok(PerturbationEvaluation::default())
        }
    }

    #[test]
    fn compose_inertial_model_adds_perturbation_acceleration() {
        let model = compose_dynamics(
            Box::new(DummyBase {
                context: DynamicsContext::inertial_translational(
                    crate::environment::frames::InertialAxes::J2000,
                ),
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
    fn composed_rhs_propagates_perturbation_provider_failure() {
        let model = compose_dynamics(
            Box::new(DummyBase {
                context: DynamicsContext::inertial_translational(
                    crate::environment::frames::InertialAxes::J2000,
                ),
            }),
            vec![Box::new(FailingPerturbation)],
        )
        .expect("composition should build");
        let state = [7000.0, 0.0, 0.0, 0.0, 7.5, 0.0];
        let mut derivative = [0.0; 6];

        let error = model
            .rhs(0.0, &state, &mut derivative)
            .expect_err("perturbation failure must escape composed RHS");

        assert!(error.to_string().contains("perturbation provider failed"));
    }

    #[test]
    fn composed_rhs_rejects_missing_layout_or_nonfinite_component_before_accumulation() {
        let context = DynamicsContext::inertial_translational(
            crate::environment::frames::InertialAxes::J2000,
        );
        let layout_error = compose_dynamics(
            Box::new(DummyBase { context }),
            vec![Box::new(MassRequiredPerturbation)],
        )
        .err()
        .expect("mass-dependent perturbation must reject a six-state model");
        assert!(
            layout_error
                .to_string()
                .contains("translational-mass 7-state")
        );

        let model = compose_dynamics(
            Box::new(DummyBase { context }),
            vec![Box::new(NonFinitePerturbation)],
        )
        .expect("layout-compatible perturbation should compose");
        let state = [7_000.0, 0.0, 0.0, 0.0, 7.5, 0.0];
        let mut derivative = [42.0; 6];
        let error = model
            .rhs(0.0, &state, &mut derivative)
            .expect_err("non-finite component output must fail the complete RHS");
        assert!(error.to_string().contains("non-finite acceleration"));
        assert_eq!(
            derivative, [42.0; 6],
            "failed composition must not partially commit its scratch derivative"
        );

        let mut malformed_derivative = [24.0; 6];
        model
            .rhs(0.0, &[0.0; 5], &mut malformed_derivative)
            .expect_err("short state must fail before base or perturbation evaluation");
        assert_eq!(malformed_derivative, [24.0; 6]);

        let mut nonfinite_derivative = [12.0; 6];
        let mut nonfinite_state = state;
        nonfinite_state[4] = f64::INFINITY;
        model
            .rhs(0.0, &nonfinite_state, &mut nonfinite_derivative)
            .expect_err("non-finite state must fail before base or perturbation evaluation");
        assert_eq!(nonfinite_derivative, [12.0; 6]);

        let mut nonfinite_time_derivative = [8.0; 6];
        model
            .rhs(f64::NAN, &state, &mut nonfinite_time_derivative)
            .expect_err("non-finite time must fail before base or perturbation evaluation");
        assert_eq!(nonfinite_time_derivative, [8.0; 6]);

        let mass_context = DynamicsContext {
            state_layout: StateLayout::TranslationalMass7,
            ..context
        };
        let mass_model = compose_dynamics(
            Box::new(DummyBase {
                context: mass_context,
            }),
            vec![Box::new(NonFiniteMassDerivativePerturbation)],
        )
        .expect("mass-layout perturbation should compose");
        let mut mass_derivative = [6.0; 7];
        mass_model
            .rhs(
                0.0,
                &[7_000.0, 0.0, 0.0, 0.0, 7.5, 0.0, 250.0],
                &mut mass_derivative,
            )
            .expect_err("non-finite component mass derivative must fail atomically");
        assert_eq!(mass_derivative, [6.0; 7]);
    }

    #[test]
    fn translational_six_rhs_does_not_evaluate_irrelevant_mass_hook() {
        let model = compose_dynamics(
            Box::new(DummyBase {
                context: DynamicsContext::inertial_translational(
                    crate::environment::frames::InertialAxes::J2000,
                ),
            }),
            vec![Box::new(MassHookRejectingPerturbation)],
        )
        .expect("composition should build");
        let mut derivative = [0.0; 6];

        model
            .rhs(0.0, &[7000.0, 0.0, 0.0, 0.0, 7.5, 0.0], &mut derivative)
            .expect("six-state RHS must skip the mass derivative hook");

        assert_eq!(derivative[3], 0.25);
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
