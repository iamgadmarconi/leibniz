pub(crate) mod build;
pub mod config;
pub mod drag;
pub mod egm_coefficients;
pub(crate) mod egm_service;
pub mod ephemeris;
pub mod gravity;
pub mod gravity_egm2008;
pub mod registry;
pub mod rotation;
pub mod srp;

use std::collections::{HashMap, HashSet};

use crate::errors::{LeibnizError, LeibnizResult};

pub(crate) use build::build_many;
pub use config::{DragConfig, PerturbationConfig, PerturbationKind};
pub(crate) use registry::required_providers;

use super::{
    AccelDiagnosticsProvider, Cr3bpScaling, DynamicsContext, DynamicsModel, PerturbationTransform,
    PropagationDynamics, StateLayout,
};

/// A perturbation contributes an additive acceleration in an inertial,
/// dimensional (km, km/s) coordinate system.
///
/// `r` and `v` are the spacecraft position/velocity relative to the
/// propagation origin (body-centered for two-body, heliocentric for n-body).
pub trait Perturbation: Send {
    fn term_id(&self) -> &'static str;
    fn acceleration(&self, t: f64, r: &[f64; 3], v: &[f64; 3], a_out: &mut [f64; 3]);

    fn acceleration_with_context(
        &self,
        t: f64,
        r: &[f64; 3],
        v: &[f64; 3],
        _step: &mut PerturbationStepContext,
        a_out: &mut [f64; 3],
    ) {
        self.acceleration(t, r, v, a_out);
    }
}

#[derive(Clone, Copy)]
struct StepSampleSlot<T: Copy> {
    key: usize,
    value: T,
}

pub struct PerturbationStepContext {
    vector_samples: [Option<StepSampleSlot<[f64; 3]>>; 2],
    rotation_samples: [Option<StepSampleSlot<rotation::RotationSnapshot>>; 2],
}

impl Default for PerturbationStepContext {
    fn default() -> Self {
        Self {
            vector_samples: [None; 2],
            rotation_samples: [None; 2],
        }
    }
}

impl PerturbationStepContext {
    pub fn vector_sample(
        &mut self,
        provider: &ephemeris::EphemerisProvider,
        sample: impl FnOnce() -> [f64; 3],
    ) -> [f64; 3] {
        let key = provider as *const ephemeris::EphemerisProvider as usize;
        if let Some(slot) = self.vector_samples[0] {
            if slot.key == key {
                return slot.value;
            }
        }
        if let Some(slot) = self.vector_samples[1] {
            if slot.key == key {
                return slot.value;
            }
        }

        let value = sample();
        if self.vector_samples[0].is_none() {
            self.vector_samples[0] = Some(StepSampleSlot { key, value });
        } else {
            self.vector_samples[1] = Some(StepSampleSlot { key, value });
        }
        value
    }

    pub fn rotation_sample(
        &mut self,
        provider: &rotation::RotationProvider,
        sample: impl FnOnce() -> rotation::RotationSnapshot,
    ) -> rotation::RotationSnapshot {
        let key = provider as *const rotation::RotationProvider as usize;
        if let Some(slot) = self.rotation_samples[0] {
            if slot.key == key {
                return slot.value;
            }
        }
        if let Some(slot) = self.rotation_samples[1] {
            if slot.key == key {
                return slot.value;
            }
        }

        let value = sample();
        if self.rotation_samples[0].is_none() {
            self.rotation_samples[0] = Some(StepSampleSlot { key, value });
        } else {
            self.rotation_samples[1] = Some(StepSampleSlot { key, value });
        }
        value
    }
}

#[derive(Debug, Clone)]
pub struct AccelTermSample {
    pub term_id: String,
    pub accel: [f64; 3],
}

impl AccelTermSample {
    pub fn new(term_id: impl Into<String>, accel: [f64; 3]) -> Self {
        Self {
            term_id: term_id.into(),
            accel,
        }
    }
}

#[derive(Debug, Clone, Default)]
pub struct AccelDiagnostics {
    pub sample_times: Vec<f64>,
    pub term_ids: Vec<String>,
    pub values_flat: Vec<f64>,
}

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

/// Convert CR3BP synodic non-dimensional state to inertial dimensional (km, km/s).
fn synodic_to_inertial(y: &[f64], tau: f64, l_star: f64, t_star: f64) -> ([f64; 3], [f64; 3]) {
    let cos_t = tau.cos();
    let sin_t = tau.sin();

    let x_rot = y[0];
    let y_rot = y[1];
    let z_rot = y[2];

    let x_in = (cos_t * x_rot - sin_t * y_rot) * l_star;
    let y_in = (sin_t * x_rot + cos_t * y_rot) * l_star;
    let z_in = z_rot * l_star;

    let v_star = l_star / t_star;
    let vx_rot = y[3];
    let vy_rot = y[4];
    let vz_rot = y[5];
    // Inertial velocity = d/dt(R * r_nd * l_star) includes frame rotation
    let vx_in = (cos_t * vx_rot - sin_t * vy_rot - sin_t * x_rot - cos_t * y_rot) * v_star;
    let vy_in = (sin_t * vx_rot + cos_t * vy_rot + cos_t * x_rot - sin_t * y_rot) * v_star;
    let vz_in = vz_rot * v_star;

    ([x_in, y_in, z_in], [vx_in, vy_in, vz_in])
}

// ---------------------------------------------------------------------------
// Acceleration diagnostics (domain logic, used by bindings)
// ---------------------------------------------------------------------------

/// Select up to `max_points` evenly-spaced indices from `0..n`.
pub fn decimated_indices(n: usize, max_points: usize) -> Vec<usize> {
    if n == 0 {
        return Vec::new();
    }
    if max_points == 0 || n <= max_points {
        return (0..n).collect();
    }
    if max_points == 1 {
        return vec![0];
    }
    let mut out = Vec::with_capacity(max_points);
    let den = max_points - 1;
    for i in 0..max_points {
        let idx = i * (n - 1) / den;
        if out.last().copied() != Some(idx) {
            out.push(idx);
        }
    }
    out
}

/// Sample acceleration-term diagnostics from a dynamics model along a trajectory.
pub fn collect_accel_diagnostics(
    model: &dyn AccelDiagnosticsProvider,
    sample_times: &[f64],
    sample_states_flat: &[f64],
    dim: usize,
    max_points: usize,
) -> AccelDiagnostics {
    let n = sample_times
        .len()
        .min(sample_states_flat.len() / dim.max(1));
    if n == 0 {
        return AccelDiagnostics::default();
    }

    let mut declared = Vec::new();
    model.declare_accel_terms(&mut declared);
    let mut term_ids = Vec::new();
    let mut seen = HashSet::new();
    for id in declared {
        if seen.insert(id.clone()) {
            term_ids.push(id);
        }
    }
    if term_ids.is_empty() {
        return AccelDiagnostics::default();
    }
    let term_index: HashMap<&str, usize> = term_ids
        .iter()
        .enumerate()
        .map(|(i, s)| (s.as_str(), i))
        .collect();

    let indices = decimated_indices(n, max_points);
    let mut out_times = Vec::with_capacity(indices.len());
    let mut values_flat = Vec::with_capacity(indices.len() * term_ids.len() * 3);
    let mut terms = Vec::new();

    for &i in &indices {
        let t = sample_times[i];
        let y = &sample_states_flat[i * dim..(i + 1) * dim];
        out_times.push(t);

        let mut per_term = vec![[0.0_f64; 3]; term_ids.len()];
        terms.clear();
        model.accel_terms(t, y, &mut terms);
        for term in &terms {
            if let Some(&j) = term_index.get(term.term_id.as_str()) {
                per_term[j][0] += term.accel[0];
                per_term[j][1] += term.accel[1];
                per_term[j][2] += term.accel[2];
            }
        }

        for a in &per_term {
            values_flat.push(a[0]);
            values_flat.push(a[1]);
            values_flat.push(a[2]);
        }
    }

    AccelDiagnostics {
        sample_times: out_times,
        term_ids,
        values_flat,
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
        fn declare_accel_terms(&self, out: &mut Vec<String>) {
            out.push("base.custom".to_string());
            out.push("base.custom".to_string());
        }

        fn accel_terms(&self, _t: f64, _y: &[f64], out: &mut Vec<AccelTermSample>) {
            out.push(AccelTermSample::new("base.custom", [1.0, 0.0, 0.0]));
            out.push(AccelTermSample::new("base.custom", [0.5, 0.0, 0.0]));
        }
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

    #[test]
    fn diagnostics_deduplicate_term_ids_and_keep_endpoints() {
        let model = DummyBase {
            context: DynamicsContext::inertial_translational(),
        };
        let diagnostics = collect_accel_diagnostics(
            &model,
            &[0.0, 1.0, 2.0, 3.0],
            &[
                0.0, 0.0, 0.0, 0.0, 0.0, 0.0, //
                0.0, 0.0, 0.0, 0.0, 0.0, 0.0, //
                0.0, 0.0, 0.0, 0.0, 0.0, 0.0, //
                0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
            ],
            6,
            3,
        );
        assert_eq!(diagnostics.sample_times, vec![0.0, 1.0, 3.0]);
        assert_eq!(diagnostics.term_ids, vec!["base.custom".to_string()]);
        assert_eq!(
            diagnostics.values_flat.len(),
            diagnostics.sample_times.len() * 3
        );
        assert!((diagnostics.values_flat[0] - 1.5).abs() < 1e-12);
    }
}
