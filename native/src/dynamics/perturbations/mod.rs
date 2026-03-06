pub mod atmo_models;
pub mod drag;
pub mod ephemeris;
pub mod factory;
pub mod gravity;
pub mod gravity_egm2008;
pub mod rotation;
pub mod srp;

use std::collections::{HashMap, HashSet};

use super::DynamicsModel;

/// A perturbation contributes an additive acceleration in an inertial,
/// dimensional (km, km/s) coordinate system.
///
/// `r` and `v` are the spacecraft position/velocity relative to the
/// propagation origin (body-centered for two-body, heliocentric for n-body).
pub trait Perturbation: Send {
    fn term_id(&self) -> &'static str;
    fn acceleration(&self, t: f64, r: &[f64; 3], v: &[f64; 3], a_out: &mut [f64; 3]);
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

/// Frame metadata for CR3BP so that perturbations (which work in inertial
/// dimensional coordinates) can be applied after a round-trip transform.
pub struct RotatingFrameInfo {
    pub l_star: f64,
    pub t_star: f64,
}

/// Wraps any base `DynamicsModel` and layers additional perturbation
/// accelerations on top.
pub struct CompositeDynamics {
    base: Box<dyn DynamicsModel>,
    perturbations: Vec<Box<dyn Perturbation>>,
    frame_info: Option<RotatingFrameInfo>,
}

impl CompositeDynamics {
    pub fn new(
        base: Box<dyn DynamicsModel>,
        perturbations: Vec<Box<dyn Perturbation>>,
        frame_info: Option<RotatingFrameInfo>,
    ) -> Self {
        Self {
            base,
            perturbations,
            frame_info,
        }
    }
}

impl DynamicsModel for CompositeDynamics {
    fn name(&self) -> &'static str {
        "composite"
    }

    fn dim(&self) -> usize {
        self.base.dim()
    }

    fn rhs(&self, t: f64, y: &[f64], dy: &mut [f64]) {
        self.base.rhs(t, y, dy);

        if self.perturbations.is_empty() {
            return;
        }

        if let Some(ref fi) = self.frame_info {
            // CR3BP rotating non-dimensional -> inertial dimensional
            let (r_in, v_in) = synodic_to_inertial(y, t, fi.l_star, fi.t_star);
            let mut a_pert = [0.0; 3];
            for p in &self.perturbations {
                p.acceleration(t * fi.t_star, &r_in, &v_in, &mut a_pert);
            }
            // Convert acceleration back: a_nd = a_dim * t_star^2 / l_star
            let scale = fi.t_star * fi.t_star / fi.l_star;
            let cos_t = t.cos();
            let sin_t = t.sin();
            // Rotate from inertial back to synodic frame
            dy[3] += (cos_t * a_pert[0] + sin_t * a_pert[1]) * scale;
            dy[4] += (-sin_t * a_pert[0] + cos_t * a_pert[1]) * scale;
            dy[5] += a_pert[2] * scale;
        } else {
            let r = [y[0], y[1], y[2]];
            let v = [y[3], y[4], y[5]];
            let mut a_pert = [0.0; 3];
            for p in &self.perturbations {
                p.acceleration(t, &r, &v, &mut a_pert);
            }
            dy[3] += a_pert[0];
            dy[4] += a_pert[1];
            dy[5] += a_pert[2];
        }
    }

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

        if let Some(ref fi) = self.frame_info {
            // CR3BP rotating non-dimensional -> inertial dimensional
            let (r_in, v_in) = synodic_to_inertial(y, t, fi.l_star, fi.t_star);
            let scale = fi.t_star * fi.t_star / fi.l_star;
            let cos_t = t.cos();
            let sin_t = t.sin();
            for (idx, p) in self.perturbations.iter().enumerate() {
                let mut a_dim = [0.0; 3];
                p.acceleration(t * fi.t_star, &r_in, &v_in, &mut a_dim);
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
        for (idx, p) in self.perturbations.iter().enumerate() {
            let mut a = [0.0; 3];
            p.acceleration(t, &r, &v, &mut a);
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
    model: &dyn DynamicsModel,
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
    let term_index: HashMap<String, usize> = term_ids
        .iter()
        .enumerate()
        .map(|(i, s)| (s.clone(), i))
        .collect();

    let indices = decimated_indices(n, max_points);
    let mut out_times = Vec::with_capacity(indices.len());
    let mut values_flat = Vec::with_capacity(indices.len() * term_ids.len() * 3);

    for &i in &indices {
        let t = sample_times[i];
        let y = &sample_states_flat[i * dim..(i + 1) * dim];
        out_times.push(t);

        let mut per_term = vec![[0.0_f64; 3]; term_ids.len()];
        let mut terms = Vec::new();
        model.accel_terms(t, y, &mut terms);
        for term in terms {
            if let Some(&j) = term_index.get(&term.term_id) {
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
