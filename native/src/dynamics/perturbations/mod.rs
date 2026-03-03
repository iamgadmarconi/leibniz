pub mod atmosphere;
pub mod drag;
pub mod ephemeris;
pub mod gravity;
pub mod gravity_egm2008;
pub mod rotation;
pub mod srp;

use super::DynamicsModel;

/// A perturbation contributes an additive acceleration in an inertial,
/// dimensional (km, km/s) coordinate system.
///
/// `r` and `v` are the spacecraft position/velocity relative to the
/// propagation origin (body-centered for two-body, heliocentric for n-body).
pub trait Perturbation: Send {
    fn acceleration(&self, t: f64, r: &[f64; 3], v: &[f64; 3], a_out: &mut [f64; 3]);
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
