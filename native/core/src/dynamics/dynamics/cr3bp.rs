use super::{
    AccelDiagnosticsProvider, Cr3bpScaling, DynamicsContext, DynamicsModel, PreparedDynamics,
    StmPropagationOptions,
    catalog::{ModelDescriptor, ModelId, ModelInputKind, ModelSpec},
    perturbations::AccelTermSample,
    prepare_dynamics,
    request::DynamicsRequest,
    state::{DynamicsState, TranslationalState6, TypedDynamics, VariationalState42},
    variational::augmented_rhs_from_typed,
};
use crate::runtime::{
    errors::{LeibnizError, LeibnizResult},
    state_layout::StateLayout,
    units::Cr3bpMassRatio,
    validation::Validatable,
};

pub(crate) const fn descriptor() -> ModelDescriptor {
    ModelDescriptor {
        id: ModelId::Cr3bp,
        display_name: "Circular Restricted Three-Body Problem",
        dim: 6,
        param_names: &["mu", "l_star", "t_star"],
        state_names: &["x", "y", "z", "vx", "vy", "vz"],
        description: "CR3BP in the rotating frame with optional dimensional scaling for perturbation compatibility",
        input_kind: ModelInputKind::ScalarParams,
    }
}

pub(crate) fn from_spec(spec: &ModelSpec) -> LeibnizResult<Cr3bp> {
    debug_assert!(matches!(spec, ModelSpec::Cr3bp { .. }));
    let ModelSpec::Cr3bp { mu, scaling } = spec else {
        return Err(LeibnizError::integration(
            "cr3bp descriptor received non-cr3bp spec",
        ));
    };
    Cr3bp::new(*mu, *scaling)
}

pub(crate) fn variational_from_spec(spec: &ModelSpec) -> LeibnizResult<Cr3bpVariational> {
    debug_assert!(matches!(spec, ModelSpec::Cr3bpVariational { .. }));
    let ModelSpec::Cr3bpVariational { mu } = spec else {
        return Err(LeibnizError::integration(
            "cr3bp variational descriptor received non-variational spec",
        ));
    };
    Ok(Cr3bpVariational::new(*mu))
}

pub(crate) fn prepare_runtime(
    mu: f64,
    scaling: Option<Cr3bpScaling>,
) -> LeibnizResult<PreparedDynamics<'static>> {
    let mu = Cr3bpMassRatio::new(mu)?;
    let validated = Validatable::validate(DynamicsRequest::new(
        ModelSpec::Cr3bp { mu, scaling },
        None,
        Vec::new(),
        Vec::new(),
        StateLayout::Translational6,
        None,
    ))?;
    prepare_dynamics(validated)
}

pub(crate) fn prepare_variational_runtime(mu: f64) -> LeibnizResult<PreparedDynamics<'static>> {
    let mu = Cr3bpMassRatio::new(mu)?;
    let validated = Validatable::validate(DynamicsRequest::new(
        ModelSpec::Cr3bpVariational { mu },
        None,
        Vec::new(),
        Vec::new(),
        StateLayout::Variational42,
        None,
    ))?;
    prepare_dynamics(validated)
}

// ---------------------------------------------------------------------------
// Shared CR3BP equations of motion
// ---------------------------------------------------------------------------

/// Evaluate the CR3BP right-hand side for a 6-D state in the rotating frame.
///
/// Returns `[vx, vy, vz, ax, ay, az]` given position, velocity, and mass
/// parameter mu.
#[inline]
pub fn cr3bp_accel(x: f64, y: f64, z: f64, vx: f64, vy: f64, vz: f64, mu: f64) -> [f64; 6] {
    let mu1 = 1.0 - mu;

    let dx1 = x + mu;
    let dx2 = x - mu1;
    let y2 = y * y;
    let z2 = z * z;

    let r1_sq = dx1 * dx1 + y2 + z2;
    let r2_sq = dx2 * dx2 + y2 + z2;
    let r1 = r1_sq.sqrt();
    let r2 = r2_sq.sqrt();
    let r1_3 = r1 * r1_sq;
    let r2_3 = r2 * r2_sq;

    let mu1_r1_3 = mu1 / r1_3;
    let mu_r2_3 = mu / r2_3;

    [
        vx,
        vy,
        vz,
        2.0 * vy + x - mu1_r1_3 * dx1 - mu_r2_3 * dx2,
        -2.0 * vx + y - mu1_r1_3 * y - mu_r2_3 * y,
        -mu1_r1_3 * z - mu_r2_3 * z,
    ]
}

// ---------------------------------------------------------------------------
// Analytical Jacobian  (translation of _jacobian_crtbp)
// ---------------------------------------------------------------------------

/// Compute the 6×6 Jacobian F = df/dy of the CR3BP vector field at position
/// (x, y, z) with mass parameter mu. Returns a row-major flat array.
///
/// Upper-right 3×3 block: identity (velocity → position coupling).
/// Lower-left 3×3 block: second derivatives of the effective potential.
/// Coriolis off-diagonals: F[3,4] = +2, F[4,3] = -2.
pub fn jacobian(x: f64, y: f64, z: f64, mu: f64) -> [f64; 36] {
    let mu2 = 1.0 - mu;

    let r2 = (x + mu) * (x + mu) + y * y + z * z;
    let big_r2 = (x - mu2) * (x - mu2) + y * y + z * z;
    let r3 = r2.powf(1.5);
    let r5 = r2.powf(2.5);
    let big_r3 = big_r2.powf(1.5);
    let big_r5 = big_r2.powf(2.5);

    let omgxx =
        1.0 + mu2 / r5 * 3.0 * (x + mu) * (x + mu) + mu / big_r5 * 3.0 * (x - mu2) * (x - mu2)
            - (mu2 / r3 + mu / big_r3);

    let omgyy = 1.0 + mu2 / r5 * 3.0 * y * y + mu / big_r5 * 3.0 * y * y - (mu2 / r3 + mu / big_r3);

    let omgzz = mu2 / r5 * 3.0 * z * z + mu / big_r5 * 3.0 * z * z - (mu2 / r3 + mu / big_r3);

    let omgxy = 3.0 * y * (mu2 * (x + mu) / r5 + mu * (x - mu2) / big_r5);
    let omgxz = 3.0 * z * (mu2 * (x + mu) / r5 + mu * (x - mu2) / big_r5);
    let omgyz = 3.0 * y * z * (mu2 / r5 + mu / big_r5);

    // Row-major 6×6, initialised to zero.
    // Index macro: row r, col c → r*6 + c
    let mut f = [0.0_f64; 36];

    // Upper-right identity block: d(pos)/d(vel)
    f[3] = 1.0; // F[0,3]
    f[6 + 4] = 1.0; // F[1,4]
    f[2 * 6 + 5] = 1.0; // F[2,5]

    // Lower-left: second-derivative-of-potential block
    f[3 * 6] = omgxx;
    f[3 * 6 + 1] = omgxy;
    f[3 * 6 + 2] = omgxz;
    f[4 * 6] = omgxy;
    f[4 * 6 + 1] = omgyy;
    f[4 * 6 + 2] = omgyz;
    f[5 * 6] = omgxz;
    f[5 * 6 + 1] = omgyz;
    f[5 * 6 + 2] = omgzz;

    // Coriolis
    f[3 * 6 + 4] = 2.0; // F[3,4]
    f[4 * 6 + 3] = -2.0; // F[4,3]

    f
}

fn write_variational_rhs(state: &VariationalState42, mu: f64, out: &mut [f64]) {
    let (base, stm_flat) = state.split();
    let (x, y, z) = (base.position[0], base.position[1], base.position[2]);
    let (vx, vy, vz) = (base.velocity[0], base.velocity[1], base.velocity[2]);
    // Compute Jacobian F at current position
    let f = jacobian(x, y, z, mu);

    // Φ_dot = F · Φ  (explicit 6×6 × 6×6 matmul, row-major)
    for i in 0..6 {
        for j in 0..6 {
            let mut s = 0.0;
            for k in 0..6 {
                s += f[i * 6 + k] * stm_flat[k * 6 + j];
            }
            out[i * 6 + j] = s;
        }
    }

    let dy = cr3bp_accel(x, y, z, vx, vy, vz, mu);
    out[36..42].copy_from_slice(&dy);
}

// ---------------------------------------------------------------------------
// DynamicsModel wrapper for the 42-dim variational system
// ---------------------------------------------------------------------------

/// CR3BP variational system (dim = 42).
///
/// State layout: first 36 components = flattened 6×6 STM (row-major),
/// last 6 components = [x, y, z, vx, vy, vz].
///
/// Initialise the STM as the 6×6 identity matrix for fundamental-solution
/// propagation.
#[derive(Debug, Clone)]
pub struct Cr3bpVariational {
    pub mu: Cr3bpMassRatio,
}

impl Cr3bpVariational {
    /// Constructs variational dynamics from a validated CR3BP mass ratio.
    pub fn new(mu: Cr3bpMassRatio) -> Self {
        Self { mu }
    }

    pub(crate) fn inherent_model_spec(&self) -> ModelSpec {
        ModelSpec::Cr3bpVariational { mu: self.mu }
    }

    /// Build the 42-dimensional initial state with Φ(0) = I₆ and the
    /// given physical initial condition.
    pub fn initial_state(y0: &[f64; 6]) -> [f64; 42] {
        let base = TranslationalState6 {
            position: [y0[0], y0[1], y0[2]],
            velocity: [y0[3], y0[4], y0[5]],
        };
        let encoded = VariationalState42::with_identity_stm(base).encode();
        let mut phi0 = [0.0_f64; 42];
        phi0.copy_from_slice(&encoded);
        phi0
    }
}

impl TypedDynamics for Cr3bpVariational {
    type State = VariationalState42;

    fn name(&self) -> &'static str {
        "cr3bp_variational"
    }

    fn rhs_typed(&self, _t: f64, state: &Self::State, dy: &mut [f64]) -> LeibnizResult<()> {
        write_variational_rhs(state, self.mu.raw(), dy);
        Ok(())
    }

    fn context(&self) -> DynamicsContext {
        DynamicsContext::variational()
    }
}

impl DynamicsModel for Cr3bpVariational {
    fn as_any(&self) -> &dyn std::any::Any {
        self
    }

    fn as_any_mut(&mut self) -> &mut dyn std::any::Any {
        self
    }

    fn name(&self) -> &'static str {
        "cr3bp_variational"
    }

    fn dim(&self) -> usize {
        42
    }

    fn context(&self) -> DynamicsContext {
        DynamicsContext::variational()
    }

    fn rhs(&self, t: f64, y: &[f64], dy: &mut [f64]) -> LeibnizResult<()> {
        augmented_rhs_from_typed(self, t, y, dy)
    }

    fn model_spec(&self) -> Option<ModelSpec> {
        Some(self.inherent_model_spec())
    }
}

impl AccelDiagnosticsProvider for Cr3bpVariational {}

// ---------------------------------------------------------------------------
// Variational propagation utilities over the canonical typed CR3BP family
// ---------------------------------------------------------------------------

/// Compute the monodromy matrix M = Φ(T) for a periodic orbit with the given
/// initial state and period T. Uses 2 000 RK4 steps by default.
pub fn compute_monodromy(y0: &[f64; 6], period: f64, mu: f64) -> LeibnizResult<[f64; 36]> {
    let variational = Cr3bpVariational::new(Cr3bpMassRatio::new(mu)?);
    let state = super::variational::propagate_variational_state42(
        &variational,
        y0,
        period,
        StmPropagationOptions {
            method: crate::dynamics::integrators::fixed_step::FixedStepMethod::Rk4,
            steps: 2000,
        },
    )?;
    let mut phi = [0.0_f64; 36];
    phi.copy_from_slice(&state.stm);
    Ok(phi)
}

/// Circular Restricted Three-Body Problem in the rotating frame.
///
/// State vector: [x, y, z, vx, vy, vz]
///   - position and velocity in the synodic (rotating) frame,
///     normalised so that the distance between the primaries is 1.
///
/// Parameter:
///   - mu: mass ratio  m2 / (m1 + m2)  where m2 is the smaller body.
///     The larger body sits at (-mu, 0, 0) and the smaller at (1-mu, 0, 0).
#[derive(Debug, Clone)]
pub struct Cr3bp {
    mu: Cr3bpMassRatio,
    scaling: Option<Cr3bpScaling>,
}

impl Cr3bp {
    /// Constructs CR3BP dynamics from a validated mass ratio and scaling.
    pub fn new(mu: Cr3bpMassRatio, scaling: Option<Cr3bpScaling>) -> LeibnizResult<Self> {
        let scaling = scaling.map(Cr3bpScaling::validate).transpose()?;
        Ok(Self { mu, scaling })
    }

    pub(crate) fn inherent_model_spec(&self) -> ModelSpec {
        ModelSpec::Cr3bp {
            mu: self.mu,
            scaling: self.scaling,
        }
    }

    fn accel_term_samples(&self, y: &[f64]) -> Option<[AccelTermSample; 4]> {
        if y.len() < 6 {
            return None;
        }
        let mu = self.mu.raw();
        let mu1 = 1.0 - mu;

        let (x, yp, z) = (y[0], y[1], y[2]);
        let (vx, vy) = (y[3], y[4]);

        let dx1 = x + mu;
        let dx2 = x - mu1;
        let y2 = yp * yp;
        let z2 = z * z;

        let r1_sq = dx1 * dx1 + y2 + z2;
        let r2_sq = dx2 * dx2 + y2 + z2;
        if r1_sq <= 0.0 || r2_sq <= 0.0 {
            return Some([
                AccelTermSample::new("base.cr3bp.primary_gravity", [0.0, 0.0, 0.0]),
                AccelTermSample::new("base.cr3bp.secondary_gravity", [0.0, 0.0, 0.0]),
                AccelTermSample::new("base.cr3bp.centrifugal", [x, yp, 0.0]),
                AccelTermSample::new("base.cr3bp.coriolis", [2.0 * vy, -2.0 * vx, 0.0]),
            ]);
        }

        let r1 = r1_sq.sqrt();
        let r2 = r2_sq.sqrt();
        let r1_3 = r1 * r1_sq;
        let r2_3 = r2 * r2_sq;
        let mu1_r1_3 = mu1 / r1_3;
        let mu_r2_3 = mu / r2_3;
        Some([
            AccelTermSample::new(
                "base.cr3bp.primary_gravity",
                [-mu1_r1_3 * dx1, -mu1_r1_3 * yp, -mu1_r1_3 * z],
            ),
            AccelTermSample::new(
                "base.cr3bp.secondary_gravity",
                [-mu_r2_3 * dx2, -mu_r2_3 * yp, -mu_r2_3 * z],
            ),
            AccelTermSample::new("base.cr3bp.centrifugal", [x, yp, 0.0]),
            AccelTermSample::new("base.cr3bp.coriolis", [2.0 * vy, -2.0 * vx, 0.0]),
        ])
    }
}

impl TypedDynamics for Cr3bp {
    type State = TranslationalState6;

    fn name(&self) -> &'static str {
        "cr3bp"
    }

    fn rhs_typed(&self, _t: f64, state: &Self::State, dy: &mut [f64]) -> LeibnizResult<()> {
        let rhs = cr3bp_accel(
            state.position[0],
            state.position[1],
            state.position[2],
            state.velocity[0],
            state.velocity[1],
            state.velocity[2],
            self.mu.raw(),
        );
        dy[..6].copy_from_slice(&rhs);
        Ok(())
    }

    fn context(&self) -> DynamicsContext {
        DynamicsContext::cr3bp_rotating(self.scaling)
    }
}

impl DynamicsModel for Cr3bp {
    fn as_any(&self) -> &dyn std::any::Any {
        self
    }

    fn as_any_mut(&mut self) -> &mut dyn std::any::Any {
        self
    }

    fn name(&self) -> &'static str {
        "cr3bp"
    }

    fn dim(&self) -> usize {
        6
    }

    fn context(&self) -> DynamicsContext {
        DynamicsContext::cr3bp_rotating(self.scaling)
    }

    fn rhs(&self, _t: f64, y: &[f64], dy: &mut [f64]) -> LeibnizResult<()> {
        if y.len() < 6 || dy.len() < 6 {
            return Err(LeibnizError::validation(format!(
                "cr3bp rhs requires state and derivative buffers of length >= 6, got y={} dy={}",
                y.len(),
                dy.len()
            )));
        }
        let a = cr3bp_accel(y[0], y[1], y[2], y[3], y[4], y[5], self.mu.raw());
        dy[..6].copy_from_slice(&a);
        Ok(())
    }

    fn model_spec(&self) -> Option<ModelSpec> {
        Some(self.inherent_model_spec())
    }
}

impl AccelDiagnosticsProvider for Cr3bp {
    fn declared_accel_terms(&self) -> LeibnizResult<Vec<String>> {
        Ok(vec![
            "base.cr3bp.primary_gravity".to_string(),
            "base.cr3bp.secondary_gravity".to_string(),
            "base.cr3bp.centrifugal".to_string(),
            "base.cr3bp.coriolis".to_string(),
        ])
    }

    fn accel_terms(&self, t: f64, y: &[f64]) -> LeibnizResult<Vec<AccelTermSample>> {
        super::perturbations::diagnostics::validate_diagnostic_query(
            "CR3BP acceleration",
            t,
            y,
            6,
        )?;
        let mu = self.mu.raw();
        let primary_r2 = (y[0] + mu).powi(2) + y[1].powi(2) + y[2].powi(2);
        let secondary_r2 = (y[0] - (1.0 - mu)).powi(2) + y[1].powi(2) + y[2].powi(2);
        if primary_r2 <= 0.0 || secondary_r2 <= 0.0 {
            return Err(LeibnizError::runtime(format!(
                "CR3BP acceleration diagnostics are singular at time {t}"
            )));
        }
        let samples = self.accel_term_samples(y).ok_or_else(|| {
            LeibnizError::runtime(format!(
                "CR3BP acceleration diagnostics could not decode the state at time {t}"
            ))
        })?;
        for term in &samples {
            super::perturbations::diagnostics::validate_diagnostic_vector(
                "acceleration",
                &term.term_id,
                t,
                term.accel,
            )?;
        }
        Ok(samples.into_iter().collect())
    }
}

#[cfg(test)]
mod tests {
    use super::{Cr3bp, Cr3bpScaling, Cr3bpVariational, StmPropagationOptions};
    use crate::{
        dynamics::{
            dynamics::{
                DynamicsModel, DynamicsState, StmPropagationResult, TypedDynamicsAdapter,
                state::VariationalState42,
            },
            integrators::fixed_step::{FixedStepMethod, FixedStepOptions, propagate_fixed},
        },
        runtime::units::Cr3bpMassRatio,
    };

    fn ratio(value: f64) -> Cr3bpMassRatio {
        Cr3bpMassRatio::new(value).expect("test CR3BP mass ratio should be valid")
    }

    #[test]
    fn typed_variational_path_matches_variational_propagation() {
        let dynamics = Cr3bpVariational::new(ratio(0.012150585609624));
        let y0 = [0.82, 0.01, -0.04, -0.015, 0.21, 0.005];
        let tf = 0.2;
        let steps = 48;

        let bridge_result = crate::dynamics::dynamics::variational::propagate_variational_state42(
            &dynamics,
            &y0,
            tf,
            StmPropagationOptions {
                method: FixedStepMethod::Rk4,
                steps,
            },
        )
        .expect("variational propagation should succeed");

        let adapter = TypedDynamicsAdapter::new(dynamics.clone());
        let initial = Cr3bpVariational::initial_state(&y0);
        let mut rhs = |t: f64, y: &[f64], dy: &mut [f64]| adapter.rhs(t, y, dy);
        let propagated = propagate_fixed(
            &mut rhs,
            &initial,
            0.0,
            tf,
            FixedStepOptions {
                method: FixedStepMethod::Rk4,
                steps,
            },
        )
        .expect("typed propagation should succeed");

        let state = VariationalState42::decode(&propagated).expect("state should decode");
        let typed_result = StmPropagationResult::from_variational_state(&state);

        assert_eq!(typed_result.state_dim, bridge_result.state_dim);
        assert_eq!(typed_result.state, bridge_result.state);
        assert_eq!(typed_result.stm, bridge_result.stm);
    }

    #[test]
    fn cr3bp_constructor_rejects_invalid_scaling() {
        let err = Cr3bp::new(
            ratio(0.012150585609624),
            Some(Cr3bpScaling {
                l_star: f64::NAN,
                t_star: 1.0,
            }),
        )
        .expect_err("nonfinite scaling should fail at construction");

        assert!(err.to_string().contains("finite l_star"));
    }

    #[test]
    fn production_surface_has_no_public_raw_mass_ratio_constructor() {
        let production = include_str!("cr3bp.rs")
            .split("#[cfg(test)]")
            .next()
            .expect("production source should precede tests");

        assert!(!production.contains("pub fn new(mu: f64"));
        assert!(production.contains("pub fn new(mu: Cr3bpMassRatio)"));
    }
}
