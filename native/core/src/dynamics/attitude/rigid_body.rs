use crate::{
    dynamics::{
        attitude::{
            reference_orbit::ReferenceOrbit,
            state,
            torques::{
                BodyAttitudeSnapshot, TorqueDiagnosticsProvider, TorqueModel, TorqueTermSample,
            },
        },
        dynamics::{
            AccelDiagnosticsProvider, DynamicsContext, DynamicsModel, PerturbationTransform,
            PropagationDynamics, StateLayout,
            context::{StateFrame, UnitSystem},
            perturbations::PerturbationStepContext,
        },
    },
    math::numerics::{
        math::{add3, cross3, mul_mat3_vec3, sub3},
        quaternion::quat_kinematics,
    },
    mission::attitude::MassProperties,
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        rigid_body_layout::RigidBodyLayout,
    },
};

/// Guard for the adjugate-based inertia inversion. SPD validation in
/// [`MassProperties`] makes a violation unreachable in practice.
const INERTIA_MIN_ABS_DET: f64 = 1.0e-30;

/// Body-frame inertia tensor paired with its precomputed inverse (kg m^2).
type InertiaPair = ([[f64; 3]; 3], [[f64; 3]; 3]);

/// Invert a 3x3 matrix via the cofactor/adjugate formula.
///
/// Errors when `|det| <= 1e-30`; the inertia tensor is SPD-validated at
/// construction, so this is a defensive guard rather than a reachable path.
fn invert3(m: &[[f64; 3]; 3]) -> LeibnizResult<[[f64; 3]; 3]> {
    // First column of cofactors (used both for det and for the adjugate).
    let c00 = m[1][1] * m[2][2] - m[1][2] * m[2][1];
    let c01 = m[1][2] * m[2][0] - m[1][0] * m[2][2];
    let c02 = m[1][0] * m[2][1] - m[1][1] * m[2][0];
    let det = m[0][0] * c00 + m[0][1] * c01 + m[0][2] * c02;
    // `<=` plus an explicit NaN arm preserves the original `!(> threshold)`
    // guard semantics: a NaN determinant must error rather than propagate.
    if det.abs() <= INERTIA_MIN_ABS_DET || det.is_nan() {
        return Err(LeibnizError::validation(format!(
            "rigid-body inertia tensor is numerically singular \
             (|det| = {:e} <= {INERTIA_MIN_ABS_DET:e})",
            det.abs()
        )));
    }
    let inv = 1.0 / det;
    // inverse = adjugate / det = cofactor-transpose / det.
    Ok([
        [
            c00 * inv,
            (m[0][2] * m[2][1] - m[0][1] * m[2][2]) * inv,
            (m[0][1] * m[1][2] - m[0][2] * m[1][1]) * inv,
        ],
        [
            c01 * inv,
            (m[0][0] * m[2][2] - m[0][2] * m[2][0]) * inv,
            (m[0][2] * m[1][0] - m[0][0] * m[1][2]) * inv,
        ],
        [
            c02 * inv,
            (m[0][1] * m[2][0] - m[0][0] * m[2][1]) * inv,
            (m[0][0] * m[1][1] - m[0][1] * m[1][0]) * inv,
        ],
    ])
}

/// Decorator over the translational stack adding quaternion kinematics and
/// Euler rigid-body EOM (M1: no wheel/gimbal states, torques additive).
///
/// Conventions: scalar-first Hamilton quaternion [qw, qx, qy, qz],
/// body-to-inertial (v_I = C_BI(q) v_B); translational km/km/s, rotational
/// SI (rad, rad/s, N*m, kg*m^2).
pub(crate) struct RigidBodyDynamics {
    layout: RigidBodyLayout,
    inertia_b_kg_m2: [[f64; 3]; 3],
    inertia_inv_b: [[f64; 3]; 3],
    torques: Vec<Box<dyn TorqueModel>>,
    /// Some iff coupled: the composed translational stack (perturbations
    /// already applied inside), delegated unchanged on the leading sub-slice.
    base: Option<Box<dyn PropagationDynamics>>,
    /// Some iff attitude-only: supplies r,v to torque models.
    reference_orbit: Option<ReferenceOrbit>,
    context: DynamicsContext,
}

impl RigidBodyDynamics {
    /// M1 carries no wheel/gimbal dynamic states.
    fn validate_m1_actuator_free(layout: RigidBodyLayout) -> LeibnizResult<()> {
        if layout.wheel_count() > 0 || layout.gimbal_count() > 0 {
            return Err(LeibnizError::validation(
                "rigid-body reaction-wheel/CMG dynamic states arrive with actuator support \
                 (M3); M1 layouts require wheel_count == 0 and gimbal_count == 0",
            ));
        }
        Ok(())
    }

    /// Precomputed context shared by both modes. Translational perturbations
    /// must be composed on the base BEFORE rigid-body wrapping, so the
    /// decorator itself refuses perturbation composition.
    fn context_for(layout: RigidBodyLayout) -> DynamicsContext {
        DynamicsContext {
            frame: StateFrame::InertialCartesian,
            units: UnitSystem::DimensionalKm,
            state_layout: StateLayout::RigidBody(layout),
            perturbation_transform: PerturbationTransform::Unsupported {
                reason: "compose translational perturbations before rigid-body wrapping",
            },
        }
    }

    /// Take the SPD-validated inertia tensor and precompute its inverse.
    fn inertia_pair(mass_properties: &MassProperties) -> LeibnizResult<InertiaPair> {
        let inertia = mass_properties.inertia_b_kg_m2();
        let inverse = invert3(&inertia)?;
        Ok((inertia, inverse))
    }

    pub(crate) fn coupled(
        base: Box<dyn PropagationDynamics>,
        mass_properties: &MassProperties,
        layout: RigidBodyLayout,
        torques: Vec<Box<dyn TorqueModel>>,
    ) -> LeibnizResult<Self> {
        Self::validate_m1_actuator_free(layout)?;
        if !layout.coupled() {
            return Err(LeibnizError::validation(
                "coupled rigid-body dynamics require a coupled layout \
                 (attitude-only layouts use attitude_only)",
            ));
        }
        let base_context = base.context();
        let expected_layout = if layout.has_mass() {
            StateLayout::TranslationalMass7
        } else {
            StateLayout::Translational6
        };
        if base_context.state_layout != expected_layout {
            return Err(LeibnizError::validation(format!(
                "coupled rigid-body base must expose state layout {expected_layout:?} \
                 for this layout (got {:?})",
                base_context.state_layout
            )));
        }
        if base.dim() != layout.translational_dim() {
            return Err(LeibnizError::validation(format!(
                "coupled rigid-body base dimension {} does not match the layout \
                 translational dimension {}",
                base.dim(),
                layout.translational_dim()
            )));
        }
        if base_context.frame != StateFrame::InertialCartesian
            || base_context.units != UnitSystem::DimensionalKm
        {
            return Err(LeibnizError::validation(format!(
                "coupled rigid-body dynamics require an inertial Cartesian translational \
                 base in dimensional km units (got frame {:?}, units {:?}); \
                 rotating/nondimensional bases such as CR3BP are not supported",
                base_context.frame, base_context.units
            )));
        }
        let (inertia_b_kg_m2, inertia_inv_b) = Self::inertia_pair(mass_properties)?;
        Ok(Self {
            layout,
            inertia_b_kg_m2,
            inertia_inv_b,
            torques,
            base: Some(base),
            reference_orbit: None,
            context: Self::context_for(layout),
        })
    }

    pub(crate) fn attitude_only(
        mass_properties: &MassProperties,
        layout: RigidBodyLayout,
        torques: Vec<Box<dyn TorqueModel>>,
        reference_orbit: ReferenceOrbit,
    ) -> LeibnizResult<Self> {
        Self::validate_m1_actuator_free(layout)?;
        if layout.coupled() {
            return Err(LeibnizError::validation(
                "attitude-only rigid-body dynamics require a non-coupled layout \
                 (coupled layouts use coupled)",
            ));
        }
        let (inertia_b_kg_m2, inertia_inv_b) = Self::inertia_pair(mass_properties)?;
        Ok(Self {
            layout,
            inertia_b_kg_m2,
            inertia_inv_b,
            torques,
            base: None,
            reference_orbit: Some(reference_orbit),
            context: Self::context_for(layout),
        })
    }

    /// Inertial (r_km, v_km_s) for torque models: coupled reads the leading
    /// translational block; attitude-only samples the reference orbit.
    fn position_velocity(&self, t: f64, y: &[f64]) -> LeibnizResult<([f64; 3], [f64; 3])> {
        if let Some(block) = state::translational_block(self.layout, y) {
            return Ok((
                [block[0], block[1], block[2]],
                [block[3], block[4], block[5]],
            ));
        }
        match &self.reference_orbit {
            Some(orbit) => orbit.state_at(t),
            // Unreachable by construction: base XOR reference_orbit is Some.
            None => Err(LeibnizError::validation(
                "rigid-body dynamics have neither a coupled base nor a reference orbit",
            )),
        }
    }
}

impl DynamicsModel for RigidBodyDynamics {
    fn as_any(&self) -> &dyn std::any::Any {
        self
    }

    fn name(&self) -> &'static str {
        "rigid_body"
    }

    fn dim(&self) -> usize {
        self.layout.dim()
    }

    fn rhs(&self, t: f64, y: &[f64], dy: &mut [f64]) -> LeibnizResult<()> {
        let dim = self.layout.dim();
        if y.len() != dim || dy.len() != dim {
            return Err(LeibnizError::validation(format!(
                "rigid-body rhs buffers must have length {dim} (got y: {}, dy: {})",
                y.len(),
                dy.len()
            )));
        }
        dy.fill(0.0);

        // 1. Delegate the translational prefix unchanged to the composed base
        //    stack (perturbations already applied inside).
        if let Some(base) = &self.base {
            let td = self.layout.translational_dim();
            base.rhs(t, &y[..td], &mut dy[..td])?;
        }

        // 2-3. Quaternion kinematics on the RAW stored quaternion. Norm drift
        //      is not amplified because d(q.q)/dt = 0 under quat_kinematics.
        let q_raw = state::read_quat(self.layout, y);
        let omega = state::read_omega(self.layout, y);
        let qdot = quat_kinematics(q_raw, omega);
        let quat = self.layout.quat_offset();
        dy[quat..quat + 4].copy_from_slice(&qdot);

        // 4. Additive body-frame torques. When no models are configured the
        //    reference orbit is deliberately never sampled (torque-free
        //    attitude-only propagation must not touch it).
        let mut tau_b_nm = [0.0; 3];
        if !self.torques.is_empty() {
            let (position_i_km, velocity_i_km_s) = self.position_velocity(t, y)?;
            let snapshot = BodyAttitudeSnapshot {
                position_i_km,
                velocity_i_km_s,
                q_bi: state::normalized_quat(self.layout, y)?,
                omega_b_rad_s: omega,
            };
            let mut step = PerturbationStepContext::default();
            for model in &self.torques {
                tau_b_nm = add3(tau_b_nm, model.torque_b_nm(t, &snapshot, &mut step));
            }
        }

        // 5. Euler equations (M1, no internal momentum):
        //    omega_dot = J_inv * (tau - omega x (J omega)). Rotational units
        //    are self-consistent SI (kg*m^2, N*m, rad/s); no km/m conversion
        //    exists here (mu/r^3-style factors live inside torque models).
        let j_omega = mul_mat3_vec3(self.inertia_b_kg_m2, omega);
        let omega_dot = mul_mat3_vec3(self.inertia_inv_b, sub3(tau_b_nm, cross3(omega, j_omega)));
        let omega_offset = self.layout.omega_offset();
        dy[omega_offset..omega_offset + 3].copy_from_slice(&omega_dot);
        Ok(())
    }

    fn context(&self) -> DynamicsContext {
        self.context
    }
}

impl AccelDiagnosticsProvider for RigidBodyDynamics {
    fn declare_accel_terms(&self, out: &mut Vec<String>) {
        // Attitude-only has no translational acceleration terms at all; the
        // 6-dim default would otherwise probe the 7-dim attitude state.
        if let Some(base) = &self.base {
            base.declare_accel_terms(out);
        }
    }

    fn accel_terms(
        &self,
        t: f64,
        y: &[f64],
        out: &mut Vec<crate::dynamics::dynamics::perturbations::AccelTermSample>,
    ) {
        let Some(base) = &self.base else {
            return;
        };
        if y.len() != self.layout.dim() {
            return;
        }
        base.accel_terms(t, &y[..self.layout.translational_dim()], out);
    }
}

impl TorqueDiagnosticsProvider for RigidBodyDynamics {
    fn declare_torque_terms(&self, out: &mut Vec<String>) {
        for (index, model) in self.torques.iter().enumerate() {
            out.push(format!("torque.{}.{}", model.term_id(), index));
        }
    }

    /// Fail-soft (mirror of `AccelDiagnosticsProvider`): silently return on
    /// any failure, never panic.
    fn torque_terms(&self, t: f64, y: &[f64], out: &mut Vec<TorqueTermSample>) {
        if self.torques.is_empty() || y.len() != self.layout.dim() {
            return;
        }
        let Ok(q_bi) = state::normalized_quat(self.layout, y) else {
            return;
        };
        let Ok((position_i_km, velocity_i_km_s)) = self.position_velocity(t, y) else {
            return;
        };
        let snapshot = BodyAttitudeSnapshot {
            position_i_km,
            velocity_i_km_s,
            q_bi,
            omega_b_rad_s: state::read_omega(self.layout, y),
        };
        let mut step = PerturbationStepContext::default();
        for (index, model) in self.torques.iter().enumerate() {
            let torque_nm = model.torque_b_nm(t, &snapshot, &mut step);
            out.push(TorqueTermSample::new(
                format!("torque.{}.{}", model.term_id(), index),
                torque_nm,
            ));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        dynamics::{
            dynamics::{Cr3bpScaling, ModelFactory, ModelSpec},
            integrators::{IntegrationResult, IntegratorConfig, IntegratorMethod, dispatch},
            propagation::EventOptions,
        },
        math::numerics::{
            math::{dot3, norm3},
            quaternion::{
                QUAT_IDENTITY, Quat, quat_angle, quat_error, quat_from_axis_angle, quat_mul,
                quat_norm, quat_normalize, quat_rotate,
            },
        },
        runtime::units::GravParam,
    };

    fn diag(a: f64, b: f64, c: f64) -> [[f64; 3]; 3] {
        [[a, 0.0, 0.0], [0.0, b, 0.0], [0.0, 0.0, c]]
    }

    fn mass_properties(inertia: [[f64; 3]; 3]) -> MassProperties {
        MassProperties::new(inertia, [0.0; 3]).expect("SPD inertia should build")
    }

    fn layout(coupled: bool, has_mass: bool, wheels: u8, gimbals: u8) -> RigidBodyLayout {
        RigidBodyLayout::new(coupled, has_mass, wheels, gimbals).expect("layout should build")
    }

    /// Kepler placeholder for attitude-only construction. All attitude-only
    /// tests are torque-free, so `state_at` is NEVER called (the empty-torques
    /// short-circuit in `rhs` guarantees it).
    fn kepler_placeholder() -> ReferenceOrbit {
        ReferenceOrbit::Kepler {
            mu_km3_s2: 398600.4418,
            r0_km: [7000.0, 0.0, 0.0],
            v0_km_s: [0.0, 7.5, 0.0],
        }
    }

    fn attitude_only_torque_free(inertia: [[f64; 3]; 3]) -> RigidBodyDynamics {
        RigidBodyDynamics::attitude_only(
            &mass_properties(inertia),
            layout(false, false, 0, 0),
            Vec::new(),
            kepler_placeholder(),
        )
        .expect("attitude-only model should build")
    }

    /// Plan-mandated integrator settings: DOP853, rtol 1e-12, atol 1e-13.
    fn propagate(model: &RigidBodyDynamics, y0: &[f64], t_eval: &[f64]) -> IntegrationResult {
        let span = t_eval[t_eval.len() - 1] - t_eval[0];
        let config = IntegratorConfig {
            method: IntegratorMethod::Dop853,
            order: 8,
            rtol: 1e-12,
            atol: 1e-13,
            max_step: span,
            min_step: 1e-12,
            max_steps: 10_000_000,
        };
        dispatch(
            config,
            &mut |t, y, dy| model.rhs(t, y, dy),
            y0,
            t_eval,
            false,
            None,
            &EventOptions::default(),
        )
        .expect("propagation should succeed")
    }

    fn time_grid(samples: usize, step: f64) -> Vec<f64> {
        (0..=samples).map(|i| i as f64 * step).collect()
    }

    /// Attitude-only flat state rows: [q(4), omega(3)].
    fn attitude_row(result: &IntegrationResult, index: usize) -> (Quat, [f64; 3]) {
        let row = &result.states_flat[index * 7..(index + 1) * 7];
        ([row[0], row[1], row[2], row[3]], [row[4], row[5], row[6]])
    }

    /// Inertial angular momentum H_I(t) = C_BI(q/|q|) * (J omega).
    fn h_inertial(inertia: [[f64; 3]; 3], q: Quat, omega: [f64; 3]) -> [f64; 3] {
        quat_rotate(
            quat_normalize(q).expect("quaternion should normalize"),
            mul_mat3_vec3(inertia, omega),
        )
    }

    /// Rotational kinetic energy T = 0.5 * omega . (J omega).
    fn kinetic_energy(inertia: [[f64; 3]; 3], omega: [f64; 3]) -> f64 {
        0.5 * dot3(omega, mul_mat3_vec3(inertia, omega))
    }

    fn assert_invariants_conserved(
        inertia: [[f64; 3]; 3],
        result: &IntegrationResult,
        samples: usize,
        tol_rel: f64,
        label: &str,
    ) {
        let (q0, omega0) = attitude_row(result, 0);
        let h0 = h_inertial(inertia, q0, omega0);
        let h0_norm = norm3(h0);
        let t0 = kinetic_energy(inertia, omega0);
        for i in 0..=samples {
            let (q, omega) = attitude_row(result, i);
            let h_drift = norm3(sub3(h_inertial(inertia, q, omega), h0)) / h0_norm;
            assert!(
                h_drift <= tol_rel,
                "{label}: sample {i} (t = {}): |H_I(t) - H_I(0)| / |H_I(0)| = \
                 {h_drift:e} > {tol_rel:e}",
                result.times[i]
            );
            let t_drift = (kinetic_energy(inertia, omega) - t0).abs() / t0;
            assert!(
                t_drift <= tol_rel,
                "{label}: sample {i} (t = {}): |T(t) - T(0)| / T(0) = {t_drift:e} > {tol_rel:e}",
                result.times[i]
            );
        }
    }

    // -----------------------------------------------------------------------
    // 1. Torque-free axisymmetric top vs closed-form precession
    // -----------------------------------------------------------------------

    #[test]
    fn torque_free_axisymmetric_top_matches_analytic_precession() {
        let (i_t, i_s) = (10.0, 6.0);
        let inertia = diag(i_t, i_t, i_s);
        let omega_s = 1.0;
        let omega0 = [0.1, 0.0, omega_s];

        // Closed forms (Schaub & Junkins symmetric-top solution).
        let lambda = (i_s - i_t) / i_t * omega_s; // -0.4 rad/s
        let h_i = [i_t * omega0[0], 0.0, i_s * omega_s]; // [1, 0, 6] (q0 = identity)
        let h_norm = norm3(h_i); // sqrt(37)
        let alpha = h_norm / i_t; // inertial precession rate about H_I
        let beta = omega_s * (1.0 - i_s / i_t); // 0.4, body spin about +z
        let omega_exact = |t: f64| [0.1 * (lambda * t).cos(), 0.1 * (lambda * t).sin(), omega_s];
        let q_exact = |t: f64| {
            quat_mul(
                quat_from_axis_angle(h_i, alpha * t).expect("H axis is non-degenerate"),
                quat_from_axis_angle([0.0, 0.0, 1.0], beta * t).expect("z axis is valid"),
            )
        };

        // Self-check the oracle at t = 0 before propagating.
        assert_eq!(q_exact(0.0), QUAT_IDENTITY, "oracle q(0) must be identity");
        assert_eq!(
            omega_exact(0.0),
            omega0,
            "oracle omega(0) must match omega0"
        );
        assert!(
            (h_norm - 37.0_f64.sqrt()).abs() <= 1e-15,
            "|H| must be sqrt(37)"
        );
        assert!((lambda + 0.4).abs() <= 1e-15, "lambda must be -0.4 rad/s");

        let model = attitude_only_torque_free(inertia);
        let samples = 100; // 0..=1000 s, step 10 s
        let t_eval = time_grid(samples, 10.0);
        let y0 = [1.0, 0.0, 0.0, 0.0, omega0[0], omega0[1], omega0[2]];
        let result = propagate(&model, &y0, &t_eval);

        for (i, &t) in t_eval.iter().enumerate() {
            let (q_num, omega_num) = attitude_row(&result, i);
            let angle_err = quat_angle(quat_error(
                q_exact(t),
                quat_normalize(q_num).expect("propagated quat should normalize"),
            ));
            assert!(
                angle_err <= 1e-9,
                "sample {i} (t = {t}): attitude error {angle_err:e} rad > 1e-9",
            );
            let omega_ref = omega_exact(t);
            for k in 0..3 {
                let err = (omega_num[k] - omega_ref[k]).abs();
                assert!(
                    err <= 1e-10,
                    "sample {i} (t = {t}): omega[{k}] error {err:e} rad/s > 1e-10",
                );
            }
        }
    }

    // -----------------------------------------------------------------------
    // 2. Torque-free tri-inertial: energy + momentum conservation
    // -----------------------------------------------------------------------

    #[test]
    fn torque_free_tri_inertial_conserves_energy_and_momentum() {
        let inertia = diag(3.0, 2.0, 1.5);
        let q0 = quat_from_axis_angle([1.0, 2.0, 3.0], 0.7).expect("axis should normalize");
        let omega0 = [0.3, -0.2, 0.4];

        let model = attitude_only_torque_free(inertia);
        let samples = 400; // 0..=2000 s, step 5 s
        let t_eval = time_grid(samples, 5.0);
        let y0 = [q0[0], q0[1], q0[2], q0[3], omega0[0], omega0[1], omega0[2]];
        let result = propagate(&model, &y0, &t_eval);

        assert_invariants_conserved(inertia, &result, samples, 1e-10, "tri-inertial");
        for i in 0..=samples {
            let (q, _) = attitude_row(&result, i);
            let norm_drift = (quat_norm(q) - 1.0).abs();
            assert!(
                norm_drift <= 1e-9,
                "sample {i}: quaternion norm drift {norm_drift:e} > 1e-9",
            );
        }
    }

    // -----------------------------------------------------------------------
    // 3. Dzhanibekov intermediate-axis flip
    // -----------------------------------------------------------------------

    #[test]
    fn dzhanibekov_intermediate_axis_flip_conserves_invariants() {
        // Intermediate axis is y (I1 = 3.0 > I2 = 2.0 > I3 = 1.5); the growth
        // rate sigma = sqrt((I1-I2)(I2-I3)/(I1*I3)) ~ 0.33 1/s puts the first
        // flip well inside 300 s.
        let inertia = diag(3.0, 2.0, 1.5);
        let omega0 = [0.02, 1.0, 0.0];

        let model = attitude_only_torque_free(inertia);
        let samples = 3000; // 0..=300 s, step 0.1 s
        let t_eval = time_grid(samples, 0.1);
        let y0 = [1.0, 0.0, 0.0, 0.0, omega0[0], omega0[1], omega0[2]];
        let result = propagate(&model, &y0, &t_eval);

        let omega_y: Vec<f64> = (0..=samples)
            .map(|i| attitude_row(&result, i).1[1])
            .collect();
        let (flip_index, &min_omega_y) = omega_y
            .iter()
            .enumerate()
            .min_by(|a, b| a.1.total_cmp(b.1))
            .expect("samples are non-empty");
        assert!(
            min_omega_y < -0.9,
            "no intermediate-axis flip: min omega_y = {min_omega_y} >= -0.9",
        );
        let max_after_flip = omega_y[flip_index..]
            .iter()
            .fold(f64::NEG_INFINITY, |max, &v| max.max(v));
        assert!(
            max_after_flip > 0.9,
            "no second flip: max omega_y after the first flip = {max_after_flip} <= 0.9",
        );

        assert_invariants_conserved(inertia, &result, samples, 1e-10, "dzhanibekov");
    }

    // -----------------------------------------------------------------------
    // 4. Coupled mode: bit-exact translational delegation
    // -----------------------------------------------------------------------

    #[test]
    fn coupled_rigid_body_delegates_translational_rhs_exactly() {
        let mu = 398600.4418;
        let base = ModelFactory::build(&ModelSpec::TwoBody {
            mu: GravParam::new(mu),
        })
        .expect("two-body");
        let inertia = diag(10.0, 10.0, 6.0);
        let coupled_layout = layout(true, false, 0, 0);
        let model =
            RigidBodyDynamics::coupled(base, &mass_properties(inertia), coupled_layout, Vec::new())
                .expect("coupled model should build");
        assert_eq!(model.dim(), 13);

        let q0 = QUAT_IDENTITY;
        let omega = [0.01, 0.02, 0.03];
        let y = [
            7000.0, 0.0, 0.0, 0.0, 7.5, 0.0, // r, v
            q0[0], q0[1], q0[2], q0[3], // q
            omega[0], omega[1], omega[2], // omega
        ];
        let mut dy = [f64::NAN; 13];
        model.rhs(0.0, &y, &mut dy).expect("rhs should succeed");

        // Translational prefix: bit-exact against a fresh TwoBody rhs.
        let fresh = ModelFactory::build(&ModelSpec::TwoBody {
            mu: GravParam::new(mu),
        })
        .expect("two-body");
        let mut dy_base = [0.0; 6];
        fresh
            .rhs(0.0, &y[..6], &mut dy_base)
            .expect("base rhs should succeed");
        assert_eq!(
            &dy[..6],
            &dy_base,
            "translational block must delegate bit-exactly"
        );

        // Quaternion block: exactly quat_kinematics on the raw state.
        assert_eq!(
            &dy[6..10],
            &quat_kinematics(q0, omega),
            "quaternion kinematics block"
        );

        // Omega block: exactly -J_inv (omega x J omega) (no torques).
        let expected_omega_dot = mul_mat3_vec3(
            model.inertia_inv_b,
            sub3([0.0; 3], cross3(omega, mul_mat3_vec3(inertia, omega))),
        );
        assert_eq!(&dy[10..13], &expected_omega_dot, "Euler equation block");
    }

    // -----------------------------------------------------------------------
    // 5. M1 constructor rejections
    // -----------------------------------------------------------------------

    /// Minimal 7-dim base declaring TranslationalMass7 (mirrors what mass
    /// promotion produces) for the layout-mismatch rejection case.
    struct MassAugmentedStub;

    impl DynamicsModel for MassAugmentedStub {
        fn as_any(&self) -> &dyn std::any::Any {
            self
        }

        fn name(&self) -> &'static str {
            "mass_augmented_stub"
        }

        fn dim(&self) -> usize {
            7
        }

        fn rhs(&self, _t: f64, _y: &[f64], dy: &mut [f64]) -> LeibnizResult<()> {
            dy.fill(0.0);
            Ok(())
        }

        fn context(&self) -> DynamicsContext {
            DynamicsContext {
                frame: StateFrame::InertialCartesian,
                units: UnitSystem::DimensionalKm,
                state_layout: StateLayout::TranslationalMass7,
                perturbation_transform: PerturbationTransform::Identity,
            }
        }
    }

    impl AccelDiagnosticsProvider for MassAugmentedStub {}

    /// `expect_err` needs `Debug` on the Ok type; `RigidBodyDynamics` holds
    /// boxed trait objects, so unwrap the error by hand.
    fn unwrap_err(result: LeibnizResult<RigidBodyDynamics>, what: &str) -> LeibnizError {
        match result {
            Ok(_) => panic!("{what} must be rejected"),
            Err(err) => err,
        }
    }

    #[test]
    fn constructor_rejections_cover_m1_limits() {
        let props = mass_properties(diag(10.0, 20.0, 25.0));

        // Wheel states are an M3 feature.
        let err = unwrap_err(
            RigidBodyDynamics::attitude_only(
                &props,
                layout(false, false, 1, 0),
                Vec::new(),
                kepler_placeholder(),
            ),
            "wheel_count 1 in M1",
        );
        assert!(
            err.to_string().contains("actuator support"),
            "unexpected error: {err}"
        );

        // Mass-carrying base under a massless layout.
        let err = unwrap_err(
            RigidBodyDynamics::coupled(
                Box::new(MassAugmentedStub),
                &props,
                layout(true, false, 0, 0),
                Vec::new(),
            ),
            "TranslationalMass7 base with a has_mass=false layout",
        );
        assert!(
            err.to_string().contains("Translational6"),
            "unexpected error: {err}"
        );

        // CR3BP bases are rotating/nondimensional.
        let cr3bp = ModelFactory::build(&ModelSpec::Cr3bp {
            mu: GravParam::new(0.0121505856),
            scaling: Some(Cr3bpScaling {
                l_star: 384400.0,
                t_star: 375190.0,
            }),
        })
        .expect("cr3bp model should build");
        let err = unwrap_err(
            RigidBodyDynamics::coupled(cr3bp, &props, layout(true, false, 0, 0), Vec::new()),
            "CR3BP base",
        );
        assert!(
            err.to_string().contains("inertial"),
            "unexpected error: {err}"
        );

        // Attitude-only demands a non-coupled layout.
        let err = unwrap_err(
            RigidBodyDynamics::attitude_only(
                &props,
                layout(true, false, 0, 0),
                Vec::new(),
                kepler_placeholder(),
            ),
            "attitude_only with a coupled layout",
        );
        assert!(
            err.to_string().contains("non-coupled"),
            "unexpected error: {err}"
        );
    }
}
