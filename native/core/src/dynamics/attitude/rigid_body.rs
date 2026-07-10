use std::sync::Arc;

use crate::{
    dynamics::{
        attitude::{
            actuators::ActuatorSuite,
            commands::ActuatorCommandSource,
            composition::check_actuator_counts,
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
    environment::frames::InertialAxes,
    math::numerics::{
        math::{add3, cross3, mul_mat3_vec3, sub3},
        quaternion::{quat_kinematics, quat_rotate},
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
/// Euler rigid-body EOM (M3: reaction-wheel momentum states, actuator
/// torques, environmental torques additive; M6: single-gimbal CMG states
/// and RCS force/mass coupling on coupled mass-carrying layouts —
/// attitude-only RCS stays torque-only exactly as M3).
///
/// Conventions: scalar-first Hamilton quaternion [qw, qx, qy, qz],
/// body-to-inertial (v_I = C_BI(q) v_B); translational km/km/s, rotational
/// SI (rad, rad/s, N*m, N*m*s, kg*m^2).
pub(crate) struct RigidBodyDynamics {
    layout: RigidBodyLayout,
    /// EFFECTIVE body-frame inertia `J_eff = J_total - sum_i I_ws,i s_i
    /// s_i^T` (kg*m^2). `MassProperties` inertia is interpreted as the TOTAL
    /// spacecraft inertia including wheel rotors; without an actuator suite
    /// `J_eff` equals it unchanged.
    inertia_b_kg_m2: [[f64; 3]; 3],
    /// Precomputed inverse of the EFFECTIVE inertia `J_eff`.
    inertia_inv_b: [[f64; 3]; 3],
    torques: Vec<Box<dyn TorqueModel>>,
    /// Some iff coupled: the composed translational stack (perturbations
    /// already applied inside), delegated unchanged on the leading sub-slice.
    base: Option<Box<dyn PropagationDynamics>>,
    /// Some iff attitude-only: supplies r,v to torque models.
    reference_orbit: Option<ReferenceOrbit>,
    /// M3: runtime actuator suite (None = torque-only rigid body).
    actuators: Option<ActuatorSuite>,
    /// M3: right-continuous ZOH actuator command source (None = zero
    /// actuation).
    commands: Option<Arc<dyn ActuatorCommandSource>>,
    context: DynamicsContext,
}

/// 3x3 determinant (cofactor expansion along the first row).
fn det3(m: &[[f64; 3]; 3]) -> f64 {
    m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
        - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
        + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
}

impl RigidBodyDynamics {
    /// Actuator gating: the layout wheel count must agree with the actuator
    /// suite's wheel count and the layout gimbal count with the suite's CMG
    /// count (both 0 without a suite); commands require a suite.
    fn validate_actuator_support(
        layout: RigidBodyLayout,
        actuators: Option<&ActuatorSuite>,
        commands: Option<&Arc<dyn ActuatorCommandSource>>,
    ) -> LeibnizResult<()> {
        let suite_wheel_count = actuators.map_or(0, ActuatorSuite::wheel_count);
        let suite_cmg_count = actuators.map_or(0, ActuatorSuite::cmg_count);
        check_actuator_counts(layout, suite_wheel_count, suite_cmg_count)?;
        if commands.is_some() && actuators.is_none() {
            return Err(LeibnizError::validation(
                "actuator commands require an actuator suite",
            ));
        }
        Ok(())
    }

    /// Precomputed context shared by both modes. Translational perturbations
    /// must be composed on the base BEFORE rigid-body wrapping, so the
    /// decorator itself refuses perturbation composition.
    fn context_for(layout: RigidBodyLayout, axes: InertialAxes) -> DynamicsContext {
        DynamicsContext {
            frame: StateFrame::InertialCartesian(axes),
            units: UnitSystem::DimensionalKm,
            state_layout: StateLayout::RigidBody(layout),
            perturbation_transform: PerturbationTransform::Unsupported {
                reason: "compose translational perturbations before rigid-body wrapping",
            },
        }
    }

    /// EFFECTIVE inertia and its precomputed inverse.
    ///
    /// `MassProperties` inertia is interpreted as the TOTAL spacecraft
    /// inertia including wheel rotors; with an actuator suite the Schaub and
    /// Junkins wheel decrement is subtracted: `J_eff = J_total - sum_i
    /// I_ws,i s_i s_i^T`. `J_eff` must stay symmetric positive definite
    /// (Sylvester's criterion on the three leading principal minors);
    /// otherwise the declared wheel rotors are unphysically large.
    fn effective_inertia_pair(
        mass_properties: &MassProperties,
        actuators: Option<&ActuatorSuite>,
    ) -> LeibnizResult<InertiaPair> {
        let mut inertia = mass_properties.inertia_b_kg_m2();
        if let Some(suite) = actuators {
            let delta = suite.delta_inertia_b_kg_m2();
            for (row, inertia_row) in inertia.iter_mut().enumerate() {
                for (col, entry) in inertia_row.iter_mut().enumerate() {
                    *entry -= delta[row][col];
                }
            }
        }
        let minor1 = inertia[0][0];
        let minor2 = inertia[0][0] * inertia[1][1] - inertia[0][1] * inertia[1][0];
        let minor3 = det3(&inertia);
        if !(minor1 > 0.0 && minor2 > 0.0 && minor3 > 0.0) {
            return Err(LeibnizError::validation(format!(
                "effective inertia J_eff = J - sum_i I_ws,i s_i s_i^T is not \
                 positive definite (leading principal minors {minor1:e}, \
                 {minor2:e}, {minor3:e}); wheel rotor axial inertia exceeds \
                 the spacecraft inertia",
            )));
        }
        let inverse = invert3(&inertia)?;
        Ok((inertia, inverse))
    }

    pub(crate) fn coupled(
        base: Box<dyn PropagationDynamics>,
        mass_properties: &MassProperties,
        layout: RigidBodyLayout,
        torques: Vec<Box<dyn TorqueModel>>,
        actuators: Option<ActuatorSuite>,
        commands: Option<Arc<dyn ActuatorCommandSource>>,
    ) -> LeibnizResult<Self> {
        Self::validate_actuator_support(layout, actuators.as_ref(), commands.as_ref())?;
        if !layout.coupled() {
            return Err(LeibnizError::validation(
                "coupled rigid-body dynamics require a coupled layout \
                 (attitude-only layouts use attitude_only)",
            ));
        }
        // M6 RCS 6DOF coupling rule: a coupled layout whose suite carries an
        // RCS needs the live mass state (it divides the force and integrates
        // the mass flow). Attitude-only RCS stays torque-only exactly as M3
        // (force and mass flow reported, never coupled), so `attitude_only`
        // deliberately has no such check.
        if let Some(suite) = &actuators
            && suite.has_rcs()
            && !layout.has_mass()
        {
            return Err(LeibnizError::validation(
                "coupled rigid-body layouts with an RCS require has_mass == \
                 true (the live mass state divides the RCS force and \
                 integrates the mass flow)",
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
        let inertial_axes = match (base_context.frame, base_context.units) {
            (
                StateFrame::InertialCartesian(axes @ (InertialAxes::J2000 | InertialAxes::Icrf)),
                UnitSystem::DimensionalKm,
            ) => axes,
            (StateFrame::InertialCartesian(InertialAxes::EclipJ2000), _) => {
                return Err(LeibnizError::validation(
                    "coupled rigid-body dynamics require J2000 or ICRF axes; \
                     ECLIPJ2000 is not supported because attitude quaternions \
                     and torque geometry are J2000-referenced",
                ));
            }
            (frame, units) => {
                return Err(LeibnizError::validation(format!(
                    "coupled rigid-body dynamics require a J2000/ICRF inertial Cartesian \
                     translational base in dimensional km units (got frame {frame:?}, \
                     units {units:?}); rotating/nondimensional bases such as CR3BP \
                     are not supported",
                )));
            }
        };
        let (inertia_b_kg_m2, inertia_inv_b) =
            Self::effective_inertia_pair(mass_properties, actuators.as_ref())?;
        Ok(Self {
            layout,
            inertia_b_kg_m2,
            inertia_inv_b,
            torques,
            base: Some(base),
            reference_orbit: None,
            actuators,
            commands,
            context: Self::context_for(layout, inertial_axes),
        })
    }

    pub(crate) fn attitude_only(
        mass_properties: &MassProperties,
        layout: RigidBodyLayout,
        torques: Vec<Box<dyn TorqueModel>>,
        reference_orbit: ReferenceOrbit,
        actuators: Option<ActuatorSuite>,
        commands: Option<Arc<dyn ActuatorCommandSource>>,
    ) -> LeibnizResult<Self> {
        Self::validate_actuator_support(layout, actuators.as_ref(), commands.as_ref())?;
        if layout.coupled() {
            return Err(LeibnizError::validation(
                "attitude-only rigid-body dynamics require a non-coupled layout \
                 (coupled layouts use coupled)",
            ));
        }
        let (inertia_b_kg_m2, inertia_inv_b) =
            Self::effective_inertia_pair(mass_properties, actuators.as_ref())?;
        Ok(Self {
            layout,
            inertia_b_kg_m2,
            inertia_inv_b,
            torques,
            base: None,
            reference_orbit: Some(reference_orbit),
            actuators,
            commands,
            context: Self::context_for(layout, InertialAxes::J2000),
        })
    }

    /// M4 closed-loop seam: the ADCS component service swaps a fresh held
    /// command source between integration segments; the exclusive `&mut self`
    /// borrow statically guarantees no swap can happen while a
    /// `propagate_segment` call on this model is in flight. The same
    /// commands-require-a-suite invariant as the constructors is re-enforced.
    #[allow(dead_code)] // Consumed by the M4 adcs simulation service.
    pub(crate) fn set_command_source(
        &mut self,
        commands: Option<Arc<dyn ActuatorCommandSource>>,
    ) -> LeibnizResult<()> {
        Self::validate_actuator_support(self.layout, self.actuators.as_ref(), commands.as_ref())?;
        self.commands = commands;
        Ok(())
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

    fn as_any_mut(&mut self) -> &mut dyn std::any::Any {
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

        let Some(suite) = &self.actuators else {
            // Actuator-free path: EXACTLY the M1 code (bit-identical
            // regression invariant; `inertia_b_kg_m2` equals the total
            // inertia when no suite is present).
            //
            // 4. Additive body-frame torques. When no models are configured
            //    the reference orbit is deliberately never sampled
            //    (torque-free attitude-only propagation must not touch it).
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
                    let evaluation = model.torque_b_nm(t, &snapshot, &mut step)?;
                    tau_b_nm = add3(tau_b_nm, evaluation.torque_b_nm);
                }
            }

            // 5. Euler equations (M1, no internal momentum):
            //    omega_dot = J_inv * (tau - omega x (J omega)). Rotational
            //    units are self-consistent SI (kg*m^2, N*m, rad/s); no km/m
            //    conversion exists here (mu/r^3-style factors live inside
            //    torque models).
            let j_omega = mul_mat3_vec3(self.inertia_b_kg_m2, omega);
            let omega_dot =
                mul_mat3_vec3(self.inertia_inv_b, sub3(tau_b_nm, cross3(omega, j_omega)));
            let omega_offset = self.layout.omega_offset();
            dy[omega_offset..omega_offset + 3].copy_from_slice(&omega_dot);
            return Ok(());
        };

        // 4. Actuated path (M3). Build the snapshot once with the normalized
        //    quaternion. Position/velocity are sampled only when torque
        //    models exist OR the suite needs a position (magnetorquers):
        //    torque-free wheel-only attitude propagation must still never
        //    sample the reference orbit.
        let (position_i_km, velocity_i_km_s) =
            if !self.torques.is_empty() || suite.requires_position() {
                self.position_velocity(t, y)?
            } else {
                ([0.0; 3], [0.0; 3])
            };
        let snapshot = BodyAttitudeSnapshot {
            position_i_km,
            velocity_i_km_s,
            q_bi: state::normalized_quat(self.layout, y)?,
            omega_b_rad_s: omega,
        };
        let mut tau_env_nm = [0.0; 3];
        if !self.torques.is_empty() {
            let mut step = PerturbationStepContext::default();
            for model in &self.torques {
                let evaluation = model.torque_b_nm(t, &snapshot, &mut step)?;
                tau_env_nm = add3(tau_env_nm, evaluation.torque_b_nm);
            }
        }

        // 5. Actuator evaluation: fills the wheel block of dy with the
        //    realized motor torques (hdot_i = u_i) and the gimbal block with
        //    the realized gimbal rates (deltadot_j), and returns the
        //    platform torque plus the internal wheel + CMG momentum. During
        //    service propagation the shared ZOH schedule's per-segment hold
        //    makes this lookup resolve to the active segment's OWN command
        //    at every stage time — including final stages evaluated exactly
        //    at the segment's closed right endpoint, where the raw
        //    right-continuous lookup would return the NEXT command.
        let commands = self
            .commands
            .as_ref()
            .and_then(|source| source.commands_at(t));
        let wheel_offset = self.layout.wheel_offset();
        let wheel_count = self.layout.wheel_count();
        // Wheel block [wheel_offset, gimbal_offset) and gimbal block
        // [gimbal_offset, dim) are adjacent: one split yields both.
        let (wheel_hdot_out, gimbal_rate_out) = dy[wheel_offset..].split_at_mut(wheel_count);
        let evaluation = suite.evaluate(
            t,
            &snapshot,
            commands,
            state::read_wheel_momenta(self.layout, y),
            state::read_gimbal_angles(self.layout, y),
            wheel_hdot_out,
            gimbal_rate_out,
        )?;

        // 6. M6 RCS 6DOF coupling (COUPLED layouts only; attitude-only RCS
        //    stays torque-only exactly as M3). The arithmetic always runs
        //    when an RCS is present — a zero force adds exactly zero — and
        //    a depleted/invalid mass state is a hard error (a silently
        //    zeroed thruster would hide a broken run).
        if self.layout.coupled() && suite.has_rcs() {
            // The constructor rule (coupled + RCS requires has_mass) makes
            // this unreachable; kept as a defensive guard.
            let mass_index = self.layout.mass_index().ok_or_else(|| {
                LeibnizError::validation("rigid-body RCS coupling requires a mass state (has_mass)")
            })?;
            let m_kg = y[mass_index];
            if !m_kg.is_finite() || m_kg <= 0.0 {
                return Err(LeibnizError::validation(format!(
                    "rigid-body RCS coupling: mass state depleted or invalid \
                     (m = {m_kg} kg must be finite and > 0)",
                )));
            }
            // NAMED CONVERSION POINT (mirrors the mu/r^3 units note below):
            // the body-frame thruster force (N) rotates to inertial with the
            // snapshot's normalized body-to-inertial quaternion; newton per
            // kg is exactly m/s^2, and the 1e-3 factor converts m/s^2 to the
            // translational km/s^2 unit system.
            let force_i_n = quat_rotate(snapshot.q_bi, evaluation.rcs_force_b_n);
            for (k, &f_k) in force_i_n.iter().enumerate() {
                dy[3 + k] += f_k / m_kg * 1.0e-3;
            }
            dy[mass_index] += -evaluation.rcs_mass_flow_kg_s;
        }

        // 7. Euler equations with internal momentum (Schaub and Junkins,
        //    absolute axial wheel momenta; M6 adds CMG rotor momentum):
        //    omega_dot = J_eff_inv * (tau_env + tau_act - omega x (J_eff
        //    omega + sum_i s_i h_i + h_cmg)). The wheel reaction -s_i u_i
        //    and the CMG gimbal torque -sum_j h_rj deltadot_j t_j are
        //    already inside tau_act; wheel and CMG torques are internal, so
        //    total H_I is conserved through them while MTQ/RCS torques are
        //    external and change it.
        let momentum_b_nms = add3(
            mul_mat3_vec3(self.inertia_b_kg_m2, omega),
            evaluation.internal_momentum_b_nms,
        );
        let omega_dot = mul_mat3_vec3(
            self.inertia_inv_b,
            sub3(
                add3(tau_env_nm, evaluation.torque_b_nm),
                cross3(omega, momentum_b_nms),
            ),
        );
        let omega_offset = self.layout.omega_offset();
        dy[omega_offset..omega_offset + 3].copy_from_slice(&omega_dot);
        Ok(())
    }

    fn context(&self) -> DynamicsContext {
        self.context
    }
}

impl AccelDiagnosticsProvider for RigidBodyDynamics {
    fn declared_accel_terms(&self) -> LeibnizResult<Vec<String>> {
        // Attitude-only has no translational acceleration terms at all; the
        // 6-dim default would otherwise probe the 7-dim attitude state.
        if let Some(base) = &self.base {
            return base.declared_accel_terms();
        }
        Ok(Vec::new())
    }

    fn accel_terms(
        &self,
        t: f64,
        y: &[f64],
    ) -> LeibnizResult<Vec<crate::dynamics::dynamics::perturbations::AccelTermSample>> {
        crate::dynamics::dynamics::perturbations::diagnostics::validate_diagnostic_query(
            "rigid-body acceleration",
            t,
            y,
            self.layout.dim(),
        )?;
        let Some(base) = &self.base else {
            return Ok(Vec::new());
        };
        base.accel_terms(t, &y[..self.layout.translational_dim()])
    }
}

impl TorqueDiagnosticsProvider for RigidBodyDynamics {
    fn declared_torque_terms(&self) -> LeibnizResult<Vec<String>> {
        Ok(self
            .torques
            .iter()
            .enumerate()
            .map(|(index, model)| format!("torque.{}.{}", model.term_id(), index))
            .collect())
    }

    fn torque_terms(&self, t: f64, y: &[f64]) -> LeibnizResult<Vec<TorqueTermSample>> {
        crate::dynamics::dynamics::perturbations::diagnostics::validate_diagnostic_query(
            "rigid-body torque",
            t,
            y,
            self.layout.dim(),
        )?;
        if self.torques.is_empty() {
            return Ok(Vec::new());
        }
        let q_bi = state::normalized_quat(self.layout, y).map_err(|error| {
            LeibnizError::runtime(format!(
                "torque diagnostics could not normalize the attitude at time {t}: {error}"
            ))
        })?;
        let (position_i_km, velocity_i_km_s) = self.position_velocity(t, y).map_err(|error| {
            LeibnizError::runtime(format!(
                "torque diagnostics could not resolve position/velocity at time {t}: {error}"
            ))
        })?;
        let snapshot = BodyAttitudeSnapshot {
            position_i_km,
            velocity_i_km_s,
            q_bi,
            omega_b_rad_s: state::read_omega(self.layout, y),
        };
        let mut step = PerturbationStepContext::default();
        let mut terms = Vec::with_capacity(self.torques.len());
        for (index, model) in self.torques.iter().enumerate() {
            let term_id = format!("torque.{}.{}", model.term_id(), index);
            let evaluation = model
                .torque_b_nm(t, &snapshot, &mut step)
                .map_err(|error| {
                    LeibnizError::runtime(format!(
                        "torque diagnostic term '{term_id}' failed at time {t}: {error}"
                    ))
                })?;
            crate::dynamics::dynamics::perturbations::diagnostics::validate_diagnostic_vector(
                "torque",
                &term_id,
                t,
                evaluation.torque_b_nm,
            )?;
            terms.push(
                TorqueTermSample::new(term_id, evaluation.torque_b_nm)
                    .with_density_provenance(evaluation.density_provenance),
            );
        }
        Ok(terms)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        dynamics::{
            attitude::{actuators::ActuatorSuiteSpec, commands::ActuatorCommands},
            dynamics::{Cr3bpScaling, ModelFactory, ModelSpec},
            integrators::{IntegrationResult, IntegratorConfig, IntegratorMethod, dispatch},
            propagation::EventOptions,
        },
        environment::magnetics::{DipoleFieldModel, MagneticFieldConfig, MagneticFieldModel},
        math::numerics::{
            math::{dot3, norm3, scale3},
            quaternion::{
                QUAT_IDENTITY, Quat, quat_angle, quat_error, quat_from_axis_angle, quat_mul,
                quat_norm, quat_normalize, quat_rotate, quat_rotate_inv,
            },
        },
        mission::{
            attitude::{CmgSpec, MagnetorquerSpec, ReactionWheelSpec},
            spacecraft::{FuelTank, PropulsionSystem, ThrusterSpec},
        },
        runtime::units::{Cr3bpMassRatio, GravitationalParameterKm3S2},
    };

    fn grav(value: f64) -> GravitationalParameterKm3S2 {
        GravitationalParameterKm3S2::new(value)
            .expect("test gravitational parameter should be valid")
    }

    fn ratio(value: f64) -> Cr3bpMassRatio {
        Cr3bpMassRatio::new(value).expect("test CR3BP mass ratio should be valid")
    }

    fn diag(a: f64, b: f64, c: f64) -> [[f64; 3]; 3] {
        [[a, 0.0, 0.0], [0.0, b, 0.0], [0.0, 0.0, c]]
    }

    fn mass_properties(inertia: [[f64; 3]; 3]) -> MassProperties {
        MassProperties::new(inertia, [0.0; 3]).expect("SPD inertia should build")
    }

    fn layout(coupled: bool, has_mass: bool, wheels: u8, gimbals: u8) -> RigidBodyLayout {
        RigidBodyLayout::new(coupled, has_mass, wheels, gimbals).expect("layout should build")
    }

    /// Test-local held command source: one command set held for all t
    /// (frozen right-continuous ZOH degenerate case, no discontinuities).
    struct Held(ActuatorCommands);

    impl ActuatorCommandSource for Held {
        fn commands_at(&self, _t: f64) -> Option<&ActuatorCommands> {
            Some(&self.0)
        }

        fn discontinuity_times(&self) -> &[f64] {
            &[]
        }
    }

    fn held(commands: ActuatorCommands) -> Arc<dyn ActuatorCommandSource> {
        Arc::new(Held(commands))
    }

    fn wheel_commands(wheel_torques_nm: Vec<f64>) -> ActuatorCommands {
        ActuatorCommands {
            wheel_torques_nm,
            mtq_dipoles_a_m2: Vec::new(),
            rcs_throttles: Vec::new(),
            cmg_gimbal_rates_rad_s: Vec::new(),
        }
    }

    /// Wheel-only actuator suite: per-wheel (axis, rotor inertia), shared
    /// torque/momentum limits.
    fn wheel_suite(
        wheels: &[([f64; 3], f64)],
        max_torque_nm: f64,
        max_momentum_nms: f64,
        props: &MassProperties,
    ) -> ActuatorSuite {
        let spec = ActuatorSuiteSpec {
            reaction_wheels: wheels
                .iter()
                .enumerate()
                .map(|(i, (axis, rotor_inertia))| {
                    ReactionWheelSpec::new(
                        format!("rw-{i}"),
                        *axis,
                        max_torque_nm,
                        max_momentum_nms,
                        *rotor_inertia,
                    )
                    .expect("wheel spec should build")
                })
                .collect(),
            magnetorquers: Vec::new(),
            magnetic_field: None,
            rcs: None,
            cmgs: Vec::new(),
        };
        ActuatorSuite::build(&spec, props, None).expect("wheel suite should build")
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
            None,
            None,
        )
        .expect("attitude-only model should build")
    }

    struct FailingTorque;

    impl TorqueModel for FailingTorque {
        fn term_id(&self) -> &'static str {
            "failing"
        }

        fn torque_b_nm(
            &self,
            _t: f64,
            _snapshot: &BodyAttitudeSnapshot,
            _step: &mut PerturbationStepContext,
        ) -> LeibnizResult<crate::dynamics::attitude::torques::TorqueEvaluation> {
            Err(LeibnizError::runtime("torque provider failed"))
        }
    }

    #[test]
    fn rigid_body_rhs_propagates_torque_provider_failure() {
        let model = RigidBodyDynamics::attitude_only(
            &mass_properties(diag(10.0, 10.0, 8.0)),
            layout(false, false, 0, 0),
            vec![Box::new(FailingTorque)],
            kepler_placeholder(),
            None,
            None,
        )
        .expect("attitude-only model should build");
        let state = [1.0, 0.0, 0.0, 0.0, 0.01, -0.02, 0.03];
        let mut derivative = [0.0; 7];

        let error = model
            .rhs(0.0, &state, &mut derivative)
            .expect_err("torque provider failure must escape rigid-body RHS");

        assert!(error.to_string().contains("torque provider failed"));
    }

    /// DOP853 at caller-selected tolerances (tick loops use looser ones).
    fn propagate_with_tols(
        model: &RigidBodyDynamics,
        y0: &[f64],
        t_eval: &[f64],
        rtol: f64,
        atol: f64,
    ) -> IntegrationResult {
        let span = t_eval[t_eval.len() - 1] - t_eval[0];
        let config = IntegratorConfig {
            method: IntegratorMethod::Dop853,
            order: 8,
            rtol,
            atol,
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

    /// Plan-mandated integrator settings: DOP853, rtol 1e-12, atol 1e-13.
    fn propagate(model: &RigidBodyDynamics, y0: &[f64], t_eval: &[f64]) -> IntegrationResult {
        propagate_with_tols(model, y0, t_eval, 1e-12, 1e-13)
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
        let base = ModelFactory::build(&ModelSpec::TwoBody { mu: grav(mu) }).expect("two-body");
        let inertia = diag(10.0, 10.0, 6.0);
        let coupled_layout = layout(true, false, 0, 0);
        let model = RigidBodyDynamics::coupled(
            base,
            &mass_properties(inertia),
            coupled_layout,
            Vec::new(),
            None,
            None,
        )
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
        let fresh = ModelFactory::build(&ModelSpec::TwoBody { mu: grav(mu) }).expect("two-body");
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
    // 5. M3 actuated EOM: hand-computed blocks
    // -----------------------------------------------------------------------

    #[test]
    fn wheel_rhs_blocks_match_hand_computed_euler_equation() {
        let inertia = diag(10.0, 10.0, 8.0);
        let props = mass_properties(inertia);
        let wheel_layout = layout(false, false, 1, 0);
        let axis = [0.0, 0.0, 1.0];
        let u = 0.05;
        let h = 0.3;
        let suite = wheel_suite(&[(axis, 0.05)], 0.2, 50.0, &props);
        let model = RigidBodyDynamics::attitude_only(
            &props,
            wheel_layout,
            Vec::new(),
            kepler_placeholder(),
            Some(suite),
            Some(held(wheel_commands(vec![u]))),
        )
        .expect("actuated attitude-only model should build");

        let q = quat_from_axis_angle([1.0, -2.0, 0.5], 0.9).expect("quat should build");
        let omega = [0.05, -0.03, 0.08];
        let y = [q[0], q[1], q[2], q[3], omega[0], omega[1], omega[2], h];
        let mut dy = [f64::NAN; 8];
        model.rhs(0.0, &y, &mut dy).expect("rhs should succeed");

        // Wheel block: hdot = the realized (unclamped here) motor torque.
        assert_eq!(dy[7], u, "wheel slot must carry hdot = u exactly");

        // Quaternion block: exactly quat_kinematics on the raw state.
        assert_eq!(
            &dy[0..4],
            &quat_kinematics(q, omega),
            "quaternion kinematics block"
        );

        // Omega block: hand-computed Euler equation with the SAME math
        // helpers and the model's own effective inertia pair.
        let tau_env = [0.0; 3];
        let actuator_torque = sub3([0.0; 3], scale3(axis, u));
        let internal = add3([0.0; 3], scale3(axis, h));
        let expected = mul_mat3_vec3(
            model.inertia_inv_b,
            sub3(
                add3(tau_env, actuator_torque),
                cross3(
                    omega,
                    add3(mul_mat3_vec3(model.inertia_b_kg_m2, omega), internal),
                ),
            ),
        );
        assert_eq!(&dy[4..7], &expected, "Euler equation block");

        // J_eff must be the total inertia minus I_ws * s s^T (z-axis wheel:
        // only the zz entry shrinks).
        assert_eq!(model.inertia_b_kg_m2, diag(10.0, 10.0, 8.0 - 0.05));

        // Regression arm: with actuators None the rhs stays the M1 code
        // bit-exactly (the coupled delegation arm lives in
        // coupled_rigid_body_delegates_translational_rhs_exactly).
        let m1 = attitude_only_torque_free(inertia);
        let y7 = [q[0], q[1], q[2], q[3], omega[0], omega[1], omega[2]];
        let mut dy7 = [f64::NAN; 7];
        m1.rhs(0.0, &y7, &mut dy7).expect("M1 rhs should succeed");
        assert_eq!(&dy7[0..4], &quat_kinematics(q, omega));
        let expected_m1 = mul_mat3_vec3(
            m1.inertia_inv_b,
            sub3(
                [0.0; 3],
                cross3(omega, mul_mat3_vec3(m1.inertia_b_kg_m2, omega)),
            ),
        );
        assert_eq!(&dy7[4..7], &expected_m1, "M1 regression arm");
    }

    // -----------------------------------------------------------------------
    // 6. Wheel spin-up conserves total inertial angular momentum
    // -----------------------------------------------------------------------

    /// Inertial angular momentum including wheels:
    /// H_I = C_BI(q/|q|) * (J_eff omega + sum_i s_i h_i).
    fn h_inertial_with_wheels(
        j_eff: [[f64; 3]; 3],
        axes: &[[f64; 3]],
        q: Quat,
        omega: [f64; 3],
        wheel_momenta: &[f64],
    ) -> [f64; 3] {
        let mut internal = [0.0; 3];
        for (axis, h) in axes.iter().zip(wheel_momenta) {
            internal = add3(internal, scale3(*axis, *h));
        }
        quat_rotate(
            quat_normalize(q).expect("quaternion should normalize"),
            add3(mul_mat3_vec3(j_eff, omega), internal),
        )
    }

    #[test]
    fn h_inertial_conserved_through_wheel_spinup() {
        let inertia = diag(10.0, 12.0, 14.0);
        let props = mass_properties(inertia);
        let wheel_layout = layout(false, false, 3, 0);
        let axes = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        let u = [0.02, -0.01, 0.015];
        let omega0 = [0.2, -0.1, 0.15];
        let suite = wheel_suite(
            &[(axes[0], 0.05), (axes[1], 0.05), (axes[2], 0.05)],
            0.1,
            50.0,
            &props,
        );
        let model = RigidBodyDynamics::attitude_only(
            &props,
            wheel_layout,
            Vec::new(),
            kepler_placeholder(),
            Some(suite),
            Some(held(wheel_commands(u.to_vec()))),
        )
        .expect("actuated attitude-only model should build");
        let j_eff = model.inertia_b_kg_m2;

        let samples = 100; // 0..=500 s, step 5 s
        let t_eval = time_grid(samples, 5.0);
        let span = 500.0;
        let y0 = [
            1.0, 0.0, 0.0, 0.0, // q
            omega0[0], omega0[1], omega0[2], // omega
            0.0, 0.0, 0.0, // h
        ];
        let result = propagate(&model, &y0, &t_eval);

        let dim = wheel_layout.dim();
        let row = |i: usize| &result.states_flat[i * dim..(i + 1) * dim];
        let decompose = |r: &[f64]| -> (Quat, [f64; 3], [f64; 3]) {
            (
                [r[0], r[1], r[2], r[3]],
                [r[4], r[5], r[6]],
                [r[7], r[8], r[9]],
            )
        };

        let (q0, w0, h0_wheels) = decompose(row(0));
        let h0 = h_inertial_with_wheels(j_eff, &axes, q0, w0, &h0_wheels);
        let h0_norm = norm3(h0);
        for i in 0..=samples {
            let (q, w, h_wheels) = decompose(row(i));
            let drift = norm3(sub3(
                h_inertial_with_wheels(j_eff, &axes, q, w, &h_wheels),
                h0,
            )) / h0_norm;
            assert!(
                drift <= 1e-10,
                "sample {i} (t = {}): |H_I(t) - H_I(0)| / |H_I(0)| = {drift:e} > 1e-10",
                result.times[i]
            );
        }

        // Wheel torques do work on the platform: rotational kinetic energy
        // must change measurably (guards against a no-op implementation).
        let (_, w_final, h_final) = decompose(row(samples));
        let ke = |w: [f64; 3]| 0.5 * dot3(w, mul_mat3_vec3(j_eff, w));
        let ke_drift = (ke(w_final) - ke(omega0)).abs() / ke(omega0);
        assert!(
            ke_drift > 1e-6,
            "wheel spin-up must change rotational kinetic energy \
             (relative change {ke_drift:e} <= 1e-6)",
        );

        // Unclamped, unsaturated constant commands integrate to h = u * T.
        for k in 0..3 {
            let expected = u[k] * span;
            assert!(
                (h_final[k] - expected).abs() <= 1e-12,
                "wheel {k}: h(T) = {} differs from u*T = {expected} by more than 1e-12",
                h_final[k]
            );
        }
    }

    // -----------------------------------------------------------------------
    // 7. Bang-bang rest-to-rest wheel slew vs the analytic double integrator
    // -----------------------------------------------------------------------

    #[test]
    fn bang_bang_wheel_slew_matches_analytic() {
        let inertia = diag(10.0, 10.0, 8.0);
        let props = mass_properties(inertia);
        let wheel_layout = layout(false, false, 1, 0);
        let axis = [0.0, 0.0, 1.0];
        let rotor_inertia = 0.05;
        let u_max = 0.1;
        let j_eff_zz = 8.0 - rotor_inertia; // 7.95

        let build = |u: f64| {
            RigidBodyDynamics::attitude_only(
                &props,
                wheel_layout,
                Vec::new(),
                kepler_placeholder(),
                Some(wheel_suite(&[(axis, rotor_inertia)], u_max, 50.0, &props)),
                Some(held(wheel_commands(vec![u]))),
            )
            .expect("actuated attitude-only model should build")
        };

        // Leg 1 on [0, 10): u = -u_max spins the wheel down, the platform
        // reaction +u_max accelerates the body about +z.
        let model_accel = build(-u_max);
        let t_eval_1: Vec<f64> = (0..=20).map(|i| i as f64 * 0.5).collect();
        let y0 = [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let result_1 = propagate(&model_accel, &y0, &t_eval_1);

        // Split exactly at t = 10: renormalize the quaternion between legs.
        let dim = wheel_layout.dim();
        let mid_raw = &result_1.states_flat[20 * dim..21 * dim];
        let q_mid = quat_normalize([mid_raw[0], mid_raw[1], mid_raw[2], mid_raw[3]])
            .expect("mid quaternion should normalize");
        let y_mid = [
            q_mid[0], q_mid[1], q_mid[2], q_mid[3], mid_raw[4], mid_raw[5], mid_raw[6], mid_raw[7],
        ];

        // Leg 2 on [10, 20): u = +u_max decelerates back to rest.
        let model_decel = build(u_max);
        let t_eval_2: Vec<f64> = (0..=20).map(|i| 10.0 + i as f64 * 0.5).collect();
        let result_2 = propagate(&model_decel, &y_mid, &t_eval_2);

        // Analytic rest-to-rest oracle: theta(T) = u_max T^2 / (4 J_eff_zz)
        // about +z (~1.2579 rad), omega(T) = 0, h(T) = 0.
        let theta = u_max * 20.0 * 20.0 / (4.0 * j_eff_zz);
        let final_raw = &result_2.states_flat[20 * dim..21 * dim];
        let q_final = quat_normalize([final_raw[0], final_raw[1], final_raw[2], final_raw[3]])
            .expect("final quaternion should normalize");
        let q_ref = quat_from_axis_angle(axis, theta).expect("reference quat should build");
        let angle_err = quat_angle(quat_error(q_ref, q_final));
        assert!(
            angle_err <= 1e-9,
            "final attitude error {angle_err:e} rad > 1e-9 (theta = {theta})",
        );
        for k in 0..3 {
            assert!(
                final_raw[4 + k].abs() <= 1e-12,
                "omega[{k}] = {:e} rad/s > 1e-12 at T",
                final_raw[4 + k]
            );
        }
        assert!(
            final_raw[7].abs() <= 1e-12,
            "wheel momentum {:e} N*m*s > 1e-12 at T",
            final_raw[7]
        );

        // H_I stays zero across both legs (rest-to-rest, wheel torques are
        // internal): relative to the 1 N*m*s peak exchanged wheel momentum
        // the drift must stay below 1e-10.
        let h_scale = u_max * 10.0; // = 1.0 N*m*s
        let j_eff = model_accel.inertia_b_kg_m2;
        for (result, label) in [(&result_1, "leg 1"), (&result_2, "leg 2")] {
            for i in 0..=20 {
                let r = &result.states_flat[i * dim..(i + 1) * dim];
                let h_i = h_inertial_with_wheels(
                    j_eff,
                    &[axis],
                    [r[0], r[1], r[2], r[3]],
                    [r[4], r[5], r[6]],
                    &[r[7]],
                );
                assert!(
                    norm3(h_i) <= 1e-10 * h_scale,
                    "{label} sample {i}: |H_I| = {:e} > 1e-10 (scale {h_scale})",
                    norm3(h_i)
                );
            }
        }
    }

    // -----------------------------------------------------------------------
    // 8. Open-loop B-dot detumble dissipates rotational energy (plan key test)
    // -----------------------------------------------------------------------

    /// Tick-driven open-loop B-dot run; returns the per-tick rotational
    /// kinetic energies (index 0 = initial state).
    fn run_bdot(gain: f64) -> Vec<f64> {
        let mu = 398600.4418_f64;
        let inertia = diag(8.0, 10.0, 12.0);
        let props = mass_properties(inertia);
        let plain_layout = layout(false, false, 0, 0);
        let r0_km = [6871.0, 0.0, 0.0];
        let v_circ = (mu / 6871.0).sqrt();
        let inc = 87.0_f64.to_radians();
        let orbit = ReferenceOrbit::Kepler {
            mu_km3_s2: mu,
            r0_km,
            v0_km_s: [0.0, v_circ * inc.cos(), v_circ * inc.sin()],
        };
        let axes = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        let suite_spec = ActuatorSuiteSpec {
            reaction_wheels: Vec::new(),
            magnetorquers: axes
                .iter()
                .enumerate()
                .map(|(j, axis)| {
                    MagnetorquerSpec::new(format!("mtq-{j}"), *axis, 20.0)
                        .expect("mtq spec should build")
                })
                .collect(),
            magnetic_field: Some(MagneticFieldConfig::Dipole {
                epoch_decimal_year: 2025.0,
                gmst0_rad: 0.0,
            }),
            rcs: None,
            cmgs: Vec::new(),
        };
        let field = DipoleFieldModel::new(2025.0, 0.0).expect("field should build");

        let dt = 10.0;
        let ticks = 1140usize; // ~2 orbits
        let mut y = [1.0, 0.0, 0.0, 0.0, 0.06, -0.05, 0.04];
        let ke = |w: [f64; 3]| 0.5 * dot3(w, mul_mat3_vec3(inertia, w));
        let mut energies = Vec::with_capacity(ticks + 1);
        energies.push(ke([y[4], y[5], y[6]]));
        let mut previous_b_b: Option<[f64; 3]> = None;

        for tick in 0..ticks {
            let t0 = tick as f64 * dt;
            // Sample the field along the reference orbit, rotated into the
            // body frame with the current normalized attitude.
            let (r_km, _) = orbit.state_at(t0).expect("reference orbit should sample");
            let q_n =
                quat_normalize([y[0], y[1], y[2], y[3]]).expect("quaternion should normalize");
            let b_b = quat_rotate_inv(
                q_n,
                field
                    .b_field_i_t(t0, r_km)
                    .expect("valid magnetic-field evaluation"),
            );

            // Open-loop B-dot: m_j = -k * (dB_B/dt . axis_j); the first tick
            // has no previous sample and commands zero dipole.
            let dipoles: Vec<f64> = match previous_b_b {
                None => vec![0.0; 3],
                Some(prev) => {
                    let b_dot = scale3(sub3(b_b, prev), 1.0 / dt);
                    axes.iter().map(|axis| -gain * dot3(b_dot, *axis)).collect()
                }
            };
            previous_b_b = Some(b_b);

            let suite =
                ActuatorSuite::build(&suite_spec, &props, None).expect("MTQ suite should build");
            let model = RigidBodyDynamics::attitude_only(
                &props,
                plain_layout,
                Vec::new(),
                orbit.clone(),
                Some(suite),
                Some(held(ActuatorCommands {
                    wheel_torques_nm: Vec::new(),
                    mtq_dipoles_a_m2: dipoles,
                    rcs_throttles: Vec::new(),
                    cmg_gimbal_rates_rad_s: Vec::new(),
                })),
            )
            .expect("actuated attitude-only model should build");

            let result = propagate_with_tols(&model, &y, &[t0, t0 + dt], 1e-10, 1e-12);
            let end = &result.states_flat[7..14];
            // Renormalize the quaternion between ticks (frozen convention).
            let q_end =
                quat_normalize([end[0], end[1], end[2], end[3]]).expect("q should normalize");
            y = [
                q_end[0], q_end[1], q_end[2], q_end[3], end[4], end[5], end[6],
            ];
            energies.push(ke([y[4], y[5], y[6]]));
        }
        energies
    }

    #[test]
    fn bdot_open_loop_detumble_dissipates_rotational_energy() {
        // Plan key test: open-loop B-dot over ~2 near-polar orbits must at
        // least halve the rotational kinetic energy.
        let energies = run_bdot(2.0e6);
        let (initial, last) = (energies[0], energies[energies.len() - 1]);
        assert!(
            last <= 0.5 * initial,
            "B-dot must dissipate: final KE {last:e} > 0.5 * initial KE {initial:e}",
        );

        // Zero-gain control run over the same span: zero dipoles exert
        // exactly zero torque, so KE is conserved to integration accuracy.
        let energies = run_bdot(0.0);
        let initial = energies[0];
        for (tick, energy) in energies.iter().enumerate() {
            let drift = (energy - initial).abs() / initial;
            assert!(
                drift <= 1e-8,
                "tick {tick}: zero-gain KE drift {drift:e} > 1e-8 relative",
            );
        }
    }

    // -----------------------------------------------------------------------
    // 9. M3 constructor rejections
    // -----------------------------------------------------------------------

    /// Minimal 7-dim base declaring TranslationalMass7 (mirrors what mass
    /// promotion produces) for the layout-mismatch rejection case.
    struct MassAugmentedStub;

    impl DynamicsModel for MassAugmentedStub {
        fn as_any(&self) -> &dyn std::any::Any {
            self
        }

        fn as_any_mut(&mut self) -> &mut dyn std::any::Any {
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
                frame: StateFrame::InertialCartesian(InertialAxes::J2000),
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
    fn constructor_rejections_cover_m3_limits() {
        let props = mass_properties(diag(10.0, 20.0, 25.0));

        // Wheel states in the layout demand an actuator suite: with no suite
        // the wheel counts (1 vs 0) disagree, and both must be named.
        let err = unwrap_err(
            RigidBodyDynamics::attitude_only(
                &props,
                layout(false, false, 1, 0),
                Vec::new(),
                kepler_placeholder(),
                None,
                None,
            ),
            "wheel_count 1 without an actuator suite",
        );
        assert!(
            err.to_string().contains("wheel_count 1") && err.to_string().contains("wheel count 0"),
            "error must name both wheel counts: {err}"
        );

        // Layout/suite wheel-count mismatch names both counts.
        let err = unwrap_err(
            RigidBodyDynamics::attitude_only(
                &props,
                layout(false, false, 2, 0),
                Vec::new(),
                kepler_placeholder(),
                Some(wheel_suite(&[([0.0, 0.0, 1.0], 0.05)], 0.1, 50.0, &props)),
                None,
            ),
            "2-wheel layout with a 1-wheel suite",
        );
        assert!(
            err.to_string().contains("wheel_count 2") && err.to_string().contains("wheel count 1"),
            "error must name both wheel counts: {err}"
        );

        // Gimbal states in the layout demand an actuator suite: with no
        // suite the gimbal/CMG counts (1 vs 0) disagree, and both must be
        // named (mirrors the wheel-count rule).
        let err = unwrap_err(
            RigidBodyDynamics::attitude_only(
                &props,
                layout(false, false, 0, 1),
                Vec::new(),
                kepler_placeholder(),
                None,
                None,
            ),
            "gimbal_count 1 without an actuator suite",
        );
        assert!(
            err.to_string().contains("gimbal_count 1") && err.to_string().contains("CMG count 0"),
            "error must name both gimbal/CMG counts: {err}"
        );

        // Commands without an actuator suite.
        let err = unwrap_err(
            RigidBodyDynamics::attitude_only(
                &props,
                layout(false, false, 0, 0),
                Vec::new(),
                kepler_placeholder(),
                None,
                Some(held(wheel_commands(Vec::new()))),
            ),
            "commands without an actuator suite",
        );
        assert!(
            err.to_string().contains("require an actuator suite"),
            "unexpected error: {err}"
        );

        // A wheel rotor large enough to break J_eff positive definiteness:
        // J_zz = 25 minus I_ws 30 goes negative.
        let err = unwrap_err(
            RigidBodyDynamics::attitude_only(
                &props,
                layout(false, false, 1, 0),
                Vec::new(),
                kepler_placeholder(),
                Some(wheel_suite(&[([0.0, 0.0, 1.0], 30.0)], 0.1, 50.0, &props)),
                None,
            ),
            "wheel rotor inertia exceeding the spacecraft inertia",
        );
        assert!(
            err.to_string()
                .contains("wheel rotor axial inertia exceeds the spacecraft inertia"),
            "unexpected error: {err}"
        );

        // Mass-carrying base under a massless layout.
        let err = unwrap_err(
            RigidBodyDynamics::coupled(
                Box::new(MassAugmentedStub),
                &props,
                layout(true, false, 0, 0),
                Vec::new(),
                None,
                None,
            ),
            "TranslationalMass7 base with a has_mass=false layout",
        );
        assert!(
            err.to_string().contains("Translational6"),
            "unexpected error: {err}"
        );

        // CR3BP bases are rotating/nondimensional.
        let cr3bp = ModelFactory::build(&ModelSpec::Cr3bp {
            mu: ratio(0.0121505856),
            scaling: Some(Cr3bpScaling {
                l_star: 384400.0,
                t_star: 375190.0,
            }),
        })
        .expect("cr3bp model should build");
        let err = unwrap_err(
            RigidBodyDynamics::coupled(
                cr3bp,
                &props,
                layout(true, false, 0, 0),
                Vec::new(),
                None,
                None,
            ),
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
                None,
                None,
            ),
            "attitude_only with a coupled layout",
        );
        assert!(
            err.to_string().contains("non-coupled"),
            "unexpected error: {err}"
        );
    }

    // -----------------------------------------------------------------------
    // 10. M6 CMG truth dynamics
    // -----------------------------------------------------------------------

    /// Four-CMG pyramid: gimbal axes tilted 54.73 deg off +z at azimuths
    /// 0/90/180/270 deg, tangential zero-angle wheel axes (unit and
    /// orthogonal by construction), rotor momenta 5 N*m*s each.
    fn pyramid_cmg_specs(
        max_gimbal_rate_rad_s: f64,
        gimbal_limits_rad: Option<(f64, f64)>,
    ) -> Vec<CmgSpec> {
        let beta = 54.73_f64.to_radians();
        (0..4)
            .map(|j| {
                let psi = std::f64::consts::FRAC_PI_2 * j as f64;
                CmgSpec::new(
                    format!("cmg-{j}"),
                    [beta.sin() * psi.cos(), beta.sin() * psi.sin(), beta.cos()],
                    [-psi.sin(), psi.cos(), 0.0],
                    5.0,
                    max_gimbal_rate_rad_s,
                    gimbal_limits_rad,
                )
                .expect("cmg spec should build")
            })
            .collect()
    }

    fn cmg_suite(specs: &[CmgSpec], props: &MassProperties) -> ActuatorSuite {
        let spec = ActuatorSuiteSpec {
            reaction_wheels: Vec::new(),
            magnetorquers: Vec::new(),
            magnetic_field: None,
            rcs: None,
            cmgs: specs.to_vec(),
        };
        ActuatorSuite::build(&spec, props, None).expect("CMG suite should build")
    }

    fn cmg_commands(rates: Vec<f64>) -> ActuatorCommands {
        ActuatorCommands {
            wheel_torques_nm: Vec::new(),
            mtq_dipoles_a_m2: Vec::new(),
            rcs_throttles: Vec::new(),
            cmg_gimbal_rates_rad_s: rates,
        }
    }

    /// Hand-computed CMG cluster momentum sum_j h_rj s_j(delta_j), built
    /// from the spec getters and cross3 only (independent oracle).
    fn hand_h_cmg(specs: &[CmgSpec], deltas: &[f64]) -> [f64; 3] {
        let mut h = [0.0; 3];
        for (spec, &delta) in specs.iter().zip(deltas) {
            let w = spec.wheel_axis_b_at_zero();
            let gxw = cross3(spec.gimbal_axis_b(), w);
            let s = add3(scale3(w, delta.cos()), scale3(gxw, delta.sin()));
            h = add3(h, scale3(s, spec.rotor_momentum_nms()));
        }
        h
    }

    /// MILESTONE KEY TEST (M6, b): total inertial angular momentum
    /// H_I = C_BI(q) (J_eff omega + h_cmg(delta)) is conserved to relative
    /// 1e-10 through 200 s of nonzero ZOH gimbal-rate commands on the
    /// torque-free 4-CMG pyramid (gimbal torques are INTERNAL), while omega
    /// visibly changes (the test cannot pass vacuously).
    #[test]
    fn h_inertial_conserved_through_cmg_gimbal_motion() {
        let inertia = diag(10.0, 12.0, 14.0);
        let props = mass_properties(inertia);
        let specs = pyramid_cmg_specs(1.5, None);
        let cmg_layout = layout(false, false, 0, 4);
        let rates = vec![0.02, -0.015, 0.01, -0.005];
        let model = RigidBodyDynamics::attitude_only(
            &props,
            cmg_layout,
            Vec::new(),
            kepler_placeholder(),
            Some(cmg_suite(&specs, &props)),
            Some(held(cmg_commands(rates.clone()))),
        )
        .expect("CMG attitude-only model should build");
        let dim = cmg_layout.dim();
        assert_eq!(dim, 11);

        let omega0 = [0.05, -0.04, 0.03];
        let samples = 100; // 0..=200 s, step 2 s
        let t_eval = time_grid(samples, 2.0);
        let y0 = [
            1.0, 0.0, 0.0, 0.0, // q
            omega0[0], omega0[1], omega0[2], // omega
            0.0, 0.0, 0.0, 0.0, // gimbal angles
        ];
        // Plan-mandated tolerances for the key test: rtol 1e-12, atol 1e-14.
        let result = propagate_with_tols(&model, &y0, &t_eval, 1e-12, 1e-14);

        let row = |i: usize| &result.states_flat[i * dim..(i + 1) * dim];
        let h_total = |r: &[f64]| -> [f64; 3] {
            let q = quat_normalize([r[0], r[1], r[2], r[3]]).expect("q should normalize");
            let omega = [r[4], r[5], r[6]];
            quat_rotate(
                q,
                add3(mul_mat3_vec3(inertia, omega), hand_h_cmg(&specs, &r[7..11])),
            )
        };

        let h0 = h_total(row(0));
        let h0_norm = norm3(h0);
        for i in 0..=samples {
            let drift = norm3(sub3(h_total(row(i)), h0)) / h0_norm;
            assert!(
                drift <= 1e-10,
                "sample {i} (t = {}): |H_I(t) - H_I(0)| / |H_I(0)| = {drift:e} > 1e-10",
                result.times[i]
            );
        }

        // Unclamped, stop-free constant gimbal rates integrate to
        // delta = rate * T exactly (ZOH bookkeeping).
        let final_row = row(samples);
        for (j, &rate) in rates.iter().enumerate() {
            let expected = rate * 200.0;
            assert!(
                (final_row[7 + j] - expected).abs() <= 1e-10,
                "gimbal {j}: delta(T) = {} differs from rate*T = {expected}",
                final_row[7 + j]
            );
        }

        // Non-vacuous: omega must visibly change under gimbal motion.
        let omega_final = [final_row[4], final_row[5], final_row[6]];
        assert!(
            norm3(sub3(omega_final, omega0)) > 1e-4,
            "omega change {:e} rad/s <= 1e-4: the CMG motion did nothing",
            norm3(sub3(omega_final, omega0))
        );
    }

    /// (c) Gimbal rate clamp and stop semantics at the RHS level: a 2x-limit
    /// command realizes exactly the limit in the dy gimbal entry
    /// (bit-compare); at the max stop a positive commanded rate is zeroed
    /// while a negative one passes, symmetric at the min stop.
    #[test]
    fn gimbal_rate_clamp_and_stops_realize_in_dy() {
        let props = mass_properties(diag(10.0, 10.0, 8.0));
        let max_rate = 1.5;
        let specs = vec![
            CmgSpec::new(
                "cmg-z",
                [0.0, 0.0, 1.0],
                [1.0, 0.0, 0.0],
                5.0,
                max_rate,
                Some((-0.5, 0.5)),
            )
            .expect("cmg spec should build"),
        ];
        let cmg_layout = layout(false, false, 0, 1);
        let rhs_gimbal_dot = |commanded: f64, delta: f64| -> f64 {
            let model = RigidBodyDynamics::attitude_only(
                &props,
                cmg_layout,
                Vec::new(),
                kepler_placeholder(),
                Some(cmg_suite(&specs, &props)),
                Some(held(cmg_commands(vec![commanded]))),
            )
            .expect("CMG attitude-only model should build");
            let y = [1.0, 0.0, 0.0, 0.0, 0.01, -0.02, 0.03, delta];
            let mut dy = [f64::NAN; 8];
            model.rhs(0.0, &y, &mut dy).expect("rhs should succeed");
            dy[7]
        };

        // 2x the limit realizes exactly the limit (bit-compare).
        assert_eq!(
            rhs_gimbal_dot(2.0 * max_rate, 0.0).to_bits(),
            max_rate.to_bits()
        );
        assert_eq!(
            rhs_gimbal_dot(-2.0 * max_rate, 0.0).to_bits(),
            (-max_rate).to_bits()
        );
        // In-range commands pass through bitwise.
        assert_eq!(rhs_gimbal_dot(0.7, 0.0).to_bits(), 0.7_f64.to_bits());

        // Stop semantics: at the max stop a positive rate is zeroed, a
        // negative one passes; symmetric at the min stop.
        assert_eq!(rhs_gimbal_dot(0.7, 0.5), 0.0);
        assert_eq!(rhs_gimbal_dot(-0.7, 0.5), -0.7);
        assert_eq!(rhs_gimbal_dot(-0.7, -0.5), 0.0);
        assert_eq!(rhs_gimbal_dot(0.7, -0.5), 0.7);
    }

    // -----------------------------------------------------------------------
    // 11. M6 RCS 6DOF coupling
    // -----------------------------------------------------------------------

    /// Minimal TranslationalMass7 two-body base for the coupled RCS tests:
    /// two-body acceleration on the leading 6 states, zero intrinsic mass
    /// derivative (RCS mass flow is added by the rigid-body decorator).
    struct TwoBodyMassBase {
        mu_km3_s2: f64,
    }

    impl DynamicsModel for TwoBodyMassBase {
        fn as_any(&self) -> &dyn std::any::Any {
            self
        }

        fn as_any_mut(&mut self) -> &mut dyn std::any::Any {
            self
        }

        fn name(&self) -> &'static str {
            "two_body_mass_base"
        }

        fn dim(&self) -> usize {
            7
        }

        fn rhs(&self, _t: f64, y: &[f64], dy: &mut [f64]) -> LeibnizResult<()> {
            let r = [y[0], y[1], y[2]];
            let r_norm = norm3(r);
            let factor = -self.mu_km3_s2 / (r_norm * r_norm * r_norm);
            dy[0] = y[3];
            dy[1] = y[4];
            dy[2] = y[5];
            dy[3] = factor * r[0];
            dy[4] = factor * r[1];
            dy[5] = factor * r[2];
            dy[6] = 0.0;
            Ok(())
        }

        fn context(&self) -> DynamicsContext {
            DynamicsContext {
                frame: StateFrame::InertialCartesian(InertialAxes::J2000),
                units: UnitSystem::DimensionalKm,
                state_layout: StateLayout::TranslationalMass7,
                perturbation_transform: PerturbationTransform::Identity,
            }
        }
    }

    impl AccelDiagnosticsProvider for TwoBodyMassBase {}

    const MU_EARTH: f64 = 398600.4418;

    /// Two-thruster pure couple (the fixture from `actuators/mod.rs`):
    /// positions +/-[1, 0, 0] m, directions +/-[0, 1, 0], 10 N each, so the
    /// force cancels exactly and the torque is a pure couple about +z.
    fn pure_couple_rcs() -> PropulsionSystem {
        PropulsionSystem::new(
            vec![FuelTank::new("tank", 50.0).expect("tank should build")],
            vec![
                ThrusterSpec::new("rcs+x", [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], 10.0, 220.0)
                    .expect("thruster should build"),
                ThrusterSpec::new("rcs-x", [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0], 10.0, 220.0)
                    .expect("thruster should build"),
            ],
            vec![0, 0],
        )
        .expect("propulsion system should build")
    }

    fn rcs_suite(propulsion: PropulsionSystem, props: &MassProperties) -> ActuatorSuite {
        let spec = ActuatorSuiteSpec {
            reaction_wheels: Vec::new(),
            magnetorquers: Vec::new(),
            magnetic_field: None,
            rcs: Some(propulsion),
            cmgs: Vec::new(),
        };
        ActuatorSuite::build(&spec, props, None).expect("RCS suite should build")
    }

    fn rcs_commands(throttles: Vec<f64>) -> ActuatorCommands {
        ActuatorCommands {
            wheel_torques_nm: Vec::new(),
            mtq_dipoles_a_m2: Vec::new(),
            rcs_throttles: throttles,
            cmg_gimbal_rates_rad_s: Vec::new(),
        }
    }

    /// Coupled has-mass RCS model over the two-body mass base.
    fn coupled_rcs_model(
        propulsion: PropulsionSystem,
        props: &MassProperties,
        commands: Option<Arc<dyn ActuatorCommandSource>>,
    ) -> RigidBodyDynamics {
        RigidBodyDynamics::coupled(
            Box::new(TwoBodyMassBase {
                mu_km3_s2: MU_EARTH,
            }),
            props,
            layout(true, true, 0, 0),
            Vec::new(),
            Some(rcs_suite(propulsion, props)),
            commands,
        )
        .expect("coupled RCS model should build")
    }

    /// MILESTONE KEY TEST (M6, d): a two-thruster pure couple at full
    /// throttle applies torque but exactly zero net force — dy[3..6] must
    /// match the command-free model within 1e-15 per component, the mass
    /// derivative must equal minus the total mass flow bitwise, and
    /// omega_dot must differ (the couple torques the body).
    #[test]
    fn pure_couple_rcs_applies_torque_with_zero_net_force() {
        let props = mass_properties(diag(10.0, 10.0, 8.0));
        let propulsion = pure_couple_rcs();
        let throttles = vec![1.0, 1.0];
        let with_commands = coupled_rcs_model(
            propulsion.clone(),
            &props,
            Some(held(rcs_commands(throttles.clone()))),
        );
        let without_commands = coupled_rcs_model(propulsion.clone(), &props, None);

        let q = quat_from_axis_angle([0.3, -0.5, 0.8], 1.1).expect("quat should build");
        let m_kg = 500.0;
        let y = [
            7000.0,
            0.0,
            0.0,
            0.0,
            (MU_EARTH / 7000.0).sqrt(),
            0.0,
            m_kg,
            q[0],
            q[1],
            q[2],
            q[3],
            0.05,
            -0.03,
            0.08,
        ];
        let mut dy_with = [f64::NAN; 14];
        let mut dy_without = [f64::NAN; 14];
        with_commands
            .rhs(0.0, &y, &mut dy_with)
            .expect("rhs should succeed");
        without_commands
            .rhs(0.0, &y, &mut dy_without)
            .expect("rhs should succeed");

        // Zero net force: the velocity derivatives agree within 1e-15 per
        // component (the thruster force sum cancels exactly).
        for k in 3..6 {
            assert!(
                (dy_with[k] - dy_without[k]).abs() <= 1e-15,
                "dy[{k}]: {} vs {} differ by more than 1e-15",
                dy_with[k],
                dy_without[k]
            );
        }

        // Mass derivative: exactly minus the total mass flow (bitwise; the
        // base writes 0.0, so 0.0 + (-mdot) == -mdot).
        let mass_flow = propulsion
            .total_mass_flow(&throttles)
            .expect("mass flow should evaluate");
        assert!(mass_flow > 0.0, "the fixture must consume propellant");
        assert_eq!(
            dy_with[6].to_bits(),
            (-mass_flow).to_bits(),
            "dy[mass] must be exactly -total_mass_flow"
        );
        assert_eq!(dy_without[6], 0.0, "command-free mass derivative is zero");

        // The couple torques the body: omega_dot must differ.
        assert_ne!(
            &dy_with[11..14],
            &dy_without[11..14],
            "the pure couple must change omega_dot"
        );
    }

    /// (e) Single off-axis thruster on the coupled stack: the velocity
    /// derivative increment must equal quat_rotate(q, F_b) / m * 1e-3
    /// bitwise (same operation order as the RHS named conversion point),
    /// and H_I is NOT conserved (external torque) — its drift over 100 s
    /// exceeds 1e-6.
    #[test]
    fn off_axis_rcs_couples_force_and_breaks_h_conservation() {
        let props = mass_properties(diag(10.0, 10.0, 8.0));
        let single = PropulsionSystem::new(
            vec![FuelTank::new("tank", 50.0).expect("tank should build")],
            vec![
                ThrusterSpec::new("rcs-1", [0.5, 0.4, 0.0], [0.0, 0.0, 1.0], 10.0, 220.0)
                    .expect("thruster should build"),
            ],
            vec![0],
        )
        .expect("propulsion system should build");
        let throttles = vec![0.1];
        let with_commands = coupled_rcs_model(
            single.clone(),
            &props,
            Some(held(rcs_commands(throttles.clone()))),
        );
        let without_commands = coupled_rcs_model(single.clone(), &props, None);

        let q_raw = quat_from_axis_angle([1.0, -2.0, 0.5], 0.9).expect("quat should build");
        let m_kg = 500.0;
        let y = [
            7000.0,
            0.0,
            0.0,
            0.0,
            (MU_EARTH / 7000.0).sqrt(),
            0.0,
            m_kg,
            q_raw[0],
            q_raw[1],
            q_raw[2],
            q_raw[3],
            0.05,
            -0.03,
            0.08,
        ];
        let mut dy_with = [f64::NAN; 14];
        let mut dy_without = [f64::NAN; 14];
        with_commands
            .rhs(0.0, &y, &mut dy_with)
            .expect("rhs should succeed");
        without_commands
            .rhs(0.0, &y, &mut dy_without)
            .expect("rhs should succeed");

        // Hand computation with the SAME operation order as the RHS named
        // conversion point: base + (f_i[k] / m * 1e-3), with the force
        // rotated by the snapshot's normalized quaternion.
        let q_n = quat_normalize(q_raw).expect("quat should normalize");
        let force_b = single
            .total_force_b(&throttles)
            .expect("force should evaluate");
        let force_i = quat_rotate(q_n, force_b);
        for k in 0..3 {
            let expected = dy_without[3 + k] + force_i[k] / m_kg * 1.0e-3;
            assert_eq!(
                dy_with[3 + k].to_bits(),
                expected.to_bits(),
                "dy[{}] must bit-match base + quat_rotate(q, F_b)/m*1e-3",
                3 + k
            );
        }

        // H_I (attitude momentum) is NOT conserved: the off-axis thruster
        // exerts an external torque, so the drift over 100 s is large.
        let t_eval = [0.0, 100.0];
        let result = propagate_with_tols(&with_commands, &y, &t_eval, 1e-10, 1e-12);
        let h_at = |r: &[f64]| -> [f64; 3] {
            let q = quat_normalize([r[7], r[8], r[9], r[10]]).expect("q should normalize");
            quat_rotate(
                q,
                mul_mat3_vec3(props.inertia_b_kg_m2(), [r[11], r[12], r[13]]),
            )
        };
        let h0 = h_at(&result.states_flat[0..14]);
        let h1 = h_at(&result.states_flat[14..28]);
        assert!(
            norm3(sub3(h1, h0)) > 1e-6,
            "an external RCS torque must break H_I conservation \
             (drift {:e} <= 1e-6)",
            norm3(sub3(h1, h0))
        );
    }

    /// (f) M6 constructor rules: a coupled layout carrying an RCS without a
    /// mass state is rejected with an error naming has_mass; an
    /// attitude-only RCS suite still builds and leaves no translational
    /// state (torque-only, exactly as M3).
    #[test]
    fn coupled_rcs_requires_mass_state_and_attitude_only_stays_torque_only() {
        let props = mass_properties(diag(10.0, 10.0, 8.0));

        // Coupled + RCS + has_mass == false is rejected, naming has_mass.
        let base = ModelFactory::build(&ModelSpec::TwoBody { mu: grav(MU_EARTH) })
            .expect("two-body base should build");
        let err = unwrap_err(
            RigidBodyDynamics::coupled(
                base,
                &props,
                layout(true, false, 0, 0),
                Vec::new(),
                Some(rcs_suite(pure_couple_rcs(), &props)),
                None,
            ),
            "coupled RCS layout without a mass state",
        );
        assert!(
            err.to_string().contains("has_mass"),
            "the rejection must name has_mass: {err}"
        );

        // Attitude-only + RCS builds (torque-only) with no translational
        // state: dim is exactly the 7-dim attitude block.
        let model = RigidBodyDynamics::attitude_only(
            &props,
            layout(false, false, 0, 0),
            Vec::new(),
            kepler_placeholder(),
            Some(rcs_suite(pure_couple_rcs(), &props)),
            Some(held(rcs_commands(vec![1.0, 1.0]))),
        )
        .expect("attitude-only RCS model should build");
        assert_eq!(
            model.dim(),
            7,
            "attitude-only leaves no translational state"
        );

        // Its RHS applies the couple torque but has no translational or
        // mass slots to write: only q and omega derivatives are filled.
        let y = [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let mut dy = [f64::NAN; 7];
        model.rhs(0.0, &y, &mut dy).expect("rhs should succeed");
        assert!(
            dy[4..7].iter().any(|&v| v != 0.0),
            "the pure couple must torque the attitude-only body"
        );
    }
}
