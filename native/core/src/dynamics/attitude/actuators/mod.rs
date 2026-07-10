//! Actuator suites (ADCS milestones M3/M6): reaction wheels, CMGs,
//! magnetorquers, RCS.
//!
//! FROZEN decisions restated here (shared by all packages):
//! - [`super::commands::ActuatorCommands`] is THE single command struct
//!   (per-device `Vec`s) shared by dynamics and future FSW.
//! - `MassProperties` inertia is the TOTAL spacecraft inertia including wheel
//!   rotors; the EOM uses `J_eff = J - sum_i I_ws,i * s_i s_i^T` (Schaub and
//!   Junkins absolute axial wheel momenta: wheel state `h_i` in N*m*s,
//!   `hdot_i` equals the realized motor torque `u_i`, platform reaction
//!   `-s_i u_i`, internal momentum `sum_i s_i h_i`).
//! - M6 CMGs do NOT change `J_eff`: only the wheel rotor axial inertia is
//!   decremented; the CMG rotor transverse inertia is neglected (documented
//!   approximation — rotor momenta dominate the gimbal-frame inertia terms).
//!   CMG contributions (see `actuators/cmg.rs` for the frozen kinematics and
//!   sign contract): internal momentum `h_cmg = sum_j h_rj s_j(delta_j)` and
//!   platform torque `tau_cmg = -sum_j h_rj deltadot_j t_j(delta_j)`.
//! - M6 closes the M3 "reported only" RCS seam: [`ActuatorSuite::evaluate`]
//!   still reports `rcs_force_b_n` / `rcs_mass_flow_kg_s`, and the COUPLED
//!   rigid-body RHS couples them into the translational and mass states
//!   (attitude-only suites stay torque-only, exactly as M3); RCS torque is
//!   taken about the COM (subtract `com x force` — a named conversion point
//!   mirroring `torques/build.rs`).
//! - FROZEN order of operations inside [`ActuatorSuite::evaluate`]:
//!   (1) wheels, (2) CMGs, (3) magnetorquers, (4) RCS.
//!
//! Units are SI rotational: torques N*m, momenta N*m*s, dipoles A*m^2,
//! magnetic field tesla, inertia kg*m^2, gimbal angles rad, gimbal rates
//! rad/s; RCS force N, mass flow kg/s. Quaternions follow the frozen
//! scalar-first Hamilton [qw, qx, qy, qz] body-to-inertial convention homed
//! in `math/numerics/quaternion.rs`.

pub(crate) mod cmg;

use cmg::CmgRuntime;

use crate::{
    dynamics::{
        attitude::{commands::ActuatorCommands, torques::BodyAttitudeSnapshot},
        dynamics::providers::ProviderWorldQuery,
    },
    environment::magnetics::{MagneticFieldConfig, MagneticFieldModel, build_magnetic_field},
    math::numerics::{
        math::{add3, cross3, scale3, sub3},
        quaternion::quat_rotate_inv,
    },
    mission::{
        attitude::{CmgSpec, MagnetorquerSpec, MassProperties, ReactionWheelSpec},
        spacecraft::PropulsionSystem,
    },
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// The only central body the Earth-hardcoded magnetic-field models support
/// (mirrors the guard in `torques/build.rs`).
const MAGNETIC_FIELD_BODY: &str = "earth";

/// Validated actuator-suite composition input (`*Spec` naming per rules.md).
///
/// Declares the actuator hardware carried by a rigid-body spec: reaction
/// wheels, magnetorquers (with the magnetic-field model they actuate
/// against), and an optional RCS propulsion system.
#[derive(Debug, Clone)]
pub struct ActuatorSuiteSpec {
    /// Reaction-wheel hardware specs (single home: `mission/attitude.rs`).
    pub reaction_wheels: Vec<ReactionWheelSpec>,
    /// Magnetorquer hardware specs (single home: `mission/attitude.rs`).
    pub magnetorquers: Vec<MagnetorquerSpec>,
    /// Magnetic-field model the magnetorquers actuate against (single home:
    /// `environment/magnetics/`); required when `magnetorquers` is non-empty.
    pub magnetic_field: Option<MagneticFieldConfig>,
    /// Control-moment-gyro hardware specs (single home:
    /// `mission/attitude.rs`); M6 single-gimbal CMG runtime in
    /// `actuators/cmg.rs`.
    pub cmgs: Vec<CmgSpec>,
    /// RCS propulsion system (reuses `mission/spacecraft.rs` thruster specs).
    pub rcs: Option<PropulsionSystem>,
}

impl ActuatorSuiteSpec {
    /// Structural validation of the suite shape:
    /// - every wheel and magnetorquer spec re-validates,
    /// - `magnetic_field` is OPTIONAL alongside magnetorquers: the truth field
    ///   magnetorquers actuate against is now a lane property (see
    ///   `simulation/trajectory.rs`), so an FSW-side actuator suite — which
    ///   only allocates dipole commands and never evaluates torque — may carry
    ///   magnetorquers with no field. The MTQ/truth-field pairing is enforced
    ///   at every torque-evaluation seam instead: the lane dynamics spec build
    ///   (`simulation/trajectory.rs`) and the direct propagation request
    ///   boundary (`PropagationRequest::validate_rigid_body`). A field WITHOUT
    ///   magnetorquers is still dead configuration and rejected,
    /// - a present magnetic-field config validates,
    /// - a present RCS propulsion system re-validates.
    pub fn validate(&self) -> LeibnizResult<()> {
        for wheel in &self.reaction_wheels {
            wheel.validate()?;
        }
        for magnetorquer in &self.magnetorquers {
            magnetorquer.validate()?;
        }
        for cmg in &self.cmgs {
            cmg.validate()?;
        }
        if self.magnetic_field.is_some() && self.magnetorquers.is_empty() {
            return Err(LeibnizError::validation(
                "actuator suite declares a magnetic_field but no magnetorquers; \
                 drop the field config or add magnetorquer specs",
            ));
        }
        if let Some(field) = &self.magnetic_field {
            field.validate()?;
        }
        if let Some(rcs) = &self.rcs {
            rcs.validate()?;
        }
        Ok(())
    }

    /// Number of reaction wheels declared by the spec.
    pub fn wheel_count(&self) -> usize {
        self.reaction_wheels.len()
    }

    /// Number of magnetorquers declared by the spec.
    pub fn mtq_count(&self) -> usize {
        self.magnetorquers.len()
    }

    /// Number of control moment gyros declared by the spec.
    pub fn cmg_count(&self) -> usize {
        self.cmgs.len()
    }

    /// Number of RCS thrusters declared by the spec (0 without an RCS).
    pub fn rcs_thruster_count(&self) -> usize {
        self.rcs
            .as_ref()
            .map_or(0, |propulsion| propulsion.thrusters().len())
    }
}

/// Precomputed per-wheel runtime data (from [`ReactionWheelSpec`]).
#[derive(Debug, Clone)]
struct WheelRuntime {
    /// Unit spin axis in body axes (validated unit by the spec).
    spin_axis_b: [f64; 3],
    /// Motor torque limit, N*m.
    max_torque_nm: f64,
    /// Momentum storage limit, N*m*s.
    max_momentum_nms: f64,
}

/// Precomputed per-magnetorquer runtime data (from [`MagnetorquerSpec`]).
#[derive(Debug, Clone)]
struct MtqRuntime {
    /// Unit dipole axis in body axes (validated unit by the spec).
    axis_b: [f64; 3],
    /// Dipole limit, A*m^2.
    max_dipole_a_m2: f64,
}

/// Runtime actuator suite built from an [`ActuatorSuiteSpec`].
///
/// Owned by [`super::rigid_body::RigidBodyDynamics`]; evaluates commanded
/// actuation into body torque, internal momentum, wheel momentum derivatives,
/// and reported (uncoupled in M3) RCS force / mass flow.
pub(crate) struct ActuatorSuite {
    wheels: Vec<WheelRuntime>,
    cmgs: Vec<CmgRuntime>,
    mtqs: Vec<MtqRuntime>,
    /// Built magnetic-field model; `Some` exactly when `mtqs` is non-empty.
    field: Option<Box<dyn MagneticFieldModel>>,
    rcs: Option<PropulsionSystem>,
    /// Precomputed `sum_i I_ws,i * s_i s_i^T` (kg*m^2).
    delta_inertia_b_kg_m2: [[f64; 3]; 3],
    /// COM offset from the body-frame origin (m, body axes); the RCS torque
    /// reference-point conversion below subtracts `com x force`.
    com_offset_b_m: [f64; 3],
}

impl std::fmt::Debug for ActuatorSuite {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("ActuatorSuite")
            .field("wheels", &self.wheels)
            .field("cmgs", &self.cmgs)
            .field("mtqs", &self.mtqs)
            .field("field", &self.field.as_ref().map(|model| model.model_id()))
            .field("rcs_thruster_count", &self.rcs_thruster_count())
            .field("delta_inertia_b_kg_m2", &self.delta_inertia_b_kg_m2)
            .field("com_offset_b_m", &self.com_offset_b_m)
            .finish()
    }
}

impl ActuatorSuite {
    /// Build the runtime suite from a spec, the TOTAL spacecraft mass
    /// properties (wheel rotors included), and the resolved provider-world
    /// facet used to check Earth-only magnetic-field models. Unified
    /// propagation supplies that facet for magnetic-field actuation; direct
    /// provider-free construction remains available only as a local fallback.
    pub(crate) fn build(
        spec: &ActuatorSuiteSpec,
        mass_properties: &MassProperties,
        environment: Option<&dyn ProviderWorldQuery>,
    ) -> LeibnizResult<Self> {
        spec.validate()?;
        let field = match &spec.magnetic_field {
            Some(config) => Some(build_magnetic_field(config)?),
            None => None,
        };
        // Earth-only central-body guard (mirrors build_torque_models): the
        // in-tree field models interpret positions as Earth-centered J2000,
        // so reject any propagation base whose central body is known to
        // differ instead of silently applying fictitious dipole torques.
        // An absent environment carries no central body and stays permissive.
        if let Some(field_model) = &field
            && let Some(central) = environment.and_then(|env| env.central_body_id())
            && central.as_str() != MAGNETIC_FIELD_BODY
        {
            return Err(LeibnizError::validation(format!(
                "magnetorquer actuation supports only an Earth central body \
                 (the '{}' field model interprets positions as Earth-centered \
                 J2000); propagation central body is '{}'",
                field_model.model_id(),
                central.as_str(),
            )));
        }
        let wheels = spec
            .reaction_wheels
            .iter()
            .map(|wheel| WheelRuntime {
                spin_axis_b: wheel.spin_axis_b(),
                max_torque_nm: wheel.max_torque_nm(),
                max_momentum_nms: wheel.max_momentum_nms(),
            })
            .collect();
        let mtqs = spec
            .magnetorquers
            .iter()
            .map(|mtq| MtqRuntime {
                axis_b: mtq.axis_b(),
                max_dipole_a_m2: mtq.max_dipole_a_m2(),
            })
            .collect();
        let mut delta_inertia_b_kg_m2 = [[0.0; 3]; 3];
        for wheel in &spec.reaction_wheels {
            let s = wheel.spin_axis_b();
            let rotor_inertia = wheel.rotor_inertia_kg_m2();
            for (row, delta_row) in delta_inertia_b_kg_m2.iter_mut().enumerate() {
                for (col, entry) in delta_row.iter_mut().enumerate() {
                    *entry += rotor_inertia * s[row] * s[col];
                }
            }
        }
        let cmgs = spec.cmgs.iter().map(CmgRuntime::from_spec).collect();
        Ok(Self {
            wheels,
            cmgs,
            mtqs,
            field,
            rcs: spec.rcs.clone(),
            delta_inertia_b_kg_m2,
            com_offset_b_m: mass_properties.com_offset_b_m(),
        })
    }

    /// Number of reaction wheels in the built suite.
    pub(crate) fn wheel_count(&self) -> usize {
        self.wheels.len()
    }

    /// Number of RCS thrusters in the built suite (0 without an RCS).
    fn rcs_thruster_count(&self) -> usize {
        self.rcs
            .as_ref()
            .map_or(0, |propulsion| propulsion.thrusters().len())
    }

    /// Whether the built suite carries an RCS propulsion system (M6: a
    /// coupled layout with an RCS requires a live mass state).
    pub(crate) fn has_rcs(&self) -> bool {
        self.rcs.is_some()
    }

    /// Number of CMGs in the built suite.
    pub(crate) fn cmg_count(&self) -> usize {
        self.cmgs.len()
    }

    /// Whether evaluation needs an inertial position (magnetorquers sample
    /// the magnetic field at r_I; wheels and RCS are position-free).
    pub(crate) fn requires_position(&self) -> bool {
        !self.mtqs.is_empty()
    }

    /// Inertia decrement `sum_i I_ws,i * s_i s_i^T` (kg*m^2) subtracted from
    /// the TOTAL inertia to form `J_eff` (Schaub and Junkins convention).
    pub(crate) fn delta_inertia_b_kg_m2(&self) -> [[f64; 3]; 3] {
        self.delta_inertia_b_kg_m2
    }

    /// Validate a command set against the suite's device counts. Structural
    /// mismatches (wrong per-device lengths) are validation errors naming
    /// the field and the expected length; device classes that are absent
    /// require empty command vectors.
    pub(crate) fn validate_commands(&self, commands: &ActuatorCommands) -> LeibnizResult<()> {
        if commands.wheel_torques_nm.len() != self.wheels.len() {
            return Err(LeibnizError::validation(format!(
                "actuator commands: wheel_torques_nm length {} does not match \
                 the suite wheel count {}",
                commands.wheel_torques_nm.len(),
                self.wheels.len(),
            )));
        }
        if commands.mtq_dipoles_a_m2.len() != self.mtqs.len() {
            return Err(LeibnizError::validation(format!(
                "actuator commands: mtq_dipoles_a_m2 length {} does not match \
                 the suite magnetorquer count {}",
                commands.mtq_dipoles_a_m2.len(),
                self.mtqs.len(),
            )));
        }
        if commands.cmg_gimbal_rates_rad_s.len() != self.cmg_count() {
            return Err(LeibnizError::validation(format!(
                "actuator commands: cmg_gimbal_rates_rad_s length {} does not \
                 match the suite CMG count {}",
                commands.cmg_gimbal_rates_rad_s.len(),
                self.cmg_count(),
            )));
        }
        if commands.rcs_throttles.len() != self.rcs_thruster_count() {
            return Err(LeibnizError::validation(format!(
                "actuator commands: rcs_throttles length {} does not match \
                 the suite RCS thruster count {}",
                commands.rcs_throttles.len(),
                self.rcs_thruster_count(),
            )));
        }
        Ok(())
    }

    /// Evaluate the commanded actuation at time `t`.
    ///
    /// `commands` follows the frozen right-continuous ZOH convention (`None`
    /// means zero actuation); `wheel_momenta_nms` are the current absolute
    /// axial wheel momenta (N*m*s); `gimbal_angles_rad` are the current CMG
    /// gimbal angles (rad); `wheel_hdot_out` receives `hdot_i = u_i` (the
    /// realized, clamp/saturation-aware motor torques, N*m) and
    /// `gimbal_rate_out` receives the realized (clamp/stop-aware) gimbal
    /// rates `deltadot_j` (rad/s) — in the RHS they are the wheel and gimbal
    /// blocks of `dy`. Allocation-free hot path.
    ///
    /// FROZEN order of operations: (1) wheels (reaction torque + internal
    /// momentum; momenta contribute even with `commands == None`), (2) CMGs
    /// (gimbal-motion torque `-sum_j h_rj deltadot_j t_j` + internal
    /// momentum `sum_j h_rj s_j`, which contributes even with `commands ==
    /// None`), (3) magnetorquers (field sampled at `snapshot.position_i_km`,
    /// with invalid field geometry propagated as an error), (4) RCS (torque about the COM;
    /// force and mass flow reported — the coupled rigid-body RHS integrates
    /// them into the translational and mass states, attitude-only stays
    /// torque-only).
    pub(crate) fn evaluate(
        &self,
        t: f64,
        snapshot: &BodyAttitudeSnapshot,
        commands: Option<&ActuatorCommands>,
        wheel_momenta_nms: &[f64],
        gimbal_angles_rad: &[f64],
        wheel_hdot_out: &mut [f64],
        gimbal_rate_out: &mut [f64],
    ) -> LeibnizResult<ActuatorEvaluation> {
        if let Some(commands) = commands {
            self.validate_commands(commands)?;
        }
        if wheel_momenta_nms.len() != self.wheels.len() || wheel_hdot_out.len() != self.wheels.len()
        {
            return Err(LeibnizError::validation(format!(
                "actuator evaluation wheel buffers must have length {} \
                 (got momenta {}, hdot {})",
                self.wheels.len(),
                wheel_momenta_nms.len(),
                wheel_hdot_out.len(),
            )));
        }
        if gimbal_angles_rad.len() != self.cmgs.len() || gimbal_rate_out.len() != self.cmgs.len() {
            return Err(LeibnizError::validation(format!(
                "actuator evaluation gimbal buffers must have length {} \
                 (got angles {}, rates {})",
                self.cmgs.len(),
                gimbal_angles_rad.len(),
                gimbal_rate_out.len(),
            )));
        }
        let mut evaluation = ActuatorEvaluation::default();

        // (1) Reaction wheels: clamp the commanded motor torque, apply the
        // momentum-saturation rule, and accumulate the platform reaction
        // -s_i u_i plus the internal momentum s_i h_i (which contributes
        // even when no commands are active).
        for (i, wheel) in self.wheels.iter().enumerate() {
            let h_i = wheel_momenta_nms[i];
            let u_cmd = commands.map_or(0.0, |c| c.wheel_torques_nm[i]);
            let mut u = u_cmd.clamp(-wheel.max_torque_nm, wheel.max_torque_nm);
            // Momentum saturation: torque INTO the saturated direction is
            // zeroed, desaturation is always allowed. `>=`/`<=` (not `==`)
            // also handles slight overshoot beyond the limit accumulated by
            // within-segment integration.
            if (h_i >= wheel.max_momentum_nms && u > 0.0)
                || (h_i <= -wheel.max_momentum_nms && u < 0.0)
            {
                u = 0.0;
            }
            wheel_hdot_out[i] = u;
            evaluation.torque_b_nm = sub3(evaluation.torque_b_nm, scale3(wheel.spin_axis_b, u));
            evaluation.internal_momentum_b_nms = add3(
                evaluation.internal_momentum_b_nms,
                scale3(wheel.spin_axis_b, h_i),
            );
        }

        // (2) CMGs (frozen kinematics and sign contract in `cmg.rs`): the
        // realized gimbal rate is the commanded rate (zero without
        // commands) clamped to the rate limit with rates INTO a stop
        // zeroed; the internal momentum h_rj * s_j(delta_j) contributes
        // even when no commands are active, exactly like wheel momenta.
        for (j, cmg) in self.cmgs.iter().enumerate() {
            let delta = gimbal_angles_rad[j];
            let commanded = commands.map_or(0.0, |c| c.cmg_gimbal_rates_rad_s[j]);
            let rate = cmg.realized_gimbal_rate(commanded, delta);
            gimbal_rate_out[j] = rate;
            let h_rj = cmg.rotor_momentum_nms();
            // tau_cmg contribution: -h_rj * deltadot_j * t_j(delta_j)
            // (INTERNAL torque — total inertial angular momentum is
            // conserved through gimbal motion; frozen sign contract
            // cross-referenced by the SR steering allocator).
            evaluation.torque_b_nm = sub3(
                evaluation.torque_b_nm,
                scale3(cmg.transverse_direction_b(delta), h_rj * rate),
            );
            evaluation.internal_momentum_b_nms = add3(
                evaluation.internal_momentum_b_nms,
                scale3(cmg.spin_direction_b(delta), h_rj),
            );
        }

        // (3) Magnetorquers: total clamped dipole crossed with the body-frame
        // field. Only active with commands (a zero dipole exerts no torque).
        if !self.mtqs.is_empty()
            && let Some(commands) = commands
            && let Some(field) = &self.field
        {
            let mut m_b_a_m2 = [0.0; 3];
            for (j, mtq) in self.mtqs.iter().enumerate() {
                let dipole =
                    commands.mtq_dipoles_a_m2[j].clamp(-mtq.max_dipole_a_m2, mtq.max_dipole_a_m2);
                m_b_a_m2 = add3(m_b_a_m2, scale3(mtq.axis_b, dipole));
            }
            let b_i_t = field.b_field_i_t(t, snapshot.position_i_km)?;
            // Body-to-inertial quaternion, so the inverse rotation maps
            // the inertial field into body axes.
            let b_b_t = quat_rotate_inv(snapshot.q_bi, b_i_t);
            // UNITS NOTE — named no-conversion point (mirrors
            // torques/magnetic.rs): A*m^2 (dipole) cross tesla (field)
            // is exactly N*m; there is deliberately NO unit conversion.
            evaluation.torque_b_nm = add3(evaluation.torque_b_nm, cross3(m_b_a_m2, b_b_t));
        }

        // (4) RCS: thruster positions are meters in body axes about the
        // body-frame origin, so PropulsionSystem torques are N*m about that
        // origin. NAMED CONVERSION POINT (mirrors the CP-minus-COM lever arm
        // in torques/build.rs): the Euler equations are written about the
        // COM, so the applied torque is tau_origin - com x force.
        // rcs_force_b_n / rcs_mass_flow_kg_s are reported here; the COUPLED
        // rigid-body RHS integrates them into the translational and mass
        // states (M6), while attitude-only suites stay torque-only (M3
        // semantics preserved).
        if let Some(rcs) = &self.rcs
            && let Some(commands) = commands
        {
            let throttles = commands.rcs_throttles.as_slice();
            let tau_origin_nm = rcs.total_torque_b(throttles)?;
            let force_b_n = rcs.total_force_b(throttles)?;
            let mass_flow_kg_s = rcs.total_mass_flow(throttles)?;
            evaluation.torque_b_nm = add3(
                evaluation.torque_b_nm,
                sub3(tau_origin_nm, cross3(self.com_offset_b_m, force_b_n)),
            );
            evaluation.rcs_force_b_n = force_b_n;
            evaluation.rcs_mass_flow_kg_s = mass_flow_kg_s;
        }

        Ok(evaluation)
    }
}

/// Result of one actuator-suite evaluation (all body frame, SI units).
///
/// `rcs_force_b_n` / `rcs_mass_flow_kg_s` are coupled into the translational
/// and mass states by the COUPLED rigid-body RHS (M6); attitude-only suites
/// consume only the torque (M3 semantics preserved).
#[derive(Debug, Clone, Copy, Default)]
pub(crate) struct ActuatorEvaluation {
    /// Net actuator torque on the platform about the COM, N*m body frame
    /// (wheel reaction `-sum_i s_i u_i` + CMG `-sum_j h_rj deltadot_j t_j`
    /// + MTQ `m x B` + RCS torque about COM).
    pub torque_b_nm: [f64; 3],
    /// Internal momentum `sum_i s_i h_i + sum_j h_rj s_j(delta_j)`, N*m*s
    /// body frame (wheels + CMG rotors).
    pub internal_momentum_b_nms: [f64; 3],
    /// Net RCS force, N body frame (coupled by the M6 coupled RHS).
    pub rcs_force_b_n: [f64; 3],
    /// Total RCS mass flow, kg/s (coupled by the M6 coupled RHS).
    pub rcs_mass_flow_kg_s: f64,
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        dynamics::dynamics::providers::{ResolvedDynamicsData, ResolvedEnvironment},
        environment::{
            bodies::{BodyRegistry, CelestialBody},
            magnetics::DipoleFieldModel,
        },
        math::numerics::{
            math::{dot3, norm3},
            quaternion::{Quat, quat_from_axis_angle},
        },
        mission::spacecraft::{FuelTank, ThrusterSpec},
    };

    const EPOCH: f64 = 2025.0;
    const GMST0_RAD: f64 = 0.3;

    fn diag(a: f64, b: f64, c: f64) -> [[f64; 3]; 3] {
        [[a, 0.0, 0.0], [0.0, b, 0.0], [0.0, 0.0, c]]
    }

    fn mass_properties(com_offset_b_m: [f64; 3]) -> MassProperties {
        MassProperties::new(diag(10.0, 10.0, 8.0), com_offset_b_m)
            .expect("SPD inertia should build")
    }

    fn wheel(name: &str, spin_axis_b: [f64; 3], rotor_inertia_kg_m2: f64) -> ReactionWheelSpec {
        ReactionWheelSpec::new(name, spin_axis_b, 0.2, 1.0, rotor_inertia_kg_m2)
            .expect("wheel spec should build")
    }

    fn mtq(name: &str, axis_b: [f64; 3], max_dipole_a_m2: f64) -> MagnetorquerSpec {
        MagnetorquerSpec::new(name, axis_b, max_dipole_a_m2).expect("mtq spec should build")
    }

    fn dipole_config() -> MagneticFieldConfig {
        MagneticFieldConfig::Dipole {
            epoch_decimal_year: EPOCH,
            gmst0_rad: GMST0_RAD,
        }
    }

    fn empty_suite_spec() -> ActuatorSuiteSpec {
        ActuatorSuiteSpec {
            reaction_wheels: Vec::new(),
            magnetorquers: Vec::new(),
            magnetic_field: None,
            rcs: None,
            cmgs: Vec::new(),
        }
    }

    /// Two-thruster pure couple: positions +/-[1,0,0] m, directions
    /// +/-[0,1,0], 10 N each, so force cancels and torque is [0,0,20] N*m.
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

    fn snapshot(position_i_km: [f64; 3], q_bi: Quat) -> BodyAttitudeSnapshot {
        BodyAttitudeSnapshot {
            position_i_km,
            velocity_i_km_s: [0.0; 3],
            q_bi,
            omega_b_rad_s: [0.0; 3],
        }
    }

    fn commands(
        wheel_torques_nm: Vec<f64>,
        mtq_dipoles_a_m2: Vec<f64>,
        rcs_throttles: Vec<f64>,
    ) -> ActuatorCommands {
        ActuatorCommands {
            wheel_torques_nm,
            mtq_dipoles_a_m2,
            rcs_throttles,
            cmg_gimbal_rates_rad_s: Vec::new(),
        }
    }

    fn celestial(name: &str) -> CelestialBody {
        BodyRegistry::default_solar_system()
            .get(name)
            .expect("body should exist in the default catalog")
            .clone()
    }

    fn environment_for(body: &str, mu: f64) -> ResolvedEnvironment {
        ResolvedEnvironment::new(
            ResolvedDynamicsData::TwoBody {
                mu: crate::runtime::units::GravitationalParameterKm3S2::new(mu)
                    .expect("test gravitational parameter should be valid"),
            },
            Some(celestial(body)),
            Vec::new(),
            None,
            None,
            None,
        )
    }

    #[test]
    fn suite_spec_validation_covers_device_and_field_consistency() {
        // K3: magnetorquers without a field model are ALLOWED — the truth field
        // magnetorquers actuate against is a lane property (see
        // simulation/trajectory.rs), so an FSW-side suite may omit it.
        let mut mtq_no_field = empty_suite_spec();
        mtq_no_field.magnetorquers = vec![mtq("mtq-x", [1.0, 0.0, 0.0], 20.0)];
        mtq_no_field
            .validate()
            .expect("MTQs without a truth field validate (the field is a lane property)");

        // A field model without magnetorquers is rejected (dead configuration).
        let mut field_no_mtq = empty_suite_spec();
        field_no_mtq.magnetic_field = Some(dipole_config());
        let err = field_no_mtq
            .validate()
            .expect_err("a field without MTQs must be rejected");
        assert!(
            err.to_string().contains("no magnetorquers"),
            "unexpected error: {err}",
        );

        // Wheel-only, MTQ-plus-field, and RCS-only suites all validate.
        let mut wheel_only = empty_suite_spec();
        wheel_only.reaction_wheels = vec![wheel("rw-z", [0.0, 0.0, 1.0], 0.05)];
        wheel_only
            .validate()
            .expect("wheel-only suite should validate");

        let mut mtq_and_field = empty_suite_spec();
        mtq_and_field.magnetorquers = vec![mtq("mtq-x", [1.0, 0.0, 0.0], 20.0)];
        mtq_and_field.magnetic_field = Some(dipole_config());
        mtq_and_field
            .validate()
            .expect("MTQ-plus-field suite should validate");

        let mut rcs_only = empty_suite_spec();
        rcs_only.rcs = Some(pure_couple_rcs());
        rcs_only.validate().expect("RCS-only suite should validate");

        // Earth-only central-body guard (mirrors
        // build_rejects_magnetic_torque_on_non_earth_central_body).
        let props = mass_properties([0.0; 3]);
        let moon_environment = environment_for("moon", 4902.800118);
        let err = match ActuatorSuite::build(
            &mtq_and_field,
            &props,
            Some(&moon_environment as &dyn ProviderWorldQuery),
        ) {
            Ok(_) => panic!("MTQ suite over a moon-centered base must be rejected"),
            Err(err) => err,
        };
        assert!(
            matches!(err, LeibnizError::Validation(_)),
            "expected a validation error, got {err:?}",
        );
        let message = err.to_string();
        assert!(
            message.contains("Earth") && message.contains("moon"),
            "error must name the Earth-only constraint and the offending \
             central body: {message}",
        );

        // Earth-centered and environment-free builds are accepted.
        let earth_environment = environment_for("earth", 398600.4418);
        assert!(
            ActuatorSuite::build(
                &mtq_and_field,
                &props,
                Some(&earth_environment as &dyn ProviderWorldQuery),
            )
            .is_ok(),
            "earth-centered base must accept the MTQ suite",
        );
        assert!(
            ActuatorSuite::build(&mtq_and_field, &props, None).is_ok(),
            "environment-free builds cannot check the central body and stay permissive",
        );
    }

    #[test]
    fn wheel_torque_clamping_and_momentum_saturation() {
        // 1 wheel on +z: max torque 0.2, max momentum 1.0 (wheel() helper).
        let axis = [0.0, 0.0, 1.0];
        let mut spec = empty_suite_spec();
        spec.reaction_wheels = vec![wheel("rw-z", axis, 0.05)];
        let suite = ActuatorSuite::build(&spec, &mass_properties([0.0; 3]), None)
            .expect("suite should build");
        let snap = snapshot([7000.0, 0.0, 0.0], [1.0, 0.0, 0.0, 0.0]);

        let evaluate = |u_cmd: f64, h: f64| -> (f64, ActuatorEvaluation) {
            let cmd = commands(vec![u_cmd], Vec::new(), Vec::new());
            let mut hdot = [f64::NAN];
            let eval = suite
                .evaluate(0.0, &snap, Some(&cmd), &[h], &[], &mut hdot, &mut [])
                .expect("evaluate should succeed");
            (hdot[0], eval)
        };

        // Over-command clamps to max torque exactly; the platform reaction
        // is exactly -axis * 0.2.
        let (hdot, eval) = evaluate(0.5, 0.0);
        assert_eq!(hdot, 0.2, "command 0.5 must realize the 0.2 N*m clamp");
        assert_eq!(
            eval.torque_b_nm,
            sub3([0.0; 3], scale3(axis, 0.2)),
            "platform reaction must be exactly -axis * 0.2",
        );

        // At h = +max_momentum a positive command is zeroed, desaturation
        // (negative command) stays allowed.
        let (hdot, _) = evaluate(0.15, 1.0);
        assert_eq!(hdot, 0.0, "saturated wheel must reject positive torque");
        let (hdot, _) = evaluate(-0.1, 1.0);
        assert_eq!(hdot, -0.1, "desaturation direction must stay allowed");

        // Symmetric at h = -max_momentum.
        let (hdot, _) = evaluate(-0.15, -1.0);
        assert_eq!(hdot, 0.0, "saturated wheel must reject negative torque");
        let (hdot, _) = evaluate(0.1, -1.0);
        assert_eq!(hdot, 0.1, "desaturation direction must stay allowed");

        // Internal momentum is exactly axis * h, even with commands = None.
        let h = 0.37;
        let mut hdot = [f64::NAN];
        let eval = suite
            .evaluate(0.0, &snap, None, &[h], &[], &mut hdot, &mut [])
            .expect("command-free evaluate should succeed");
        assert_eq!(hdot[0], 0.0, "no command means zero realized torque");
        assert_eq!(
            eval.internal_momentum_b_nms,
            add3([0.0; 3], scale3(axis, h)),
            "internal momentum must be exactly axis * h",
        );
    }

    #[test]
    fn mtq_torque_matches_hand_cross_product_and_clamps() {
        let axes = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        let max_dipole = 12.0;
        let mut spec = empty_suite_spec();
        spec.magnetorquers = vec![
            mtq("mtq-x", axes[0], max_dipole),
            mtq("mtq-y", axes[1], max_dipole),
            mtq("mtq-z", axes[2], max_dipole),
        ];
        spec.magnetic_field = Some(dipole_config());
        let suite = ActuatorSuite::build(&spec, &mass_properties([0.0; 3]), None)
            .expect("suite should build");

        let q = quat_from_axis_angle([0.3, -0.5, 0.8], 1.1).expect("quat should build");
        let r_i_km = [7000.0, 0.0, 0.0];
        let t = 123.0;
        let snap = snapshot(r_i_km, q);
        // One dipole command at 2x the limit exercises the clamp.
        let dipoles = vec![2.0 * max_dipole, 5.0, -7.5];
        let cmd = commands(Vec::new(), dipoles.clone(), Vec::new());
        let eval = suite
            .evaluate(t, &snap, Some(&cmd), &[], &[], &mut [], &mut [])
            .expect("evaluate should succeed");

        // Hand computation with the same accumulation order as the suite.
        let field = DipoleFieldModel::new(EPOCH, GMST0_RAD).expect("field should build");
        let mut m_b = [0.0; 3];
        for (dipole, axis) in dipoles.iter().zip(axes) {
            m_b = add3(m_b, scale3(axis, dipole.clamp(-max_dipole, max_dipole)));
        }
        let b_b_t = quat_rotate_inv(
            q,
            field
                .b_field_i_t(t, r_i_km)
                .expect("valid magnetic-field evaluation"),
        );
        let expected = cross3(m_b, b_b_t);
        assert_eq!(eval.torque_b_nm, expected, "hand cross product must match");

        // The 2x-limit command clamps to the limit exactly: commanding the
        // limit itself must produce a bit-identical torque.
        let clamped = commands(Vec::new(), vec![max_dipole, 5.0, -7.5], Vec::new());
        let eval_clamped = suite
            .evaluate(t, &snap, Some(&clamped), &[], &[], &mut [], &mut [])
            .expect("evaluate should succeed");
        assert_eq!(
            eval.torque_b_nm, eval_clamped.torque_b_nm,
            "a 2x-limit dipole command must clamp to the limit exactly",
        );

        // tau perpendicular to B_B within floating-point cancellation.
        let tau = eval.torque_b_nm;
        assert!(norm3(tau) > 0.0, "test geometry must produce torque");
        let bound = 1.0e-15 * norm3(tau) * norm3(b_b_t);
        assert!(
            dot3(tau, b_b_t).abs() <= bound,
            "|tau . B_B| = {:e} > {bound:e}",
            dot3(tau, b_b_t).abs(),
        );

        let invalid = snapshot([f64::NAN, 0.0, 0.0], q);
        assert!(
            suite
                .evaluate(t, &invalid, Some(&cmd), &[], &[], &mut [], &mut [],)
                .is_err(),
            "MTQ evaluation must propagate invalid magnetic-field geometry",
        );
    }

    #[test]
    fn rcs_evaluation_matches_propulsion_system_about_com() {
        // Pure couple with zero COM offset: zero net force, exact torque.
        let propulsion = pure_couple_rcs();
        let mut spec = empty_suite_spec();
        spec.rcs = Some(propulsion.clone());
        let props = mass_properties([0.0; 3]);
        let suite = ActuatorSuite::build(&spec, &props, None).expect("suite should build");
        let snap = snapshot([7000.0, 0.0, 0.0], [1.0, 0.0, 0.0, 0.0]);
        let throttles = vec![1.0, 1.0];
        let cmd = commands(Vec::new(), Vec::new(), throttles.clone());
        let eval = suite
            .evaluate(0.0, &snap, Some(&cmd), &[], &[], &mut [], &mut [])
            .expect("evaluate should succeed");

        assert_eq!(eval.rcs_force_b_n, [0.0; 3], "pure couple: zero net force");
        let tau_origin = propulsion
            .total_torque_b(&throttles)
            .expect("torque should evaluate");
        let force = propulsion
            .total_force_b(&throttles)
            .expect("force should evaluate");
        let expected = sub3(tau_origin, cross3([0.0; 3], force));
        assert!(
            expected.iter().any(|&c| c != 0.0),
            "pure couple must produce a nonzero torque",
        );
        assert_eq!(eval.torque_b_nm, expected, "COM-referenced torque");
        assert_eq!(
            eval.rcs_mass_flow_kg_s,
            propulsion
                .total_mass_flow(&throttles)
                .expect("mass flow should evaluate"),
            "mass flow must be reported exactly",
        );

        // A nonzero COM offset with a single off-axis thruster: the COM
        // correction must change the torque vs the origin-referenced value.
        let com_offset_b_m = [0.2, -0.1, 0.3];
        let single = PropulsionSystem::new(
            vec![FuelTank::new("tank", 50.0).expect("tank should build")],
            vec![
                ThrusterSpec::new("rcs-1", [0.5, 0.4, 0.0], [0.0, 0.0, 1.0], 10.0, 220.0)
                    .expect("thruster should build"),
            ],
            vec![0],
        )
        .expect("propulsion system should build");
        let mut spec = empty_suite_spec();
        spec.rcs = Some(single.clone());
        let suite = ActuatorSuite::build(&spec, &mass_properties(com_offset_b_m), None)
            .expect("suite should build");
        let throttles = vec![0.7];
        let cmd = commands(Vec::new(), Vec::new(), throttles.clone());
        let eval = suite
            .evaluate(0.0, &snap, Some(&cmd), &[], &[], &mut [], &mut [])
            .expect("evaluate should succeed");
        let tau_origin = single
            .total_torque_b(&throttles)
            .expect("torque should evaluate");
        let force = single
            .total_force_b(&throttles)
            .expect("force should evaluate");
        assert_eq!(
            eval.torque_b_nm,
            sub3(tau_origin, cross3(com_offset_b_m, force)),
            "COM-referenced torque with a nonzero offset",
        );
        assert_ne!(
            eval.torque_b_nm, tau_origin,
            "the COM correction must change the origin-referenced torque",
        );
        assert_eq!(eval.rcs_force_b_n, force, "force must be reported exactly");
        assert_eq!(
            eval.rcs_mass_flow_kg_s,
            single
                .total_mass_flow(&throttles)
                .expect("mass flow should evaluate"),
        );
    }

    #[test]
    fn delta_inertia_and_command_length_validation() {
        // Delta inertia for 2 wheels: hand-built sum of I_ws * s s^T.
        let inv_sqrt2 = 1.0 / 2.0_f64.sqrt();
        let wheel_axes = [[0.0, 0.0, 1.0], [inv_sqrt2, inv_sqrt2, 0.0]];
        let rotor_inertias = [0.05, 0.08];
        let mut spec = empty_suite_spec();
        spec.reaction_wheels = vec![
            wheel("rw-1", wheel_axes[0], rotor_inertias[0]),
            wheel("rw-2", wheel_axes[1], rotor_inertias[1]),
        ];
        let props = mass_properties([0.0; 3]);
        let suite = ActuatorSuite::build(&spec, &props, None).expect("suite should build");
        let mut expected = [[0.0; 3]; 3];
        for (wheel, rotor_inertia) in spec.reaction_wheels.iter().zip(rotor_inertias) {
            let axis = wheel.spin_axis_b();
            for (row, expected_row) in expected.iter_mut().enumerate() {
                for (col, entry) in expected_row.iter_mut().enumerate() {
                    *entry += rotor_inertia * axis[row] * axis[col];
                }
            }
        }
        assert_eq!(
            suite.delta_inertia_b_kg_m2(),
            expected,
            "delta inertia must be the exact canonical-axis outer-product sum",
        );

        // Command length validation: 2 wheels, no MTQs, 2-thruster RCS.
        let mut spec_with_rcs = spec;
        spec_with_rcs.rcs = Some(pure_couple_rcs());
        let suite = ActuatorSuite::build(&spec_with_rcs, &props, None).expect("suite should build");

        // Wrong wheel command length.
        assert!(matches!(
            suite.validate_commands(&commands(vec![0.1], Vec::new(), vec![0.0, 0.0])),
            Err(LeibnizError::Validation(_)),
        ));
        // Missing RCS throttles while an RCS is present.
        assert!(matches!(
            suite.validate_commands(&commands(vec![0.1, 0.1], Vec::new(), Vec::new())),
            Err(LeibnizError::Validation(_)),
        ));
        // Non-empty MTQ dipoles while no MTQs exist.
        assert!(matches!(
            suite.validate_commands(&commands(vec![0.1, 0.1], vec![1.0], vec![0.0, 0.0])),
            Err(LeibnizError::Validation(_)),
        ));
        // Matching lengths validate.
        suite
            .validate_commands(&commands(vec![0.1, 0.1], Vec::new(), vec![0.0, 0.0]))
            .expect("matching command lengths should validate");
    }

    /// CMG evaluation: torque `-h_r deltadot t(delta)` and internal
    /// momentum `h_r s(delta)` against a hand computation with the same
    /// helpers, gimbal-rate clamp/stop realization in `gimbal_rate_out`,
    /// command-free momentum contribution, and gimbal buffer validation.
    #[test]
    fn cmg_evaluation_matches_hand_kinematics_and_realized_rates() {
        let g = [0.0, 0.0, 1.0];
        let w = [1.0, 0.0, 0.0];
        let h_r = 5.0;
        let max_rate = 1.5;
        let cmg_spec = CmgSpec::new("cmg-z", g, w, h_r, max_rate, Some((-0.5, 0.5)))
            .expect("cmg spec should build");
        let mut spec = empty_suite_spec();
        spec.cmgs = vec![cmg_spec.clone()];
        let suite = ActuatorSuite::build(&spec, &mass_properties([0.0; 3]), None)
            .expect("suite should build");
        let snap = snapshot([7000.0, 0.0, 0.0], [1.0, 0.0, 0.0, 0.0]);
        let cmg_commands = |rate: f64| ActuatorCommands {
            wheel_torques_nm: Vec::new(),
            mtq_dipoles_a_m2: Vec::new(),
            rcs_throttles: Vec::new(),
            cmg_gimbal_rates_rad_s: vec![rate],
        };

        // In-range command at a non-trivial gimbal angle: exact hand match.
        let delta = 0.3;
        let rate = 0.7;
        let cmd = cmg_commands(rate);
        let mut gimbal_rate = [f64::NAN];
        let eval = suite
            .evaluate(
                0.0,
                &snap,
                Some(&cmd),
                &[],
                &[delta],
                &mut [],
                &mut gimbal_rate,
            )
            .expect("evaluate should succeed");
        assert_eq!(gimbal_rate[0], rate, "in-range rate passes through");
        let runtime = cmg::CmgRuntime::from_spec(&cmg_spec);
        let expected_torque = sub3(
            [0.0; 3],
            scale3(runtime.transverse_direction_b(delta), h_r * rate),
        );
        let expected_momentum = add3([0.0; 3], scale3(runtime.spin_direction_b(delta), h_r));
        assert_eq!(eval.torque_b_nm, expected_torque, "CMG torque");
        assert_eq!(
            eval.internal_momentum_b_nms, expected_momentum,
            "CMG internal momentum"
        );

        // 2x-limit command realizes exactly the limit (bit-compare).
        let mut gimbal_rate = [f64::NAN];
        suite
            .evaluate(
                0.0,
                &snap,
                Some(&cmg_commands(2.0 * max_rate)),
                &[],
                &[delta],
                &mut [],
                &mut gimbal_rate,
            )
            .expect("evaluate should succeed");
        assert_eq!(gimbal_rate[0], max_rate, "2x command clamps to the limit");

        // At the max stop: a positive command is zeroed (zero torque), a
        // negative one passes; symmetric at the min stop.
        let cases = [
            (0.5, 0.7, 0.0),
            (0.5, -0.7, -0.7),
            (-0.5, -0.7, 0.0),
            (-0.5, 0.7, 0.7),
        ];
        for (angle, commanded, expected) in cases {
            let mut gimbal_rate = [f64::NAN];
            let eval = suite
                .evaluate(
                    0.0,
                    &snap,
                    Some(&cmg_commands(commanded)),
                    &[],
                    &[angle],
                    &mut [],
                    &mut gimbal_rate,
                )
                .expect("evaluate should succeed");
            assert_eq!(
                gimbal_rate[0], expected,
                "angle {angle}, command {commanded}: realized rate"
            );
            if expected == 0.0 {
                assert_eq!(
                    eval.torque_b_nm, [0.0; 3],
                    "a zeroed gimbal rate exerts no CMG torque"
                );
            }
        }

        // No commands: zero realized rate, zero torque, but the rotor
        // momentum still contributes (mirrors wheel momenta).
        let mut gimbal_rate = [f64::NAN];
        let eval = suite
            .evaluate(0.0, &snap, None, &[], &[delta], &mut [], &mut gimbal_rate)
            .expect("command-free evaluate should succeed");
        assert_eq!(gimbal_rate[0], 0.0);
        assert_eq!(eval.torque_b_nm, [0.0; 3]);
        assert_eq!(eval.internal_momentum_b_nms, expected_momentum);

        // Gimbal buffer validation: wrong angle / rate-out lengths error.
        assert!(matches!(
            suite.evaluate(0.0, &snap, None, &[], &[], &mut [], &mut [f64::NAN]),
            Err(LeibnizError::Validation(_)),
        ));
        assert!(matches!(
            suite.evaluate(0.0, &snap, None, &[], &[delta], &mut [], &mut []),
            Err(LeibnizError::Validation(_)),
        ));
        // Wrong CMG command length (2 rates for 1 CMG) names the field.
        let mut wrong = cmg_commands(0.0);
        wrong.cmg_gimbal_rates_rad_s = vec![0.0, 0.0];
        let err = suite
            .validate_commands(&wrong)
            .expect_err("2 gimbal rates for 1 CMG must be rejected");
        assert!(
            err.to_string().contains("cmg_gimbal_rates_rad_s"),
            "unexpected error: {err}"
        );
    }
}
