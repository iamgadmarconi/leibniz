//! Closed-loop RPO simulation request (M9), owned by the
//! rpo-simulation-service package; shapes frozen by the M9 scaffold.
//!
//! FROZEN conventions: scalar-first Hamilton quaternion `[qw, qx, qy, qz]`,
//! body-to-inertial; translational km, km/s; rotational SI (rad, rad/s,
//! N*m*s); target LVLH frame from `rsw_basis_from_rv`, relative order
//! `[x, y, z, vx, vy, vz]`; seeded RNG substreams derive from `seed` via
//! `math/rng.rs` only.
//!
//! SINGLE-MU DECISION (frozen): the request carries ONE central-body
//! gravitational parameter, `target.mu_km3_s2`. It drives the target truth
//! propagation, the chaser truth two-body base, AND the CW guidance model's
//! mean motion — target and chaser orbit one body, and CW linearizes about
//! the target's orbit.
//!
//! # FROZEN M10 additions
//!
//! Every new field defaults to the M9 behavior: `safety` empty, `docking`
//! `None`, `burn_model` `Impulsive`, `navigation` `Truth`. Cross-field
//! pairing rules (rejected at the request boundary): an Abort-policy
//! safety condition (or an Abort-policy `passive_abort`) requires
//! `abort.abort_phase_index` — the Abort response IS the declared abort
//! phase; `docking` requires `target.port` (port-to-port capture needs
//! both ports); `RcsFinite` requires an RCS suite on the chaser actuators
//! (the existing rcs-requires-mass rule already forces the live mass
//! state); `NoisyRangeBearing` navigation needs no extra pairing.

use super::super::{
    docking::RpoDockingConfig,
    navigation::RelativeNavConfig,
    rcs_burns::RpoBurnModelConfig,
    safety::{SafetyConfig, ViolationPolicy},
    sequencer::{RpoAbortPolicy, RpoPhaseSpec},
    target_ephemeris::ScriptedAttitudeMode,
};
use crate::{
    adcs::{
        AocsEnvironmentSpec, CmgSteeringConfig, ControllerConfig, EstimatorConfig,
        GuidanceModeConfig, MomentumManagerConfig, SensorSuiteSpec, SlewConfig,
        WheelAllocatorConfig,
    },
    dynamics::{
        attitude::{
            ReferenceOrbit, RigidBodySpec, commands::MAX_ZOH_COMMAND_TICKS,
            torques::TorqueModelConfig,
        },
        integrators::{IntegratorConfig, IntegratorMethod, validate_steps, validate_tol},
    },
    math::numerics::{
        math::{cross3, dot3, is_finite_vec3, norm3},
        quaternion::quat_norm,
    },
    mission::spacecraft::DockingPort,
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        validation::{
            Validatable, Validated, require_all_finite, require_finite, require_positive_finite,
        },
    },
};

/// Maximum allowed deviation of a validated quaternion norm from unity
/// (mirrors `UNIT_QUAT_TOL` in `adcs/simulation/request.rs` and `UNIT_TOL`
/// in `rpo/target_ephemeris.rs`).
const UNIT_QUAT_TOL: f64 = 1e-9;

/// Maximum allowed deviation of a validated unit vector norm from unity.
const UNIT_VEC_TOL: f64 = 1e-9;

/// Minimum target position norm (km) for a well-defined RSW/LVLH frame —
/// CW guidance needs a well-defined target frame over the whole run, so
/// the request boundary rejects the degenerate geometry up front (mirrors
/// `rpo/relative.rs` at a coarser, orbit-scale threshold).
const MIN_TARGET_RADIUS_KM: f64 = 1e-3;

/// Minimum target specific angular momentum norm (km^2/s) for a
/// well-defined RSW/LVLH frame (mirrors `rpo/relative.rs`).
const MIN_TARGET_ANGULAR_MOMENTUM: f64 = 1e-12;

/// Target attitude configuration (M9: analytic scripted profiles only;
/// recorded-telemetry sources are wired at the transport layer in a later
/// milestone).
#[derive(Debug, Clone)]
pub enum RpoTargetAttitudeConfig {
    /// Analytic scripted attitude profile
    /// (`rpo/target_ephemeris.rs::ScriptedAttitudeMode`).
    Scripted(ScriptedAttitudeMode),
}

impl RpoTargetAttitudeConfig {
    /// Structural validation of the target attitude configuration.
    ///
    /// Request-boundary checks (unit quaternions/axes, finite scalars,
    /// non-parallel TRIAD pairs) with the same tolerances as the
    /// authoritative construction-time validation, which
    /// `TrajectoryTargetEphemeris::new` re-runs at prepare (defense in
    /// depth; the ephemeris validation is the single source of truth for
    /// the full rule set).
    pub fn validate(&self) -> LeibnizResult<()> {
        let RpoTargetAttitudeConfig::Scripted(mode) = self;
        match mode {
            ScriptedAttitudeMode::LvlhHold => Ok(()),
            ScriptedAttitudeMode::InertialHold { q_bi } => {
                require_unit_quat(*q_bi, "target attitude InertialHold q_bi")
            }
            ScriptedAttitudeMode::Spin {
                q0_bi,
                axis_b,
                rate_rad_s,
                t0_s,
            } => {
                require_unit_quat(*q0_bi, "target attitude Spin q0_bi")?;
                require_unit_vec3(*axis_b, "target attitude Spin axis_b")?;
                if !rate_rad_s.is_finite() || !t0_s.is_finite() {
                    return Err(LeibnizError::validation(format!(
                        "target attitude Spin requires finite rate_rad_s and t0_s \
                         (got rate_rad_s = {rate_rad_s}, t0_s = {t0_s})",
                    )));
                }
                Ok(())
            }
            ScriptedAttitudeMode::SunPoint {
                boresight_b,
                reference_b,
                ..
            } => {
                require_unit_vec3(*boresight_b, "target attitude SunPoint boresight_b")?;
                require_unit_vec3(*reference_b, "target attitude SunPoint reference_b")
                // The nearly-parallel TRIAD pair rejection and the sun-line
                // conditioning checks need the trajectory span; they run at
                // ephemeris construction in prepare.
            }
        }
    }
}

/// Validation helper: `q` must be finite and unit within [`UNIT_QUAT_TOL`].
fn require_unit_quat(q: [f64; 4], label: &str) -> LeibnizResult<()> {
    let norm = quat_norm(q);
    if !norm.is_finite() || (norm - 1.0).abs() > UNIT_QUAT_TOL {
        return Err(LeibnizError::validation(format!(
            "{label} must be a unit quaternion within {UNIT_QUAT_TOL:e} \
             (got {q:?}, norm {norm})",
        )));
    }
    Ok(())
}

/// Validation helper: `v` must be finite and unit within [`UNIT_VEC_TOL`].
fn require_unit_vec3(v: [f64; 3], label: &str) -> LeibnizResult<()> {
    if !is_finite_vec3(v) || (norm3(v) - 1.0).abs() > UNIT_VEC_TOL {
        return Err(LeibnizError::validation(format!(
            "{label} must be a unit vector within {UNIT_VEC_TOL:e} \
             (got {v:?}, norm {})",
            norm3(v),
        )));
    }
    Ok(())
}

/// Target vehicle configuration: a two-body Kepler orbit, a scripted
/// attitude source, and an optional docking port.
#[derive(Debug, Clone)]
pub struct RpoTargetConfig {
    /// Central-body gravitational parameter, km^3/s^2 (the frozen
    /// single-mu decision: this ONE value drives the target truth, the
    /// chaser truth base, and the CW guidance model).
    pub mu_km3_s2: f64,
    /// Target initial inertial position, km.
    pub r0_km: [f64; 3],
    /// Target initial inertial velocity, km/s.
    pub v0_km_s: [f64; 3],
    /// Target attitude source.
    pub attitude: RpoTargetAttitudeConfig,
    /// Target docking port (required by port-alignment guidance).
    pub port: Option<DockingPort>,
}

impl RpoTargetConfig {
    /// Structural validation: reuses the Kepler orbit-geometry guards
    /// (`ReferenceOrbit::Kepler` is the single home for the rectilinear /
    /// parabolic / degenerate-state rejections), adds the CW-specific
    /// RSW-frame non-degeneracy floors, and runs the attitude and port
    /// validations.
    pub fn validate(&self) -> LeibnizResult<()> {
        ReferenceOrbit::Kepler {
            mu_km3_s2: self.mu_km3_s2,
            r0_km: self.r0_km,
            v0_km_s: self.v0_km_s,
        }
        .validate()?;
        // CW needs a well-defined RSW/LVLH frame at the epoch: reject a
        // near-zero radius or near-parallel r0/v0 explicitly (mirrors the
        // `rpo/relative.rs` guards at the request boundary).
        if norm3(self.r0_km) <= MIN_TARGET_RADIUS_KM {
            return Err(LeibnizError::validation(format!(
                "rpo simulation request: target r0_km norm {} km is at or \
                 below {MIN_TARGET_RADIUS_KM} km; the target RSW/LVLH frame \
                 is undefined",
                norm3(self.r0_km),
            )));
        }
        if norm3(cross3(self.r0_km, self.v0_km_s)) <= MIN_TARGET_ANGULAR_MOMENTUM {
            return Err(LeibnizError::validation(
                "rpo simulation request: target r0_km and v0_km_s are \
                 parallel; the target RSW/LVLH frame is undefined",
            ));
        }
        self.attitude.validate()?;
        if let Some(port) = &self.port {
            port.validate()?;
        }
        Ok(())
    }
}

/// Chaser vehicle configuration: the coupled 6DOF truth spec plus the FSW
/// stack (mirrors the `AocsSimulationRequest` FSW surface) and the initial
/// state RELATIVE to the target in target LVLH.
#[derive(Debug, Clone)]
pub struct RpoChaserConfig {
    /// Rigid-body truth dynamics spec: a COUPLED layout (`reference_orbit`
    /// None); the translational base derives from the target's `mu` and
    /// the initial relative state.
    pub rigid_body: RigidBodySpec,
    /// Chaser initial position relative to the target, target LVLH, km.
    pub r0_lvlh_km: [f64; 3],
    /// Chaser initial velocity relative to the target, target LVLH, km/s.
    pub v0_lvlh_km_s: [f64; 3],
    /// Initial body-to-inertial quaternion, scalar-first Hamilton.
    pub q0_bi: [f64; 4],
    /// Initial body angular rate, rad/s.
    pub omega0_b_rad_s: [f64; 3],
    /// Initial stored wheel momenta, N*m*s, one per wheel.
    pub wheel_momenta0_nms: Vec<f64>,
    /// Initial chaser mass, kg; `Some` exactly when the layout carries a
    /// mass state.
    pub mass0_kg: Option<f64>,
    /// Attitude estimator configuration.
    pub estimator: EstimatorConfig,
    /// Sensor suite specification.
    pub sensors: SensorSuiteSpec,
    /// FSW-side AOCS environment specification.
    pub environment: AocsEnvironmentSpec,
    /// Attitude controller configuration.
    pub controller: ControllerConfig,
    /// Wheel torque allocator configuration.
    pub allocator: WheelAllocatorConfig,
    /// Eigenaxis slew shaping applied on guidance mode transitions.
    pub slew: Option<SlewConfig>,
    /// CMG steering allocator configuration (CMG-primary suites).
    pub cmg_allocator: Option<CmgSteeringConfig>,
    /// Wheel momentum manager configuration (MTQ/RCS desaturation).
    pub momentum_manager: Option<MomentumManagerConfig>,
}

impl RpoChaserConfig {
    /// Structural validation of the chaser configuration, mirroring the
    /// `AocsSimulationRequest` pairing rules for the coupled truth arm:
    /// coupled layout required (attitude-only rejected), the mass slot
    /// pairs with `has_mass`, an actuator suite with the primary-actuator
    /// minimums, unit initial quaternion, suite-shaped finite wheel
    /// momenta within each wheel's momentum limit, and the FSW sub-config
    /// validations. Cadence integrality and the null-space-unload
    /// stability bound need `control_dt_s` and are enforced by the
    /// request-level [`Validatable`] impl.
    pub fn validate(&self) -> LeibnizResult<()> {
        self.rigid_body.validate()?;

        // The chaser truth is ALWAYS coupled orbit+attitude 6DOF: the
        // impulsive burn executor mutates the translational velocity block,
        // which an attitude-only layout does not carry.
        if !self.rigid_body.layout.coupled() {
            return Err(LeibnizError::validation(
                "rpo simulation request: chaser.rigid_body.layout must be a \
                 coupled orbit+attitude layout — attitude-only layouts carry \
                 no translational block for the impulsive burns to act on",
            ));
        }
        if self.mass0_kg.is_some() != self.rigid_body.layout.has_mass() {
            return Err(LeibnizError::validation(format!(
                "rpo simulation request: chaser.mass0_kg must be Some exactly \
                 when the layout carries a mass state (layout has_mass = {}, \
                 mass0_kg = {:?})",
                self.rigid_body.layout.has_mass(),
                self.mass0_kg,
            )));
        }
        if let Some(mass0_kg) = self.mass0_kg {
            require_positive_finite(mass0_kg, "rpo simulation request chaser.mass0_kg")?;
        }

        if !is_finite_vec3(self.r0_lvlh_km) {
            return Err(LeibnizError::validation(
                "rpo simulation request: chaser.r0_lvlh_km components must be finite",
            ));
        }
        if !is_finite_vec3(self.v0_lvlh_km_s) {
            return Err(LeibnizError::validation(
                "rpo simulation request: chaser.v0_lvlh_km_s components must be finite",
            ));
        }

        if !self.q0_bi.iter().all(|component| component.is_finite()) {
            return Err(LeibnizError::validation(
                "rpo simulation request: chaser.q0_bi components must be finite",
            ));
        }
        require_unit_quat(self.q0_bi, "rpo simulation request chaser.q0_bi")?;
        if !is_finite_vec3(self.omega0_b_rad_s) {
            return Err(LeibnizError::validation(
                "rpo simulation request: chaser.omega0_b_rad_s components must be finite",
            ));
        }

        let Some(actuators) = self.rigid_body.actuators.as_ref() else {
            return Err(LeibnizError::validation(
                "rpo simulation request: chaser.rigid_body.actuators must \
                 declare an actuator suite (three-axis closed-loop control \
                 needs at least 3 reaction wheels, or at least 3 CMGs with \
                 cmg_allocator)",
            ));
        };
        // Primary actuator rule (mirrors adcs): a CMG steering config
        // selects the CMG cluster as the primary (wheels optional);
        // otherwise the wheel pseudoinverse primary needs at least 3
        // wheels.
        if let Some(cmg_config) = &self.cmg_allocator {
            cmg_config.validate()?;
            let gimbal_count = self.rigid_body.layout.gimbal_count();
            if gimbal_count < 3 {
                return Err(LeibnizError::validation(format!(
                    "rpo simulation request: chaser.cmg_allocator requires a \
                     layout with at least 3 gimbal states backed by a matching \
                     CMG suite (got gimbal_count {gimbal_count})",
                )));
            }
        } else {
            let wheel_count = actuators.reaction_wheels.len();
            if wheel_count < 3 {
                return Err(LeibnizError::validation(format!(
                    "rpo simulation request: chaser.rigid_body.actuators must \
                     declare at least 3 reaction wheels for three-axis \
                     closed-loop control (got {wheel_count})",
                )));
            }
        }
        // Magnetorquer device-count minimum (three-axis dipole allocation).
        let mtq_count = actuators.magnetorquers.len();
        if mtq_count > 0 && mtq_count < 3 {
            return Err(LeibnizError::validation(format!(
                "rpo simulation request: \
                 chaser.rigid_body.actuators.magnetorquers declares \
                 {mtq_count} magnetorquer(s), but three-axis dipole allocation \
                 needs at least 3 devices — declare at least 3 or none",
            )));
        }
        // Coupled RCS 6DOF rule: the live mass state divides the RCS force
        // and integrates the mass flow.
        if actuators.rcs.is_some() && !self.rigid_body.layout.has_mass() {
            return Err(LeibnizError::validation(
                "rpo simulation request: an RCS suite under coupled truth \
                 requires has_mass == true on the chaser rigid-body layout",
            ));
        }
        // SRP torque needs a resolved environment; that plumbing is
        // deferred (same rule as the adcs request).
        for torque in &self.rigid_body.torques {
            if matches!(torque, TorqueModelConfig::Srp { .. }) {
                return Err(LeibnizError::validation(
                    "rpo simulation request: chaser.rigid_body.torques must \
                     not contain the Srp variant — SRP torque needs a resolved \
                     environment, and that plumbing is deferred to a later \
                     environment-resolution milestone",
                ));
            }
        }

        let layout_wheel_count = self.rigid_body.layout.wheel_count();
        if self.wheel_momenta0_nms.len() != layout_wheel_count {
            return Err(LeibnizError::validation(format!(
                "rpo simulation request: chaser.wheel_momenta0_nms length {} \
                 does not match the layout wheel count {layout_wheel_count}",
                self.wheel_momenta0_nms.len(),
            )));
        }
        require_all_finite(
            &self.wheel_momenta0_nms,
            "rpo simulation request chaser.wheel_momenta0_nms",
        )?;
        // Initial wheel momenta must respect each wheel's momentum limit
        // (same telemetry-divergence rationale as the adcs request).
        for (index, (momentum, wheel)) in self
            .wheel_momenta0_nms
            .iter()
            .zip(&actuators.reaction_wheels)
            .enumerate()
        {
            if momentum.abs() > wheel.max_momentum_nms() {
                return Err(LeibnizError::validation(format!(
                    "rpo simulation request: chaser.wheel_momenta0_nms[{index}] \
                     = {momentum} N*m*s exceeds the max_momentum_nms {} of \
                     wheel '{}'",
                    wheel.max_momentum_nms(),
                    wheel.name(),
                )));
            }
        }

        self.estimator.validate()?;
        self.sensors.validate()?;
        self.environment.validate()?;
        self.controller.validate()?;
        self.allocator.validate()?;
        if let Some(slew) = &self.slew {
            slew.validate()?;
        }

        // MEKF wiring: the MEKF propagates by gyro measurements.
        if matches!(self.estimator, EstimatorConfig::Mekf(_)) && self.sensors.gyros.is_empty() {
            return Err(LeibnizError::validation(
                "rpo simulation request: EstimatorConfig::Mekf requires at \
                 least one gyro in the chaser sensor suite",
            ));
        }
        // Sensor/environment pairings (the sensor models read reference
        // vectors from the FSW environment facade).
        if !self.sensors.magnetometers.is_empty() && self.environment.magnetic_field.is_none() {
            return Err(LeibnizError::validation(
                "rpo simulation request: the chaser sensor suite declares \
                 magnetometer(s) but environment.magnetic_field is None",
            ));
        }
        if !self.sensors.sun_sensors.is_empty() && self.environment.sun.is_none() {
            return Err(LeibnizError::validation(
                "rpo simulation request: the chaser sensor suite declares sun \
                 sensor(s) but environment.sun is None",
            ));
        }
        // Magnetic controller pairing (same rule as the adcs request).
        if matches!(self.controller, ControllerConfig::Bdot { .. }) {
            if self.environment.magnetic_field.is_none() {
                return Err(LeibnizError::validation(
                    "rpo simulation request: ControllerConfig::Bdot requires \
                     chaser.environment.magnetic_field",
                ));
            }
            if actuators.magnetorquers.is_empty() {
                return Err(LeibnizError::validation(
                    "rpo simulation request: ControllerConfig::Bdot requires \
                     at least one magnetorquer in the chaser actuator suite",
                ));
            }
        }
        // Momentum manager: momentum to manage plus at least one
        // desaturation authority (mirrors the adcs pairing rules).
        if let Some(momentum_manager) = &self.momentum_manager {
            momentum_manager.validate()?;
            if actuators.reaction_wheels.is_empty() {
                return Err(LeibnizError::validation(
                    "rpo simulation request: chaser.momentum_manager requires \
                     a non-empty reaction-wheel suite",
                ));
            }
            let mtq_authority = momentum_manager.k_mtq_per_s > 0.0
                && !actuators.magnetorquers.is_empty()
                && self.environment.magnetic_field.is_some();
            let rcs_authority = momentum_manager.rcs.is_some() && actuators.rcs.is_some();
            if !(mtq_authority || rcs_authority) {
                return Err(LeibnizError::validation(
                    "rpo simulation request: chaser.momentum_manager has no \
                     desaturation authority — declare the MTQ path \
                     (k_mtq_per_s > 0, suite magnetorquers, AND \
                     environment.magnetic_field) or the RCS path (an rcs \
                     stage config AND an RCS suite)",
                ));
            }
            if momentum_manager.k_mtq_per_s > 0.0 && actuators.magnetorquers.is_empty() {
                return Err(LeibnizError::validation(
                    "rpo simulation request: chaser.momentum_manager.k_mtq_per_s \
                     is above 0 but the actuator suite declares no magnetorquers",
                ));
            }
            if momentum_manager.rcs.is_some() {
                match actuators.rcs.as_ref() {
                    None => {
                        return Err(LeibnizError::validation(
                            "rpo simulation request: \
                             chaser.momentum_manager.rcs is configured but \
                             chaser.rigid_body.actuators.rcs is None",
                        ));
                    }
                    Some(system) => {
                        let thruster_count = system.thrusters().len();
                        if thruster_count < 3 {
                            return Err(LeibnizError::validation(format!(
                                "rpo simulation request: \
                                 chaser.momentum_manager.rcs requires at least \
                                 3 RCS thrusters (got {thruster_count})",
                            )));
                        }
                    }
                }
            }
        }
        Ok(())
    }
}

/// Validated executable input for one closed-loop RPO simulation.
#[derive(Debug, Clone)]
pub struct RpoSimulationRequest {
    /// Target vehicle configuration.
    pub target: RpoTargetConfig,
    /// Chaser vehicle configuration (coupled 6DOF truth + FSW stack).
    pub chaser: RpoChaserConfig,
    /// Declarative RPO phases, in order (at least one).
    pub phases: Vec<RpoPhaseSpec>,
    /// Run-level abort policy.
    pub abort: RpoAbortPolicy,
    /// Relative navigation configuration.
    pub navigation: RelativeNavConfig,
    /// M10 safety configuration (keep-out zones, corridor containment,
    /// closing-rate envelopes, passive-abort screening); the default
    /// (empty) reproduces the M9 behavior exactly.
    pub safety: SafetyConfig,
    /// M10 docking configuration (chaser port plus capture criteria);
    /// `None` disables capture detection (the M9 behavior).
    pub docking: Option<RpoDockingConfig>,
    /// M10 burn realization model; `Impulsive` reproduces the M9 behavior
    /// exactly.
    pub burn_model: RpoBurnModelConfig,
    /// Simulation start time, seconds.
    pub t_start_s: f64,
    /// Control tick length, seconds.
    pub control_dt_s: f64,
    /// Number of control ticks to run.
    pub tick_count: usize,
    /// Truth-segment integrator configuration.
    pub integrator: IntegratorConfig,
    /// Master determinism seed (all RNG substreams derive from it).
    pub seed: u64,
}

impl RpoSimulationRequest {
    /// Default truth-segment integrator configuration: the plan-frozen
    /// DOP853 values mirrored from `AocsSimulationRequest::default_integrator`.
    pub fn default_integrator() -> IntegratorConfig {
        IntegratorConfig {
            method: IntegratorMethod::Dop853,
            order: 4,
            rtol: 1.0e-10,
            atol: 1.0e-12,
            max_step: 1.0e6,
            min_step: 1.0e-12,
            max_steps: 1_000_000,
        }
    }
}

impl Validatable for RpoSimulationRequest {
    fn validate(self) -> LeibnizResult<Validated<Self>> {
        self.target.validate()?;
        self.chaser.validate()?;

        // Phase + abort validation via the sequencer constructor probe:
        // `RpoSequencer::new` is the single home for the phase-list rules
        // (non-empty, per-phase validation, abort policy, abort-phase index
        // range); the probe is dropped and prepare() rebuilds the real one.
        super::super::sequencer::RpoSequencer::new(self.phases.clone(), self.abort.clone())
            .map(drop)?;
        self.navigation.validate()?;

        // M10 sub-config validations plus the cross-field pairing rules
        // (frozen M10 additions; the M9 rules above and below are
        // byte-identical to M9).
        self.safety.validate()?;
        // Abort-policy safety responses REQUIRE the declared abort phase:
        // the Abort response IS the abort phase, so an Abort-policy
        // condition without abort.abort_phase_index could never route.
        if self.abort.abort_phase_index.is_none() {
            for (index, condition) in self.safety.conditions.iter().enumerate() {
                if condition.policy() == ViolationPolicy::Abort {
                    return Err(LeibnizError::validation(format!(
                        "rpo simulation request: safety condition '{}' declares \
                         the Abort violation policy but abort.abort_phase_index \
                         is None — the Abort response IS the declared abort \
                         phase, so declare one (or use the Terminate/Log \
                         policy)",
                        condition.condition_id(index),
                    )));
                }
            }
            if let Some(passive_abort) = &self.safety.passive_abort
                && passive_abort.policy == ViolationPolicy::Abort
            {
                return Err(LeibnizError::validation(
                    "rpo simulation request: safety.passive_abort declares the \
                     Abort violation policy but abort.abort_phase_index is None \
                     — the Abort response IS the declared abort phase, so \
                     declare one (or use the Terminate/Log policy)",
                ));
            }
        }
        // Port-to-port capture pairing: docking needs BOTH ports (mirrors
        // the PortAlignment pairing rule below).
        if let Some(docking) = &self.docking {
            docking.validate()?;
            if self.target.port.is_none() {
                return Err(LeibnizError::validation(
                    "rpo simulation request: docking is configured but \
                     target.port is None — port-to-port capture detection \
                     needs both the chaser and the target docking-port \
                     geometry",
                ));
            }
        }
        self.burn_model.validate()?;
        // RcsFinite burns realize through the RCS thruster suite (the
        // layout's live mass state is already forced by the existing
        // rcs-requires-mass rule in the chaser validation).
        if matches!(self.burn_model, RpoBurnModelConfig::RcsFinite { .. })
            && !self
                .chaser
                .rigid_body
                .actuators
                .as_ref()
                .is_some_and(|actuators| actuators.rcs.is_some())
        {
            return Err(LeibnizError::validation(
                "rpo simulation request: burn_model RcsFinite requires \
                 chaser.rigid_body.actuators.rcs — the finite burn realizes \
                 the commanded delta-v through the RCS thruster suite",
            ));
        }

        // Sun-consuming attitude guidance pairing: SunPointing anywhere in
        // the phase list needs the FSW environment's sun direction.
        if self.chaser.environment.sun.is_none()
            && self
                .phases
                .iter()
                .any(|phase| matches!(phase.attitude, GuidanceModeConfig::SunPointing { .. }))
        {
            return Err(LeibnizError::validation(
                "rpo simulation request: a phase declares SunPointing attitude \
                 guidance but chaser.environment.sun is None",
            ));
        }
        // Port-consuming attitude guidance pairing: PortAlignment anywhere
        // in the phase list needs the target's docking-port geometry (the
        // run loop hands it to the guidance-target slot every tick, and
        // `PortAlignment::reference` fails without it — reject at the
        // request boundary instead of at the phase's first mid-run tick).
        if self.target.port.is_none()
            && let Some(index) = self
                .phases
                .iter()
                .position(|phase| matches!(phase.attitude, GuidanceModeConfig::PortAlignment { .. }))
        {
            return Err(LeibnizError::validation(format!(
                "rpo simulation request: phase {index} ('{}') declares \
                 PortAlignment attitude guidance but target.port is None — \
                 port alignment needs the target docking-port geometry",
                self.phases[index].name,
            )));
        }

        require_finite(self.t_start_s, "rpo simulation request t_start_s")?;
        require_positive_finite(self.control_dt_s, "rpo simulation request control_dt_s")?;
        if self.tick_count < 1 {
            return Err(LeibnizError::validation(
                "rpo simulation request: tick_count must be at least 1",
            ));
        }
        if self.tick_count > MAX_ZOH_COMMAND_TICKS {
            return Err(LeibnizError::validation(format!(
                "rpo simulation request: tick_count {} exceeds the supported \
                 limit of {MAX_ZOH_COMMAND_TICKS} (every tick becomes one \
                 truth integration segment)",
                self.tick_count,
            )));
        }

        // The control tick must be resolvable on the f64 time grid across
        // the whole run (mirrors the adcs request's 4-ulp margin rule).
        let t_end_s = self.t_start_s + self.tick_count as f64 * self.control_dt_s;
        if !t_end_s.is_finite() {
            return Err(LeibnizError::validation(format!(
                "rpo simulation request: t_start_s + tick_count * control_dt_s \
                 overflows f64 (t_start_s {}, control_dt_s {}, tick_count {})",
                self.t_start_s, self.control_dt_s, self.tick_count,
            )));
        }
        let grid_scale = self.t_start_s.abs().max(t_end_s.abs());
        let min_resolvable_dt_s = 4.0 * f64::EPSILON * grid_scale;
        if self.control_dt_s <= min_resolvable_dt_s {
            return Err(LeibnizError::validation(format!(
                "rpo simulation request: control_dt_s = {} s is at or below \
                 the f64 time-grid resolution for this epoch (grid times reach \
                 |t| = {grid_scale} s, requiring control_dt_s > \
                 {min_resolvable_dt_s:e} s)",
                self.control_dt_s,
            )));
        }

        // FROZEN M5 sensor-cadence and MEKF TRIAD pairing rules, shared
        // with the adcs request boundary (single home:
        // `adcs/simulation/request.rs::validate_fsw_cadence_rules`):
        // everything `FswPipeline::new` rejects at prepare must be
        // rejected here too (validate/run parity for `simulate-rpo`).
        crate::adcs::simulation::request::validate_fsw_cadence_rules(
            &self.chaser.sensors,
            &self.chaser.estimator,
            &self.chaser.environment,
            self.control_dt_s,
            "rpo simulation request",
        )?;

        // Mid-course transfer timing: the mid-course burn fires at the
        // FIRST control tick at or after transfer_time_s / 2 and re-targets
        // over the remaining time of flight, so a transfer_time_s at or
        // below that quantized epoch always errors mid-run — reject it at
        // the request boundary (guidance construction re-checks with the
        // same rule).
        for (index, phase) in self.phases.iter().enumerate() {
            if let super::super::guidance::TranslationalGuidanceConfig::TransferToHold {
                transfer_time_s,
                midcourse_correction: true,
                ..
            } = &phase.translational
            {
                let fire_s = (0.5 * transfer_time_s / self.control_dt_s).ceil() * self.control_dt_s;
                if *transfer_time_s - fire_s <= 0.0 {
                    return Err(LeibnizError::validation(format!(
                        "rpo simulation request: phase {index} ('{}') declares \
                         TransferToHold with midcourse_correction, but the \
                         mid-course burn fires at the first control tick at or \
                         after transfer_time_s / 2 = {} s, which is t = \
                         {fire_s} s on the control_dt_s = {} s grid, at or \
                         past transfer_time_s = {transfer_time_s} s — disable \
                         midcourse_correction or use a transfer_time_s above \
                         the control tick",
                        phase.name,
                        0.5 * transfer_time_s,
                        self.control_dt_s,
                    )));
                }
            }
        }

        // Discrete-time stability of the null-space momentum unload (same
        // (1 - k*dt) bound as the adcs request; the gain lives on the
        // chaser config, the tick at the request level).
        let unload_per_tick = self.chaser.allocator.null_space_unload_per_s * self.control_dt_s;
        if unload_per_tick >= 2.0 {
            return Err(LeibnizError::validation(format!(
                "rpo simulation request: chaser.allocator.null_space_unload_per_s \
                 ({} 1/s) times control_dt_s ({} s) is {unload_per_tick}, but \
                 the discrete null-space momentum update (1 - k*dt) h bleeds \
                 momentum only for k*dt < 2",
                self.chaser.allocator.null_space_unload_per_s, self.control_dt_s,
            )));
        }

        // The elliptical-target guard for the CW mean motion: vis-viva must
        // give a positive finite semi-major axis (prepare recomputes the
        // same quantity; rejecting here names the request fields).
        let radius_km = norm3(self.target.r0_km);
        let speed_sq = dot3(self.target.v0_km_s, self.target.v0_km_s);
        let inv_sma = 2.0 / radius_km - speed_sq / self.target.mu_km3_s2;
        if !inv_sma.is_finite() || inv_sma <= 0.0 {
            return Err(LeibnizError::validation(format!(
                "rpo simulation request: the target orbit is not elliptical \
                 (vis-viva 2/r - v^2/mu = {inv_sma} 1/km must be positive \
                 finite) — the CW guidance model needs a well-defined mean \
                 motion",
            )));
        }

        validate_tol(self.integrator.rtol, self.integrator.atol)?;
        validate_steps(
            self.integrator.max_step,
            self.integrator.min_step,
            self.integrator.max_steps,
        )?;

        Ok(Validated::new(self))
    }
}
