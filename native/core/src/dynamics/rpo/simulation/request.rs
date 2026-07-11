//! Closed-loop RPO component-run request (M9), owned by the
//! rpo-simulation-service package; shapes frozen by the M9 scaffold.
//!
//! FROZEN conventions: scalar-first Hamilton quaternion `[qw, qx, qy, qz]`,
//! body-to-inertial; translational km, km/s; rotational SI (rad, rad/s,
//! N*m*s); target LVLH frame from `LocalOrbitalBasis::rsw`, relative order
//! `[x, y, z, vx, vy, vz]`; seeded RNG substreams derive from `seed` via
//! `math/rng.rs` only.
//!
//! K5: FSW requests carry no truth seeds and no truth-segment integration
//! configuration; the lane dynamics component is the single writer of
//! truth and performs all truth integration. The chaser
//! `r0_lvlh_km`/`v0_lvlh_km_s` survive as the FSW's a-priori guidance
//! anchor (phase-activation reference), never as authoritative truth.
//!
//! SINGLE-MU DECISION (frozen): the request carries ONE central-body
//! gravitational parameter, `target.mu_km3_s2`. It is a-priori FSW
//! knowledge driving the CW guidance model's mean motion and the passive
//! safety screening — CW linearizes about the target's orbit. Truth
//! propagation (target and chaser) is a lane dynamics property.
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
        FswControlInputs, FswControlSpec, GuidanceModeConfig, MomentumManagerConfig,
        SensorSuiteSpec, SlewConfig, WheelAllocatorConfig,
    },
    dynamics::attitude::{ReferenceOrbit, RigidBodySpec},
    math::numerics::math::{cross3, dot3, is_finite_vec3, norm3},
    mission::spacecraft::DockingPort,
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        validation::{Validatable, Validated, require_unit_quat, require_unit_vec3},
    },
};

/// Minimum target position norm (km) for a well-defined RSW/LVLH frame —
/// CW guidance needs a well-defined target frame over the whole run, so
/// the request boundary rejects the degenerate geometry up front (mirrors
/// `rpo/relative.rs` at a coarser, orbit-scale threshold).
const MIN_TARGET_RADIUS_KM: f64 = 1e-3;

/// Minimum target specific angular momentum norm (km^2/s) for a
/// well-defined RSW/LVLH frame (mirrors `rpo/relative.rs`).
const MIN_TARGET_ANGULAR_MOMENTUM: f64 = 1e-12;

/// Explicit target-attitude override configuration.
///
/// When this configuration is absent, RPO reads attitude and angular rate
/// from the target lane's authoritative rigid-body state. A value here
/// deliberately replaces that live pose with the selected scripted profile.
#[derive(Debug, Clone)]
pub enum RpoTargetAttitudeConfig {
    /// Analytic scripted attitude profile
    /// (`rpo/target_ephemeris.rs::ScriptedAttitudeMode`).
    Scripted(ScriptedAttitudeMode),
}

/// Provenance of the target attitude and angular rate consumed by an RPO run.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum RpoTargetAttitudeProvenance {
    /// Pose came from the target lane's authoritative object state and
    /// trajectory intervals.
    AuthoritativeObjectState {
        /// Simulation object id of the target lane.
        object_id: String,
    },
    /// Pose came from an explicitly configured scripted override.
    ScriptedOverride {
        /// Simulation object id whose translational truth remains active.
        object_id: String,
        /// Stable scripted mode label.
        mode: String,
    },
}

impl RpoTargetAttitudeProvenance {
    /// Stable source label for transport surfaces.
    pub fn source(&self) -> &'static str {
        match self {
            Self::AuthoritativeObjectState { .. } => "authoritative_object_state",
            Self::ScriptedOverride { .. } => "scripted_override",
        }
    }

    /// Target simulation object id.
    pub fn object_id(&self) -> &str {
        match self {
            Self::AuthoritativeObjectState { object_id }
            | Self::ScriptedOverride { object_id, .. } => object_id,
        }
    }

    /// Scripted mode label, or `None` for authoritative target truth.
    pub fn scripted_mode(&self) -> Option<&str> {
        match self {
            Self::AuthoritativeObjectState { .. } => None,
            Self::ScriptedOverride { mode, .. } => Some(mode),
        }
    }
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
                require_unit_vec3(*reference_b, "target attitude SunPoint reference_b")?;
                // The nearly-parallel TRIAD pair rejection and the sun-line
                // conditioning checks need the trajectory span; they run at
                // ephemeris construction in prepare.
                Ok(())
            }
        }
    }
}

/// Target vehicle configuration: mandatory simulation identity, a-priori
/// Kepler knowledge, an optional explicit scripted attitude override, and an
/// optional docking port.
#[derive(Debug, Clone)]
pub struct RpoTargetConfig {
    /// Simulation object id of the authoritative target lane.
    pub object_id: String,
    /// Central-body gravitational parameter, km^3/s^2 (the frozen
    /// single-mu decision: this ONE value is a-priori FSW knowledge driving
    /// the CW guidance model's mean motion and the passive safety
    /// screening; truth propagation is a lane dynamics property).
    pub mu_km3_s2: f64,
    /// Target initial inertial position, km (a-priori FSW knowledge for
    /// the CW mean-motion derivation, not authoritative truth).
    pub r0_km: [f64; 3],
    /// Target initial inertial velocity, km/s (a-priori FSW knowledge for
    /// the CW mean-motion derivation, not authoritative truth).
    pub v0_km_s: [f64; 3],
    /// Explicit scripted attitude override. `None` means the target lane's
    /// authoritative attitude and angular rate are consumed live.
    pub attitude_override: Option<RpoTargetAttitudeConfig>,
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
        if self.object_id.trim().is_empty() {
            return Err(LeibnizError::validation(
                "rpo component-run request: target object_id must be non-empty",
            ));
        }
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
                "rpo component-run request: target r0_km norm {} km is at or \
                 below {MIN_TARGET_RADIUS_KM} km; the target RSW/LVLH frame \
                 is undefined",
                norm3(self.r0_km),
            )));
        }
        if norm3(cross3(self.r0_km, self.v0_km_s)) <= MIN_TARGET_ANGULAR_MOMENTUM {
            return Err(LeibnizError::validation(
                "rpo component-run request: target r0_km and v0_km_s are \
                 parallel; the target RSW/LVLH frame is undefined",
            ));
        }
        if let Some(attitude_override) = &self.attitude_override {
            attitude_override.validate()?;
        }
        if let Some(port) = &self.port {
            port.validate()?;
        }
        Ok(())
    }

    /// Provenance of the target pose selected by this request.
    pub fn attitude_provenance(&self) -> RpoTargetAttitudeProvenance {
        match &self.attitude_override {
            Some(RpoTargetAttitudeConfig::Scripted(mode)) => {
                RpoTargetAttitudeProvenance::ScriptedOverride {
                    object_id: self.object_id.clone(),
                    mode: mode.provenance_name().to_string(),
                }
            }
            None => RpoTargetAttitudeProvenance::AuthoritativeObjectState {
                object_id: self.object_id.clone(),
            },
        }
    }
}

/// Chaser vehicle configuration: the FSW-side rigid-body geometry plus the
/// FSW stack (mirrors the ADCS component-run request FSW surface) and the
/// FSW's a-priori relative-state anchor in target LVLH (K5: not
/// authoritative truth — the kernel-seeded lane `ObjectState` is).
#[derive(Debug, Clone)]
pub struct RpoChaserConfig {
    /// FSW-side rigid-body spec: a COUPLED layout (`reference_orbit` None)
    /// whose mass properties, layout, and actuator suite feed the FSW
    /// allocator geometry only. K4: truth models are lane properties —
    /// `torques` is `Vec::new()` by convention and `actuators.magnetic_field`
    /// is dead FSW-side (the truth field magnetorquers actuate against is a
    /// lane dynamics property, enforced by the lane's rigid-body spec build).
    pub rigid_body: RigidBodySpec,
    /// Chaser a-priori position relative to the target, target LVLH, km.
    /// FSW guidance anchor (K5): consumed by the compiler's phase
    /// activation (`PhaseActivation.state_lvlh_at_activation`), NOT
    /// authoritative truth — truth lives on the kernel-seeded lane
    /// `ObjectState`.
    pub r0_lvlh_km: [f64; 3],
    /// Chaser a-priori velocity relative to the target, target LVLH, km/s.
    /// FSW guidance anchor (K5), NOT authoritative truth (see
    /// `r0_lvlh_km`).
    pub v0_lvlh_km_s: [f64; 3],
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
    /// Validate the cadence-independent chaser structure. The private run
    /// request additionally compiles [`FswControlSpec`] for shared ADCS/RPO
    /// cross-field and cadence invariants.
    pub fn validate(&self) -> LeibnizResult<()> {
        self.rigid_body.validate()?;
        // The chaser truth is ALWAYS coupled orbit+attitude 6DOF: the
        // impulsive burn executor mutates the translational velocity block,
        // which an attitude-only layout does not carry.
        if !self.rigid_body.layout.coupled() {
            return Err(LeibnizError::validation(
                "rpo component-run request: chaser.rigid_body.layout must be a \
                 coupled orbit+attitude layout — attitude-only layouts carry \
                 no translational block for the impulsive burns to act on",
            ));
        }

        if !is_finite_vec3(self.r0_lvlh_km) {
            return Err(LeibnizError::validation(
                "rpo component-run request: chaser.r0_lvlh_km components must be finite",
            ));
        }
        if !is_finite_vec3(self.v0_lvlh_km_s) {
            return Err(LeibnizError::validation(
                "rpo component-run request: chaser.v0_lvlh_km_s components must be finite",
            ));
        }
        self.estimator.validate()?;
        self.sensors.validate()?;
        self.environment.validate()?;
        self.controller.validate()?;
        self.allocator.validate()?;
        if let Some(slew) = &self.slew {
            slew.validate()?;
        }
        if let Some(cmg_allocator) = &self.cmg_allocator {
            cmg_allocator.validate()?;
        }
        if let Some(momentum_manager) = &self.momentum_manager {
            momentum_manager.validate()?;
        }
        Ok(())
    }
}

/// Validated executable input for one closed-loop RPO component run.
///
/// Internal compiler vocabulary for one RPO component lane. Public callers use
/// the unified spacecraft-centric simulation API.
#[derive(Debug, Clone)]
pub(crate) struct RpoComponentRunRequest {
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
    /// Master determinism seed (all RNG substreams derive from it).
    pub seed: u64,
}

impl RpoComponentRunRequest {
    /// Compile the shared validated control policy consumed by both request
    /// validation and the private RPO compiler.
    pub(crate) fn fsw_control_spec(&self) -> LeibnizResult<FswControlSpec> {
        FswControlSpec::compile(
            &self.chaser.rigid_body,
            FswControlInputs {
                control_dt_s: self.control_dt_s,
                tick_count: self.tick_count,
                estimator: &self.chaser.estimator,
                sensors: &self.chaser.sensors,
                environment: &self.chaser.environment,
                controller: &self.chaser.controller,
                allocator: &self.chaser.allocator,
                slew: self.chaser.slew.as_ref(),
                cmg_allocator: self.chaser.cmg_allocator.as_ref(),
                momentum_manager: self.chaser.momentum_manager.as_ref(),
                seed: self.seed,
            },
            "rpo component-run request",
        )
    }
}

impl Validatable for RpoComponentRunRequest {
    fn validate(self) -> LeibnizResult<Validated<Self>> {
        self.target.validate()?;
        self.chaser.validate()?;
        let fsw = self.fsw_control_spec()?;
        fsw.validate_time_grid(self.t_start_s, "rpo component-run request")?;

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
                        "rpo component-run request: safety condition '{}' declares \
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
                    "rpo component-run request: safety.passive_abort declares the \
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
                    "rpo component-run request: docking is configured but \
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
                "rpo component-run request: burn_model RcsFinite requires \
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
                "rpo component-run request: a phase declares SunPointing attitude \
                 guidance but chaser.environment.sun is None",
            ));
        }
        // Port-consuming attitude guidance pairing: PortAlignment anywhere
        // in the phase list needs the target's docking-port geometry (the
        // run loop hands it to the guidance-target slot every tick, and
        // `PortAlignment::reference` fails without it — reject at the
        // request boundary instead of at the phase's first mid-run tick).
        if self.target.port.is_none()
            && let Some(index) = self.phases.iter().position(|phase| {
                matches!(phase.attitude, GuidanceModeConfig::PortAlignment { .. })
            })
        {
            return Err(LeibnizError::validation(format!(
                "rpo component-run request: phase {index} ('{}') declares \
                 PortAlignment attitude guidance but target.port is None — \
                 port alignment needs the target docking-port geometry",
                self.phases[index].name,
            )));
        }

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
                        "rpo component-run request: phase {index} ('{}') declares \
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

        // The elliptical-target guard for the CW mean motion: vis-viva must
        // give a positive finite semi-major axis (prepare recomputes the
        // same quantity; rejecting here names the request fields).
        let radius_km = norm3(self.target.r0_km);
        let speed_sq = dot3(self.target.v0_km_s, self.target.v0_km_s);
        let inv_sma = 2.0 / radius_km - speed_sq / self.target.mu_km3_s2;
        if !inv_sma.is_finite() || inv_sma <= 0.0 {
            return Err(LeibnizError::validation(format!(
                "rpo component-run request: the target orbit is not elliptical \
                 (vis-viva 2/r - v^2/mu = {inv_sma} 1/km must be positive \
                 finite) — the CW guidance model needs a well-defined mean \
                 motion",
            )));
        }

        Ok(Validated::new(self))
    }
}
