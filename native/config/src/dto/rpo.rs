//! The single RPO component transport schema. RPO no longer has a public
//! standalone simulation operation; JSON RPO component blocks embedded under
//! unified `simulate.spacecraft[]` entries and Python builder specs are
//! lowered through this module and nowhere else.
//!
//! House rules (mirroring `dto/adcs.rs`): DTOs derive `Deserialize` with
//! `deny_unknown_fields`, do only string/shape parsing, and delegate ALL
//! structural validation to core validated constructors; serde never leaks
//! into `native-core`. Every lowering function takes a JSON-pointer path
//! and wraps failures with [`CliError::at`].
//!
//! FROZEN conventions: scalar-first Hamilton quaternion `[qw, qx, qy, qz]`,
//! body-to-inertial; translational km, km/s; rotational SI; target LVLH
//! frame rows R/S/W, relative order `[x, y, z, vx, vy, vz]`.
//!
//! Shape notes:
//! - The chaser is ALWAYS coupled orbit+attitude 6DOF (the impulsive burn
//!   executor mutates the translational velocity block), so this schema has
//!   no attitude-only arm — the initial chaser state is RELATIVE to the
//!   target in target LVLH and the truth base derives from the frozen
//!   single-mu decision (`target.mu_km3_s2`).
//! - The FSW block reuses the ADCS component sub-DTOs but has NO guidance
//!   timeline: per-phase attitude modes come from `phases[i].attitude`.

use native_core::{
    adcs::AocsEnvironmentSpec,
    dynamics::{
        attitude::{ActuatorSuiteSpec, RigidBodySpec},
        rpo::{
            CaptureCriteria, KeepOutZoneShape, NoisyRangeBearingConfig, PassiveAbortConfig,
            RelativeNavConfig, RpoAbortPolicy, RpoBurnModelConfig, RpoChaserConfig,
            RpoComponentRunRequest, RpoDockingConfig, RpoExitRule, RpoPhaseSpec,
            RpoTargetAttitudeConfig, RpoTargetConfig, SafetyConditionSpec, SafetyConfig,
            ScriptedAttitudeMode, TranslationalGuidanceConfig, ViolationPolicy,
        },
    },
    mission::spacecraft::{DockingPort, PhysicalProperties},
    runtime::rigid_body_layout::RigidBodyLayout,
    simulation::{RpoComponentConfig, RpoSpacecraftConfig, RpoTargetSource, SimulatedObjectId},
};
use serde::Deserialize;
use serde_json::Value;

use crate::{
    dto::{
        adcs::{
            AllocatorDto, CmgSteeringDto, ComponentRunDto, ControllerDto, EnvironmentDto,
            EstimatorDto, GuidanceModeDto, MagneticFieldDto, MomentumManagerDto, SlewDto,
            TorqueConfigDto, attitude_subsystem_into_core, environment_into_core,
            fsw_common_into_core, guidance_mode_into_core, magnetorquer_field_pairing_check,
            optional_magnetic_field_into_core, rcs_into_core, sensor_suite_into_core,
            torque_into_core, wheel_gimbal_u8_guard,
        },
        spacecraft::SpacecraftDto,
    },
    error::CliError,
};

// ── Top-level spec ───────────────────────────────────────────────────────────

/// Full RPO mirror DTO used by the RPO component builder.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct RpoComponentDto {
    /// Target vehicle: two-body orbit, scripted attitude, optional port.
    pub target: RpoTargetDto,
    /// Chaser vehicle: spacecraft + initial relative state + FSW stack.
    pub chaser: RpoChaserDto,
    /// Declarative RPO phases, in order (at least one).
    pub phases: Vec<RpoPhaseDto>,
    /// Run-level abort policy; defaults to no budget and terminate-on-abort.
    #[serde(default)]
    pub abort: Option<RpoAbortDto>,
    /// Relative navigation configuration; defaults to truth passthrough.
    #[serde(default)]
    pub navigation: Option<RpoNavigationDto>,
    /// M10 safety block (keep-out zones, corridors, closing-rate
    /// envelopes, range crossings, passive-abort screening); absent means
    /// no conditions and no screen (the M9 behavior exactly).
    #[serde(default)]
    pub safety: Option<SafetyDto>,
    /// M10 docking capture block (chaser port plus capture criteria);
    /// absent disables capture detection (the M9 behavior).
    #[serde(default)]
    pub docking: Option<DockingDto>,
    /// M10 burn realization model; absent means impulsive (the M9
    /// behavior exactly).
    #[serde(default)]
    pub burn_model: Option<BurnModelDto>,
    /// Run controls (span, integrator, seed) for the standalone RPO request.
    pub run: RpoRunDto,
}

/// Run controls for the standalone RPO component request (start time, tick
/// count, integrator, seed). Formerly reused `dto/adcs.rs::RunDto`, which was
/// removed when the ADCS component lost its standalone run path (K3); the RPO
/// standalone path keeps its own copy of this shape until the K4 cutover.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct RpoRunDto {
    /// Simulation start time, seconds.
    #[serde(default)]
    pub t_start_s: f64,
    /// Number of control ticks to run.
    pub tick_count: usize,
    /// Truth-segment integrator configuration; defaults to
    /// `RpoComponentRunRequest::default_integrator()` (dop853, rtol 1e-10,
    /// atol 1e-12).
    #[serde(default)]
    pub integrator: Option<crate::dto::options::IntegratorConfigDto>,
    /// Master determinism seed (all RNG substreams derive from it).
    pub seed: u64,
}

/// RPO component block embedded under one unified `simulate.spacecraft[]`
/// chaser object. The chaser spacecraft hardware model comes from the
/// parent object; target, relative state, guidance, safety, and run controls
/// remain RPO-local.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct EmbeddedRpoComponentDto {
    /// Target object resolved from the same unified simulation spec.
    pub target: RpoComponentTargetDto,
    /// Chaser vehicle state and FSW stack, excluding spacecraft hardware.
    pub chaser: RpoChaserComponentDto,
    /// Declarative RPO phases, in order (at least one).
    pub phases: Vec<RpoPhaseDto>,
    /// Run-level abort policy; defaults to no budget and terminate-on-abort.
    #[serde(default)]
    pub abort: Option<RpoAbortDto>,
    /// Relative navigation configuration; defaults to truth passthrough.
    #[serde(default)]
    pub navigation: Option<RpoNavigationDto>,
    /// M10 safety block.
    #[serde(default)]
    pub safety: Option<SafetyDto>,
    /// M10 docking capture block.
    #[serde(default)]
    pub docking: Option<DockingDto>,
    /// M10 burn realization model; absent means impulsive.
    #[serde(default)]
    pub burn_model: Option<BurnModelDto>,
    /// Run controls. Start time comes from the parent simulation clock.
    pub run: ComponentRunDto,
}

// ── Target ───────────────────────────────────────────────────────────────────

/// Target reference for an embedded unified-simulation RPO component.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct RpoComponentTargetDto {
    /// Simulation object id for the target spacecraft.
    pub object_id: String,
    /// Central-body gravitational parameter, km^3/s^2.
    pub mu_km3_s2: f64,
    /// Optional scripted target attitude. When absent, the target object state
    /// drives the default attitude source.
    #[serde(default)]
    pub attitude: Option<TargetAttitudeDto>,
    /// Optional target docking-port name sourced from the target object model.
    #[serde(default)]
    pub docking_port_name: Option<String>,
}

/// Target vehicle configuration.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct RpoTargetDto {
    /// Central-body gravitational parameter, km^3/s^2 (the frozen
    /// single-mu decision: this ONE value drives the target truth, the
    /// chaser truth base, and the CW guidance model).
    pub mu_km3_s2: f64,
    /// Target initial inertial position, km.
    pub r0_km: [f64; 3],
    /// Target initial inertial velocity, km/s.
    pub v0_km_s: [f64; 3],
    /// Scripted target attitude profile.
    pub attitude: TargetAttitudeDto,
    /// Target docking port (required by port-alignment guidance).
    #[serde(default)]
    pub port: Option<DockingPortDto>,
}

/// Scripted target attitude profile (mirrors
/// `rpo/target_ephemeris.rs::ScriptedAttitudeMode`; the sun-pointing
/// variant is deferred to the environment-resolution milestone).
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum TargetAttitudeDto {
    /// Hold the target LVLH frame.
    LvlhHold,
    /// Hold a fixed inertial attitude.
    InertialHold {
        /// Held body-to-inertial quaternion, scalar-first Hamilton.
        q_bi: [f64; 4],
    },
    /// Constant-rate spin about a fixed body axis.
    Spin {
        /// Attitude at `t0_s`, scalar-first Hamilton body-to-inertial.
        q0_bi: [f64; 4],
        /// Spin axis in the body frame (unit).
        axis_b: [f64; 3],
        /// Spin rate, rad/s.
        rate_rad_s: f64,
        /// Reference time for `q0_bi`, s.
        t0_s: f64,
    },
}

/// Docking port fixed to the target body frame (mirrors
/// `mission/spacecraft.rs::DockingPort`).
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct DockingPortDto {
    /// Port name.
    pub name: String,
    /// Port position in the body frame, meters (SI).
    pub position_b_m: [f64; 3],
    /// Outward approach axis in the body frame (unit).
    pub boresight_b: [f64; 3],
    /// Roll-reference direction in the body frame (unit, orthogonal to
    /// the boresight).
    pub reference_b: [f64; 3],
}

// ── Chaser ───────────────────────────────────────────────────────────────────

/// Chaser vehicle configuration: spacecraft (with the required `attitude`
/// subsystem), initial state relative to the target, disturbance torques,
/// and the FSW stack (reused ADCS component shapes).
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct RpoChaserDto {
    /// Spacecraft description; the RPO component requires the `attitude`
    /// subsystem block to be present.
    pub spacecraft: SpacecraftDto,
    /// Initial chaser state relative to the target plus attitude.
    pub initial_state: ChaserInitialStateDto,
    /// Carry a live mass state on the coupled truth: sets the layout's
    /// `has_mass` and seeds `mass0_kg = spacecraft.mass_kg` (the ONLY mass
    /// source in this schema, mirroring the ADCS component `carry_mass`
    /// rule); required for an RCS suite (mass flow coupling).
    #[serde(default)]
    pub carry_mass: bool,
    /// Environmental disturbance torque configurations (reused ADCS
    /// component shape).
    #[serde(default)]
    pub torques: Vec<TorqueConfigDto>,
    /// TRUTH-side magnetic field the magnetorquers physically actuate
    /// against; required exactly when magnetorquers are declared.
    #[serde(default)]
    pub truth_magnetic_field: Option<MagneticFieldDto>,
    /// FSW-side AOCS environment (what the flight software believes);
    /// defaults to no sun, no field, no eclipse.
    #[serde(default)]
    pub environment: Option<EnvironmentDto>,
    /// Flight-software configuration (reused ADCS component sub-shapes;
    /// NO guidance timeline — the RPO sequencer drives per-phase attitude
    /// modes from `phases[i].attitude`).
    pub fsw: RpoFswDto,
}

/// Chaser block embedded in unified `simulate`: the spacecraft hardware is
/// inherited from the parent object.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct RpoChaserComponentDto {
    /// Environmental disturbance torque configurations.
    #[serde(default)]
    pub torques: Vec<TorqueConfigDto>,
    /// TRUTH-side magnetic field the magnetorquers physically actuate
    /// against; required exactly when magnetorquers are declared.
    #[serde(default)]
    pub truth_magnetic_field: Option<MagneticFieldDto>,
    /// FSW-side AOCS environment.
    #[serde(default)]
    pub environment: Option<EnvironmentDto>,
    /// Flight-software configuration.
    pub fsw: RpoFswDto,
}

/// Initial chaser state: translational RELATIVE to the target in target
/// LVLH (frozen order `[x, y, z, vx, vy, vz]`, km and km/s) plus the
/// initial truth attitude.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct ChaserInitialStateDto {
    /// Initial position relative to the target, target LVLH, km.
    pub r0_lvlh_km: [f64; 3],
    /// Initial velocity relative to the target, target LVLH, km/s.
    pub v0_lvlh_km_s: [f64; 3],
    /// Initial body-to-inertial quaternion, scalar-first Hamilton.
    pub q0_bi: [f64; 4],
    /// Initial body angular rate, rad/s.
    pub omega0_b_rad_s: [f64; 3],
    /// Initial stored wheel momenta, N*m*s, one per wheel; defaults to
    /// zeros sized to the declared wheel count.
    #[serde(default)]
    pub wheel_momenta0_nms: Option<Vec<f64>>,
}

/// Chaser flight-software configuration: the ADCS component FSW surface
/// minus the guidance timeline (per-phase attitude modes live on the
/// phases) — mirrors `RpoChaserConfig` field-for-field.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct RpoFswDto {
    /// Control tick length, seconds.
    pub control_dt_s: f64,
    /// Attitude estimator configuration.
    pub estimator: EstimatorDto,
    /// Attitude controller configuration.
    pub controller: ControllerDto,
    /// Wheel torque allocator configuration; defaults to no null-space
    /// momentum unloading.
    #[serde(default)]
    pub allocator: Option<AllocatorDto>,
    /// Eigenaxis slew shaping applied on guidance mode transitions.
    #[serde(default)]
    pub slew: Option<SlewDto>,
    /// CMG steering allocator (selects the CMG cluster as the primary
    /// torque actuator). Canonical field name shared with the
    /// ADCS component FSW surface (mirrors the core `CmgSteeringConfig`).
    #[serde(default)]
    pub cmg_steering: Option<CmgSteeringDto>,
    /// Wheel momentum manager (MTQ/RCS desaturation).
    #[serde(default)]
    pub momentum_manager: Option<MomentumManagerDto>,
}

// ── Phases ───────────────────────────────────────────────────────────────────

/// One declarative RPO phase.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct RpoPhaseDto {
    /// Human-readable phase name (unique within the sequence).
    pub name: String,
    /// Translational guidance active during the phase.
    pub translational: TranslationalGuidanceDto,
    /// Attitude guidance mode active during the phase (REUSED
    /// ADCS component shape, `dto/adcs.rs::GuidanceModeDto`, including
    /// the M9 `target_pointing` / `port_alignment` variants).
    pub attitude: GuidanceModeDto,
    /// Exit rules; the phase exits when ANY rule is satisfied. Empty means
    /// the phase never exits on its own (timeout/abort ends the run).
    #[serde(default)]
    pub exit: Vec<ExitRuleDto>,
    /// Optional phase timeout, seconds: exceeding it without an exit rule
    /// firing routes through the abort policy.
    #[serde(default)]
    pub max_duration_s: Option<f64>,
}

/// Translational guidance configuration (mirrors
/// `rpo/guidance.rs::TranslationalGuidanceConfig`).
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum TranslationalGuidanceDto {
    /// No translational actuation.
    Coast,
    /// Station-keep at a fixed LVLH hold point.
    HoldPoint {
        /// Hold position in target LVLH, km.
        position_lvlh_km: [f64; 3],
        /// Interval between station-keeping correction impulses, s.
        correction_period_s: f64,
    },
    /// CW two-impulse transfer to a hold point.
    TransferToHold {
        /// Transfer destination in target LVLH, km.
        target_lvlh_km: [f64; 3],
        /// Transfer time of flight, s.
        transfer_time_s: f64,
        /// Re-target with a mid-course correction impulse.
        #[serde(default)]
        midcourse_correction: bool,
    },
    /// Hablani multi-impulse glideslope approach.
    GlideslopeImpulsive {
        /// Approach destination in target LVLH, km.
        target_lvlh_km: [f64; 3],
        /// Initial range rate, km/s (negative closes).
        rho_dot_0_km_s: f64,
        /// Arrival range rate, km/s (negative closes).
        rho_dot_t_km_s: f64,
        /// Number of impulses along the glideslope (at least 2).
        impulse_count: usize,
    },
    /// Continuous (velocity-setpoint) glideslope approach.
    GlideslopeContinuous {
        /// Approach destination in target LVLH, km.
        target_lvlh_km: [f64; 3],
        /// Initial range rate, km/s (negative closes).
        rho_dot_0_km_s: f64,
        /// Arrival range rate, km/s (negative closes).
        rho_dot_t_km_s: f64,
    },
    /// Corridor approach along a piecewise closing-rate-vs-range profile.
    ProfiledApproach {
        /// Approach destination in target LVLH, km.
        target_lvlh_km: [f64; 3],
        /// Profile knots `[range_km, closing_rate_km_s]`, strictly
        /// decreasing in range.
        knots: Vec<[f64; 2]>,
    },
    /// Football/safety-ellipse fly-around of the target.
    FlyAround {
        /// Along-track semi-axis of the 2x1 CW football ellipse, km.
        amplitude_km: f64,
    },
    /// Open-loop retreat along a fixed LVLH direction.
    Retreat {
        /// Retreat direction in target LVLH (unit).
        direction_lvlh: [f64; 3],
        /// Retreat rate, km/s (positive opens).
        rate_km_s: f64,
    },
}

/// Phase exit rule (mirrors `rpo/sequencer.rs::RpoExitRule`).
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum ExitRuleDto {
    /// Exit when the target range drops below `range_km`.
    RangeBelow {
        /// Range threshold, km.
        range_km: f64,
    },
    /// Exit when the target range rises above `range_km`.
    RangeAbove {
        /// Range threshold, km.
        range_km: f64,
    },
    /// Exit after `duration_s` seconds inside the phase.
    ElapsedInPhase {
        /// In-phase dwell, seconds.
        duration_s: f64,
    },
    /// Exit after dwelling `hold_s` seconds continuously inside an LVLH
    /// box below a relative-speed ceiling.
    HoldBox {
        /// Box center in target LVLH, km.
        center_lvlh_km: [f64; 3],
        /// Box half extents in target LVLH, km (each positive).
        half_extents_km: [f64; 3],
        /// Relative-speed ceiling inside the box, km/s.
        max_speed_km_s: f64,
        /// Required continuous dwell inside the box, seconds.
        hold_s: f64,
    },
}

// ── Abort / navigation ───────────────────────────────────────────────────────

/// Run-level abort policy (mirrors `rpo/sequencer.rs::RpoAbortPolicy`).
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct RpoAbortDto {
    /// Hard cap on the total commanded delta-v, km/s; `None` disables the
    /// budget check.
    #[serde(default)]
    pub dv_budget_km_s: Option<f64>,
    /// Index of the phase entered on an abort trigger; `None` means abort
    /// triggers terminate the run instead.
    #[serde(default)]
    pub abort_phase_index: Option<usize>,
}

/// Relative navigation configuration (mirrors
/// `rpo/navigation.rs::RelativeNavConfig`).
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum RpoNavigationDto {
    /// Truth passthrough.
    Truth,
    /// Noisy range/bearing measurement model (M10; mirrors
    /// `rpo/navigation.rs::NoisyRangeBearingConfig`).
    NoisyRangeBearing {
        /// Range noise 1-sigma, km.
        sigma_range_km: f64,
        /// Range-rate noise 1-sigma, km/s.
        sigma_range_rate_km_s: f64,
        /// Bearing noise 1-sigma per transverse angle, rad (small-angle
        /// model; must stay below 0.5 rad).
        sigma_bearing_rad: f64,
        /// Constant range bias, km; defaults to 0.
        #[serde(default)]
        bias_range_km: f64,
        /// Constant range-rate bias, km/s; defaults to 0.
        #[serde(default)]
        bias_range_rate_km_s: f64,
        /// Maximum sensing range, km: above it the estimate degrades to
        /// the truth passthrough.
        max_range_km: f64,
    },
}

// ── Safety / docking / burn model (M10) ──────────────────────────────────────

/// What the safety monitor does when a condition's margin crosses zero
/// (mirrors `rpo/safety.rs::ViolationPolicy`).
#[derive(Debug, Clone, Copy, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(rename_all = "snake_case")]
pub enum ViolationPolicyDto {
    /// Record a safety event and keep running.
    Log,
    /// Force the sequencer into the declared abort routing.
    Abort,
    /// Terminate the run with the `koz_violation` outcome.
    Terminate,
}

/// Serde default for informational range crossings ([`ViolationPolicyDto::Log`]).
fn default_log_policy() -> ViolationPolicyDto {
    ViolationPolicyDto::Log
}

/// Keep-out zone geometry, target-centered in target LVLH axes (mirrors
/// `rpo/safety.rs::KeepOutZoneShape`).
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum KozShapeDto {
    /// Sphere around the target.
    Sphere {
        /// Keep-out radius, km (positive finite).
        radius_km: f64,
    },
    /// Axis-aligned ellipsoid in target LVLH axes.
    Ellipsoid {
        /// Semi-axes along LVLH `[x, y, z]`, km (each positive finite).
        semi_axes_km: [f64; 3],
    },
}

/// One declarative safety condition (mirrors
/// `rpo/safety.rs::SafetyConditionSpec`).
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum SafetyConditionDto {
    /// Keep-out zone the chaser must stay OUTSIDE (id `koz[i]`).
    KeepOutZone {
        /// Zone geometry.
        shape: KozShapeDto,
        /// What a violation does.
        policy: ViolationPolicyDto,
    },
    /// Approach-corridor cone containment inside an activation range
    /// (id `corridor[i]`).
    ApproachCorridor {
        /// Corridor axis in target LVLH (unit, away from the target).
        axis_lvlh: [f64; 3],
        /// Cone half angle, rad (open interval (0, pi/2)).
        half_angle_rad: f64,
        /// The corridor constrains only inside this range, km.
        applies_within_range_km: f64,
        /// What a violation does.
        policy: ViolationPolicyDto,
    },
    /// Closing-rate envelope: max closing rate vs range, piecewise linear
    /// (id `closing_rate[i]`).
    ClosingRateEnvelope {
        /// Envelope knots `[range_km, max_closing_rate_km_s]`, strictly
        /// increasing in range, rates positive finite.
        knots: Vec<[f64; 2]>,
        /// What a violation does.
        policy: ViolationPolicyDto,
    },
    /// Informational range crossing (id `range_crossing[i]`); the policy
    /// must be `log` (core validation rejects anything else) and defaults
    /// to it.
    RangeCrossing {
        /// Crossing threshold range, km (positive finite).
        range_km: f64,
        /// Crossing direction: `-1` inbound, `1` outbound, `0` either.
        direction: i32,
        /// Must be `log`; defaults to `log`.
        #[serde(default = "default_log_policy")]
        policy: ViolationPolicyDto,
    },
}

/// Passive-abort CW screening (mirrors `rpo/safety.rs::PassiveAbortConfig`).
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct PassiveAbortDto {
    /// Screening horizon, seconds (positive finite).
    pub horizon_s: f64,
    /// Number of CW coast samples over the horizon (2 to 10 000).
    pub sample_count: usize,
    /// What a predicted violation does.
    pub policy: ViolationPolicyDto,
}

/// Run-level safety block (mirrors `rpo/safety.rs::SafetyConfig`); the
/// empty default reproduces the M9 behavior exactly.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct SafetyDto {
    /// Declarative safety conditions, in declaration order.
    #[serde(default)]
    pub conditions: Vec<SafetyConditionDto>,
    /// Optional passive-abort CW screening (requires at least one
    /// keep-out zone condition).
    #[serde(default)]
    pub passive_abort: Option<PassiveAbortDto>,
}

/// Capture box and hold-time criteria (mirrors
/// `rpo/docking.rs::CaptureCriteria`; all limits INCLUSIVE, SI meters /
/// m/s / rad).
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct CaptureCriteriaDto {
    /// Maximum port-to-port axial offset along the target port boresight,
    /// meters.
    pub max_axial_offset_m: f64,
    /// Maximum lateral offset perpendicular to the target port boresight,
    /// meters.
    pub max_lateral_offset_m: f64,
    /// Minimum closing rate, m/s (may be zero or negative).
    pub min_closing_rate_m_s: f64,
    /// Maximum closing rate, m/s.
    pub max_closing_rate_m_s: f64,
    /// Maximum boresight misalignment, rad.
    pub max_misalignment_rad: f64,
    /// Maximum roll error magnitude about the target port boresight, rad.
    pub max_roll_error_rad: f64,
    /// Maximum relative angular rate magnitude, rad/s.
    pub max_relative_rate_rad_s: f64,
    /// Required continuous hold inside the capture box, seconds.
    pub hold_time_s: f64,
}

/// Docking capture block (mirrors `rpo/docking.rs::RpoDockingConfig`): the
/// CHASER port (the target port lives on `target.port`, REUSING the same
/// [`DockingPortDto`] shape) plus the capture criteria.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct DockingDto {
    /// Chaser docking port (body frame, SI meters lever arm).
    pub chaser_port: DockingPortDto,
    /// Capture box and hold-time criteria.
    pub criteria: CaptureCriteriaDto,
}

/// Burn realization model (mirrors `rpo/rcs_burns.rs::RpoBurnModelConfig`).
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum BurnModelDto {
    /// Ideal instantaneous delta-v at a tick boundary (M9 behavior).
    Impulsive,
    /// Finite burn through the RCS thruster set and the TRUE attitude.
    RcsFinite {
        /// Maximum burn length, control ticks (1 to 100 000).
        max_burn_ticks: usize,
        /// Maximum angle between the commanded and the realizable thrust
        /// direction, rad (open interval (0, pi/2)).
        direction_tolerance_rad: f64,
    },
}

// ── RPO-specific lowering ────────────────────────────────────────────────────

/// Lower a [`ViolationPolicyDto`] (pure data).
fn policy_into_core(dto: ViolationPolicyDto) -> ViolationPolicy {
    match dto {
        ViolationPolicyDto::Log => ViolationPolicy::Log,
        ViolationPolicyDto::Abort => ViolationPolicy::Abort,
        ViolationPolicyDto::Terminate => ViolationPolicy::Terminate,
    }
}

/// Lower a [`KozShapeDto`] (pure data; validated by the caller).
fn koz_shape_into_core(dto: &KozShapeDto) -> KeepOutZoneShape {
    match dto {
        KozShapeDto::Sphere { radius_km } => KeepOutZoneShape::Sphere {
            radius_km: *radius_km,
        },
        KozShapeDto::Ellipsoid { semi_axes_km } => KeepOutZoneShape::Ellipsoid {
            semi_axes_km: *semi_axes_km,
        },
    }
}

/// Lower a [`SafetyConditionDto`] (pure data; validated at the condition
/// path by the caller).
fn safety_condition_into_core(dto: &SafetyConditionDto) -> SafetyConditionSpec {
    match dto {
        SafetyConditionDto::KeepOutZone { shape, policy } => SafetyConditionSpec::KeepOutZone {
            shape: koz_shape_into_core(shape),
            policy: policy_into_core(*policy),
        },
        SafetyConditionDto::ApproachCorridor {
            axis_lvlh,
            half_angle_rad,
            applies_within_range_km,
            policy,
        } => SafetyConditionSpec::ApproachCorridor {
            axis_lvlh: *axis_lvlh,
            half_angle_rad: *half_angle_rad,
            applies_within_range_km: *applies_within_range_km,
            policy: policy_into_core(*policy),
        },
        SafetyConditionDto::ClosingRateEnvelope { knots, policy } => {
            SafetyConditionSpec::ClosingRateEnvelope {
                knots: knots.iter().map(|knot| (knot[0], knot[1])).collect(),
                policy: policy_into_core(*policy),
            }
        }
        SafetyConditionDto::RangeCrossing {
            range_km,
            direction,
            policy,
        } => SafetyConditionSpec::RangeCrossing {
            range_km: *range_km,
            direction: *direction,
            policy: policy_into_core(*policy),
        },
    }
}

/// Lower a [`TargetAttitudeDto`] (pure data; validated by the caller).
fn target_attitude_into_core(dto: &TargetAttitudeDto) -> ScriptedAttitudeMode {
    match dto {
        TargetAttitudeDto::LvlhHold => ScriptedAttitudeMode::LvlhHold,
        TargetAttitudeDto::InertialHold { q_bi } => {
            ScriptedAttitudeMode::InertialHold { q_bi: *q_bi }
        }
        TargetAttitudeDto::Spin {
            q0_bi,
            axis_b,
            rate_rad_s,
            t0_s,
        } => ScriptedAttitudeMode::Spin {
            q0_bi: *q0_bi,
            axis_b: *axis_b,
            rate_rad_s: *rate_rad_s,
            t0_s: *t0_s,
        },
    }
}

/// Lower a [`TranslationalGuidanceDto`] (pure data; validated at the phase
/// path by the caller).
fn translational_into_core(dto: &TranslationalGuidanceDto) -> TranslationalGuidanceConfig {
    match dto {
        TranslationalGuidanceDto::Coast => TranslationalGuidanceConfig::Coast,
        TranslationalGuidanceDto::HoldPoint {
            position_lvlh_km,
            correction_period_s,
        } => TranslationalGuidanceConfig::HoldPoint {
            position_lvlh_km: *position_lvlh_km,
            correction_period_s: *correction_period_s,
        },
        TranslationalGuidanceDto::TransferToHold {
            target_lvlh_km,
            transfer_time_s,
            midcourse_correction,
        } => TranslationalGuidanceConfig::TransferToHold {
            target_lvlh_km: *target_lvlh_km,
            transfer_time_s: *transfer_time_s,
            midcourse_correction: *midcourse_correction,
        },
        TranslationalGuidanceDto::GlideslopeImpulsive {
            target_lvlh_km,
            rho_dot_0_km_s,
            rho_dot_t_km_s,
            impulse_count,
        } => TranslationalGuidanceConfig::GlideslopeImpulsive {
            target_lvlh_km: *target_lvlh_km,
            rho_dot_0_km_s: *rho_dot_0_km_s,
            rho_dot_t_km_s: *rho_dot_t_km_s,
            impulse_count: *impulse_count,
        },
        TranslationalGuidanceDto::GlideslopeContinuous {
            target_lvlh_km,
            rho_dot_0_km_s,
            rho_dot_t_km_s,
        } => TranslationalGuidanceConfig::GlideslopeContinuous {
            target_lvlh_km: *target_lvlh_km,
            rho_dot_0_km_s: *rho_dot_0_km_s,
            rho_dot_t_km_s: *rho_dot_t_km_s,
        },
        TranslationalGuidanceDto::ProfiledApproach {
            target_lvlh_km,
            knots,
        } => TranslationalGuidanceConfig::ProfiledApproach {
            target_lvlh_km: *target_lvlh_km,
            knots: knots.iter().map(|knot| (knot[0], knot[1])).collect(),
        },
        TranslationalGuidanceDto::FlyAround { amplitude_km } => {
            TranslationalGuidanceConfig::FlyAround {
                amplitude_km: *amplitude_km,
            }
        }
        TranslationalGuidanceDto::Retreat {
            direction_lvlh,
            rate_km_s,
        } => TranslationalGuidanceConfig::Retreat {
            direction_lvlh: *direction_lvlh,
            rate_km_s: *rate_km_s,
        },
    }
}

/// Lower an [`ExitRuleDto`] (pure data; validated at the rule path by the
/// caller).
fn exit_rule_into_core(dto: &ExitRuleDto) -> RpoExitRule {
    match dto {
        ExitRuleDto::RangeBelow { range_km } => RpoExitRule::RangeBelow {
            range_km: *range_km,
        },
        ExitRuleDto::RangeAbove { range_km } => RpoExitRule::RangeAbove {
            range_km: *range_km,
        },
        ExitRuleDto::ElapsedInPhase { duration_s } => RpoExitRule::ElapsedInPhase {
            duration_s: *duration_s,
        },
        ExitRuleDto::HoldBox {
            center_lvlh_km,
            half_extents_km,
            max_speed_km_s,
            hold_s,
        } => RpoExitRule::HoldBox {
            center_lvlh_km: *center_lvlh_km,
            half_extents_km: *half_extents_km,
            max_speed_km_s: *max_speed_km_s,
            hold_s: *hold_s,
        },
    }
}

// ── Lowering entry points ────────────────────────────────────────────────────

/// Lower a deserialized [`RpoComponentDto`] into a core
/// [`RpoComponentRunRequest`].
///
/// Lowering only: the request's own `Validatable::validate` runs in the
/// operation's validate/run paths; the unified simulation engine revalidates
/// the RPO component request while preparing its lane.
pub fn rpo_request_from_dto(dto: RpoComponentDto) -> Result<RpoComponentRunRequest, CliError> {
    // ── Target ──
    let attitude =
        RpoTargetAttitudeConfig::Scripted(target_attitude_into_core(&dto.target.attitude));
    attitude
        .validate()
        .map_err(|e| CliError::from(e).at("/spec/target/attitude"))?;
    let port = dto
        .target
        .port
        .as_ref()
        .map(|port| {
            DockingPort::new(
                port.name.clone(),
                port.position_b_m,
                port.boresight_b,
                port.reference_b,
            )
            .map_err(|e| CliError::from(e).at("/spec/target/port"))
        })
        .transpose()?;
    let target = RpoTargetConfig {
        mu_km3_s2: dto.target.mu_km3_s2,
        r0_km: dto.target.r0_km,
        v0_km_s: dto.target.v0_km_s,
        attitude,
        port,
    };
    target
        .validate()
        .map_err(|e| CliError::from(e).at("/spec/target"))?;

    // ── Chaser spacecraft / attitude hardware ──
    // The spacecraft's physical properties lower through the core validated
    // constructor exactly as unified simulation spacecraft lowering does; the
    // constructed value is discarded (carry_mass reads mass_kg below), but the
    // validation GATE must be consistent across every component sharing the one
    // `SpacecraftDto`.
    PhysicalProperties::new(
        dto.chaser.spacecraft.mass_kg,
        dto.chaser.spacecraft.area_m2,
        dto.chaser.spacecraft.cd,
        dto.chaser.spacecraft.cr,
    )
    .map_err(|e| CliError::from(e).at("/spec/chaser/spacecraft"))?;
    let attitude = dto.chaser.spacecraft.attitude.as_ref().ok_or_else(|| {
        CliError::validation(
            "RPO component requires chaser.spacecraft.attitude (mass properties \
             plus actuator/sensor hardware specs)",
        )
        .at("/spec/chaser/spacecraft")
    })?;
    let attitude_path = "/spec/chaser/spacecraft/attitude";

    // Attitude hardware through the shared core-validated subsystem lowering
    // (the SAME path `adcs_request_from_dto` takes), then the RCS system.
    let subsystem = attitude_subsystem_into_core(attitude, attitude_path)?;
    let rcs = attitude
        .rcs
        .as_ref()
        .map(|rcs| rcs_into_core(rcs, attitude_path))
        .transpose()?;

    let wheel_count = subsystem.reaction_wheels().len();
    let gimbal_count = subsystem.cmgs().len();
    let (wheel_count_u8, gimbal_count_u8) =
        wheel_gimbal_u8_guard(wheel_count, gimbal_count, "RPO component", attitude_path)?;

    // The chaser truth is ALWAYS coupled orbit+attitude 6DOF; carry_mass
    // seeds the live mass state from `spacecraft.mass_kg` (the ONLY mass
    // source in this schema).
    let layout = RigidBodyLayout::new(true, dto.chaser.carry_mass, wheel_count_u8, gimbal_count_u8)
        .map_err(|e| CliError::from(e).at("/spec/chaser"))?;
    let mass0_kg = dto
        .chaser
        .carry_mass
        .then_some(dto.chaser.spacecraft.mass_kg);

    // Truth-side magnetic field pairing surfaced at the field's own path
    // (the actuator-suite validation enforces the same rule with a
    // suite-relative message). Shared with the ADCS component.
    let truth_magnetic_field = magnetorquer_field_pairing_check(
        !subsystem.magnetorquers().is_empty(),
        dto.chaser.truth_magnetic_field.as_ref(),
        "chaser.spacecraft.attitude",
        "chaser.truth_magnetic_field",
        "/spec/chaser/truth_magnetic_field",
    )?;

    let mut torques = Vec::with_capacity(dto.chaser.torques.len());
    for (index, torque) in dto.chaser.torques.iter().enumerate() {
        torques.push(torque_into_core(
            torque,
            &format!("/spec/chaser/torques/{index}"),
        )?);
    }

    let environment = match &dto.chaser.environment {
        Some(environment) => environment_into_core(environment, "/spec/chaser/environment")?,
        None => AocsEnvironmentSpec {
            sun: None,
            magnetic_field: None,
            eclipse: None,
        },
    };

    // Sensor suite from the spacecraft attitude block, through the SAME
    // shared helper `adcs_request_from_dto` uses.
    let sensors = sensor_suite_into_core(attitude, attitude_path)?;

    // ── FSW stack ──
    // RPO has NO guidance timeline (per-phase modes drive attitude); the
    // rest of the FSW surface lowers through the shared helper, the SAME
    // path the ADCS component takes.
    let fsw = &dto.chaser.fsw;
    let (estimator, controller, allocator, slew, cmg_allocator, momentum_manager) =
        fsw_common_into_core(
            &fsw.estimator,
            &fsw.controller,
            fsw.allocator.as_ref(),
            fsw.slew.as_ref(),
            fsw.cmg_steering.as_ref(),
            fsw.momentum_manager.as_ref(),
            "/spec/chaser/fsw",
        )?;

    let wheel_momenta0_nms = dto
        .chaser
        .initial_state
        .wheel_momenta0_nms
        .clone()
        .unwrap_or_else(|| vec![0.0; wheel_count]);

    let rigid_body = RigidBodySpec {
        mass_properties: subsystem.mass_properties().clone(),
        layout,
        torques,
        reference_orbit: None,
        actuators: Some(ActuatorSuiteSpec {
            reaction_wheels: subsystem.reaction_wheels().to_vec(),
            magnetorquers: subsystem.magnetorquers().to_vec(),
            magnetic_field: truth_magnetic_field,
            cmgs: subsystem.cmgs().to_vec(),
            rcs,
        }),
    };

    let chaser = RpoChaserConfig {
        rigid_body,
        r0_lvlh_km: dto.chaser.initial_state.r0_lvlh_km,
        v0_lvlh_km_s: dto.chaser.initial_state.v0_lvlh_km_s,
        q0_bi: dto.chaser.initial_state.q0_bi,
        omega0_b_rad_s: dto.chaser.initial_state.omega0_b_rad_s,
        wheel_momenta0_nms,
        mass0_kg,
        estimator,
        sensors,
        environment,
        controller,
        allocator,
        slew,
        cmg_allocator,
        momentum_manager,
    };

    // ── Phases ──
    let mut phases = Vec::with_capacity(dto.phases.len());
    for (index, phase) in dto.phases.iter().enumerate() {
        let translational = translational_into_core(&phase.translational);
        translational
            .validate()
            .map_err(|e| CliError::from(e).at(&format!("/spec/phases/{index}/translational")))?;
        let mode = guidance_mode_into_core(&phase.attitude);
        mode.validate()
            .map_err(|e| CliError::from(e).at(&format!("/spec/phases/{index}/attitude")))?;
        let mut exit = Vec::with_capacity(phase.exit.len());
        for (rule_index, rule) in phase.exit.iter().enumerate() {
            let rule = exit_rule_into_core(rule);
            rule.validate().map_err(|e| {
                CliError::from(e).at(&format!("/spec/phases/{index}/exit/{rule_index}"))
            })?;
            exit.push(rule);
        }
        phases.push(RpoPhaseSpec {
            name: phase.name.clone(),
            translational,
            attitude: mode,
            exit,
            max_duration_s: phase.max_duration_s,
        });
    }

    // ── Abort / navigation / run ──
    let abort = dto
        .abort
        .as_ref()
        .map(|abort| RpoAbortPolicy {
            dv_budget_km_s: abort.dv_budget_km_s,
            abort_phase_index: abort.abort_phase_index,
        })
        .unwrap_or_default();
    let navigation = match &dto.navigation {
        None | Some(RpoNavigationDto::Truth) => RelativeNavConfig::Truth,
        Some(RpoNavigationDto::NoisyRangeBearing {
            sigma_range_km,
            sigma_range_rate_km_s,
            sigma_bearing_rad,
            bias_range_km,
            bias_range_rate_km_s,
            max_range_km,
        }) => {
            let config = RelativeNavConfig::NoisyRangeBearing(NoisyRangeBearingConfig {
                sigma_range_km: *sigma_range_km,
                sigma_range_rate_km_s: *sigma_range_rate_km_s,
                sigma_bearing_rad: *sigma_bearing_rad,
                bias_range_km: *bias_range_km,
                bias_range_rate_km_s: *bias_range_rate_km_s,
                max_range_km: *max_range_km,
            });
            config
                .validate()
                .map_err(|e| CliError::from(e).at("/spec/navigation"))?;
            config
        }
    };

    // ── Safety / docking / burn model (M10) ──
    let safety = match &dto.safety {
        None => SafetyConfig::default(),
        Some(safety) => {
            let mut conditions = Vec::with_capacity(safety.conditions.len());
            for (index, condition) in safety.conditions.iter().enumerate() {
                let spec = safety_condition_into_core(condition);
                spec.validate().map_err(|e| {
                    CliError::from(e).at(&format!("/spec/safety/conditions/{index}"))
                })?;
                conditions.push(spec);
            }
            let passive_abort = match &safety.passive_abort {
                None => None,
                Some(passive_abort) => {
                    let config = PassiveAbortConfig {
                        horizon_s: passive_abort.horizon_s,
                        sample_count: passive_abort.sample_count,
                        policy: policy_into_core(passive_abort.policy),
                    };
                    config
                        .validate()
                        .map_err(|e| CliError::from(e).at("/spec/safety/passive_abort"))?;
                    Some(config)
                }
            };
            let config = SafetyConfig {
                conditions,
                passive_abort,
            };
            config
                .validate()
                .map_err(|e| CliError::from(e).at("/spec/safety"))?;
            config
        }
    };
    let docking = match &dto.docking {
        None => None,
        Some(docking) => {
            let chaser_port = DockingPort::new(
                docking.chaser_port.name.clone(),
                docking.chaser_port.position_b_m,
                docking.chaser_port.boresight_b,
                docking.chaser_port.reference_b,
            )
            .map_err(|e| CliError::from(e).at("/spec/docking"))?;
            let criteria = CaptureCriteria {
                max_axial_offset_m: docking.criteria.max_axial_offset_m,
                max_lateral_offset_m: docking.criteria.max_lateral_offset_m,
                min_closing_rate_m_s: docking.criteria.min_closing_rate_m_s,
                max_closing_rate_m_s: docking.criteria.max_closing_rate_m_s,
                max_misalignment_rad: docking.criteria.max_misalignment_rad,
                max_roll_error_rad: docking.criteria.max_roll_error_rad,
                max_relative_rate_rad_s: docking.criteria.max_relative_rate_rad_s,
                hold_time_s: docking.criteria.hold_time_s,
            };
            criteria
                .validate()
                .map_err(|e| CliError::from(e).at("/spec/docking/criteria"))?;
            Some(RpoDockingConfig {
                chaser_port,
                criteria,
            })
        }
    };
    let burn_model = match &dto.burn_model {
        None | Some(BurnModelDto::Impulsive) => RpoBurnModelConfig::Impulsive,
        Some(BurnModelDto::RcsFinite {
            max_burn_ticks,
            direction_tolerance_rad,
        }) => {
            let config = RpoBurnModelConfig::RcsFinite {
                max_burn_ticks: *max_burn_ticks,
                direction_tolerance_rad: *direction_tolerance_rad,
            };
            config
                .validate()
                .map_err(|e| CliError::from(e).at("/spec/burn_model"))?;
            config
        }
    };

    let integrator = match dto.run.integrator {
        Some(integrator) => {
            crate::translate::integrator_into_core(integrator, "/spec/run/integrator")?
        }
        None => RpoComponentRunRequest::default_integrator(),
    };

    Ok(RpoComponentRunRequest {
        target,
        chaser,
        phases,
        abort,
        navigation,
        safety,
        docking,
        burn_model,
        t_start_s: dto.run.t_start_s,
        control_dt_s: dto.chaser.fsw.control_dt_s,
        tick_count: dto.run.tick_count,
        integrator,
        seed: dto.run.seed,
    })
}

/// Lower an embedded RPO component into the spacecraft-derived core component
/// config. Target/chaser spacecraft models and initial states come from the
/// unified simulation object catalog.
pub fn rpo_component_config_from_dto(
    dto: EmbeddedRpoComponentDto,
) -> Result<RpoComponentConfig, CliError> {
    let object_id = SimulatedObjectId::new(dto.target.object_id)
        .map_err(|e| CliError::from(e).at("/spec/target/object_id"))?;
    if !dto.target.mu_km3_s2.is_finite() || dto.target.mu_km3_s2 <= 0.0 {
        return Err(
            CliError::validation("RPO target mu_km3_s2 must be finite and positive")
                .at("/spec/target/mu_km3_s2"),
        );
    }
    let attitude = dto
        .target
        .attitude
        .as_ref()
        .map(|attitude| {
            let config = RpoTargetAttitudeConfig::Scripted(target_attitude_into_core(attitude));
            config
                .validate()
                .map_err(|e| CliError::from(e).at("/spec/target/attitude"))?;
            Ok::<_, CliError>(config)
        })
        .transpose()?;

    let mut torques = Vec::with_capacity(dto.chaser.torques.len());
    for (index, torque) in dto.chaser.torques.iter().enumerate() {
        torques.push(torque_into_core(
            torque,
            &format!("/spec/chaser/torques/{index}"),
        )?);
    }

    let environment = match &dto.chaser.environment {
        Some(environment) => environment_into_core(environment, "/spec/chaser/environment")?,
        None => AocsEnvironmentSpec {
            sun: None,
            magnetic_field: None,
            eclipse: None,
        },
    };
    let truth_magnetic_field = optional_magnetic_field_into_core(
        dto.chaser.truth_magnetic_field.as_ref(),
        "/spec/chaser/truth_magnetic_field",
    )?;

    let fsw = &dto.chaser.fsw;
    let (estimator, controller, allocator, slew, cmg_allocator, momentum_manager) =
        fsw_common_into_core(
            &fsw.estimator,
            &fsw.controller,
            fsw.allocator.as_ref(),
            fsw.slew.as_ref(),
            fsw.cmg_steering.as_ref(),
            fsw.momentum_manager.as_ref(),
            "/spec/chaser/fsw",
        )?;

    let mut phases = Vec::with_capacity(dto.phases.len());
    for (index, phase) in dto.phases.iter().enumerate() {
        let translational = translational_into_core(&phase.translational);
        translational
            .validate()
            .map_err(|e| CliError::from(e).at(&format!("/spec/phases/{index}/translational")))?;
        let mode = guidance_mode_into_core(&phase.attitude);
        mode.validate()
            .map_err(|e| CliError::from(e).at(&format!("/spec/phases/{index}/attitude")))?;
        let mut exit = Vec::with_capacity(phase.exit.len());
        for (rule_index, rule) in phase.exit.iter().enumerate() {
            let rule = exit_rule_into_core(rule);
            rule.validate().map_err(|e| {
                CliError::from(e).at(&format!("/spec/phases/{index}/exit/{rule_index}"))
            })?;
            exit.push(rule);
        }
        phases.push(RpoPhaseSpec {
            name: phase.name.clone(),
            translational,
            attitude: mode,
            exit,
            max_duration_s: phase.max_duration_s,
        });
    }

    let abort = dto
        .abort
        .as_ref()
        .map(|abort| RpoAbortPolicy {
            dv_budget_km_s: abort.dv_budget_km_s,
            abort_phase_index: abort.abort_phase_index,
        })
        .unwrap_or_default();
    let navigation = match &dto.navigation {
        None | Some(RpoNavigationDto::Truth) => RelativeNavConfig::Truth,
        Some(RpoNavigationDto::NoisyRangeBearing {
            sigma_range_km,
            sigma_range_rate_km_s,
            sigma_bearing_rad,
            bias_range_km,
            bias_range_rate_km_s,
            max_range_km,
        }) => {
            let config = RelativeNavConfig::NoisyRangeBearing(NoisyRangeBearingConfig {
                sigma_range_km: *sigma_range_km,
                sigma_range_rate_km_s: *sigma_range_rate_km_s,
                sigma_bearing_rad: *sigma_bearing_rad,
                bias_range_km: *bias_range_km,
                bias_range_rate_km_s: *bias_range_rate_km_s,
                max_range_km: *max_range_km,
            });
            config
                .validate()
                .map_err(|e| CliError::from(e).at("/spec/navigation"))?;
            config
        }
    };
    let safety = match &dto.safety {
        None => SafetyConfig::default(),
        Some(safety) => {
            let mut conditions = Vec::with_capacity(safety.conditions.len());
            for (index, condition) in safety.conditions.iter().enumerate() {
                let spec = safety_condition_into_core(condition);
                spec.validate().map_err(|e| {
                    CliError::from(e).at(&format!("/spec/safety/conditions/{index}"))
                })?;
                conditions.push(spec);
            }
            let passive_abort = match &safety.passive_abort {
                None => None,
                Some(passive_abort) => {
                    let config = PassiveAbortConfig {
                        horizon_s: passive_abort.horizon_s,
                        sample_count: passive_abort.sample_count,
                        policy: policy_into_core(passive_abort.policy),
                    };
                    config
                        .validate()
                        .map_err(|e| CliError::from(e).at("/spec/safety/passive_abort"))?;
                    Some(config)
                }
            };
            let config = SafetyConfig {
                conditions,
                passive_abort,
            };
            config
                .validate()
                .map_err(|e| CliError::from(e).at("/spec/safety"))?;
            config
        }
    };
    let docking = match &dto.docking {
        None => None,
        Some(docking) => {
            let chaser_port = DockingPort::new(
                docking.chaser_port.name.clone(),
                docking.chaser_port.position_b_m,
                docking.chaser_port.boresight_b,
                docking.chaser_port.reference_b,
            )
            .map_err(|e| CliError::from(e).at("/spec/docking"))?;
            let criteria = CaptureCriteria {
                max_axial_offset_m: docking.criteria.max_axial_offset_m,
                max_lateral_offset_m: docking.criteria.max_lateral_offset_m,
                min_closing_rate_m_s: docking.criteria.min_closing_rate_m_s,
                max_closing_rate_m_s: docking.criteria.max_closing_rate_m_s,
                max_misalignment_rad: docking.criteria.max_misalignment_rad,
                max_roll_error_rad: docking.criteria.max_roll_error_rad,
                max_relative_rate_rad_s: docking.criteria.max_relative_rate_rad_s,
                hold_time_s: docking.criteria.hold_time_s,
            };
            criteria
                .validate()
                .map_err(|e| CliError::from(e).at("/spec/docking/criteria"))?;
            Some(RpoDockingConfig {
                chaser_port,
                criteria,
            })
        }
    };
    let burn_model = match &dto.burn_model {
        None | Some(BurnModelDto::Impulsive) => RpoBurnModelConfig::Impulsive,
        Some(BurnModelDto::RcsFinite {
            max_burn_ticks,
            direction_tolerance_rad,
        }) => {
            let config = RpoBurnModelConfig::RcsFinite {
                max_burn_ticks: *max_burn_ticks,
                direction_tolerance_rad: *direction_tolerance_rad,
            };
            config
                .validate()
                .map_err(|e| CliError::from(e).at("/spec/burn_model"))?;
            config
        }
    };
    let integrator = match dto.run.integrator {
        Some(integrator) => {
            crate::translate::integrator_into_core(integrator, "/spec/run/integrator")?
        }
        None => RpoComponentRunRequest::default_integrator(),
    };

    Ok(RpoComponentConfig::from_spacecraft(RpoSpacecraftConfig {
        target: RpoTargetSource::Object {
            object_id,
            mu_km3_s2: dto.target.mu_km3_s2,
            attitude,
            docking_port_name: dto.target.docking_port_name,
        },
        torques,
        phases,
        abort,
        navigation,
        safety,
        docking,
        burn_model,
        control_dt_s: fsw.control_dt_s,
        tick_count: dto.run.tick_count,
        integrator,
        estimator,
        environment,
        truth_magnetic_field,
        controller,
        allocator,
        slew,
        cmg_allocator,
        momentum_manager,
        seed: dto.run.seed,
    }))
}

/// Lower a JSON value RPO component spec into a spacecraft-derived core
/// component config.
pub fn rpo_component_config_from_value(spec: Value) -> Result<RpoComponentConfig, CliError> {
    let dto: EmbeddedRpoComponentDto =
        serde_json::from_value(spec).map_err(|e| CliError::from(e).at("/spec"))?;
    rpo_component_config_from_dto(dto)
}

/// Lower a JSON string RPO component spec into a spacecraft-derived core
/// component config.
pub fn rpo_component_config_from_json(spec_json: &str) -> Result<RpoComponentConfig, CliError> {
    let spec: Value = serde_json::from_str(spec_json).map_err(|e| CliError::from(e).at("/spec"))?;
    rpo_component_config_from_value(spec)
}

/// Best-effort localization of a whole-spec parse failure onto one of the
/// M10 optional blocks: re-probe each block's DTO against its sub-value
/// and name the block's JSON pointer when it is the one that fails;
/// otherwise fall back to the whole-spec error at `/spec`.
fn localize_spec_parse_error(spec: &Value, err: serde_json::Error) -> CliError {
    if let Some(value) = spec.get("safety")
        && !value.is_null()
        && let Err(e) = SafetyDto::deserialize(value)
    {
        return CliError::from(e).at("/spec/safety");
    }
    if let Some(value) = spec.get("docking")
        && !value.is_null()
        && let Err(e) = DockingDto::deserialize(value)
    {
        return CliError::from(e).at("/spec/docking");
    }
    if let Some(value) = spec.get("burn_model")
        && !value.is_null()
        && let Err(e) = BurnModelDto::deserialize(value)
    {
        return CliError::from(e).at("/spec/burn_model");
    }
    if let Some(value) = spec.get("navigation")
        && !value.is_null()
        && let Err(e) = RpoNavigationDto::deserialize(value)
    {
        return CliError::from(e).at("/spec/navigation");
    }
    CliError::from(err).at("/spec")
}

/// Deserialize a JSON `spec` value and lower it into a core request.
///
/// FROZEN signature — `native-python` compiles against it.
pub fn rpo_request_from_value(spec: Value) -> Result<RpoComponentRunRequest, CliError> {
    let dto =
        RpoComponentDto::deserialize(&spec).map_err(|e| localize_spec_parse_error(&spec, e))?;
    rpo_request_from_dto(dto)
}

/// Deserialize a JSON `spec` string and lower it into a core request.
///
/// FROZEN signature — `native-python` compiles against it.
pub fn rpo_request_from_json(spec_json: &str) -> Result<RpoComponentRunRequest, CliError> {
    let spec: Value = serde_json::from_str(spec_json).map_err(|e| CliError::from(e).at("/spec"))?;
    rpo_request_from_value(spec)
}

#[cfg(test)]
mod tests {
    use native_core::{adcs::GuidanceModeConfig, runtime::validation::Validatable};
    use serde_json::json;

    use super::*;
    use crate::error::ErrorKind;

    /// The canonical example spec (the envelope's `spec` member).
    fn example_spec() -> Value {
        crate::operations::rpo::example()
    }

    fn validate_rpo_request_spec(spec: Value) -> Result<(), crate::error::CliError> {
        let request = rpo_request_from_value(spec)?;
        request
            .validate()
            .map(|_| ())
            .map_err(|e| crate::error::CliError::from(e).at("/spec"))
    }

    #[test]
    fn example_spec_deserializes_and_lowers_with_frozen_defaults() {
        let dto: RpoComponentDto =
            serde_json::from_value(example_spec()).expect("example spec deserializes");
        let request = rpo_request_from_dto(dto).expect("example spec lowers");

        // Chaser layout: coupled, no live mass, 3 wheels, 0 gimbals.
        assert!(request.chaser.rigid_body.layout.coupled());
        assert!(!request.chaser.rigid_body.layout.has_mass());
        assert_eq!(request.chaser.rigid_body.layout.wheel_count(), 3);
        assert_eq!(request.chaser.rigid_body.layout.gimbal_count(), 0);
        assert!(request.chaser.rigid_body.reference_orbit.is_none());
        assert_eq!(request.chaser.wheel_momenta0_nms, vec![0.0; 3]);
        assert!(request.chaser.mass0_kg.is_none());

        // Run controls per the frozen example.
        assert_eq!(request.t_start_s, 0.0);
        assert_eq!(request.control_dt_s, 2.0);
        assert_eq!(request.tick_count, 30);
        assert_eq!(request.seed, 7);
        assert!(matches!(request.navigation, RelativeNavConfig::Truth));
        assert_eq!(request.abort, RpoAbortPolicy::default());

        // Integrator defaults equal RpoComponentRunRequest::default_integrator.
        let defaults = RpoComponentRunRequest::default_integrator();
        assert_eq!(request.integrator.rtol, defaults.rtol);
        assert_eq!(request.integrator.atol, defaults.atol);

        // The lowered request passes the core validation gate.
        request.validate().expect("example request validates");
    }

    /// Every translational tag deserializes into the matching core
    /// `TranslationalGuidanceConfig` variant.
    #[test]
    fn phase_translational_tags_round_trip() {
        let cases: Vec<(Value, &str)> = vec![
            (json!({ "type": "coast" }), "Coast"),
            (
                json!({
                    "type": "hold_point",
                    "position_lvlh_km": [0.0, -0.5, 0.0],
                    "correction_period_s": 60.0
                }),
                "HoldPoint",
            ),
            (
                json!({
                    "type": "transfer_to_hold",
                    "target_lvlh_km": [0.0, -0.2, 0.0],
                    "transfer_time_s": 300.0,
                    "midcourse_correction": true
                }),
                "TransferToHold",
            ),
            (
                json!({
                    "type": "glideslope_impulsive",
                    "target_lvlh_km": [0.0, -0.05, 0.0],
                    "rho_dot_0_km_s": -0.002,
                    "rho_dot_t_km_s": -0.0005,
                    "impulse_count": 4
                }),
                "GlideslopeImpulsive",
            ),
            (
                json!({
                    "type": "glideslope_continuous",
                    "target_lvlh_km": [0.0, -0.05, 0.0],
                    "rho_dot_0_km_s": -0.002,
                    "rho_dot_t_km_s": -0.0005
                }),
                "GlideslopeContinuous",
            ),
            (
                json!({
                    "type": "profiled_approach",
                    "target_lvlh_km": [0.0, -0.01, 0.0],
                    "knots": [[1.0, -0.002], [0.1, -0.0005]]
                }),
                "ProfiledApproach",
            ),
            (
                json!({ "type": "fly_around", "amplitude_km": 0.5 }),
                "FlyAround",
            ),
            (
                json!({
                    "type": "retreat",
                    "direction_lvlh": [0.0, -1.0, 0.0],
                    "rate_km_s": 0.001
                }),
                "Retreat",
            ),
        ];
        for (value, expected) in cases {
            let dto: TranslationalGuidanceDto = serde_json::from_value(value.clone())
                .unwrap_or_else(|e| panic!("{expected} deserializes: {e}"));
            let config = translational_into_core(&dto);
            config
                .validate()
                .unwrap_or_else(|e| panic!("{expected} validates: {e}"));
            let matched = match (&config, expected) {
                (TranslationalGuidanceConfig::Coast, "Coast") => true,
                (
                    TranslationalGuidanceConfig::HoldPoint {
                        position_lvlh_km,
                        correction_period_s,
                    },
                    "HoldPoint",
                ) => *position_lvlh_km == [0.0, -0.5, 0.0] && *correction_period_s == 60.0,
                (
                    TranslationalGuidanceConfig::TransferToHold {
                        midcourse_correction,
                        ..
                    },
                    "TransferToHold",
                ) => *midcourse_correction,
                (
                    TranslationalGuidanceConfig::GlideslopeImpulsive { impulse_count, .. },
                    "GlideslopeImpulsive",
                ) => *impulse_count == 4,
                (
                    TranslationalGuidanceConfig::GlideslopeContinuous { .. },
                    "GlideslopeContinuous",
                ) => true,
                (
                    TranslationalGuidanceConfig::ProfiledApproach { knots, .. },
                    "ProfiledApproach",
                ) => *knots == vec![(1.0, -0.002), (0.1, -0.0005)],
                (TranslationalGuidanceConfig::FlyAround { amplitude_km }, "FlyAround") => {
                    *amplitude_km == 0.5
                }
                (TranslationalGuidanceConfig::Retreat { rate_km_s, .. }, "Retreat") => {
                    *rate_km_s == 0.001
                }
                _ => false,
            };
            assert!(
                matched,
                "tag {expected} lowered into the wrong variant: {config:?}"
            );
        }
    }

    /// The M9 RPO guidance-mode tags lower into the new core variants.
    #[test]
    fn rpo_guidance_mode_tags_lower_into_the_new_variants() {
        let dto: GuidanceModeDto = serde_json::from_value(json!({
            "type": "target_pointing",
            "boresight_b": [0.0, 1.0, 0.0],
            "secondary_b": [0.0, 0.0, 1.0]
        }))
        .expect("target_pointing deserializes");
        let config = guidance_mode_into_core(&dto);
        assert!(
            matches!(
                config,
                GuidanceModeConfig::TargetPointing {
                    boresight_b: [0.0, 1.0, 0.0],
                    secondary_b: [0.0, 0.0, 1.0],
                }
            ),
            "target_pointing lowered into the wrong variant: {config:?}",
        );

        let dto: GuidanceModeDto = serde_json::from_value(json!({
            "type": "port_alignment",
            "chaser_boresight_b": [1.0, 0.0, 0.0],
            "chaser_reference_b": [0.0, 1.0, 0.0]
        }))
        .expect("port_alignment deserializes");
        let config = guidance_mode_into_core(&dto);
        assert!(
            matches!(
                config,
                GuidanceModeConfig::PortAlignment {
                    chaser_boresight_b: [1.0, 0.0, 0.0],
                    chaser_reference_b: [0.0, 1.0, 0.0],
                }
            ),
            "port_alignment lowered into the wrong variant: {config:?}",
        );
    }

    /// A bad translational tag fails deserialization, and through the
    /// entry point the failure carries the spec JSON pointer.
    #[test]
    fn bad_translational_tag_is_a_parse_error_with_the_offending_path() {
        assert!(
            serde_json::from_value::<TranslationalGuidanceDto>(json!({ "type": "warp" })).is_err(),
            "unknown translational tag must fail to deserialize",
        );

        let mut spec = example_spec();
        spec["phases"][0]["translational"] = json!({ "type": "warp" });
        let err = rpo_request_from_value(spec).expect_err("bad tag rejected");
        assert_eq!(err.kind, ErrorKind::Parse);
        assert_eq!(err.path.as_deref(), Some("/spec"));
        assert!(
            err.message.contains("warp") || err.message.contains("unknown variant"),
            "message must name the offending tag: {}",
            err.message,
        );
    }

    #[test]
    fn missing_chaser_attitude_rejected_at_the_chaser_spacecraft_path() {
        let mut spec = example_spec();
        spec["chaser"]["spacecraft"]
            .as_object_mut()
            .expect("spacecraft object")
            .remove("attitude");
        let dto: RpoComponentDto =
            serde_json::from_value(spec).expect("spec without attitude still deserializes");
        let err = rpo_request_from_dto(dto).expect_err("missing attitude must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/chaser/spacecraft"));
        assert!(
            err.message.contains("attitude"),
            "message must name the attitude field: {}",
            err.message,
        );
    }

    /// M9 compatibility: the PREVIOUS example spec shape (no safety /
    /// docking / burn_model keys) still deserializes and lowers with the
    /// exact M9-equivalent defaults.
    #[test]
    fn m9_spec_without_new_keys_lowers_with_m9_equivalent_defaults() {
        let mut spec = example_spec();
        spec.as_object_mut().expect("spec object").remove("safety");
        assert!(spec.get("docking").is_none() && spec.get("burn_model").is_none());
        let dto: RpoComponentDto =
            serde_json::from_value(spec).expect("M9-shaped spec still deserializes");
        let request = rpo_request_from_dto(dto).expect("M9-shaped spec still lowers");
        assert_eq!(request.safety.conditions, Vec::new());
        assert!(request.safety.passive_abort.is_none());
        assert!(request.docking.is_none());
        assert_eq!(request.burn_model, RpoBurnModelConfig::Impulsive);
        assert!(matches!(request.navigation, RelativeNavConfig::Truth));
        request.validate().expect("M9-shaped request validates");
    }

    /// The extended canonical example (log-only spherical KOZ) lowers into
    /// the exact core safety values.
    #[test]
    fn example_safety_block_lowers_into_the_log_koz_condition() {
        let dto: RpoComponentDto =
            serde_json::from_value(example_spec()).expect("example spec deserializes");
        let request = rpo_request_from_dto(dto).expect("example spec lowers");
        assert_eq!(
            request.safety.conditions,
            vec![SafetyConditionSpec::KeepOutZone {
                shape: KeepOutZoneShape::Sphere { radius_km: 0.2 },
                policy: ViolationPolicy::Log,
            }],
        );
        assert!(request.safety.passive_abort.is_none());
    }

    /// Every M10 tag round trips: all four safety-condition variants,
    /// passive abort, the docking block, the rcs_finite burn model, and
    /// noisy range/bearing navigation lower into the exact core values.
    #[test]
    fn m10_tags_round_trip_into_the_exact_core_values() {
        let mut spec = example_spec();
        spec["safety"] = json!({
            "conditions": [
                {
                    "type": "keep_out_zone",
                    "shape": { "type": "ellipsoid", "semi_axes_km": [0.3, 0.2, 0.1] },
                    "policy": "terminate"
                },
                {
                    "type": "approach_corridor",
                    "axis_lvlh": [0.0, -1.0, 0.0],
                    "half_angle_rad": 0.3,
                    "applies_within_range_km": 1.0,
                    "policy": "terminate"
                },
                {
                    "type": "closing_rate_envelope",
                    "knots": [[0.1, 0.0005], [1.0, 0.005]],
                    "policy": "log"
                },
                { "type": "range_crossing", "range_km": 0.4, "direction": -1 }
            ],
            "passive_abort": { "horizon_s": 300.0, "sample_count": 30, "policy": "log" }
        });
        spec["docking"] = json!({
            "chaser_port": {
                "name": "chaser-port",
                "position_b_m": [1.0, 0.0, 0.0],
                "boresight_b": [1.0, 0.0, 0.0],
                "reference_b": [0.0, 1.0, 0.0]
            },
            "criteria": {
                "max_axial_offset_m": 0.1,
                "max_lateral_offset_m": 0.05,
                "min_closing_rate_m_s": 0.001,
                "max_closing_rate_m_s": 0.05,
                "max_misalignment_rad": 0.05,
                "max_roll_error_rad": 0.04,
                "max_relative_rate_rad_s": 0.01,
                "hold_time_s": 5.0
            }
        });
        spec["burn_model"] = json!({
            "type": "rcs_finite",
            "max_burn_ticks": 3,
            "direction_tolerance_rad": 0.2
        });
        spec["navigation"] = json!({
            "type": "noisy_range_bearing",
            "sigma_range_km": 0.001,
            "sigma_range_rate_km_s": 1.0e-5,
            "sigma_bearing_rad": 0.002,
            "max_range_km": 50.0
        });

        let request = rpo_request_from_value(spec).expect("M10 spec lowers");

        assert_eq!(
            request.safety.conditions,
            vec![
                SafetyConditionSpec::KeepOutZone {
                    shape: KeepOutZoneShape::Ellipsoid {
                        semi_axes_km: [0.3, 0.2, 0.1],
                    },
                    policy: ViolationPolicy::Terminate,
                },
                SafetyConditionSpec::ApproachCorridor {
                    axis_lvlh: [0.0, -1.0, 0.0],
                    half_angle_rad: 0.3,
                    applies_within_range_km: 1.0,
                    policy: ViolationPolicy::Terminate,
                },
                SafetyConditionSpec::ClosingRateEnvelope {
                    knots: vec![(0.1, 0.0005), (1.0, 0.005)],
                    policy: ViolationPolicy::Log,
                },
                // The range-crossing policy defaults to Log via serde.
                SafetyConditionSpec::RangeCrossing {
                    range_km: 0.4,
                    direction: -1,
                    policy: ViolationPolicy::Log,
                },
            ],
        );
        assert_eq!(
            request.safety.passive_abort,
            Some(PassiveAbortConfig {
                horizon_s: 300.0,
                sample_count: 30,
                policy: ViolationPolicy::Log,
            }),
        );

        let docking = request.docking.as_ref().expect("docking block lowered");
        assert_eq!(docking.chaser_port.name(), "chaser-port");
        assert_eq!(docking.chaser_port.position_b_m(), [1.0, 0.0, 0.0]);
        assert_eq!(docking.chaser_port.boresight_b(), [1.0, 0.0, 0.0]);
        assert_eq!(docking.chaser_port.reference_b(), [0.0, 1.0, 0.0]);
        assert_eq!(
            docking.criteria,
            CaptureCriteria {
                max_axial_offset_m: 0.1,
                max_lateral_offset_m: 0.05,
                min_closing_rate_m_s: 0.001,
                max_closing_rate_m_s: 0.05,
                max_misalignment_rad: 0.05,
                max_roll_error_rad: 0.04,
                max_relative_rate_rad_s: 0.01,
                hold_time_s: 5.0,
            },
        );

        assert_eq!(
            request.burn_model,
            RpoBurnModelConfig::RcsFinite {
                max_burn_ticks: 3,
                direction_tolerance_rad: 0.2,
            },
        );

        // The omitted biases default to 0 via serde.
        assert_eq!(
            request.navigation,
            RelativeNavConfig::NoisyRangeBearing(NoisyRangeBearingConfig {
                sigma_range_km: 0.001,
                sigma_range_rate_km_s: 1.0e-5,
                sigma_bearing_rad: 0.002,
                bias_range_km: 0.0,
                bias_range_rate_km_s: 0.0,
                max_range_km: 50.0,
            }),
        );
    }

    /// Bad M10 tags are parse errors whose paths name the offending block.
    #[test]
    fn bad_m10_tags_are_parse_errors_at_the_offending_block_path() {
        // Unknown violation-policy string names /spec/safety.
        let mut spec = example_spec();
        spec["safety"] = json!({
            "conditions": [{
                "type": "keep_out_zone",
                "shape": { "type": "sphere", "radius_km": 0.2 },
                "policy": "explode"
            }]
        });
        let err = rpo_request_from_value(spec).expect_err("unknown policy rejected");
        assert_eq!(err.kind, ErrorKind::Parse);
        let path = err.path.as_deref().expect("error carries a path");
        assert!(
            path.contains("/spec/safety"),
            "path must name the safety block, got {path}",
        );
        assert!(
            err.message.contains("explode") || err.message.contains("unknown variant"),
            "message must name the offending tag: {}",
            err.message,
        );

        // Unknown navigation tag names /spec/navigation.
        let mut spec = example_spec();
        spec["navigation"] = json!({ "type": "psychic" });
        let err = rpo_request_from_value(spec).expect_err("unknown navigation tag rejected");
        assert_eq!(err.kind, ErrorKind::Parse);
        let path = err.path.as_deref().expect("error carries a path");
        assert!(
            path.contains("/spec/navigation"),
            "path must name the navigation block, got {path}",
        );

        // Unknown burn_model tag names /spec/burn_model.
        let mut spec = example_spec();
        spec["burn_model"] = json!({ "type": "warp" });
        let err = rpo_request_from_value(spec).expect_err("unknown burn_model tag rejected");
        assert_eq!(err.kind, ErrorKind::Parse);
        let path = err.path.as_deref().expect("error carries a path");
        assert!(
            path.contains("/spec/burn_model"),
            "path must name the burn_model block, got {path}",
        );
    }

    /// Validate/run parity: an Abort-policy safety condition without a
    /// declared abort phase fails the request validation path.
    #[test]
    fn abort_policy_condition_without_abort_phase_fails_request_validate() {
        let mut spec = example_spec();
        spec["safety"] = json!({
            "conditions": [{
                "type": "keep_out_zone",
                "shape": { "type": "sphere", "radius_km": 0.2 },
                "policy": "abort"
            }]
        });
        assert!(
            spec.get("abort").is_none(),
            "the example must not declare an abort block for this test",
        );
        let err = validate_rpo_request_spec(spec)
            .expect_err("Abort-policy condition without abort_phase_index rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert!(
            err.message.contains("abort_phase_index"),
            "message must name the missing abort phase index: {}",
            err.message,
        );
    }

    #[test]
    fn carry_mass_seeds_the_live_mass_state_from_the_spacecraft_mass() {
        let mut spec = example_spec();
        spec["chaser"]["carry_mass"] = json!(true);
        let dto: RpoComponentDto = serde_json::from_value(spec).expect("deserializes");
        let request = rpo_request_from_dto(dto).expect("carry_mass spec lowers");
        assert!(request.chaser.rigid_body.layout.has_mass());
        assert_eq!(request.chaser.mass0_kg, Some(500.0));
        request
            .validate()
            .expect("the carry_mass request passes the core gate");
    }
}
