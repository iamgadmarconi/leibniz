//! The single ADCS component transport schema. ADCS no longer has a public
//! standalone simulation operation; JSON ADCS component blocks embedded under
//! unified `simulate.spacecraft[]` entries and Python builder specs are
//! lowered through this module and nowhere else.
//!
//! House rules: DTOs derive `Deserialize` with `deny_unknown_fields`, do
//! only string/shape parsing, and delegate ALL structural validation to
//! core validated constructors; serde never leaks into `native-core`.
//! Every lowering function takes a JSON-pointer path and wraps failures
//! with [`CliError::at`].
//!
//! v1 torque exposure (DELIBERATE): only the `gravity_gradient` and
//! `magnetic` torque configs are exposed. The core `Aero` and `Srp`
//! variants are deferred — SRP torque needs a resolved environment (the
//! core request rejects it, see `adcs/simulation/request.rs`), and aero
//! torque needs the atmosphere provider plumbing that arrives with the
//! environment-resolution milestone.

use std::collections::BTreeMap;

use native_core::{
    adcs::{
        AocsComponentRunRequest, AocsEnvironmentSpec, BdotConfig, CmgSteeringConfig,
        ControllerConfig, CoupledTruthConfig, EclipseSpec, EstimatorConfig, GuidanceModeConfig,
        InitialAttitude, LqrConfig, MekfConfig, ModeTimeline, ModeTimelineEntry,
        MomentumManagerConfig, PdGains, PidGains, RcsDesatConfig, ScriptedControllerConfig,
        ScriptedOutputKind, SensorSuiteSpec, SlewConfig, SunModelSpec, WheelAllocatorConfig,
    },
    dynamics::attitude::{
        ActuatorSuiteSpec, ReferenceOrbit, RigidBodySpec, torques::TorqueModelConfig,
    },
    environment::{eclipse::EclipseModel, magnetics::MagneticFieldConfig},
    mission::{
        attitude::{
            AttitudeSubsystem, CmgSpec, GyroSpec, MagnetometerSpec, MagnetorquerSpec,
            MassProperties, OrbitKnowledgeSpec, ReactionWheelSpec, StarTrackerSpec, SunSensorSpec,
        },
        spacecraft::{FuelTank, PhysicalProperties, PropulsionSystem, ThrusterSpec},
    },
    runtime::rigid_body_layout::RigidBodyLayout,
    simulation::{AdcsComponentConfig, AdcsSpacecraftConfig, AdcsTruthConfig},
};
use serde::Deserialize;
use serde_json::Value;

use crate::{
    dto::{options::IntegratorConfigDto, spacecraft::SpacecraftDto},
    error::CliError,
};

// ── Top-level spec ───────────────────────────────────────────────────────────

/// Full ADCS mirror DTO used by the ADCS component builder.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct AdcsComponentDto {
    /// Spacecraft description; the ADCS component requires the `attitude`
    /// subsystem block to be present.
    pub spacecraft: SpacecraftDto,
    /// Initial truth attitude state.
    pub initial_state: InitialStateDto,
    /// Truth-dynamics mode (attitude-only reference orbit or coupled
    /// orbit+attitude).
    pub truth: TruthDto,
    /// Environmental disturbance torque configurations.
    pub torques: Vec<TorqueConfigDto>,
    /// TRUTH-side magnetic field the magnetorquers physically actuate
    /// against; required exactly when magnetorquers are declared.
    #[serde(default)]
    pub truth_magnetic_field: Option<MagneticFieldDto>,
    /// FSW-side AOCS environment (what the flight software believes).
    pub environment: EnvironmentDto,
    /// Flight-software configuration.
    pub fsw: FswConfigDto,
    /// Run controls (span, integrator, seed).
    pub run: RunDto,
}

/// ADCS component block embedded under one unified `simulate.spacecraft[]`
/// object. The spacecraft hardware model comes from the parent object.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct EmbeddedAdcsComponentDto {
    /// Truth-dynamics mode (attitude-only reference orbit or coupled
    /// orbit+attitude).
    pub truth: AdcsComponentTruthDto,
    /// Environmental disturbance torque configurations.
    pub torques: Vec<TorqueConfigDto>,
    /// TRUTH-side magnetic field the magnetorquers physically actuate
    /// against; required exactly when magnetorquers are declared.
    #[serde(default)]
    pub truth_magnetic_field: Option<MagneticFieldDto>,
    /// FSW-side AOCS environment.
    pub environment: EnvironmentDto,
    /// Flight-software configuration.
    pub fsw: FswConfigDto,
    /// Run controls. Start time comes from the parent simulation clock.
    pub run: ComponentRunDto,
}

/// ADCS truth mode for embedded unified-simulation components. Object-owned
/// state supplies attitude, wheel/gimbal states, optional mass, and coupled
/// translational state.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum AdcsComponentTruthDto {
    /// Attitude-only truth samples translational context from a reference orbit.
    AttitudeOnly {
        /// Reference orbit sampled by environmental torque models and sensors.
        reference_orbit: ReferenceOrbitDto,
    },
    /// Coupled 6DOF truth gets r/v/mass from the parent object initial state.
    Coupled {
        /// Central-body gravitational parameter, km^3/s^2.
        mu_km3_s2: f64,
    },
}

/// Run controls for embedded ADCS/RPO components. The parent simulation object
/// and clock own the start time.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct ComponentRunDto {
    /// Number of control ticks to run.
    pub tick_count: usize,
    /// Truth-segment integrator configuration; defaults to the domain
    /// component's request default.
    #[serde(default)]
    pub integrator: Option<IntegratorConfigDto>,
    /// Master determinism seed (all RNG substreams derive from it).
    pub seed: u64,
}

/// Initial truth attitude state.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct InitialStateDto {
    /// Initial body-to-inertial quaternion, scalar-first Hamilton
    /// `[qw, qx, qy, qz]`.
    pub q0_bi: [f64; 4],
    /// Initial body angular rate, rad/s.
    pub omega0_b_rad_s: [f64; 3],
    /// Initial stored wheel momenta, N*m*s, one per wheel; defaults to
    /// zeros sized to the declared wheel count.
    #[serde(default)]
    pub wheel_momenta0_nms: Option<Vec<f64>>,
}

/// Truth-dynamics mode.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum TruthDto {
    /// Attitude-only truth: position/velocity sampled from a reference
    /// orbit.
    AttitudeOnly {
        /// Reference orbit sampled for torque models and guidance.
        reference_orbit: ReferenceOrbitDto,
    },
    /// Coupled orbit+attitude truth: a two-body translational base wrapped
    /// by the rigid-body decorator.
    Coupled {
        /// Central-body gravitational parameter, km^3/s^2.
        mu_km3_s2: f64,
        /// Initial inertial position, km.
        r0_km: [f64; 3],
        /// Initial inertial velocity, km/s.
        v0_km_s: [f64; 3],
        /// Carry a live mass state: sets the layout's `has_mass` and seeds
        /// `mass0_kg = spacecraft.mass_kg` (the ONLY mass source in this
        /// schema); required for a coupled RCS suite (mass flow coupling).
        #[serde(default)]
        carry_mass: bool,
    },
}

/// Reference orbit for attitude-only truth.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum ReferenceOrbitDto {
    /// Analytic Kepler orbit about a central body at the inertial origin.
    Kepler {
        /// Central-body gravitational parameter, km^3/s^2.
        mu_km3_s2: f64,
        /// Initial inertial position, km.
        r0_km: [f64; 3],
        /// Initial inertial velocity, km/s.
        v0_km_s: [f64; 3],
    },
}

/// Disturbance torque configuration (v1 exposes gravity-gradient and
/// magnetic only; Aero/Srp are deliberately deferred — module docs).
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum TorqueConfigDto {
    /// Gravity-gradient torque about the central body.
    GravityGradient {
        /// Central-body gravitational parameter, km^3/s^2.
        mu_km3_s2: f64,
    },
    /// Residual-dipole magnetic torque against a truth-side field model.
    Magnetic {
        /// Residual body-frame magnetic dipole, A*m^2.
        residual_dipole_b_a_m2: [f64; 3],
        /// Magnetic-field model the residual dipole torques against.
        field: MagneticFieldDto,
    },
}

/// Magnetic-field model configuration
/// (`environment/magnetics/MagneticFieldConfig` mirror).
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum MagneticFieldDto {
    /// Tilted-dipole IGRF-14 epoch-2025 field.
    Dipole {
        /// Model epoch as a decimal year (sanctioned window 2020-2035).
        epoch_decimal_year: f64,
        /// Greenwich mean sidereal time at `t = 0`, rad.
        gmst0_rad: f64,
    },
    /// Full IGRF-14 spherical-harmonic field (embedded official
    /// coefficients).
    Igrf {
        /// Model epoch as a decimal year. Sanctioned window: [1900, 2030]
        /// (the definitive IGRF-14 span plus the 5-year secular-variation
        /// extrapolation window) — enforced by the core `validate()`.
        epoch_decimal_year: f64,
        /// Greenwich mean sidereal time at `t = 0`, rad.
        gmst0_rad: f64,
        /// Truncation degree of the spherical-harmonic expansion, 1..=13;
        /// defaults to the full degree-13 expansion.
        #[serde(default = "default_igrf_n_max")]
        n_max: u8,
    },
}

/// Serde default for [`MagneticFieldDto::Igrf::n_max`]: the full
/// degree-13 IGRF-14 expansion.
fn default_igrf_n_max() -> u8 {
    13
}

/// FSW-side AOCS environment specification.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct EnvironmentDto {
    /// Fixed analytic sun model, or absent for no sun.
    #[serde(default)]
    pub sun: Option<SunDto>,
    /// FSW magnetic-field model, or absent for no field.
    #[serde(default)]
    pub magnetic_field: Option<MagneticFieldDto>,
    /// Eclipse geometry, or absent for always fully sunlit.
    #[serde(default)]
    pub eclipse: Option<EclipseDto>,
}

/// Fixed analytic sun model.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct SunDto {
    /// Spacecraft-to-sun direction on J2000 inertial axes (normalized by
    /// the core builder).
    pub direction_i: [f64; 3],
    /// Sun distance, km.
    pub distance_km: f64,
}

/// Eclipse geometry specification.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct EclipseDto {
    /// Shadow-geometry model: `"cylindrical"` or `"conical"`.
    pub model: String,
    /// Occulting-body radius, km.
    pub occulting_body_radius_km: f64,
    /// Sun radius, km.
    pub sun_radius_km: f64,
}

// ── FSW configuration ────────────────────────────────────────────────────────

/// Flight-software configuration.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct FswConfigDto {
    /// Control tick length, seconds.
    pub control_dt_s: f64,
    /// Attitude estimator configuration.
    pub estimator: EstimatorDto,
    /// Guidance mode timeline entries (chronological).
    pub guidance: Vec<GuidanceEntryDto>,
    /// Eigenaxis slew shaping applied on guidance mode transitions.
    #[serde(default)]
    pub slew: Option<SlewDto>,
    /// Attitude controller configuration.
    pub controller: ControllerDto,
    /// Wheel torque allocator configuration; defaults to no null-space
    /// momentum unloading.
    #[serde(default)]
    pub allocator: Option<AllocatorDto>,
    /// CMG steering allocator (selects the CMG cluster as the primary
    /// torque actuator).
    #[serde(default)]
    pub cmg_steering: Option<CmgSteeringDto>,
    /// Wheel momentum manager (MTQ/RCS desaturation).
    #[serde(default)]
    pub momentum_manager: Option<MomentumManagerDto>,
}

/// Attitude estimator configuration.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum EstimatorDto {
    /// Perfect navigation (truth echoed as the estimate).
    PerfectNav,
    /// Multiplicative EKF.
    Mekf {
        /// Gyro angle random walk density, rad/sqrt(s).
        sigma_v_rad_per_sqrt_s: f64,
        /// Gyro rate random walk density, (rad/s)/sqrt(s).
        sigma_u_rad_per_s_per_sqrt_s: f64,
        /// Initial attitude source.
        initial_attitude: InitialAttitudeDto,
        /// Initial per-axis attitude uncertainty, rad (1-sigma).
        sigma_att0_rad: f64,
        /// Initial per-axis gyro-bias uncertainty, rad/s (1-sigma).
        sigma_bias0_rad_s: f64,
        /// Optional innovation chi-square gate threshold.
        #[serde(default)]
        gate_chi2: Option<f64>,
    },
}

/// MEKF initial attitude source.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum InitialAttitudeDto {
    /// Explicit initial body-to-inertial quaternion, scalar-first Hamilton.
    Quaternion {
        /// Initial body-to-inertial quaternion `[qw, qx, qy, qz]`.
        q_bi: [f64; 4],
    },
    /// Initialize from the first simultaneous vector pair via TRIAD.
    Triad,
}

/// One guidance timeline entry.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct GuidanceEntryDto {
    /// Activation time of this entry, seconds.
    pub start_s: f64,
    /// Guidance mode active from `start_s`.
    pub mode: GuidanceModeDto,
}

/// Guidance mode configuration.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum GuidanceModeDto {
    /// Hold a fixed reference-to-inertial quaternion.
    InertialHold {
        /// Reference-to-inertial quaternion, scalar-first Hamilton.
        q_ri: [f64; 4],
    },
    /// Track the LVLH frame of the reference orbit.
    LvlhHold,
    /// Point `boresight_b` at the sun; `secondary_b` resolves roll.
    SunPointing {
        /// Body-frame boresight direction.
        boresight_b: [f64; 3],
        /// Body-frame secondary (roll-resolving) direction.
        secondary_b: [f64; 3],
    },
    /// Track a fixed ground target on a rotating spherical central body.
    GroundTargetTrack {
        /// Body-frame boresight direction.
        boresight_b: [f64; 3],
        /// Body-frame secondary (roll-resolving) direction.
        secondary_b: [f64; 3],
        /// Target geodetic latitude, rad.
        target_lat_rad: f64,
        /// Target longitude, rad.
        target_lon_rad: f64,
        /// Central-body radius, km.
        body_radius_km: f64,
        /// Central-body rotation rate, rad/s.
        rotation_rate_rad_s: f64,
        /// Greenwich mean sidereal time at `t = 0`, rad.
        gmst0_rad: f64,
    },
    /// Align `boresight_b` with the inertial velocity direction.
    VelocityAligned {
        /// Body-frame boresight direction.
        boresight_b: [f64; 3],
        /// Body-frame secondary (roll-resolving) direction.
        secondary_b: [f64; 3],
    },
    /// Interpolate a time-tagged reference quaternion track.
    QuaternionProfile {
        /// Knot times, seconds (strictly increasing).
        times_s: Vec<f64>,
        /// Reference-to-inertial quaternion per knot, scalar-first.
        q_ri: Vec<[f64; 4]>,
    },
    /// Rate-damping detumble reference (for the B-dot controller).
    Detumble,
    /// RPO mode (M9): point `boresight_b` at the target's center of mass.
    /// Meaningful only under the RPO component; an ADCS component without RPO
    /// target context fails at guidance resolve because no target slot exists.
    TargetPointing {
        /// Body-frame boresight direction.
        boresight_b: [f64; 3],
        /// Body-frame secondary (roll-resolving) direction.
        secondary_b: [f64; 3],
    },
    /// RPO mode (M9): align the chaser docking axis with the target
    /// docking port. Meaningful only under the RPO component; an ADCS
    /// component without RPO target context fails at guidance resolve because
    /// no target slot exists.
    PortAlignment {
        /// Chaser body docking-axis boresight (unit).
        chaser_boresight_b: [f64; 3],
        /// Chaser body roll-reference direction (unit).
        chaser_reference_b: [f64; 3],
    },
}

/// Eigenaxis slew shaping configuration.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct SlewDto {
    /// Maximum slew rate about the eigenaxis, rad/s.
    pub max_rate_rad_s: f64,
    /// Maximum slew angular acceleration about the eigenaxis, rad/s^2.
    pub max_accel_rad_s2: f64,
}

/// Attitude controller configuration.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum ControllerDto {
    /// Quaternion-feedback PD.
    Pd {
        /// Proportional gains, N*m per rad, per body axis.
        kp_nm_per_rad: [f64; 3],
        /// Derivative gains, N*m*s per rad, per body axis.
        kd_nms_per_rad: [f64; 3],
    },
    /// Quaternion-feedback PID with clamped anti-windup integral state.
    Pid {
        /// Proportional gains, N*m per rad, per body axis.
        kp_nm_per_rad: [f64; 3],
        /// Derivative gains, N*m*s per rad, per body axis.
        kd_nms_per_rad: [f64; 3],
        /// Integral gains, N*m per (rad*s), per body axis.
        ki_nm_per_rad_s: [f64; 3],
        /// Anti-windup clamp on the integrated attitude error, rad*s.
        integral_limit_rad_s: [f64; 3],
    },
    /// Per-axis analytic-CARE LQR.
    Lqr {
        /// FSW-assumed principal-axis inertia diagonal, kg*m^2.
        inertia_b_kg_m2_diag: [f64; 3],
        /// State weight on the attitude error, 1/rad^2, per axis.
        q_angle_per_rad2: [f64; 3],
        /// State weight on the rate error, s^2/rad^2, per axis.
        q_rate_s2_per_rad2: [f64; 3],
        /// Control weight, 1/(N*m)^2, per axis.
        r_per_n2m2: [f64; 3],
    },
    /// B-dot magnetic detumble.
    Bdot {
        /// Dipole gain on the filtered field rate, A*m^2*s per tesla.
        gain_a_m2_s_per_t: f64,
        /// First-order filter time constant on dB_B/dt, seconds.
        filter_time_constant_s: f64,
    },
    /// Expression-scripted controller (three jit-VM expressions).
    Scripted {
        /// X-axis output expression (jit-VM source).
        tau_x: String,
        /// Y-axis output expression (jit-VM source).
        tau_y: String,
        /// Z-axis output expression (jit-VM source).
        tau_z: String,
        /// Named parameters resolved at expression compile time. A
        /// `BTreeMap` so lowering to the core's ordered pair list is
        /// deterministic (sorted key order).
        #[serde(default)]
        params: BTreeMap<String, f64>,
        /// Output interpretation: `"body_torque"` or `"dipole"`.
        output: String,
        /// Leak rate applied to the harness-owned integral slots, 1/s.
        #[serde(default)]
        integral_leak_per_s: f64,
        /// Clamp applied to the harness-owned integral slots, rad*s.
        #[serde(default = "default_integral_limit_rad_s")]
        integral_limit_rad_s: f64,
        /// Per-axis output clamp (N*m or A*m^2, per `output`).
        #[serde(default = "default_output_limit")]
        output_limit: [f64; 3],
    },
}

/// Default scripted-controller integral clamp, rad*s.
fn default_integral_limit_rad_s() -> f64 {
    1.0
}

/// Default scripted-controller per-axis output clamp.
fn default_output_limit() -> [f64; 3] {
    [1.0e3; 3]
}

/// Wheel torque allocator configuration.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct AllocatorDto {
    /// Null-space momentum unload gain, 1/s (0 disables unloading).
    pub null_space_unload_per_s: f64,
}

/// CMG steering allocator configuration.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct CmgSteeringDto {
    /// SR-inverse damping at full singularity, (N*m)^2*s^2.
    pub lambda0_n2m2s2: f64,
    /// Scale of the singularity measure in the damping schedule.
    pub singularity_measure_scale: f64,
}

/// Wheel momentum manager configuration.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct MomentumManagerDto {
    /// Total stored wheel momentum (RSS, N*m*s) triggering desaturation.
    pub h_trigger_nms: f64,
    /// Target total momentum (N*m*s) ending the desaturation stage.
    pub h_target_nms: f64,
    /// MTQ momentum-unload staging gain, 1/s (0 disables the MTQ stage).
    pub k_mtq_per_s: f64,
    /// Optional RCS desaturation stage.
    #[serde(default)]
    pub rcs: Option<RcsDesatDto>,
}

/// RCS desaturation stage configuration.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct RcsDesatDto {
    /// Momentum-to-torque staging gain routed to the RCS allocator, 1/s.
    pub k_per_s: f64,
}

/// Run controls.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct RunDto {
    /// Simulation start time, seconds.
    #[serde(default)]
    pub t_start_s: f64,
    /// Number of control ticks to run.
    pub tick_count: usize,
    /// Truth-segment integrator configuration; defaults to
    /// `AocsComponentRunRequest::default_integrator()` (dop853, rtol 1e-10,
    /// atol 1e-12).
    #[serde(default)]
    pub integrator: Option<IntegratorConfigDto>,
    /// Master determinism seed (all RNG substreams derive from it).
    pub seed: u64,
}

// ── Attitude subsystem (shared with `SpacecraftDto.attitude`) ────────────────

/// Mirror of [`native_core::mission::attitude::AttitudeSubsystem`]: mass
/// properties plus actuator and sensor hardware specs. Attached to
/// [`SpacecraftDto`] as the optional `attitude` field.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct AttitudeSubsystemDto {
    /// Rigid-body mass properties.
    pub mass_properties: MassPropertiesDto,
    /// Reaction-wheel hardware specs.
    #[serde(default)]
    pub reaction_wheels: Vec<ReactionWheelDto>,
    /// Control-moment-gyro hardware specs.
    #[serde(default)]
    pub cmgs: Vec<CmgDto>,
    /// Magnetorquer hardware specs.
    #[serde(default)]
    pub magnetorquers: Vec<MagnetorquerDto>,
    /// Rate-gyro hardware specs.
    #[serde(default)]
    pub gyros: Vec<GyroDto>,
    /// Star-tracker hardware specs.
    #[serde(default)]
    pub star_trackers: Vec<StarTrackerDto>,
    /// Magnetometer hardware specs.
    #[serde(default)]
    pub magnetometers: Vec<MagnetometerDto>,
    /// Sun-sensor hardware specs.
    #[serde(default)]
    pub sun_sensors: Vec<SunSensorDto>,
    /// Onboard orbit-knowledge channel.
    #[serde(default)]
    pub orbit_knowledge: Option<OrbitKnowledgeDto>,
    /// RCS propulsion system.
    #[serde(default)]
    pub rcs: Option<RcsSystemDto>,
}

/// Mirror of [`native_core::mission::attitude::MassProperties`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct MassPropertiesDto {
    /// Body-frame inertia tensor, kg*m^2 (symmetric positive definite).
    pub inertia_b_kg_m2: [[f64; 3]; 3],
    /// Center-of-mass offset from the body origin, m.
    pub com_offset_b_m: [f64; 3],
}

/// Mirror of [`native_core::mission::attitude::ReactionWheelSpec`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct ReactionWheelDto {
    /// Unique wheel name (RNG substreams derive from names).
    pub name: String,
    /// Body-frame spin axis (unit).
    pub spin_axis_b: [f64; 3],
    /// Maximum motor torque, N*m.
    pub max_torque_nm: f64,
    /// Maximum stored momentum, N*m*s.
    pub max_momentum_nms: f64,
    /// Rotor axial inertia, kg*m^2.
    pub rotor_inertia_kg_m2: f64,
}

/// Mirror of [`native_core::mission::attitude::CmgSpec`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct CmgDto {
    /// Unique CMG name.
    pub name: String,
    /// Body-frame gimbal axis (unit).
    pub gimbal_axis_b: [f64; 3],
    /// Body-frame wheel axis at zero gimbal angle (unit, orthogonal to
    /// the gimbal axis).
    pub wheel_axis_b_at_zero: [f64; 3],
    /// Rotor angular momentum, N*m*s.
    pub rotor_momentum_nms: f64,
    /// Maximum gimbal rate, rad/s.
    pub max_gimbal_rate_rad_s: f64,
    /// Optional gimbal angle limits `[min, max]`, rad.
    #[serde(default)]
    pub gimbal_limits_rad: Option<[f64; 2]>,
}

/// Mirror of [`native_core::mission::attitude::MagnetorquerSpec`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct MagnetorquerDto {
    /// Unique magnetorquer name.
    pub name: String,
    /// Body-frame dipole axis (unit).
    pub axis_b: [f64; 3],
    /// Maximum dipole moment, A*m^2.
    pub max_dipole_a_m2: f64,
}

/// Mirror of [`native_core::mission::attitude::GyroSpec`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct GyroDto {
    /// Unique gyro name.
    pub name: String,
    /// Sample rate, Hz.
    pub sample_rate_hz: f64,
    /// Angle random walk density, rad/sqrt(s).
    pub arw_rad_per_sqrt_s: f64,
    /// Rate random walk (bias instability) density, (rad/s)/sqrt(s).
    pub rrw_rad_per_s_per_sqrt_s: f64,
    /// Initial bias 1-sigma, rad/s.
    pub initial_bias_sigma_rad_s: f64,
    /// Optional misalignment matrix.
    #[serde(default)]
    pub misalignment: Option<[[f64; 3]; 3]>,
}

/// Mirror of [`native_core::mission::attitude::StarTrackerSpec`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct StarTrackerDto {
    /// Unique star-tracker name.
    pub name: String,
    /// Sample rate, Hz.
    pub sample_rate_hz: f64,
    /// Sensor-to-body mounting quaternion, scalar-first Hamilton.
    pub q_bs: [f64; 4],
    /// Cross-boresight noise 1-sigma, rad.
    pub sigma_cross_rad: f64,
    /// About-boresight (roll) noise 1-sigma, rad.
    pub sigma_roll_rad: f64,
    /// Sun exclusion half-angle, rad.
    pub sun_exclusion_rad: f64,
    /// Earth exclusion half-angle, rad.
    pub earth_exclusion_rad: f64,
    /// Maximum tracked body rate, rad/s.
    pub max_rate_rad_s: f64,
}

/// Mirror of [`native_core::mission::attitude::MagnetometerSpec`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct MagnetometerDto {
    /// Unique magnetometer name.
    pub name: String,
    /// Sample rate, Hz.
    pub sample_rate_hz: f64,
    /// Per-axis noise 1-sigma, tesla.
    pub sigma_t: f64,
    /// Body-frame bias, tesla.
    pub bias_b_t: [f64; 3],
    /// Optional misalignment matrix.
    #[serde(default)]
    pub misalignment: Option<[[f64; 3]; 3]>,
}

/// Mirror of [`native_core::mission::attitude::SunSensorSpec`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct SunSensorDto {
    /// Unique sun-sensor name.
    pub name: String,
    /// Sample rate, Hz.
    pub sample_rate_hz: f64,
    /// Body-frame boresight direction (unit).
    pub boresight_b: [f64; 3],
    /// Field-of-view half angle, rad (in (0, pi]).
    pub fov_half_angle_rad: f64,
    /// Angular noise 1-sigma, rad.
    pub sigma_rad: f64,
}

/// Mirror of [`native_core::mission::attitude::OrbitKnowledgeSpec`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum OrbitKnowledgeDto {
    /// Perfect (truth) orbit knowledge.
    Truth,
    /// GPS-like noisy orbit knowledge.
    GpsNoise {
        /// Per-axis position noise 1-sigma, km.
        position_sigma_km: f64,
        /// Per-axis velocity noise 1-sigma, km/s.
        velocity_sigma_km_s: f64,
    },
}

/// Mirror of an RCS [`native_core::mission::spacecraft::PropulsionSystem`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct RcsSystemDto {
    /// Fuel tanks.
    pub tanks: Vec<FuelTankDto>,
    /// RCS thrusters.
    pub thrusters: Vec<RcsThrusterDto>,
    /// Tank index feeding each thruster (parallel to `thrusters`).
    pub thruster_tank_map: Vec<usize>,
}

/// Mirror of [`native_core::mission::spacecraft::FuelTank`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct FuelTankDto {
    /// Unique tank name.
    pub name: String,
    /// Fuel mass, kg.
    pub fuel_mass_kg: f64,
}

/// Mirror of [`native_core::mission::spacecraft::ThrusterSpec`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct RcsThrusterDto {
    /// Unique thruster name.
    pub name: String,
    /// Body-frame mounting position, m.
    pub position_b_m: [f64; 3],
    /// Body-frame thrust direction (unit).
    pub direction_b: [f64; 3],
    /// Maximum thrust, N.
    pub max_thrust_n: f64,
    /// Specific impulse, s.
    pub isp_s: f64,
}

// ── Attitude hardware lowering ───────────────────────────────────────────────

/// Lower a [`MassPropertiesDto`] through the core validated constructor.
fn mass_properties_into_core(
    dto: &MassPropertiesDto,
    path: &str,
) -> Result<MassProperties, CliError> {
    MassProperties::new(dto.inertia_b_kg_m2, dto.com_offset_b_m)
        .map_err(|e| CliError::from(e).at(path))
}

/// Lower the reaction-wheel spec list through the core constructors.
fn reaction_wheels_into_core(
    dtos: &[ReactionWheelDto],
    path: &str,
) -> Result<Vec<ReactionWheelSpec>, CliError> {
    dtos.iter()
        .map(|dto| {
            ReactionWheelSpec::new(
                dto.name.clone(),
                dto.spin_axis_b,
                dto.max_torque_nm,
                dto.max_momentum_nms,
                dto.rotor_inertia_kg_m2,
            )
            .map_err(|e| CliError::from(e).at(path))
        })
        .collect()
}

/// Lower the CMG spec list through the core constructors.
fn cmgs_into_core(dtos: &[CmgDto], path: &str) -> Result<Vec<CmgSpec>, CliError> {
    dtos.iter()
        .map(|dto| {
            CmgSpec::new(
                dto.name.clone(),
                dto.gimbal_axis_b,
                dto.wheel_axis_b_at_zero,
                dto.rotor_momentum_nms,
                dto.max_gimbal_rate_rad_s,
                dto.gimbal_limits_rad.map(|limits| (limits[0], limits[1])),
            )
            .map_err(|e| CliError::from(e).at(path))
        })
        .collect()
}

/// Lower the magnetorquer spec list through the core constructors.
fn magnetorquers_into_core(
    dtos: &[MagnetorquerDto],
    path: &str,
) -> Result<Vec<MagnetorquerSpec>, CliError> {
    dtos.iter()
        .map(|dto| {
            MagnetorquerSpec::new(dto.name.clone(), dto.axis_b, dto.max_dipole_a_m2)
                .map_err(|e| CliError::from(e).at(path))
        })
        .collect()
}

/// Lower the gyro spec list through the core constructors.
fn gyros_into_core(dtos: &[GyroDto], path: &str) -> Result<Vec<GyroSpec>, CliError> {
    dtos.iter()
        .map(|dto| {
            GyroSpec::new(
                dto.name.clone(),
                dto.sample_rate_hz,
                dto.arw_rad_per_sqrt_s,
                dto.rrw_rad_per_s_per_sqrt_s,
                dto.initial_bias_sigma_rad_s,
                dto.misalignment,
            )
            .map_err(|e| CliError::from(e).at(path))
        })
        .collect()
}

/// Lower the star-tracker spec list through the core constructors.
fn star_trackers_into_core(
    dtos: &[StarTrackerDto],
    path: &str,
) -> Result<Vec<StarTrackerSpec>, CliError> {
    dtos.iter()
        .map(|dto| {
            StarTrackerSpec::new(
                dto.name.clone(),
                dto.sample_rate_hz,
                dto.q_bs,
                dto.sigma_cross_rad,
                dto.sigma_roll_rad,
                dto.sun_exclusion_rad,
                dto.earth_exclusion_rad,
                dto.max_rate_rad_s,
            )
            .map_err(|e| CliError::from(e).at(path))
        })
        .collect()
}

/// Lower the magnetometer spec list through the core constructors.
fn magnetometers_into_core(
    dtos: &[MagnetometerDto],
    path: &str,
) -> Result<Vec<MagnetometerSpec>, CliError> {
    dtos.iter()
        .map(|dto| {
            MagnetometerSpec::new(
                dto.name.clone(),
                dto.sample_rate_hz,
                dto.sigma_t,
                dto.bias_b_t,
                dto.misalignment,
            )
            .map_err(|e| CliError::from(e).at(path))
        })
        .collect()
}

/// Lower the sun-sensor spec list through the core constructors.
fn sun_sensors_into_core(
    dtos: &[SunSensorDto],
    path: &str,
) -> Result<Vec<SunSensorSpec>, CliError> {
    dtos.iter()
        .map(|dto| {
            SunSensorSpec::new(
                dto.name.clone(),
                dto.sample_rate_hz,
                dto.boresight_b,
                dto.fov_half_angle_rad,
                dto.sigma_rad,
            )
            .map_err(|e| CliError::from(e).at(path))
        })
        .collect()
}

/// Lower an [`OrbitKnowledgeDto`] (pure data, validated by the core spec).
fn orbit_knowledge_into_core(dto: &OrbitKnowledgeDto) -> OrbitKnowledgeSpec {
    match dto {
        OrbitKnowledgeDto::Truth => OrbitKnowledgeSpec::Truth,
        OrbitKnowledgeDto::GpsNoise {
            position_sigma_km,
            velocity_sigma_km_s,
        } => OrbitKnowledgeSpec::GpsNoise {
            position_sigma_km: *position_sigma_km,
            velocity_sigma_km_s: *velocity_sigma_km_s,
        },
    }
}

/// Lower an [`RcsSystemDto`] through the core `mission/spacecraft.rs`
/// constructors.
pub(crate) fn rcs_into_core(dto: &RcsSystemDto, path: &str) -> Result<PropulsionSystem, CliError> {
    let tanks = dto
        .tanks
        .iter()
        .map(|tank| {
            FuelTank::new(tank.name.clone(), tank.fuel_mass_kg)
                .map_err(|e| CliError::from(e).at(path))
        })
        .collect::<Result<Vec<_>, _>>()?;
    let thrusters = dto
        .thrusters
        .iter()
        .map(|thruster| {
            ThrusterSpec::new(
                thruster.name.clone(),
                thruster.position_b_m,
                thruster.direction_b,
                thruster.max_thrust_n,
                thruster.isp_s,
            )
            .map_err(|e| CliError::from(e).at(path))
        })
        .collect::<Result<Vec<_>, _>>()?;
    PropulsionSystem::new(tanks, thrusters, dto.thruster_tank_map.clone())
        .map_err(|e| CliError::from(e).at(path))
}

/// Lower an [`AttitudeSubsystemDto`] into a validated mission
/// [`AttitudeSubsystem`] (the `Spacecraft::with_attitude` payload used by
/// the propagate lowering in `translate.rs`).
pub(crate) fn attitude_subsystem_into_core(
    dto: &AttitudeSubsystemDto,
    path: &str,
) -> Result<AttitudeSubsystem, CliError> {
    let mass_properties = mass_properties_into_core(&dto.mass_properties, path)?;
    let mut subsystem = AttitudeSubsystem::new(mass_properties)
        .with_reaction_wheels(reaction_wheels_into_core(&dto.reaction_wheels, path)?)
        .map_err(|e| CliError::from(e).at(path))?
        .with_cmgs(cmgs_into_core(&dto.cmgs, path)?)
        .map_err(|e| CliError::from(e).at(path))?
        .with_magnetorquers(magnetorquers_into_core(&dto.magnetorquers, path)?)
        .map_err(|e| CliError::from(e).at(path))?
        .with_gyros(gyros_into_core(&dto.gyros, path)?)
        .map_err(|e| CliError::from(e).at(path))?
        .with_star_trackers(star_trackers_into_core(&dto.star_trackers, path)?)
        .map_err(|e| CliError::from(e).at(path))?
        .with_magnetometers(magnetometers_into_core(&dto.magnetometers, path)?)
        .map_err(|e| CliError::from(e).at(path))?
        .with_sun_sensors(sun_sensors_into_core(&dto.sun_sensors, path)?)
        .map_err(|e| CliError::from(e).at(path))?;
    if let Some(orbit_knowledge) = &dto.orbit_knowledge {
        subsystem = subsystem
            .with_orbit_knowledge(orbit_knowledge_into_core(orbit_knowledge))
            .map_err(|e| CliError::from(e).at(path))?;
    }
    Ok(subsystem)
}

// ── Simulation-request lowering ──────────────────────────────────────────────

/// Lower a [`MagneticFieldDto`] (pure data).
pub(crate) fn magnetic_field_into_core(dto: &MagneticFieldDto) -> MagneticFieldConfig {
    match dto {
        MagneticFieldDto::Dipole {
            epoch_decimal_year,
            gmst0_rad,
        } => MagneticFieldConfig::Dipole {
            epoch_decimal_year: *epoch_decimal_year,
            gmst0_rad: *gmst0_rad,
        },
        MagneticFieldDto::Igrf {
            epoch_decimal_year,
            gmst0_rad,
            n_max,
        } => MagneticFieldConfig::Igrf {
            epoch_decimal_year: *epoch_decimal_year,
            gmst0_rad: *gmst0_rad,
            n_max: *n_max,
        },
    }
}

/// Lower a [`TorqueConfigDto`] and validate it in place.
pub(crate) fn torque_into_core(
    dto: &TorqueConfigDto,
    path: &str,
) -> Result<TorqueModelConfig, CliError> {
    let config = match dto {
        TorqueConfigDto::GravityGradient { mu_km3_s2 } => TorqueModelConfig::GravityGradient {
            mu_km3_s2: *mu_km3_s2,
        },
        TorqueConfigDto::Magnetic {
            residual_dipole_b_a_m2,
            field,
        } => TorqueModelConfig::Magnetic {
            residual_dipole_b_a_m2: *residual_dipole_b_a_m2,
            field: magnetic_field_into_core(field),
        },
    };
    config.validate().map_err(|e| CliError::from(e).at(path))?;
    Ok(config)
}

/// Lower an [`EnvironmentDto`] into a validated [`AocsEnvironmentSpec`].
pub(crate) fn environment_into_core(
    dto: &EnvironmentDto,
    path: &str,
) -> Result<AocsEnvironmentSpec, CliError> {
    let eclipse = match &dto.eclipse {
        None => None,
        Some(eclipse) => {
            let model = EclipseModel::parse(&eclipse.model).ok_or_else(|| {
                CliError::parse(format!(
                    "unknown eclipse model '{}' (supported: {})",
                    eclipse.model,
                    EclipseModel::supported_ids().join(", "),
                ))
                .at(path)
            })?;
            Some(EclipseSpec {
                model,
                occulting_body_radius_km: eclipse.occulting_body_radius_km,
                sun_radius_km: eclipse.sun_radius_km,
            })
        }
    };
    let spec = AocsEnvironmentSpec {
        sun: dto.sun.as_ref().map(|sun| SunModelSpec {
            direction_i: sun.direction_i,
            distance_km: sun.distance_km,
        }),
        magnetic_field: dto.magnetic_field.as_ref().map(magnetic_field_into_core),
        eclipse,
    };
    spec.validate().map_err(|e| CliError::from(e).at(path))?;
    Ok(spec)
}

/// Lower an [`EstimatorDto`] and validate it in place.
pub(crate) fn estimator_into_core(
    dto: &EstimatorDto,
    path: &str,
) -> Result<EstimatorConfig, CliError> {
    let config = match dto {
        EstimatorDto::PerfectNav => EstimatorConfig::PerfectNav,
        EstimatorDto::Mekf {
            sigma_v_rad_per_sqrt_s,
            sigma_u_rad_per_s_per_sqrt_s,
            initial_attitude,
            sigma_att0_rad,
            sigma_bias0_rad_s,
            gate_chi2,
        } => EstimatorConfig::Mekf(MekfConfig {
            sigma_v_rad_per_sqrt_s: *sigma_v_rad_per_sqrt_s,
            sigma_u_rad_per_s_per_sqrt_s: *sigma_u_rad_per_s_per_sqrt_s,
            initial_attitude: match initial_attitude {
                InitialAttitudeDto::Quaternion { q_bi } => InitialAttitude::Quaternion(*q_bi),
                InitialAttitudeDto::Triad => InitialAttitude::Triad,
            },
            sigma_att0_rad: *sigma_att0_rad,
            sigma_bias0_rad_s: *sigma_bias0_rad_s,
            gate_chi2: *gate_chi2,
        }),
    };
    config.validate().map_err(|e| CliError::from(e).at(path))?;
    Ok(config)
}

/// Lower a [`GuidanceModeDto`] (pure data; per-mode validation runs inside
/// `ModeTimeline::new`, re-checked per entry for a precise path).
pub(crate) fn guidance_mode_into_core(dto: &GuidanceModeDto) -> GuidanceModeConfig {
    match dto {
        GuidanceModeDto::InertialHold { q_ri } => GuidanceModeConfig::InertialHold { q_ri: *q_ri },
        GuidanceModeDto::LvlhHold => GuidanceModeConfig::LvlhHold,
        GuidanceModeDto::SunPointing {
            boresight_b,
            secondary_b,
        } => GuidanceModeConfig::SunPointing {
            boresight_b: *boresight_b,
            secondary_b: *secondary_b,
        },
        GuidanceModeDto::GroundTargetTrack {
            boresight_b,
            secondary_b,
            target_lat_rad,
            target_lon_rad,
            body_radius_km,
            rotation_rate_rad_s,
            gmst0_rad,
        } => GuidanceModeConfig::GroundTargetTrack {
            boresight_b: *boresight_b,
            secondary_b: *secondary_b,
            target_lat_rad: *target_lat_rad,
            target_lon_rad: *target_lon_rad,
            body_radius_km: *body_radius_km,
            rotation_rate_rad_s: *rotation_rate_rad_s,
            gmst0_rad: *gmst0_rad,
        },
        GuidanceModeDto::VelocityAligned {
            boresight_b,
            secondary_b,
        } => GuidanceModeConfig::VelocityAligned {
            boresight_b: *boresight_b,
            secondary_b: *secondary_b,
        },
        GuidanceModeDto::QuaternionProfile { times_s, q_ri } => {
            GuidanceModeConfig::QuaternionProfile {
                times_s: times_s.clone(),
                q_ri: q_ri.clone(),
            }
        }
        GuidanceModeDto::Detumble => GuidanceModeConfig::Detumble,
        GuidanceModeDto::TargetPointing {
            boresight_b,
            secondary_b,
        } => GuidanceModeConfig::TargetPointing {
            boresight_b: *boresight_b,
            secondary_b: *secondary_b,
        },
        GuidanceModeDto::PortAlignment {
            chaser_boresight_b,
            chaser_reference_b,
        } => GuidanceModeConfig::PortAlignment {
            chaser_boresight_b: *chaser_boresight_b,
            chaser_reference_b: *chaser_reference_b,
        },
    }
}

/// Lower the guidance entry list into a validated [`ModeTimeline`],
/// pinning per-entry mode failures to `{path}/N`.
fn guidance_into_core(dtos: &[GuidanceEntryDto], path: &str) -> Result<ModeTimeline, CliError> {
    let mut entries = Vec::with_capacity(dtos.len());
    for (index, dto) in dtos.iter().enumerate() {
        let mode = guidance_mode_into_core(&dto.mode);
        mode.validate()
            .map_err(|e| CliError::from(e).at(&format!("{path}/{index}")))?;
        entries.push(ModeTimelineEntry {
            start_s: dto.start_s,
            mode,
        });
    }
    ModeTimeline::new(entries).map_err(|e| CliError::from(e).at(path))
}

/// Lower a [`ControllerDto`] and validate it in place (scripted
/// expressions parse and compile here, so a bad expression surfaces at
/// the controller path).
pub(crate) fn controller_into_core(
    dto: &ControllerDto,
    path: &str,
) -> Result<ControllerConfig, CliError> {
    let config = match dto {
        ControllerDto::Pd {
            kp_nm_per_rad,
            kd_nms_per_rad,
        } => ControllerConfig::QuaternionFeedbackPd {
            gains: PdGains {
                kp_nm_per_rad: *kp_nm_per_rad,
                kd_nms_per_rad: *kd_nms_per_rad,
            },
        },
        ControllerDto::Pid {
            kp_nm_per_rad,
            kd_nms_per_rad,
            ki_nm_per_rad_s,
            integral_limit_rad_s,
        } => ControllerConfig::Pid {
            gains: PidGains {
                kp_nm_per_rad: *kp_nm_per_rad,
                kd_nms_per_rad: *kd_nms_per_rad,
                ki_nm_per_rad_s: *ki_nm_per_rad_s,
                integral_limit_rad_s: *integral_limit_rad_s,
            },
        },
        ControllerDto::Lqr {
            inertia_b_kg_m2_diag,
            q_angle_per_rad2,
            q_rate_s2_per_rad2,
            r_per_n2m2,
        } => ControllerConfig::Lqr {
            config: LqrConfig {
                inertia_b_kg_m2_diag: *inertia_b_kg_m2_diag,
                q_angle_per_rad2: *q_angle_per_rad2,
                q_rate_s2_per_rad2: *q_rate_s2_per_rad2,
                r_per_n2m2: *r_per_n2m2,
            },
        },
        ControllerDto::Bdot {
            gain_a_m2_s_per_t,
            filter_time_constant_s,
        } => ControllerConfig::Bdot {
            config: BdotConfig {
                gain_a_m2_s_per_t: *gain_a_m2_s_per_t,
                filter_time_constant_s: *filter_time_constant_s,
            },
        },
        ControllerDto::Scripted {
            tau_x,
            tau_y,
            tau_z,
            params,
            output,
            integral_leak_per_s,
            integral_limit_rad_s,
            output_limit,
        } => {
            let output = match output.as_str() {
                "body_torque" => ScriptedOutputKind::BodyTorque,
                "dipole" => ScriptedOutputKind::Dipole,
                other => {
                    return Err(CliError::parse(format!(
                        "unknown scripted controller output '{other}' \
                         (supported: body_torque, dipole)",
                    ))
                    .at(path));
                }
            };
            ControllerConfig::Scripted {
                config: ScriptedControllerConfig {
                    tau_x: tau_x.clone(),
                    tau_y: tau_y.clone(),
                    tau_z: tau_z.clone(),
                    // BTreeMap iteration is sorted by key: the lowering to
                    // the core's ordered pair list is deterministic.
                    params: params
                        .iter()
                        .map(|(name, value)| (name.clone(), *value))
                        .collect(),
                    output,
                    integral_leak_per_s: *integral_leak_per_s,
                    integral_limit_rad_s: *integral_limit_rad_s,
                    output_limit: *output_limit,
                },
            }
        }
    };
    config.validate().map_err(|e| CliError::from(e).at(path))?;
    Ok(config)
}

/// The common FSW-block lowering shared by the ADCS component
/// ([`adcs_request_from_dto`]) and RPO component
/// (`rpo::rpo_request_from_dto`): everything on the FSW surface EXCEPT the
/// guidance timeline (which is ADCS-only — RPO drives per-phase attitude
/// modes off the phases).
pub(crate) type FswCommonConfig = (
    EstimatorConfig,
    ControllerConfig,
    WheelAllocatorConfig,
    Option<SlewConfig>,
    Option<CmgSteeringConfig>,
    Option<MomentumManagerConfig>,
);

/// Lower the FSW sub-DTOs shared by both simulation schemas into their
/// validated core configs, pinning each failure under `base_path`
/// (`/spec/fsw` for ADCS, `/spec/chaser/fsw` for RPO). The guidance
/// timeline is deliberately excluded — it is ADCS-only.
pub(crate) fn fsw_common_into_core(
    estimator: &EstimatorDto,
    controller: &ControllerDto,
    allocator: Option<&AllocatorDto>,
    slew: Option<&SlewDto>,
    cmg_steering: Option<&CmgSteeringDto>,
    momentum_manager: Option<&MomentumManagerDto>,
    base_path: &str,
) -> Result<FswCommonConfig, CliError> {
    let estimator = estimator_into_core(estimator, &format!("{base_path}/estimator"))?;
    let controller = controller_into_core(controller, &format!("{base_path}/controller"))?;
    let allocator = WheelAllocatorConfig {
        null_space_unload_per_s: allocator
            .map_or(0.0, |allocator| allocator.null_space_unload_per_s),
    };
    let slew = match slew {
        None => None,
        Some(slew) => {
            let config = SlewConfig {
                max_rate_rad_s: slew.max_rate_rad_s,
                max_accel_rad_s2: slew.max_accel_rad_s2,
            };
            config
                .validate()
                .map_err(|e| CliError::from(e).at(&format!("{base_path}/slew")))?;
            Some(config)
        }
    };
    let cmg_steering = cmg_steering.map(|cmg| CmgSteeringConfig {
        lambda0_n2m2s2: cmg.lambda0_n2m2s2,
        singularity_measure_scale: cmg.singularity_measure_scale,
    });
    let momentum_manager = match momentum_manager {
        None => None,
        Some(manager) => {
            let config = MomentumManagerConfig {
                h_trigger_nms: manager.h_trigger_nms,
                h_target_nms: manager.h_target_nms,
                k_mtq_per_s: manager.k_mtq_per_s,
                rcs: manager.rcs.as_ref().map(|rcs| RcsDesatConfig {
                    k_per_s: rcs.k_per_s,
                }),
            };
            config
                .validate()
                .map_err(|e| CliError::from(e).at(&format!("{base_path}/momentum_manager")))?;
            Some(config)
        }
    };
    Ok((
        estimator,
        controller,
        allocator,
        slew,
        cmg_steering,
        momentum_manager,
    ))
}

/// Enforce the magnetorquer / truth-side-field pairing rule shared by both
/// schemas and lower the field. Magnetorquers physically actuate against a
/// truth-side field, so the field is required exactly when magnetorquers
/// are declared. `attitude_label` / `field_label` name the two blocks in
/// the message (e.g. `spacecraft.attitude` / `truth_magnetic_field` for
/// ADCS, prefixed with `chaser.` for RPO); `field_path` is the JSON pointer
/// every failure is pinned to.
pub(crate) fn magnetorquer_field_pairing_check(
    has_magnetorquers: bool,
    field: Option<&MagneticFieldDto>,
    attitude_label: &str,
    field_label: &str,
    field_path: &str,
) -> Result<Option<MagneticFieldConfig>, CliError> {
    if has_magnetorquers && field.is_none() {
        return Err(CliError::validation(format!(
            "{attitude_label} declares magnetorquers but {field_label} is \
             absent — magnetorquers actuate against a truth-side field model"
        ))
        .at(field_path));
    }
    if !has_magnetorquers && field.is_some() {
        return Err(CliError::validation(format!(
            "{field_label} is declared but {attitude_label} has no \
             magnetorquers — drop the field or declare magnetorquer specs"
        ))
        .at(field_path));
    }
    match field {
        None => Ok(None),
        Some(field) => {
            let config = magnetic_field_into_core(field);
            config
                .validate()
                .map_err(|e| CliError::from(e).at(field_path))?;
            Ok(Some(config))
        }
    }
}

/// Assemble the [`SensorSuiteSpec`] from an attitude subsystem DTO, lowering
/// each sensor list through its core constructor at `path`. Shared by both
/// simulation schemas (hardware specs are re-validated here; suite-level
/// rules re-run in the core request validation).
pub(crate) fn sensor_suite_into_core(
    dto: &AttitudeSubsystemDto,
    path: &str,
) -> Result<SensorSuiteSpec, CliError> {
    Ok(SensorSuiteSpec {
        gyros: gyros_into_core(&dto.gyros, path)?,
        star_trackers: star_trackers_into_core(&dto.star_trackers, path)?,
        magnetometers: magnetometers_into_core(&dto.magnetometers, path)?,
        sun_sensors: sun_sensors_into_core(&dto.sun_sensors, path)?,
        orbit: dto.orbit_knowledge.as_ref().map(orbit_knowledge_into_core),
    })
}

/// Enforce the shared reaction-wheel / CMG `u8` count ceiling
/// (`RigidBodyLayout` stores counts as `u8`) and return the validated
/// counts. `op` names the component in the message; failures pin to `path`.
pub(crate) fn wheel_gimbal_u8_guard(
    wheel_count: usize,
    gimbal_count: usize,
    op: &str,
    path: &str,
) -> Result<(u8, u8), CliError> {
    if wheel_count > usize::from(u8::MAX) {
        return Err(CliError::validation(format!(
            "{op} supports at most {} reaction wheels (got {wheel_count})",
            u8::MAX,
        ))
        .at(path));
    }
    if gimbal_count > usize::from(u8::MAX) {
        return Err(CliError::validation(format!(
            "{op} supports at most {} CMGs (got {gimbal_count})",
            u8::MAX,
        ))
        .at(path));
    }
    Ok((wheel_count as u8, gimbal_count as u8))
}

fn reference_orbit_into_core(dto: &ReferenceOrbitDto) -> ReferenceOrbit {
    match dto {
        ReferenceOrbitDto::Kepler {
            mu_km3_s2,
            r0_km,
            v0_km_s,
        } => ReferenceOrbit::Kepler {
            mu_km3_s2: *mu_km3_s2,
            r0_km: *r0_km,
            v0_km_s: *v0_km_s,
        },
    }
}

pub(crate) fn optional_magnetic_field_into_core(
    dto: Option<&MagneticFieldDto>,
    path: &str,
) -> Result<Option<MagneticFieldConfig>, CliError> {
    dto.map(|field| {
        let config = magnetic_field_into_core(field);
        config.validate().map_err(|e| CliError::from(e).at(path))?;
        Ok(config)
    })
    .transpose()
}

/// Lower an embedded ADCS component into the spacecraft-derived core
/// component config. The parent simulation object's spacecraft and
/// initial_state are the only hardware/state source.
pub fn adcs_component_config_from_dto(
    dto: EmbeddedAdcsComponentDto,
) -> Result<AdcsComponentConfig, CliError> {
    let truth = match &dto.truth {
        AdcsComponentTruthDto::AttitudeOnly { reference_orbit } => {
            let reference_orbit = reference_orbit_into_core(reference_orbit);
            reference_orbit
                .validate()
                .map_err(|e| CliError::from(e).at("/spec/truth"))?;
            AdcsTruthConfig::AttitudeOnly { reference_orbit }
        }
        AdcsComponentTruthDto::Coupled { mu_km3_s2 } => {
            if !mu_km3_s2.is_finite() || *mu_km3_s2 <= 0.0 {
                return Err(CliError::validation(
                    "ADCS coupled truth mu_km3_s2 must be finite and positive",
                )
                .at("/spec/truth"));
            }
            let truth = AdcsTruthConfig::Coupled {
                mu_km3_s2: *mu_km3_s2,
            };
            truth
        }
    };

    let mut torques = Vec::with_capacity(dto.torques.len());
    for (index, torque) in dto.torques.iter().enumerate() {
        torques.push(torque_into_core(torque, &format!("/spec/torques/{index}"))?);
    }

    let environment = environment_into_core(&dto.environment, "/spec/environment")?;
    let truth_magnetic_field = optional_magnetic_field_into_core(
        dto.truth_magnetic_field.as_ref(),
        "/spec/truth_magnetic_field",
    )?;
    let guidance = guidance_into_core(&dto.fsw.guidance, "/spec/fsw/guidance")?;
    let (estimator, controller, allocator, slew, cmg_allocator, momentum_manager) =
        fsw_common_into_core(
            &dto.fsw.estimator,
            &dto.fsw.controller,
            dto.fsw.allocator.as_ref(),
            dto.fsw.slew.as_ref(),
            dto.fsw.cmg_steering.as_ref(),
            dto.fsw.momentum_manager.as_ref(),
            "/spec/fsw",
        )?;
    let integrator = match dto.run.integrator {
        Some(integrator) => {
            crate::translate::integrator_into_core(integrator, "/spec/run/integrator")?
        }
        None => AocsComponentRunRequest::default_integrator(),
    };

    Ok(AdcsComponentConfig::from_spacecraft(AdcsSpacecraftConfig {
        truth,
        torques,
        control_dt_s: dto.fsw.control_dt_s,
        tick_count: dto.run.tick_count,
        estimator,
        environment,
        truth_magnetic_field,
        guidance,
        controller,
        allocator,
        integrator,
        slew,
        cmg_allocator,
        momentum_manager,
        seed: dto.run.seed,
    }))
}

/// Build a validated [`AocsComponentRunRequest`] from an
/// [`AdcsComponentDto`].
///
/// Lowering only: the request's own `Validatable::validate` runs in the
/// operation's validate/run paths; the unified simulation engine revalidates
/// the ADCS component request while preparing its lane.
pub fn adcs_request_from_dto(dto: AdcsComponentDto) -> Result<AocsComponentRunRequest, CliError> {
    // The spacecraft's physical properties lower through the core validated
    // constructor exactly as the unified simulation spacecraft lowering does:
    // the DTO house rule delegates ALL structural validation to core
    // constructors. The constructed value is discarded — attitude-only truth
    // reads none of these fields, and coupled carry_mass reads mass_kg through
    // `CoupledTruthConfig` below — but the validation GATE must be consistent
    // across every component sharing the one `SpacecraftDto`.
    PhysicalProperties::new(
        dto.spacecraft.mass_kg,
        dto.spacecraft.area_m2,
        dto.spacecraft.cd,
        dto.spacecraft.cr,
    )
    .map_err(|e| CliError::from(e).at("/spec/spacecraft"))?;
    let attitude = dto.spacecraft.attitude.as_ref().ok_or_else(|| {
        CliError::validation(
            "ADCS component requires spacecraft.attitude (mass properties plus \
             actuator/sensor hardware specs)",
        )
        .at("/spec/spacecraft")
    })?;
    let attitude_path = "/spec/spacecraft/attitude";

    // Attitude hardware through the core validated constructors.
    let mass_properties = mass_properties_into_core(&attitude.mass_properties, attitude_path)?;
    let reaction_wheels = reaction_wheels_into_core(&attitude.reaction_wheels, attitude_path)?;
    let cmgs = cmgs_into_core(&attitude.cmgs, attitude_path)?;
    let magnetorquers = magnetorquers_into_core(&attitude.magnetorquers, attitude_path)?;
    let rcs = attitude
        .rcs
        .as_ref()
        .map(|rcs| rcs_into_core(rcs, attitude_path))
        .transpose()?;

    let wheel_count = reaction_wheels.len();
    let gimbal_count = cmgs.len();
    let (wheel_count_u8, gimbal_count_u8) =
        wheel_gimbal_u8_guard(wheel_count, gimbal_count, "ADCS component", attitude_path)?;

    // Truth mode: attitude-only (reference orbit) or coupled two-body base.
    // Under coupled truth with carry_mass, `spacecraft.mass_kg` is the ONLY
    // mass source for the live mass state (required for a coupled RCS
    // suite: the mass state divides the RCS force and integrates the mass
    // flow).
    let (coupled_flag, has_mass, reference_orbit, coupled) = match &dto.truth {
        TruthDto::AttitudeOnly { reference_orbit } => {
            let orbit = match reference_orbit {
                ReferenceOrbitDto::Kepler {
                    mu_km3_s2,
                    r0_km,
                    v0_km_s,
                } => ReferenceOrbit::Kepler {
                    mu_km3_s2: *mu_km3_s2,
                    r0_km: *r0_km,
                    v0_km_s: *v0_km_s,
                },
            };
            orbit
                .validate()
                .map_err(|e| CliError::from(e).at("/spec/truth"))?;
            (false, false, Some(orbit), None)
        }
        TruthDto::Coupled {
            mu_km3_s2,
            r0_km,
            v0_km_s,
            carry_mass,
        } => {
            let config = CoupledTruthConfig {
                mu_km3_s2: *mu_km3_s2,
                r0_km: *r0_km,
                v0_km_s: *v0_km_s,
                mass0_kg: carry_mass.then_some(dto.spacecraft.mass_kg),
            };
            config
                .validate()
                .map_err(|e| CliError::from(e).at("/spec/truth"))?;
            (true, *carry_mass, None, Some(config))
        }
    };

    let layout = RigidBodyLayout::new(coupled_flag, has_mass, wheel_count_u8, gimbal_count_u8)
        .map_err(|e| CliError::from(e).at("/spec/truth"))?;

    // Truth-side magnetic field pairing surfaced at the field's own path
    // (the actuator-suite validation enforces the same rule with a
    // suite-relative message).
    let truth_magnetic_field = magnetorquer_field_pairing_check(
        !magnetorquers.is_empty(),
        dto.truth_magnetic_field.as_ref(),
        "spacecraft.attitude",
        "truth_magnetic_field",
        "/spec/truth_magnetic_field",
    )?;

    let mut torques = Vec::with_capacity(dto.torques.len());
    for (index, torque) in dto.torques.iter().enumerate() {
        torques.push(torque_into_core(torque, &format!("/spec/torques/{index}"))?);
    }

    let environment = environment_into_core(&dto.environment, "/spec/environment")?;

    // Sensor suite (hardware specs already validated by their `new`
    // constructors above; suite-level rules re-run in the core request
    // validation). Shared with the RPO component.
    let sensors = sensor_suite_into_core(attitude, attitude_path)?;

    // FSW stack. Guidance is ADCS-only; the rest of the FSW surface lowers
    // through the shared helper (the RPO component takes the SAME path).
    let guidance = guidance_into_core(&dto.fsw.guidance, "/spec/fsw/guidance")?;
    let (estimator, controller, allocator, slew, cmg_allocator, momentum_manager) =
        fsw_common_into_core(
            &dto.fsw.estimator,
            &dto.fsw.controller,
            dto.fsw.allocator.as_ref(),
            dto.fsw.slew.as_ref(),
            dto.fsw.cmg_steering.as_ref(),
            dto.fsw.momentum_manager.as_ref(),
            "/spec/fsw",
        )?;

    // Run controls: reuse the shared integrator DTO, defaulting to the
    // plan-frozen DOP853 configuration.
    let integrator = match dto.run.integrator {
        Some(integrator) => {
            crate::translate::integrator_into_core(integrator, "/spec/run/integrator")?
        }
        None => AocsComponentRunRequest::default_integrator(),
    };

    let wheel_momenta0_nms = dto
        .initial_state
        .wheel_momenta0_nms
        .clone()
        .unwrap_or_else(|| vec![0.0; wheel_count]);

    let rigid_body = RigidBodySpec {
        mass_properties,
        layout,
        torques,
        reference_orbit,
        actuators: Some(ActuatorSuiteSpec {
            reaction_wheels,
            magnetorquers,
            magnetic_field: truth_magnetic_field,
            cmgs,
            rcs,
        }),
    };

    Ok(AocsComponentRunRequest {
        rigid_body,
        q0_bi: dto.initial_state.q0_bi,
        omega0_b_rad_s: dto.initial_state.omega0_b_rad_s,
        wheel_momenta0_nms,
        t_start_s: dto.run.t_start_s,
        control_dt_s: dto.fsw.control_dt_s,
        tick_count: dto.run.tick_count,
        estimator,
        sensors,
        environment,
        guidance,
        controller,
        allocator,
        integrator,
        slew,
        cmg_allocator,
        momentum_manager,
        coupled,
        seed: dto.run.seed,
    })
}

/// Lower a raw JSON ADCS component spec into a core component-kernel request.
///
/// FROZEN signature — `native-python` compiles against it.
pub fn adcs_request_from_value(
    spec: Value,
) -> Result<native_core::adcs::AocsComponentRunRequest, CliError> {
    let dto: AdcsComponentDto =
        serde_json::from_value(spec).map_err(|e| CliError::from(e).at("/spec"))?;
    adcs_request_from_dto(dto)
}

/// Lower a JSON string ADCS component spec into a core component-kernel request.
///
/// FROZEN signature — `native-python` compiles against it.
pub fn adcs_request_from_json(
    spec: &str,
) -> Result<native_core::adcs::AocsComponentRunRequest, CliError> {
    let value: Value = serde_json::from_str(spec)?;
    adcs_request_from_value(value)
}

/// Lower a JSON value ADCS component spec into a spacecraft-derived core
/// component config.
pub fn adcs_component_config_from_value(spec: Value) -> Result<AdcsComponentConfig, CliError> {
    let dto: EmbeddedAdcsComponentDto =
        serde_json::from_value(spec).map_err(|e| CliError::from(e).at("/spec"))?;
    adcs_component_config_from_dto(dto)
}

/// Lower a JSON string ADCS component spec into a spacecraft-derived core
/// component config.
pub fn adcs_component_config_from_json(spec: &str) -> Result<AdcsComponentConfig, CliError> {
    let value: Value = serde_json::from_str(spec)?;
    adcs_component_config_from_value(value)
}

#[cfg(test)]
mod tests {
    use native_core::{dynamics::integrators::IntegratorMethod, runtime::validation::Validatable};
    use serde_json::json;

    use super::*;
    use crate::error::ErrorKind;

    /// The canonical example spec (the envelope's `spec` member).
    fn example_spec() -> Value {
        crate::operations::adcs::example()
    }

    fn validate_adcs_request_spec(spec: Value) -> Result<(), crate::error::CliError> {
        let request = adcs_request_from_value(spec)?;
        request
            .validate()
            .map(|_| ())
            .map_err(|e| crate::error::CliError::from(e).at("/spec"))
    }

    #[test]
    fn example_spec_deserializes_and_lowers_with_frozen_defaults() {
        let dto: AdcsComponentDto =
            serde_json::from_value(example_spec()).expect("example spec deserializes");
        let request = adcs_request_from_dto(dto).expect("example spec lowers");

        // Wheel count 3, attitude-only non-coupled layout.
        assert_eq!(request.rigid_body.layout.wheel_count(), 3);
        assert!(!request.rigid_body.layout.coupled());
        assert!(!request.rigid_body.layout.has_mass());
        assert!(request.rigid_body.reference_orbit.is_some());
        assert!(request.coupled.is_none());
        assert_eq!(request.wheel_momenta0_nms, vec![0.0; 3]);

        // Controller is QuaternionFeedbackPd with the exact example gains.
        match &request.controller {
            ControllerConfig::QuaternionFeedbackPd { gains } => {
                assert_eq!(gains.kp_nm_per_rad, [0.02, 0.02, 0.016]);
                assert_eq!(gains.kd_nms_per_rad, [0.4, 0.4, 0.32]);
            }
            other => panic!("expected the PD controller, got {other:?}"),
        }

        assert_eq!(request.tick_count, 60);
        assert_eq!(request.seed, 42);
        assert_eq!(request.t_start_s, 0.0);
        assert_eq!(request.control_dt_s, 1.0);

        // Integrator defaults equal AocsComponentRunRequest::default_integrator.
        let defaults = AocsComponentRunRequest::default_integrator();
        assert_eq!(request.integrator.method, IntegratorMethod::Dop853);
        assert_eq!(request.integrator.rtol, 1.0e-10);
        assert_eq!(request.integrator.atol, 1.0e-12);
        assert_eq!(request.integrator.rtol, defaults.rtol);
        assert_eq!(request.integrator.atol, defaults.atol);
        assert_eq!(request.integrator.max_step, defaults.max_step);
        assert_eq!(request.integrator.min_step, defaults.min_step);
        assert_eq!(request.integrator.max_steps, defaults.max_steps);

        // The lowered request passes the core validation gate.
        request.validate().expect("example request validates");
    }

    #[test]
    fn unknown_keys_rejected_at_top_level_and_nested() {
        // Unknown top-level key.
        let mut spec = example_spec();
        spec["unexpected_key"] = json!(1.0);
        assert!(
            serde_json::from_value::<AdcsComponentDto>(spec).is_err(),
            "unknown top-level key must be rejected",
        );

        // Unknown nested key inside initial_state.
        let mut spec = example_spec();
        spec["initial_state"]["bogus"] = json!(true);
        assert!(
            serde_json::from_value::<AdcsComponentDto>(spec).is_err(),
            "unknown nested initial_state key must be rejected",
        );

        // Unknown nested key inside the attitude subsystem block.
        let mut spec = example_spec();
        spec["spacecraft"]["attitude"]["surprise"] = json!([]);
        assert!(
            serde_json::from_value::<AdcsComponentDto>(spec).is_err(),
            "unknown nested attitude key must be rejected",
        );
    }

    #[test]
    fn missing_attitude_rejected_at_spacecraft_path_naming_attitude() {
        let mut spec = example_spec();
        spec["spacecraft"]
            .as_object_mut()
            .expect("spacecraft object")
            .remove("attitude");
        let dto: AdcsComponentDto =
            serde_json::from_value(spec).expect("spec without attitude still deserializes");
        let err = adcs_request_from_dto(dto).expect_err("missing attitude must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/spacecraft"));
        assert!(
            err.message.contains("attitude"),
            "message must name the attitude field: {}",
            err.message,
        );
    }

    #[test]
    fn bad_initial_quaternion_surfaces_core_unit_norm_validation() {
        let mut spec = example_spec();
        spec["initial_state"]["q0_bi"] = json!([2.0, 0.0, 0.0, 0.0]);
        let dto: AdcsComponentDto = serde_json::from_value(spec).expect("deserializes");
        // Lowering succeeds (shape-only); the core request validation gate
        // rejects the non-unit quaternion.
        let request = adcs_request_from_dto(dto).expect("lowering is shape-only");
        let err = request
            .validate()
            .expect_err("non-unit q0_bi must be rejected");
        let err = crate::error::CliError::from(err).at("/spec");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert!(
            err.message.contains("q0_bi"),
            "message must name q0_bi: {}",
            err.message,
        );
    }

    #[test]
    fn scripted_controller_with_unparsable_expression_rejected_at_controller_path() {
        let mut spec = example_spec();
        spec["fsw"]["controller"] = json!({
            "type": "scripted",
            "tau_x": "this is (not an expression",
            "tau_y": "0.0",
            "tau_z": "0.0",
            "output": "body_torque"
        });
        let dto: AdcsComponentDto = serde_json::from_value(spec).expect("deserializes");
        let err = adcs_request_from_dto(dto).expect_err("unparsable expression must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/fsw/controller"));
        assert!(
            err.message.contains("tau_x"),
            "message must name the failing axis: {}",
            err.message,
        );
    }

    #[test]
    fn magnetorquers_without_truth_field_rejected_naming_the_field() {
        let mut spec = example_spec();
        spec["spacecraft"]["attitude"]["magnetorquers"] = json!([
            { "name": "mtq-x", "axis_b": [1.0, 0.0, 0.0], "max_dipole_a_m2": 20.0 },
            { "name": "mtq-y", "axis_b": [0.0, 1.0, 0.0], "max_dipole_a_m2": 20.0 },
            { "name": "mtq-z", "axis_b": [0.0, 0.0, 1.0], "max_dipole_a_m2": 20.0 }
        ]);
        let dto: AdcsComponentDto = serde_json::from_value(spec).expect("deserializes");
        let err = adcs_request_from_dto(dto).expect_err("mtqs without truth field rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/truth_magnetic_field"));
        assert!(
            err.message.contains("truth_magnetic_field"),
            "message must name the field: {}",
            err.message,
        );
    }

    #[test]
    fn coupled_rcs_without_carry_mass_surfaces_the_core_has_mass_rule() {
        let mut spec = example_spec();
        spec["truth"] = json!({
            "type": "coupled",
            "mu_km3_s2": 398600.4418,
            "r0_km": [7000.0, 0.0, 0.0],
            "v0_km_s": [0.0, 7.546053, 0.0],
            "carry_mass": false
        });
        spec["spacecraft"]["attitude"]["rcs"] = json!({
            "tanks": [ { "name": "tank", "fuel_mass_kg": 10.0 } ],
            "thrusters": [
                { "name": "t1", "position_b_m": [1.0, 0.0, 0.0], "direction_b": [0.0, 1.0, 0.0],
                  "max_thrust_n": 10.0, "isp_s": 220.0 },
                { "name": "t2", "position_b_m": [0.0, 1.0, 0.0], "direction_b": [0.0, 0.0, 1.0],
                  "max_thrust_n": 10.0, "isp_s": 220.0 },
                { "name": "t3", "position_b_m": [0.0, 0.0, 1.0], "direction_b": [1.0, 0.0, 0.0],
                  "max_thrust_n": 10.0, "isp_s": 220.0 }
            ],
            "thruster_tank_map": [0, 0, 0]
        });
        let dto: AdcsComponentDto = serde_json::from_value(spec).expect("deserializes");
        let request = adcs_request_from_dto(dto).expect("lowering is shape-only");
        let err = request
            .validate()
            .expect_err("coupled RCS without a mass state must be rejected");
        let message = err.to_string();
        assert!(
            message.contains("has_mass"),
            "message must surface the core has_mass rule: {message}",
        );
    }

    /// The required spacecraft physical fields (mass_kg/area_m2/cd/cr)
    /// must pass the SAME core gate (`PhysicalProperties::new`) as unified
    /// simulation spacecraft lowering.
    #[test]
    fn spacecraft_physical_properties_are_gated_by_the_core_constructor() {
        let cases = [
            ("mass_kg", json!(-5.0), "mass_kg"),
            ("area_m2", json!(-1.0), "area_m2"),
            ("cd", json!(-2.2), "cd"),
            ("cr", json!(-1.2), "cr"),
        ];
        for (field, value, needle) in cases {
            let mut spec = example_spec();
            spec["spacecraft"][field] = value;
            let dto: AdcsComponentDto = serde_json::from_value(spec).expect("deserializes");
            let err = adcs_request_from_dto(dto)
                .expect_err("an invalid spacecraft physical field must be rejected");
            assert_eq!(
                err.path.as_deref(),
                Some("/spec/spacecraft"),
                "{field}: error must locate the spacecraft block",
            );
            assert!(
                err.message.contains(needle),
                "{field}: message must name the field: {}",
                err.message,
            );
        }
    }

    #[test]
    fn igrf_field_dto_deserializes_and_lowers_to_the_core_variant() {
        let dto: MagneticFieldDto = serde_json::from_value(json!({
            "type": "igrf",
            "epoch_decimal_year": 2026.0,
            "gmst0_rad": 0.25,
            "n_max": 8
        }))
        .expect("igrf field dict deserializes");
        assert_eq!(
            magnetic_field_into_core(&dto),
            MagneticFieldConfig::Igrf {
                epoch_decimal_year: 2026.0,
                gmst0_rad: 0.25,
                n_max: 8,
            },
        );
    }

    #[test]
    fn igrf_field_dto_defaults_n_max_to_the_full_degree_13() {
        let dto: MagneticFieldDto = serde_json::from_value(json!({
            "type": "igrf",
            "epoch_decimal_year": 2026.0,
            "gmst0_rad": 0.25
        }))
        .expect("igrf field dict without n_max deserializes");
        assert_eq!(
            magnetic_field_into_core(&dto),
            MagneticFieldConfig::Igrf {
                epoch_decimal_year: 2026.0,
                gmst0_rad: 0.25,
                n_max: 13,
            },
        );
    }

    #[test]
    fn igrf_field_dto_rejects_unknown_keys() {
        assert!(
            serde_json::from_value::<MagneticFieldDto>(json!({
                "type": "igrf",
                "epoch_decimal_year": 2026.0,
                "gmst0_rad": 0.25,
                "surprise": 1.0
            }))
            .is_err(),
            "an unknown key inside the igrf object must be rejected",
        );
    }

    #[test]
    fn dipole_field_dto_shape_still_round_trips_unchanged() {
        let dto: MagneticFieldDto = serde_json::from_value(json!({
            "type": "dipole",
            "epoch_decimal_year": 2025.0,
            "gmst0_rad": 0.5
        }))
        .expect("the existing dipole dict shape still deserializes");
        assert_eq!(
            magnetic_field_into_core(&dto),
            MagneticFieldConfig::Dipole {
                epoch_decimal_year: 2025.0,
                gmst0_rad: 0.5,
            },
        );
    }

    /// The example spec with a magnetorquer suite added and the dipole
    /// truth field swapped for igrf (mirrors
    /// `magnetorquers_without_truth_field_rejected_naming_the_field`).
    fn example_spec_with_igrf_truth_field(n_max: Option<u8>) -> Value {
        let mut spec = example_spec();
        spec["spacecraft"]["attitude"]["magnetorquers"] = json!([
            { "name": "mtq-x", "axis_b": [1.0, 0.0, 0.0], "max_dipole_a_m2": 20.0 },
            { "name": "mtq-y", "axis_b": [0.0, 1.0, 0.0], "max_dipole_a_m2": 20.0 },
            { "name": "mtq-z", "axis_b": [0.0, 0.0, 1.0], "max_dipole_a_m2": 20.0 }
        ]);
        let mut field = json!({
            "type": "igrf",
            "epoch_decimal_year": 2026.0,
            "gmst0_rad": 0.25
        });
        if let Some(n_max) = n_max {
            field["n_max"] = json!(n_max);
        }
        spec["truth_magnetic_field"] = field;
        spec
    }

    #[test]
    fn igrf_truth_field_spec_passes_request_validation() {
        validate_adcs_request_spec(example_spec_with_igrf_truth_field(Some(8)))
            .expect("a full spec with an igrf truth field and a magnetorquer suite validates");
    }

    #[test]
    fn igrf_truth_field_with_n_max_zero_fails_naming_n_max() {
        let err = validate_adcs_request_spec(example_spec_with_igrf_truth_field(Some(0)))
            .expect_err("n_max 0 must be rejected by the core validate arm");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert!(
            err.message.contains("n_max"),
            "message must name n_max: {}",
            err.message,
        );
    }

    #[test]
    fn igrf_truth_field_epoch_outside_the_sanctioned_window_is_rejected() {
        for epoch in [1899.0, 2031.0] {
            let mut spec = example_spec_with_igrf_truth_field(None);
            spec["truth_magnetic_field"]["epoch_decimal_year"] = json!(epoch);
            let err = validate_adcs_request_spec(spec)
                .expect_err("an epoch outside [1900, 2030] must be rejected by core");
            assert_eq!(err.kind, ErrorKind::Validation);
            assert!(
                err.message.contains("epoch_decimal_year"),
                "epoch {epoch}: message must name epoch_decimal_year: {}",
                err.message,
            );
        }
    }

    #[test]
    fn spacecraft_dto_regression_attitude_block_is_additive() {
        let mut spec = example_spec();
        spec["spacecraft"]["attitude"] = example_spec()["spacecraft"]["attitude"].clone();
        let spacecraft_dto: crate::dto::spacecraft::SpacecraftDto =
            serde_json::from_value(spec["spacecraft"].clone()).expect("spacecraft deserializes");
        let spacecraft = crate::translate::spacecraft_into_core(spacecraft_dto, "/spec/spacecraft")
            .expect("spacecraft with attitude lowers");
        assert!(
            spacecraft.attitude().is_some(),
            "Spacecraft::attitude() must be Some after lowering an attitude block",
        );
    }
}
