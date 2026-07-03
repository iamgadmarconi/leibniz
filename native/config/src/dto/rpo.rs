//! The single FROZEN RPO transport schema (owned by the
//! rpo-config-transport package): every JSON `simulate-rpo` spec — CLI,
//! Python bindings, and golden tests alike — is lowered through this
//! module and nowhere else.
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
//! - The FSW block reuses the `simulate-adcs` sub-DTOs but has NO guidance
//!   timeline: per-phase attitude modes come from `phases[i].attitude`.

use native_core::{
    adcs::{
        AocsEnvironmentSpec, CmgSteeringConfig, MomentumManagerConfig, RcsDesatConfig,
        SensorSuiteSpec, SlewConfig, WheelAllocatorConfig,
    },
    dynamics::{
        attitude::{ActuatorSuiteSpec, RigidBodySpec},
        rpo::{
            RelativeNavConfig, RpoAbortPolicy, RpoChaserConfig, RpoExitRule, RpoPhaseSpec,
            RpoSimulationRequest, RpoTargetAttitudeConfig, RpoTargetConfig, ScriptedAttitudeMode,
            TranslationalGuidanceConfig,
        },
    },
    mission::spacecraft::{DockingPort, PhysicalProperties},
    runtime::rigid_body_layout::RigidBodyLayout,
};
use serde::Deserialize;
use serde_json::Value;

use crate::{
    dto::{
        adcs::{
            AllocatorDto, CmgSteeringDto, ControllerDto, EnvironmentDto, EstimatorDto,
            GuidanceModeDto, MagneticFieldDto, MomentumManagerDto, RunDto, SlewDto,
            TorqueConfigDto, attitude_subsystem_into_core, controller_into_core,
            environment_into_core, estimator_into_core, guidance_mode_into_core,
            magnetic_field_into_core, rcs_into_core, torque_into_core,
        },
        spacecraft::SpacecraftDto,
    },
    error::CliError,
};

// ── Top-level spec ───────────────────────────────────────────────────────────

/// Top-level mirror DTO for the `simulate-rpo` operation spec (FROZEN
/// JSON schema).
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct RpoSimulationDto {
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
    /// Run controls (span, integrator, seed) — REUSED `simulate-adcs`
    /// shape (`dto/adcs.rs::RunDto`).
    pub run: RunDto,
}

// ── Target ───────────────────────────────────────────────────────────────────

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
/// and the FSW stack (REUSED `simulate-adcs` shapes).
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct RpoChaserDto {
    /// Spacecraft description; `simulate-rpo` REQUIRES the `attitude`
    /// subsystem block to be present.
    pub spacecraft: SpacecraftDto,
    /// Initial chaser state relative to the target plus attitude.
    pub initial_state: ChaserInitialStateDto,
    /// Carry a live mass state on the coupled truth: sets the layout's
    /// `has_mass` and seeds `mass0_kg = spacecraft.mass_kg` (the ONLY mass
    /// source in this schema, mirroring the `simulate-adcs` `carry_mass`
    /// rule); required for an RCS suite (mass flow coupling).
    #[serde(default)]
    pub carry_mass: bool,
    /// Environmental disturbance torque configurations (REUSED
    /// `simulate-adcs` shape).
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
    /// Flight-software configuration (REUSED `simulate-adcs` sub-shapes;
    /// NO guidance timeline — the RPO sequencer drives per-phase attitude
    /// modes from `phases[i].attitude`).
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

/// Chaser flight-software configuration: the `simulate-adcs` FSW surface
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
    /// torque actuator).
    #[serde(default)]
    pub cmg_allocator: Option<CmgSteeringDto>,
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
    /// `simulate-adcs` shape, `dto/adcs.rs::GuidanceModeDto`, including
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
}

// ── RPO-specific lowering ────────────────────────────────────────────────────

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

/// Lower a deserialized [`RpoSimulationDto`] into a core
/// [`RpoSimulationRequest`].
///
/// Lowering only: the request's own `Validatable::validate` runs in the
/// operation's validate/run paths (`RpoSimulationService::simulate`
/// re-validates internally).
pub fn rpo_request_from_dto(dto: RpoSimulationDto) -> Result<RpoSimulationRequest, CliError> {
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
    // constructor exactly as propagate and simulate-adcs do; the constructed
    // value is discarded (carry_mass reads mass_kg below), but the
    // validation GATE must be consistent across every operation sharing the
    // one `SpacecraftDto`.
    PhysicalProperties::new(
        dto.chaser.spacecraft.mass_kg,
        dto.chaser.spacecraft.area_m2,
        dto.chaser.spacecraft.cd,
        dto.chaser.spacecraft.cr,
    )
    .map_err(|e| CliError::from(e).at("/spec/chaser/spacecraft"))?;
    let attitude = dto.chaser.spacecraft.attitude.as_ref().ok_or_else(|| {
        CliError::validation(
            "simulate-rpo requires chaser.spacecraft.attitude (mass properties \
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
    if wheel_count > usize::from(u8::MAX) {
        return Err(CliError::validation(format!(
            "simulate-rpo supports at most {} reaction wheels (got {wheel_count})",
            u8::MAX,
        ))
        .at(attitude_path));
    }
    let gimbal_count = subsystem.cmgs().len();
    if gimbal_count > usize::from(u8::MAX) {
        return Err(CliError::validation(format!(
            "simulate-rpo supports at most {} CMGs (got {gimbal_count})",
            u8::MAX,
        ))
        .at(attitude_path));
    }

    // The chaser truth is ALWAYS coupled orbit+attitude 6DOF; carry_mass
    // seeds the live mass state from `spacecraft.mass_kg` (the ONLY mass
    // source in this schema).
    let layout = RigidBodyLayout::new(
        true,
        dto.chaser.carry_mass,
        wheel_count as u8,
        gimbal_count as u8,
    )
    .map_err(|e| CliError::from(e).at("/spec/chaser"))?;
    let mass0_kg = dto
        .chaser
        .carry_mass
        .then_some(dto.chaser.spacecraft.mass_kg);

    // Truth-side magnetic field pairing surfaced at the field's own path
    // (the actuator-suite validation enforces the same rule with a
    // suite-relative message).
    if !subsystem.magnetorquers().is_empty() && dto.chaser.truth_magnetic_field.is_none() {
        return Err(CliError::validation(
            "chaser.spacecraft.attitude declares magnetorquers but \
             chaser.truth_magnetic_field is absent — magnetorquers actuate \
             against a truth-side field model",
        )
        .at("/spec/chaser/truth_magnetic_field"));
    }
    if subsystem.magnetorquers().is_empty() && dto.chaser.truth_magnetic_field.is_some() {
        return Err(CliError::validation(
            "chaser.truth_magnetic_field is declared but \
             chaser.spacecraft.attitude has no magnetorquers — drop the field \
             or declare magnetorquer specs",
        )
        .at("/spec/chaser/truth_magnetic_field"));
    }
    let truth_magnetic_field = match &dto.chaser.truth_magnetic_field {
        None => None,
        Some(field) => {
            let config = magnetic_field_into_core(field);
            config
                .validate()
                .map_err(|e| CliError::from(e).at("/spec/chaser/truth_magnetic_field"))?;
            Some(config)
        }
    };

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

    // Sensor suite from the spacecraft attitude block, exactly as
    // `adcs_request_from_dto` shapes it.
    let sensors = SensorSuiteSpec {
        gyros: subsystem.gyros().to_vec(),
        star_trackers: subsystem.star_trackers().to_vec(),
        magnetometers: subsystem.magnetometers().to_vec(),
        sun_sensors: subsystem.sun_sensors().to_vec(),
        orbit: subsystem.orbit_knowledge().cloned(),
    };

    // ── FSW stack ──
    let fsw = &dto.chaser.fsw;
    let estimator = estimator_into_core(&fsw.estimator, "/spec/chaser/fsw/estimator")?;
    let controller = controller_into_core(&fsw.controller, "/spec/chaser/fsw/controller")?;
    let allocator = WheelAllocatorConfig {
        null_space_unload_per_s: fsw
            .allocator
            .as_ref()
            .map_or(0.0, |allocator| allocator.null_space_unload_per_s),
    };
    let slew = match &fsw.slew {
        None => None,
        Some(slew) => {
            let config = SlewConfig {
                max_rate_rad_s: slew.max_rate_rad_s,
                max_accel_rad_s2: slew.max_accel_rad_s2,
            };
            config
                .validate()
                .map_err(|e| CliError::from(e).at("/spec/chaser/fsw/slew"))?;
            Some(config)
        }
    };
    let cmg_allocator = fsw.cmg_allocator.as_ref().map(|cmg| CmgSteeringConfig {
        lambda0_n2m2s2: cmg.lambda0_n2m2s2,
        singularity_measure_scale: cmg.singularity_measure_scale,
    });
    let momentum_manager = match &fsw.momentum_manager {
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
                .map_err(|e| CliError::from(e).at("/spec/chaser/fsw/momentum_manager"))?;
            Some(config)
        }
    };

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
    let navigation = match dto.navigation {
        None | Some(RpoNavigationDto::Truth) => RelativeNavConfig::Truth,
    };
    let integrator = match dto.run.integrator {
        Some(integrator) => {
            crate::translate::integrator_into_core(integrator, "/spec/run/integrator")?
        }
        None => RpoSimulationRequest::default_integrator(),
    };

    Ok(RpoSimulationRequest {
        target,
        chaser,
        phases,
        abort,
        navigation,
        t_start_s: dto.run.t_start_s,
        control_dt_s: dto.chaser.fsw.control_dt_s,
        tick_count: dto.run.tick_count,
        integrator,
        seed: dto.run.seed,
    })
}

/// Deserialize a JSON `spec` value and lower it into a core request.
///
/// FROZEN signature — `native-python` compiles against it.
pub fn rpo_request_from_value(spec: Value) -> Result<RpoSimulationRequest, CliError> {
    let dto: RpoSimulationDto =
        serde_json::from_value(spec).map_err(|e| CliError::from(e).at("/spec"))?;
    rpo_request_from_dto(dto)
}

/// Deserialize a JSON `spec` string and lower it into a core request.
///
/// FROZEN signature — `native-python` compiles against it.
pub fn rpo_request_from_json(spec_json: &str) -> Result<RpoSimulationRequest, CliError> {
    let dto: RpoSimulationDto =
        serde_json::from_str(spec_json).map_err(|e| CliError::from(e).at("/spec"))?;
    rpo_request_from_dto(dto)
}

#[cfg(test)]
mod tests {
    use native_core::{adcs::GuidanceModeConfig, runtime::validation::Validatable};
    use serde_json::json;

    use super::*;
    use crate::error::ErrorKind;

    /// The canonical example spec (the envelope's `spec` member).
    fn example_spec() -> Value {
        let envelope = crate::operations::rpo::example();
        envelope["spec"].clone()
    }

    #[test]
    fn example_spec_deserializes_and_lowers_with_frozen_defaults() {
        let dto: RpoSimulationDto =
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

        // Integrator defaults equal RpoSimulationRequest::default_integrator.
        let defaults = RpoSimulationRequest::default_integrator();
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
        let dto: RpoSimulationDto =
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

    #[test]
    fn carry_mass_seeds_the_live_mass_state_from_the_spacecraft_mass() {
        let mut spec = example_spec();
        spec["chaser"]["carry_mass"] = json!(true);
        let dto: RpoSimulationDto = serde_json::from_value(spec).expect("deserializes");
        let request = rpo_request_from_dto(dto).expect("carry_mass spec lowers");
        assert!(request.chaser.rigid_body.layout.has_mass());
        assert_eq!(request.chaser.mass0_kg, Some(500.0));
        request
            .validate()
            .expect("the carry_mass request passes the core gate");
    }
}
