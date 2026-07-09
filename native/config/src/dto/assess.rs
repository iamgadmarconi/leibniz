//! The single FROZEN `assess-payload` transport schema (owned by the
//! assess-config-transport package): every JSON `assess-payload` spec — CLI,
//! Python bindings, and golden tests alike — is lowered through this module
//! and nowhere else.
//!
//! House rules: DTOs derive `Deserialize` with `deny_unknown_fields`, do only
//! string/shape parsing, and delegate ALL structural validation to core
//! validated constructors; serde never leaks into `native-core`. Every
//! lowering function takes a JSON-pointer path and wraps failures with
//! [`CliError::at`].
//!
//! Conventions (FROZEN program-wide): quaternions are scalar-first Hamilton
//! `[qw, qx, qy, qz]` body-to-inertial; translational units km/km/s;
//! rotational units SI (rad, rad/s, N*m, N*m*s, kg*m^2).

use native_core::{
    analysis::adcs::{AgilityConfig, PointingReference, WheelBudgetConfig, WheelPowerParams},
    dynamics::integrators::{IntegratorConfig, IntegratorMethod},
    mission::{
        fov::FovGeometry,
        spacecraft::{
            FrameSpec, PayloadSpec, PointingRequirement, PointingStabilityRequirement, Spacecraft,
            SpacecraftState, TimeTag,
        },
    },
    runtime::rigid_body_layout::RigidBodyLayout,
    simulation::{AdcsSpacecraftConfig, LaneDynamicsModel, LaneDynamicsSpec},
};
use serde::Deserialize;
use serde_json::Value;

use crate::{
    dto::{
        adcs::{EmbeddedAdcsComponentDto, InitialStateDto, adcs_spacecraft_config_from_dto},
        lane_dynamics::{LaneDynamicsDto, lane_dynamics_into_core},
        options::IntegratorConfigDto,
        spacecraft::SpacecraftDto,
    },
    error::CliError,
    translate::{integrator_into_core, spacecraft_into_core},
};

// ── Top-level spec ───────────────────────────────────────────────────────────

/// Top-level mirror DTO for the `assess-payload` operation spec (FROZEN JSON
/// schema): an embedded closed-loop ADCS run on lane dynamics, the payload
/// under assessment, and the metric selections.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct AssessPayloadDto {
    /// Embedded closed-loop ADCS simulation on lane dynamics.
    pub simulate: AssessSimulateDto,
    /// Payload under assessment.
    pub payload: PayloadDto,
    /// Metric selections; omitted sections skip the corresponding metric.
    #[serde(default)]
    pub metrics: MetricsDto,
}

/// The embedded closed-loop ADCS simulation for `assess-payload`. Truth is a
/// LANE property carried on `dynamics`; the ADCS block is the FSW strategy.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct AssessSimulateDto {
    /// Spacecraft physical + attitude hardware definition (attitude required).
    pub spacecraft: SpacecraftDto,
    /// Initial rigid-body truth state (attitude/rate/wheels, optional
    /// translational + mass).
    pub initial_state: InitialStateDto,
    /// Lane dynamics spec supplying truth (reference orbit / coupled two-body
    /// base, torques, truth magnetic field).
    pub dynamics: LaneDynamicsDto,
    /// Simulation start time, seconds (default 0.0). The FSW/telemetry epoch
    /// axis is `t_start_s + k * control_dt_s`.
    #[serde(default)]
    pub t_start_s: f64,
    /// Truth-segment integrator for the embedded lane-dynamics run (K5: the
    /// truth integrator is a LANE/simulation property, so it lives on the
    /// truth side of the schema next to `dynamics`/`t_start_s`, never on the
    /// FSW component's run block). Omitted uses the frozen DOP853 default
    /// ([`default_truth_integrator`]).
    #[serde(default)]
    pub integrator: Option<IntegratorConfigDto>,
    /// FSW-only embedded ADCS component spec whose run block carries
    /// tick_count / seed only (the removed `run.integrator` key is rejected
    /// loudly; the truth integrator is `/spec/simulate/integrator`).
    pub adcs: EmbeddedAdcsComponentDto,
}

/// The plan-frozen DOP853 truth-segment integrator default for the embedded
/// `assess-payload` run, applied when `/spec/simulate/integrator` is omitted.
///
/// Values are mirrored verbatim from the K5-deleted AOCS component-run
/// request's default-integrator helper, so a default-config assess run is
/// numerically identical to the pre-K5 embedded run.
pub(crate) fn default_truth_integrator() -> IntegratorConfig {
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

// ── Payload ──────────────────────────────────────────────────────────────────

/// Mirror of [`native_core::mission::spacecraft::PayloadSpec`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct PayloadDto {
    /// Payload name (non-empty).
    pub name: String,
    /// Optional boresight unit vector, body frame (required by the pointing
    /// and access metrics).
    #[serde(default)]
    pub boresight_b: Option<[f64; 3]>,
    /// Optional reference axis unit vector (orthogonal to the boresight),
    /// body frame.
    #[serde(default)]
    pub reference_b: Option<[f64; 3]>,
    /// Optional field-of-view geometry.
    #[serde(default)]
    pub fov: Option<FovDto>,
    /// Optional declared pointing requirement.
    #[serde(default)]
    pub pointing: Option<PointingRequirementDto>,
}

/// Mirror of [`native_core::mission::fov::FovGeometry`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum FovDto {
    /// Circular (conical) FOV.
    Circular {
        /// Half-cone angle, rad, in (0, pi/2).
        half_angle_rad: f64,
    },
    /// Rectangular FOV.
    Rectangular {
        /// Cross-track half-angle, rad, in (0, pi/2).
        cross_track_rad: f64,
        /// Along-track half-angle, rad, in (0, pi/2).
        along_track_rad: f64,
    },
}

/// Mirror of [`native_core::mission::spacecraft::PointingRequirement`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct PointingRequirementDto {
    /// Required pointing accuracy, rad.
    pub accuracy_rad: f64,
    /// Optional stability requirement.
    #[serde(default)]
    pub stability: Option<StabilityRequirementDto>,
}

/// Mirror of `native_core::mission::spacecraft::PointingStabilityRequirement`.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct StabilityRequirementDto {
    /// Sliding stability window, seconds.
    pub window_s: f64,
    /// Optional windowed rate-RMS limit, rad/s.
    #[serde(default)]
    pub max_rate_rms_rad_s: Option<f64>,
    /// Optional windowed drift limit, rad.
    #[serde(default)]
    pub max_drift_rad: Option<f64>,
}

// ── Metrics ──────────────────────────────────────────────────────────────────

/// Metric selections; each omitted section skips its metric.
#[derive(Debug, Clone, Default, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct MetricsDto {
    /// Pointing accuracy/stability metric.
    #[serde(default)]
    pub pointing: Option<PointingMetricDto>,
    /// Slew agility metric.
    #[serde(default)]
    pub agility: Option<AgilityMetricDto>,
    /// Wheel momentum/torque/power budget metric (limits derive from the
    /// declared hardware in the embedded simulate spec).
    #[serde(default)]
    pub budgets: Option<BudgetsMetricDto>,
    /// Achieved-access metric.
    #[serde(default)]
    pub access: Option<AccessMetricDto>,
}

/// Pointing metric selection.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct PointingMetricDto {
    /// Pointing-error reference; omitted defaults to the commanded attitude.
    #[serde(default)]
    pub reference: Option<PointingReferenceDto>,
}

/// Mirror of [`native_core::analysis::adcs::PointingReference`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum PointingReferenceDto {
    /// Error against the commanded/reference attitude channel.
    Commanded {},
    /// Error of the boresight against a fixed inertial unit direction.
    InertialDirection {
        /// Inertial unit direction the boresight should track.
        direction: [f64; 3],
    },
}

/// Mirror of [`native_core::analysis::adcs::AgilityConfig`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct AgilityMetricDto {
    /// Settling tolerance, rad.
    pub settle_tolerance_rad: f64,
    /// Required hold duration inside tolerance, seconds.
    pub settle_hold_s: f64,
}

/// Wheel budget metric selection. Per-wheel limits are NOT declared here:
/// they derive from the reaction-wheel hardware specs declared in the
/// embedded simulate spec (declaration order), keeping one source of truth.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct BudgetsMetricDto {
    /// Optional wheel power model.
    #[serde(default)]
    pub power: Option<PowerDto>,
}

/// Mirror of [`native_core::analysis::adcs::WheelPowerParams`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct PowerDto {
    /// Electromechanical efficiency, dimensionless in (0, 1].
    pub efficiency: f64,
    /// Idle power draw per wheel, W.
    pub idle_w: f64,
}

/// Achieved-access metric selection.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct AccessMetricDto {
    /// Target the payload observes.
    pub target: AccessTargetDto,
    /// Coarse access sampling step, seconds.
    pub sample_step_s: f64,
    /// Optional `[start_s, end_s]` assessment span in RELATIVE simulation
    /// seconds (the frozen op convention: the access epoch axis IS simulation
    /// time); omitted means the full simulation span.
    #[serde(default)]
    pub time_span_s: Option<[f64; 2]>,
    /// Optional Brent boundary-refinement tolerance override, seconds.
    #[serde(default)]
    pub brent_tol_s: Option<f64>,
}

/// Access target: an analytic Kepler orbit or a fixed inertial state
/// (J2000, km/km/s).
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum AccessTargetDto {
    /// Analytic two-body target orbit.
    Kepler {
        /// Gravitational parameter, km^3/s^2.
        mu_km3_s2: f64,
        /// Initial position, km (J2000).
        r0_km: [f64; 3],
        /// Initial velocity, km/s (J2000).
        v0_km_s: [f64; 3],
    },
    /// Fixed inertial target state `[x, y, z, vx, vy, vz]`, km and km/s
    /// (J2000).
    Fixed {
        /// Fixed state vector, km / km/s.
        state: [f64; 6],
    },
}

// ── Deserialization + lowering ───────────────────────────────────────────────

/// Deserialize a raw JSON `assess-payload` spec through the frozen schema
/// (serde only; structural validation happens during lowering).
pub fn assess_dto_from_value(spec: Value) -> Result<AssessPayloadDto, CliError> {
    serde_json::from_value(spec).map_err(|e| CliError::from(e).at("/spec"))
}

/// Lowered `assess-payload` inputs: the pieces that build the embedded ADCS
/// lane (spacecraft, initial state, lane dynamics, start time, slimmed ADCS
/// config) plus the core metric configs.
pub struct AssessLowered {
    /// Assessed spacecraft (physical + attitude hardware).
    pub spacecraft: Spacecraft,
    /// Initial rigid-body truth state.
    pub initial_state: SpacecraftState,
    /// Lane dynamics spec supplying truth.
    pub lane_dynamics: LaneDynamicsSpec,
    /// Simulation start time, seconds.
    pub t_start_s: f64,
    /// Truth-segment integrator for the embedded lane-dynamics run
    /// (`/spec/simulate/integrator`, defaulting to the frozen DOP853 config).
    pub integrator: IntegratorConfig,
    /// Slimmed ADCS FSW component config.
    pub adcs: AdcsSpacecraftConfig,
    /// Payload under assessment.
    pub payload: PayloadSpec,
    /// Pointing metric selection: `Some(reference)` iff `metrics.pointing`
    /// was supplied (an omitted `reference` defaults to the commanded
    /// attitude); `None` skips the metric.
    pub pointing: Option<PointingReference>,
    /// Agility metric config, when selected.
    pub agility: Option<AgilityConfig>,
    /// Wheel budget metric config (limits from the declared simulate
    /// hardware), when selected.
    pub budgets: Option<WheelBudgetConfig>,
    /// Achieved-access metric inputs, when selected.
    pub access: Option<LoweredAccess>,
}

/// Lowered achieved-access inputs. The target is kept as schema data: the
/// operation layer builds the concrete `StateProvider` (it owns the frozen
/// epoch-axis convention).
pub struct LoweredAccess {
    /// Access target (kept as data; the operation builds the provider).
    pub target: AccessTargetDto,
    /// Coarse access sampling step, seconds.
    pub sample_step_s: f64,
    /// Optional `[start_s, end_s]` span in relative simulation seconds;
    /// `None` means the full simulation span.
    pub time_span_s: Option<[f64; 2]>,
    /// Optional Brent tolerance override, seconds.
    pub brent_tol_s: Option<f64>,
}

/// Re-path an error produced by the embedded ADCS component lowering (which
/// emits `/spec/...` pointers for a top-level ADCS spec) under the assess
/// spec's `/spec/simulate/adcs` subtree.
fn repath_adcs(error: CliError) -> CliError {
    let rebased = match error.path.as_deref().and_then(|p| p.strip_prefix("/spec")) {
        Some(rest) => format!("/spec/simulate/adcs{rest}"),
        None => "/spec/simulate/adcs".to_string(),
    };
    error.at(&rebased)
}

/// Build the initial rigid-body truth [`SpacecraftState`] from the assess
/// initial-state DTO. The layout is coupled iff the translational block is
/// present (both `position_km` and `velocity_km_s`, mirroring the rigid-body
/// state lowering in `translate.rs`); `mass_kg` sets `has_mass`.
fn initial_state_into_core(
    dto: &InitialStateDto,
    wheel_count: usize,
    gimbal_count: usize,
    t_start_s: f64,
    path: &str,
) -> Result<SpacecraftState, CliError> {
    let translational_km = match (dto.position_km, dto.velocity_km_s) {
        (Some(position_km), Some(velocity_km_s)) => Some((position_km, velocity_km_s)),
        (None, None) => None,
        _ => {
            return Err(CliError::validation(
                "initial_state.position_km and initial_state.velocity_km_s must both be \
                 present (a coupled lane) or both absent (an attitude-only lane)",
            )
            .at(path));
        }
    };
    let (wheel_count_u8, gimbal_count_u8) = crate::dto::adcs::wheel_gimbal_u8_guard(
        wheel_count,
        gimbal_count,
        "assess-payload spacecraft",
        path,
    )?;
    let layout = RigidBodyLayout::new(
        translational_km.is_some(),
        dto.mass_kg.is_some(),
        wheel_count_u8,
        gimbal_count_u8,
    )
    .map_err(|e| CliError::from(e).at(path))?;
    let wheel_momenta_nms = dto
        .wheel_momenta0_nms
        .clone()
        .unwrap_or_else(|| vec![0.0; wheel_count]);
    SpacecraftState::rigid_body(
        TimeTag::EphemerisTime(t_start_s),
        FrameSpec::physical("J2000"),
        layout,
        translational_km,
        dto.mass_kg,
        dto.q0_bi,
        dto.omega0_b_rad_s,
        wheel_momenta_nms,
        vec![0.0; gimbal_count],
    )
    .map_err(|e| CliError::from(e).at(path))
}

/// Lower a deserialized [`AssessPayloadDto`] into core-typed inputs through
/// the core validated constructors, attaching JSON-pointer paths on failure.
///
/// Metric prerequisites enforced here (mirroring the core
/// `PayloadAssessmentRequest` gate, but with JSON-pointer paths): the
/// pointing metric requires `payload.boresight_b`; the access metric
/// requires BOTH `payload.boresight_b` and `payload.fov`, plus the
/// statically checkable access preconditions (positive sample step and
/// Brent tolerance, a time span inside the simulation span, a reference
/// axis for rectangular FOVs, a pointing accuracy strictly below the FOV
/// half-angles, and no coupled-truth RCS desaturation).
pub fn assess_lowered_from_dto(dto: AssessPayloadDto) -> Result<AssessLowered, CliError> {
    let AssessSimulateDto {
        spacecraft: spacecraft_dto,
        initial_state: initial_state_dto,
        dynamics: dynamics_dto,
        t_start_s,
        integrator: integrator_dto,
        adcs: adcs_dto,
    } = dto.simulate;

    // Spacecraft (attitude required — the ADCS component has no private
    // hardware model).
    let spacecraft = spacecraft_into_core(spacecraft_dto, "/spec/simulate/spacecraft")?;
    let attitude = spacecraft.attitude().ok_or_else(|| {
        CliError::validation(
            "assess-payload requires simulate.spacecraft.attitude (mass properties plus \
             actuator/sensor hardware specs)",
        )
        .at("/spec/simulate/spacecraft")
    })?;
    let wheel_count = attitude.reaction_wheels().len();
    let gimbal_count = attitude.cmgs().len();

    // Initial rigid-body truth state and lane dynamics supplying truth.
    let initial_state = initial_state_into_core(
        &initial_state_dto,
        wheel_count,
        gimbal_count,
        t_start_s,
        "/spec/simulate/initial_state",
    )?;
    let lane_dynamics = lane_dynamics_into_core(dynamics_dto, "/spec/simulate/dynamics")?;

    // Truth-segment integrator (truth side of the schema, like `dynamics`);
    // omitted falls back to the frozen DOP853 default. The tolerance gate is
    // a JSON-pointer twin of the core integrator gate (`validate_tol`), which
    // otherwise only fires mid-run at integration time.
    let integrator = match integrator_dto {
        Some(dto) => {
            let integrator = integrator_into_core(dto, "/spec/simulate/integrator")?;
            if !integrator.rtol.is_finite() || integrator.rtol <= 0.0 {
                return Err(CliError::validation(format!(
                    "the truth-segment integrator rtol must be finite and strictly \
                     positive, got {}",
                    integrator.rtol,
                ))
                .at("/spec/simulate/integrator"));
            }
            if !integrator.atol.is_finite() || integrator.atol <= 0.0 {
                return Err(CliError::validation(format!(
                    "the truth-segment integrator atol must be finite and strictly \
                     positive, got {}",
                    integrator.atol,
                ))
                .at("/spec/simulate/integrator"));
            }
            integrator
        }
        None => default_truth_integrator(),
    };

    // Slimmed FSW-only ADCS component config; sub-paths rebased under
    // /spec/simulate/adcs.
    let adcs = adcs_spacecraft_config_from_dto(adcs_dto).map_err(repath_adcs)?;

    // Payload through the core validated builders.
    let payload_path = "/spec/payload";
    let at_payload =
        |e: native_core::runtime::errors::LeibnizError| CliError::from(e).at(payload_path);
    let mut payload = PayloadSpec::new(dto.payload.name).map_err(at_payload)?;
    if let Some(boresight_b) = dto.payload.boresight_b {
        payload = payload.with_boresight(boresight_b).map_err(at_payload)?;
    }
    if let Some(reference_b) = dto.payload.reference_b {
        payload = payload.with_reference(reference_b).map_err(at_payload)?;
    }
    if let Some(fov) = dto.payload.fov {
        let fov = match fov {
            FovDto::Circular { half_angle_rad } => FovGeometry::Circular { half_angle_rad },
            FovDto::Rectangular {
                cross_track_rad,
                along_track_rad,
            } => FovGeometry::Rectangular {
                cross_track_rad,
                along_track_rad,
            },
        };
        payload = payload.with_fov(fov).map_err(at_payload)?;
    }
    if let Some(pointing) = dto.payload.pointing {
        let mut requirement =
            PointingRequirement::new(pointing.accuracy_rad).map_err(at_payload)?;
        if let Some(stability) = pointing.stability {
            let stability = PointingStabilityRequirement::new(
                stability.window_s,
                stability.max_rate_rms_rad_s,
                stability.max_drift_rad,
            )
            .map_err(at_payload)?;
            requirement = requirement.with_stability(stability).map_err(at_payload)?;
        }
        payload = payload.with_pointing(requirement).map_err(at_payload)?;
    }

    // Metric prerequisites (JSON-pointer twins of the core request gate).
    if dto.metrics.pointing.is_some() && payload.boresight_b().is_none() {
        return Err(CliError::validation(
            "the pointing metric requires payload.boresight_b (the assessed \
             axis) to be declared",
        )
        .at("/spec/metrics/pointing"));
    }
    if dto.metrics.access.is_some() && (payload.boresight_b().is_none() || payload.fov().is_none())
    {
        return Err(CliError::validation(
            "the access metric requires the payload to declare BOTH \
             boresight_b and fov (the body-frame field of view under \
             assessment)",
        )
        .at("/spec/metrics/access"));
    }
    if let Some(access) = &dto.metrics.access {
        let access_path = "/spec/metrics/access";
        // Coupled-truth observers are reconstructed as the initial-condition
        // Kepler arc; an RCS desaturation stage perturbs the flown orbit
        // away from that arc, silently corrupting every access tier. Reject
        // the combination (the caveat cannot be detected downstream: the
        // telemetry view carries no truth translational channel). "Coupled
        // truth" is the two-body lane dynamics model (the flown orbit is a
        // two-body integration seeded at r0/v0); a reference-orbit model is
        // analytic and never desaturates translationally.
        let coupled_truth = matches!(lane_dynamics.model, LaneDynamicsModel::TwoBody { .. });
        let rcs_desat_configured = adcs
            .momentum_manager
            .as_ref()
            .is_some_and(|manager| manager.rcs.is_some())
            && spacecraft.propulsion().is_some();
        if coupled_truth && rcs_desat_configured {
            return Err(CliError::validation(
                "the access metric cannot be combined with a coupled truth \
                 AND an RCS desaturation stage: the access observer samples \
                 the initial-condition Kepler reconstruction of the coupled \
                 orbit, and RCS desaturation forces perturb the flown orbit \
                 away from that arc (remove momentum_manager.rcs, or use an \
                 attitude-only reference orbit)",
            )
            .at(access_path));
        }
        // Statically checkable access preconditions (JSON-pointer twins of
        // the core PayloadAssessmentRequest gate) — surfaced here so
        // `validate` rejects them without running the embedded simulation.
        if !access.sample_step_s.is_finite() || access.sample_step_s <= 0.0 {
            return Err(CliError::validation(format!(
                "the access metric sample_step_s must be finite and strictly \
                 positive, got {}",
                access.sample_step_s,
            ))
            .at(access_path));
        }
        if let Some(brent_tol_s) = access.brent_tol_s
            && (!brent_tol_s.is_finite() || brent_tol_s <= 0.0)
        {
            return Err(CliError::validation(format!(
                "the access metric brent_tol_s must be finite and strictly \
                 positive, got {brent_tol_s} (a degenerate tolerance \
                 silently degrades every window edge to the coarse-sample \
                 bracket midpoint)",
            ))
            .at(access_path));
        }
        if let Some([start_s, end_s]) = access.time_span_s {
            // Access spans ride the RELATIVE simulation axis (telemetry
            // times are `0 ..= tick_count * dt` after the kernel's epoch-
            // relative clock). `t_start_s` is only the scenario epoch
            // anchor, not the access-axis origin.
            let sim_start_s = 0.0;
            let sim_end_s = adcs.tick_count as f64 * adcs.control_dt_s;
            if !start_s.is_finite() || !end_s.is_finite() || start_s >= end_s {
                return Err(CliError::validation(format!(
                    "the access metric time_span_s must be finite and strictly \
                     increasing, got [{start_s}, {end_s}]",
                ))
                .at(access_path));
            }
            if start_s < sim_start_s || end_s > sim_end_s {
                return Err(CliError::validation(format!(
                    "the access metric time_span_s [{start_s}, {end_s}] must \
                     lie within the relative simulation span [{sim_start_s}, \
                     {sim_end_s}] (0 to tick_count * control_dt_s)",
                ))
                .at(access_path));
            }
        }
        if let Some(fov) = payload.fov() {
            if matches!(fov, FovGeometry::Rectangular { .. }) && payload.reference_b().is_none() {
                return Err(CliError::validation(
                    "the access metric with a Rectangular payload fov requires \
                     payload.reference_b (the along-track body axis of the \
                     sensor frame)",
                )
                .at(access_path));
            }
            if let Some(pointing) = payload.pointing() {
                let min_half_angle_rad = match fov {
                    FovGeometry::Circular { half_angle_rad } => half_angle_rad,
                    FovGeometry::Rectangular {
                        cross_track_rad,
                        along_track_rad,
                    } => cross_track_rad.min(along_track_rad),
                };
                if pointing.accuracy_rad() >= min_half_angle_rad {
                    return Err(CliError::validation(format!(
                        "the declared payload pointing accuracy ({} rad) must \
                         be strictly below every fov half-angle (smallest: \
                         {min_half_angle_rad} rad) — the within-budget access \
                         tier shrinks the fov by the accuracy budget and the \
                         shrunk field of view must stay strictly positive",
                        pointing.accuracy_rad(),
                    ))
                    .at(access_path));
                }
            }
        }
    }

    // Metric SELECTION is the presence of the metrics.pointing section (the
    // frozen omitted-section-skips-the-metric rule); an omitted reference
    // inside a selected section defaults to the commanded attitude.
    let pointing = dto.metrics.pointing.map(|metric| match metric.reference {
        None | Some(PointingReferenceDto::Commanded {}) => PointingReference::CommandedAttitude,
        Some(PointingReferenceDto::InertialDirection { direction }) => {
            PointingReference::InertialDirection(direction)
        }
    });

    let agility = dto.metrics.agility.map(|metric| AgilityConfig {
        settle_tolerance_rad: metric.settle_tolerance_rad,
        settle_hold_s: metric.settle_hold_s,
    });

    // Budgets: per-wheel limits from the DECLARED HARDWARE on the assessed
    // spacecraft's attitude subsystem (declaration order; empty vectors when
    // no wheels are declared — the frozen empty-equals-absent convention).
    let budgets = dto.metrics.budgets.map(|metric| {
        let wheels = spacecraft
            .attitude()
            .map(|attitude| attitude.reaction_wheels())
            .unwrap_or(&[]);
        WheelBudgetConfig {
            max_momentum_nms: wheels.iter().map(|w| w.max_momentum_nms()).collect(),
            max_torque_nm: wheels.iter().map(|w| w.max_torque_nm()).collect(),
            wheel_inertia_kg_m2: wheels.iter().map(|w| w.rotor_inertia_kg_m2()).collect(),
            power: metric.power.map(|power| WheelPowerParams {
                efficiency: power.efficiency,
                idle_w: power.idle_w,
            }),
        }
    });

    let access = dto.metrics.access.map(|metric| LoweredAccess {
        target: metric.target,
        sample_step_s: metric.sample_step_s,
        time_span_s: metric.time_span_s,
        brent_tol_s: metric.brent_tol_s,
    });

    Ok(AssessLowered {
        spacecraft,
        initial_state,
        lane_dynamics,
        t_start_s,
        integrator,
        adcs,
        payload,
        pointing,
        agility,
        budgets,
        access,
    })
}

#[cfg(test)]
mod tests {
    use serde_json::{Value, json};

    use super::*;
    use crate::error::ErrorKind;

    /// The canonical `assess-payload` spec (no `/spec/simulate/integrator`
    /// key — the frozen DOP853 default path).
    fn example_spec() -> Value {
        crate::operations::assess::example()["spec"].clone()
    }

    /// K5 re-freeze pin: an assess spec WITHOUT `/spec/simulate/integrator`
    /// lowers to the frozen DOP853 truth-segment default — the exact values
    /// mirrored from the K5-deleted AOCS component-run request's
    /// default-integrator helper (frozen constants, so exact equality).
    #[test]
    fn omitted_simulate_integrator_lowers_to_the_frozen_dop853_default() {
        let spec = example_spec();
        assert!(
            spec["simulate"].get("integrator").is_none(),
            "the canonical example must exercise the default path",
        );
        let dto = assess_dto_from_value(spec).expect("example spec deserializes");
        let lowered = assess_lowered_from_dto(dto).expect("example spec lowers");

        assert_eq!(lowered.integrator.method, IntegratorMethod::Dop853);
        assert_eq!(lowered.integrator.order, 4);
        assert_eq!(lowered.integrator.rtol, 1.0e-10);
        assert_eq!(lowered.integrator.atol, 1.0e-12);
        assert_eq!(lowered.integrator.max_step, 1.0e6);
        assert_eq!(lowered.integrator.min_step, 1.0e-12);
        assert_eq!(lowered.integrator.max_steps, 1_000_000);
    }

    /// An explicit `/spec/simulate/integrator` block lowers verbatim into
    /// `AssessLowered.integrator`.
    #[test]
    fn explicit_simulate_integrator_lowers_verbatim() {
        let mut spec = example_spec();
        spec["simulate"]["integrator"] = json!({
            "method": "rk45",
            "rtol": 1.0e-9,
            "atol": 1.0e-11,
            "max_step": 500.0,
            "min_step": 1.0e-10,
            "max_steps": 250000
        });
        let dto = assess_dto_from_value(spec).expect("spec deserializes");
        let lowered = assess_lowered_from_dto(dto).expect("spec lowers");

        assert_eq!(lowered.integrator.method, IntegratorMethod::Rk45);
        assert_eq!(lowered.integrator.rtol, 1.0e-9);
        assert_eq!(lowered.integrator.atol, 1.0e-11);
        assert_eq!(lowered.integrator.max_step, 500.0);
        assert_eq!(lowered.integrator.min_step, 1.0e-10);
        assert_eq!(lowered.integrator.max_steps, 250_000);
    }

    /// An invalid tolerance pair is rejected at lowering with the
    /// `/spec/simulate/integrator` pointer (the JSON-pointer twin of the core
    /// integration-time tolerance gate).
    #[test]
    fn invalid_simulate_integrator_tolerances_are_rejected_at_the_integrator_pointer() {
        let mut spec = example_spec();
        spec["simulate"]["integrator"] = json!({
            "method": "rk45",
            "rtol": -1.0e-9,
            "atol": 0.0,
            "max_step": 500.0,
            "min_step": 1.0e-10,
            "max_steps": 250000
        });
        let dto = assess_dto_from_value(spec).expect("spec deserializes (shape is fine)");
        let err = match assess_lowered_from_dto(dto) {
            Ok(_) => panic!("a non-positive tolerance pair must be rejected"),
            Err(err) => err,
        };
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/simulate/integrator"));
    }

    /// An unknown integrator method is rejected with the
    /// `/spec/simulate/integrator` pointer.
    #[test]
    fn unknown_simulate_integrator_method_is_rejected_at_the_integrator_pointer() {
        let mut spec = example_spec();
        spec["simulate"]["integrator"] = json!({
            "method": "not-an-integrator",
            "rtol": 1.0e-9,
            "atol": 1.0e-11,
            "max_step": 500.0,
            "min_step": 1.0e-10,
            "max_steps": 250000
        });
        let dto = assess_dto_from_value(spec).expect("spec deserializes (shape is fine)");
        let err = match assess_lowered_from_dto(dto) {
            Ok(_) => panic!("an unknown method must be rejected"),
            Err(err) => err,
        };
        assert_eq!(err.path.as_deref(), Some("/spec/simulate/integrator"));
    }
}
