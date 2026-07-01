//! By-value `into_core` conversions from mirror DTOs to validated `native-core`
//! types.
//!
//! Every conversion moves owned data into the core's *validated* constructors;
//! all structural validation is delegated to core `::new()`. Each fallible step
//! is wrapped with a JSON-pointer path via [`CliError::at`] so failures point at
//! the offending input field.

use crate::dto::analysis::AnalysisPropagationDto;
use crate::dto::maneuvers::{
    BurnFrameDto, FiniteBurnDto, ImpulsiveBurnDto, ManeuverCommandDto, ManeuverPlanDto,
};
use crate::dto::options::{
    DiagnosticsOptionsDto, EventConfigDto, IntegratorConfigDto, OutputSamplingDto,
    PropagationOptionsDto, TEvalDto,
};
use crate::dto::scenario::{
    Cr3bpSystemDto, DynamicsSpecDto, PerturbationSpecDto, ScenarioSpecDto,
};
use crate::dto::spacecraft::SpacecraftDto;
use crate::dto::state::{
    FrameSemanticsDto, SpacecraftStateDto, StateLayoutDto, StateVectorLayoutDto, TimeTagDto,
};
use crate::dto::PropagationDto;
use crate::error::CliError;

use native_core::dynamics::cr3bp::Cr3bpDynamicSystem;
use native_core::dynamics::dynamics::perturbations::srp::EclipseModel;
use native_core::dynamics::integrators::IntegratorConfig;
use native_core::dynamics::maneuvers::types::{
    BurnFrame, ImpulsiveBurnSpec, ManeuverCommand, ManeuverPlan,
};
use native_core::dynamics::propagation::{
    DiagnosticsOptions, EventOptions, NativeEventConfig, OutputSampling, PropagationOptions,
    PropagationRequest,
};
use native_core::mission::scenario::{
    AtmosphereModelId, BodyId, DragPerturbationDecl, DynamicsSpec, GravityPerturbationDecl,
    PerturbationSpec, ScenarioSpec, SphericalHarmonicsPerturbationDecl, SrpPerturbationDecl,
};
use native_core::mission::spacecraft::{
    FrameSpec, PhysicalProperties, Spacecraft, SpacecraftState, TimeTag,
};
use native_core::runtime::state_layout::StateLayout;
use native_core::runtime::validation::Validated;

/// Maximum number of points a `linspace` t_eval generator may expand to.
///
/// Mirrors the core `MAX_T_EVAL_POINTS` ceiling so the generator cannot be used
/// to allocate an unbounded grid before the core validates it.
const MAX_T_EVAL_POINTS: usize = native_core::dynamics::propagation::MAX_T_EVAL_POINTS;

// ── BodyId ───────────────────────────────────────────────────────────────────

fn body_id(name: String, path: &str) -> Result<BodyId, CliError> {
    BodyId::new(name).map_err(|e| CliError::from(e).at(path))
}

// ── Spacecraft ────────────────────────────────────────────────────────────────

/// Lower a [`SpacecraftDto`] into a validated [`Spacecraft`].
pub fn spacecraft_into_core(dto: SpacecraftDto, path: &str) -> Result<Spacecraft, CliError> {
    let physical = PhysicalProperties::new(dto.mass_kg, dto.area_m2, dto.cd, dto.cr)
        .map_err(|e| CliError::from(e).at(path))?;
    Spacecraft::new(physical).map_err(|e| CliError::from(e).at(path))
}

// ── SpacecraftState ─────────────────────────────────────────────────────────

fn time_tag_into_core(dto: TimeTagDto) -> TimeTag {
    match dto {
        TimeTagDto::EphemerisTime { epoch_et_s } => TimeTag::EphemerisTime(epoch_et_s),
        TimeTagDto::RelativeSeconds { seconds } => TimeTag::RelativeSeconds(seconds),
        TimeTagDto::Nondimensional { tau } => TimeTag::Nondimensional(tau),
    }
}

fn frame_spec_into_core(name: String, semantics: FrameSemanticsDto) -> FrameSpec {
    match semantics {
        FrameSemanticsDto::PhysicalCartesian => FrameSpec::physical(name),
        FrameSemanticsDto::RotatingNondimensional => FrameSpec::rotating_nondimensional(name),
        FrameSemanticsDto::HamiltonianCanonical => FrameSpec::hamiltonian(name),
    }
}

fn state_vector_layout_into_core(dto: StateVectorLayoutDto) -> StateLayout {
    match dto {
        StateVectorLayoutDto::Translational6 => StateLayout::Translational6,
        StateVectorLayoutDto::TranslationalMass7 => StateLayout::TranslationalMass7,
        StateVectorLayoutDto::Hamiltonian6 => StateLayout::Hamiltonian6,
    }
}

/// Lower a [`SpacecraftStateDto`] into a validated [`SpacecraftState`].
pub fn state_into_core(
    dto: SpacecraftStateDto,
    path: &str,
) -> Result<SpacecraftState, CliError> {
    let time = time_tag_into_core(dto.time);
    let frame = frame_spec_into_core(dto.frame.name, dto.frame.semantics);
    let state = match dto.layout {
        StateLayoutDto::Translational {
            position_km,
            velocity_kms,
        } => SpacecraftState::translational(time, frame, position_km, velocity_kms),
        StateLayoutDto::TranslationalMass {
            position_km,
            velocity_kms,
            mass_kg,
        } => SpacecraftState::translational_mass(time, frame, position_km, velocity_kms, mass_kg),
        StateLayoutDto::Hamiltonian { q, p } => SpacecraftState::hamiltonian(time, frame, q, p),
        StateLayoutDto::StateVector {
            layout,
            state_vector,
        } => SpacecraftState::from_state_vector(
            time,
            frame,
            state_vector_layout_into_core(layout),
            state_vector,
        ),
    };
    state.map_err(|e| CliError::from(e).at(path))
}

// ── Scenario ──────────────────────────────────────────────────────────────────

pub(crate) fn cr3bp_into_core(
    dto: Cr3bpSystemDto,
    path: &str,
) -> Result<Cr3bpDynamicSystem, CliError> {
    match dto {
        Cr3bpSystemDto::Named { system } => {
            Cr3bpDynamicSystem::named(&system).map_err(|e| CliError::from(e).at(path))
        }
        Cr3bpSystemDto::Explicit {
            primary,
            secondary,
            mu_primary_km3_s2,
            mu_secondary_km3_s2,
            distance_scale_km,
        } => Cr3bpDynamicSystem::new(
            primary,
            secondary,
            mu_primary_km3_s2,
            mu_secondary_km3_s2,
            distance_scale_km,
        )
        .map_err(|e| CliError::from(e).at(path)),
    }
}

fn dynamics_into_core(dto: DynamicsSpecDto, path: &str) -> Result<DynamicsSpec, CliError> {
    match dto {
        DynamicsSpecDto::TwoBody => Ok(DynamicsSpec::TwoBody),
        DynamicsSpecDto::NBody => Ok(DynamicsSpec::NBody),
        DynamicsSpecDto::Cr3bp { system } => {
            let system = cr3bp_into_core(system, path)?;
            Ok(DynamicsSpec::Cr3bp { system })
        }
        DynamicsSpecDto::Hamiltonian { jac_h, clmo } => Ok(DynamicsSpec::Hamiltonian { jac_h, clmo }),
    }
}

fn atmosphere_model_into_core(value: &str, path: &str) -> Result<AtmosphereModelId, CliError> {
    AtmosphereModelId::parse(value).ok_or_else(|| {
        CliError::validation(format!(
            "unknown atmosphere_model '{value}' (supported: {})",
            AtmosphereModelId::supported_ids().join(", ")
        ))
        .at(path)
    })
}

fn eclipse_model_into_core(value: &str, path: &str) -> Result<EclipseModel, CliError> {
    EclipseModel::parse(value).ok_or_else(|| {
        CliError::validation(format!(
            "unknown eclipse_model '{value}' (supported: {})",
            EclipseModel::supported_ids().join(", ")
        ))
        .at(path)
    })
}

fn perturbation_into_core(
    dto: PerturbationSpecDto,
    path: &str,
) -> Result<PerturbationSpec, CliError> {
    match dto {
        PerturbationSpecDto::ZonalGravity { body, degree } => {
            Ok(PerturbationSpec::ZonalGravity(GravityPerturbationDecl {
                body: body_id(body, path)?,
                degree,
            }))
        }
        PerturbationSpecDto::SphericalHarmonics {
            body,
            degree,
            order,
        } => Ok(PerturbationSpec::SphericalHarmonics(
            SphericalHarmonicsPerturbationDecl {
                body: body_id(body, path)?,
                degree,
                order,
            },
        )),
        PerturbationSpecDto::Drag {
            body,
            atmosphere_model,
        } => {
            let atmosphere_model = atmosphere_model_into_core(&atmosphere_model, path)?;
            Ok(PerturbationSpec::Drag(DragPerturbationDecl {
                body: body_id(body, path)?,
                atmosphere_model,
            }))
        }
        PerturbationSpecDto::Srp {
            body,
            eclipse_model,
        } => {
            let eclipse_model = eclipse_model_into_core(&eclipse_model, path)?;
            Ok(PerturbationSpec::Srp(SrpPerturbationDecl {
                body: body_id(body, path)?,
                eclipse_model,
            }))
        }
    }
}

/// Lower a [`ScenarioSpecDto`] into a validated [`ScenarioSpec`].
pub fn scenario_into_core(
    dto: ScenarioSpecDto,
    path: &str,
) -> Result<Validated<ScenarioSpec>, CliError> {
    let dynamics = dynamics_into_core(dto.dynamics, &format!("{path}/dynamics"))?;

    let central_body = match dto.central_body {
        Some(name) => Some(body_id(name, &format!("{path}/central_body"))?),
        None => None,
    };

    let mut body_ids = Vec::with_capacity(dto.body_ids.len());
    for (i, name) in dto.body_ids.into_iter().enumerate() {
        body_ids.push(body_id(name, &format!("{path}/body_ids/{i}"))?);
    }

    let mut perturbations = Vec::with_capacity(dto.perturbations.len());
    for (i, p) in dto.perturbations.into_iter().enumerate() {
        perturbations.push(perturbation_into_core(p, &format!("{path}/perturbations/{i}"))?);
    }

    ScenarioSpec::new(
        dynamics,
        dto.frame,
        dto.epoch_et_s,
        central_body,
        body_ids,
        perturbations,
    )
    .map_err(|e| CliError::from(e).at(path))
}

// ── Options ──────────────────────────────────────────────────────────────────

/// Expand a [`TEvalDto`] into a concrete, strictly-increasing time grid.
///
/// The `linspace` generator is expanded *before* the core constructor so the
/// core validates the materialized grid.
fn t_eval_into_vec(dto: TEvalDto, path: &str) -> Result<Vec<f64>, CliError> {
    match dto {
        TEvalDto::Explicit(values) => Ok(values),
        TEvalDto::Linspace { start, stop, num } => {
            if num < 2 {
                return Err(CliError::validation(
                    "t_eval_s linspace 'num' must be at least 2",
                )
                .at(path));
            }
            if num > MAX_T_EVAL_POINTS {
                return Err(CliError::validation(format!(
                    "t_eval_s linspace 'num' ({num}) exceeds the supported limit of {MAX_T_EVAL_POINTS}"
                ))
                .at(path));
            }
            if !start.is_finite() || !stop.is_finite() {
                return Err(CliError::validation(
                    "t_eval_s linspace 'start' and 'stop' must be finite",
                )
                .at(path));
            }
            let denom = (num - 1) as f64;
            let step = (stop - start) / denom;
            let mut grid = Vec::with_capacity(num);
            for i in 0..num {
                grid.push(start + step * i as f64);
            }
            // Pin the final point exactly to `stop` to avoid rounding drift.
            grid[num - 1] = stop;
            Ok(grid)
        }
    }
}

fn integrator_into_core(
    dto: IntegratorConfigDto,
    path: &str,
) -> Result<IntegratorConfig, CliError> {
    IntegratorConfig::from_method_str(
        &dto.method,
        dto.order,
        dto.rtol,
        dto.atol,
        dto.max_step,
        dto.min_step,
        dto.max_steps,
    )
    .map_err(|e| CliError::from(e).at(path))
}

fn event_into_core(dto: Option<EventConfigDto>) -> NativeEventConfig {
    match dto {
        None => NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
        Some(ev) => NativeEventConfig::from_parts(
            Some(ev.event_type.as_str()),
            ev.component,
            ev.value,
            EventOptions {
                direction: ev.direction,
                terminal: ev.terminal,
                xtol: ev.xtol,
                gtol: ev.gtol,
            },
        ),
    }
}

fn diagnostics_into_core(dto: Option<DiagnosticsOptionsDto>) -> DiagnosticsOptions {
    match dto {
        None => DiagnosticsOptions::default(),
        Some(d) => {
            let defaults = DiagnosticsOptions::default();
            DiagnosticsOptions {
                return_accel_diagnostics: d.return_accel_diagnostics,
                max_points: d.max_points.unwrap_or(defaults.max_points),
            }
        }
    }
}

fn output_sampling_into_core(dto: OutputSamplingDto) -> OutputSampling {
    match dto {
        OutputSamplingDto::RequestedGrid => OutputSampling::RequestedGrid,
        OutputSamplingDto::RuntimeAcceptedSteps => OutputSampling::RuntimeAcceptedSteps,
    }
}

/// Lower a [`PropagationOptionsDto`] into a validated [`PropagationOptions`].
pub fn options_into_core(
    dto: PropagationOptionsDto,
    path: &str,
) -> Result<PropagationOptions, CliError> {
    let t_eval = t_eval_into_vec(dto.t_eval_s, &format!("{path}/t_eval_s"))?;
    let integrator = integrator_into_core(dto.integrator, &format!("{path}/integrator"))?;
    let event = event_into_core(dto.event);
    let diagnostics = diagnostics_into_core(dto.diagnostics);
    let output_sampling = dto.output_sampling;

    let options = PropagationOptions::new(t_eval, integrator, event, diagnostics)
        .map_err(|e| CliError::from(e).at(path))?;

    Ok(match output_sampling {
        Some(sampling) => options.with_output_sampling(output_sampling_into_core(sampling)),
        None => options,
    })
}

// ── Maneuvers ─────────────────────────────────────────────────────────────────

fn burn_frame_into_core(dto: BurnFrameDto) -> BurnFrame {
    match dto {
        BurnFrameDto::Inertial => BurnFrame::Inertial,
        BurnFrameDto::Lvlh => BurnFrame::Lvlh,
        BurnFrameDto::Vnb => BurnFrame::Vnb,
    }
}

fn impulsive_into_core(dto: ImpulsiveBurnDto) -> ManeuverCommand {
    let spec = ImpulsiveBurnSpec::with_frame(
        dto.epoch_s,
        dto.delta_v_kms,
        burn_frame_into_core(dto.frame),
    );
    ManeuverCommand::Impulsive(spec)
}

/// Reject finite burns with a clear, structured unsupported error.
///
/// Finite burns carry an `Arc<dyn GuidanceLaw>` which is not serializable; v1
/// supports only impulsive (epoch-triggered) burns. TODO: expose named concrete
/// guidance laws once a faithful mirror exists.
fn finite_unsupported(_dto: &FiniteBurnDto, path: &str) -> CliError {
    CliError::unsupported(
        "finite burns are not supported in this build (guidance laws are not serializable); use impulsive burns",
    )
    .at(path)
}

/// Lower a [`ManeuverPlanDto`] into a validated [`ManeuverPlan`], returning the
/// inner plain `ManeuverPlan` (ready for `PropagationRequest::with_plan`).
pub fn maneuver_plan_into_core(
    dto: ManeuverPlanDto,
    path: &str,
) -> Result<ManeuverPlan, CliError> {
    let mut commands = Vec::with_capacity(dto.commands.len());
    for (i, cmd) in dto.commands.into_iter().enumerate() {
        let cmd_path = format!("{path}/commands/{i}");
        match cmd {
            ManeuverCommandDto::Impulsive(burn) => commands.push(impulsive_into_core(burn)),
            ManeuverCommandDto::Finite(burn) => {
                return Err(finite_unsupported(&burn, &cmd_path));
            }
        }
    }
    Ok(ManeuverPlan::new(commands)
        .map_err(|e| CliError::from(e).at(path))?
        .into_inner())
}

// ── PropagationRequest ─────────────────────────────────────────────────────────

/// Build a validated [`PropagationRequest`] from a [`PropagationDto`].
///
/// Each component is lowered through its core validated constructor; the
/// maneuver plan (if any) is attached with `.with_plan`. The final
/// `PropagationRequest::new` performs the cross-field validation.
pub fn propagation_request_from_dto(
    dto: PropagationDto,
) -> Result<PropagationRequest, CliError> {
    let spacecraft = spacecraft_into_core(dto.spacecraft, "/spec/spacecraft")?;
    let initial_state = state_into_core(dto.initial_state, "/spec/initial_state")?;
    let scenario = scenario_into_core(dto.scenario, "/spec/scenario")?;
    let options = options_into_core(dto.options, "/spec/options")?;

    let request = PropagationRequest::new(spacecraft, initial_state, scenario, options)
        .map_err(|e| CliError::from(e).at("/spec"))?;

    match dto.maneuvers {
        Some(plan_dto) => {
            let plan = maneuver_plan_into_core(plan_dto, "/spec/maneuvers")?;
            Ok(request.with_plan(plan))
        }
        None => Ok(request),
    }
}

// ── Analysis propagation block ──────────────────────────────────────────────

/// Lower an [`AnalysisPropagationDto`] into a validated [`PropagationRequest`]
/// together with the validated [`ScenarioSpec`] it was built from.
///
/// The analysis services (access / coverage) need both a propagated trajectory
/// *and* the validated scenario that produced it. Rather than route through
/// [`propagation_request_from_dto`] (which consumes the scenario into the
/// request), this lowers the scenario once, clones the validated result for the
/// analysis request, and moves the other clone into the propagation request.
pub fn analysis_propagation_into_core(
    dto: AnalysisPropagationDto,
    base_path: &str,
) -> Result<(PropagationRequest, Validated<ScenarioSpec>), CliError> {
    let spacecraft = spacecraft_into_core(dto.spacecraft, &format!("{base_path}/spacecraft"))?;
    let initial_state = state_into_core(dto.initial_state, &format!("{base_path}/initial_state"))?;
    let scenario = scenario_into_core(dto.scenario, &format!("{base_path}/scenario"))?;
    let options = options_into_core(dto.options, &format!("{base_path}/options"))?;

    let request = PropagationRequest::new(spacecraft, initial_state, scenario.clone(), options)
        .map_err(|e| CliError::from(e).at(base_path))?;

    Ok((request, scenario))
}
