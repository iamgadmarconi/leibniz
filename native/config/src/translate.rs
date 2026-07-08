//! By-value `into_core` conversions from mirror DTOs to validated `native-core`
//! types.
//!
//! Every conversion moves owned data into the core's *validated* constructors;
//! all structural validation is delegated to core `::new()`. Each fallible step
//! is wrapped with a JSON-pointer path via [`CliError::at`] so failures point at
//! the offending input field.

use std::sync::Arc;

use native_core::{
    dynamics::{
        cr3bp::Cr3bpDynamicSystem,
        dynamics::perturbations::srp::EclipseModel,
        integrators::IntegratorConfig,
        maneuvers::types::{BurnFrame, ImpulsiveBurnSpec, ManeuverCommand, ManeuverPlan},
        propagation::{
            DiagnosticsOptions, EventOptions, NativeEventConfig, OutputSampling,
            PropagationOptions, PropagationRequest,
        },
    },
    mission::{
        attitude::AttitudeSubsystem,
        scenario::{
            AtmosphereModelId, BodyId, DragPerturbationDecl, DynamicsSpec, GravityPerturbationDecl,
            PerturbationSpec, ScenarioSpec, SphericalHarmonicsPerturbationDecl,
            SrpPerturbationDecl,
        },
        spacecraft::{FrameSpec, PhysicalProperties, Spacecraft, SpacecraftState, TimeTag},
    },
    runtime::{
        rigid_body_layout::RigidBodyLayout, state_layout::StateLayout, validation::Validated,
    },
    simulation::{
        ComponentKind, SimulatedObjectId, SimulatedSpacecraft, SimulationSpec,
        SpacecraftComponentSpec,
    },
};

use crate::{
    dto::{
        adcs::{AttitudeSubsystemDto, adcs_component_config_from_dto},
        analysis::AnalysisPropagationDto,
        cr3bp::Cr3bpSystemDto,
        lane_dynamics::lane_dynamics_into_core,
        maneuvers::{
            BurnFrameDto, FiniteBurnDto, ImpulsiveBurnDto, ManeuverCommandDto, ManeuverPlanDto,
        },
        options::{
            DiagnosticsOptionsDto, EventConfigDto, IntegratorConfigDto, OutputSamplingDto,
            PropagationOptionsDto, TEvalDto,
        },
        rpo::rpo_component_config_from_dto,
        scenario::{DynamicsSpecDto, PerturbationSpecDto, ScenarioSpecDto},
        simulation::{
            SimulatedSpacecraftDto, SimulationComponentDto, SimulationDto, SimulationOptionsDto,
        },
        spacecraft::SpacecraftDto,
        state::{
            FrameSemanticsDto, SpacecraftStateDto, StateLayoutDto, StateVectorLayoutDto, TimeTagDto,
        },
    },
    error::CliError,
};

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
///
/// A present `attitude` block lowers into the mission
/// [`native_core::mission::attitude::AttitudeSubsystem`] and attaches via
/// `Spacecraft::with_attitude` — additive: the trajectory component accepts
/// the subsystem, with no behavior change when the block is absent.
pub fn spacecraft_into_core(dto: SpacecraftDto, path: &str) -> Result<Spacecraft, CliError> {
    let physical = PhysicalProperties::new(dto.mass_kg, dto.area_m2, dto.cd, dto.cr)
        .map_err(|e| CliError::from(e).at(path))?;
    let spacecraft = Spacecraft::new(physical).map_err(|e| CliError::from(e).at(path))?;
    match dto.attitude {
        None => Ok(spacecraft),
        Some(attitude_dto) => {
            let attitude_path = format!("{path}/attitude");
            // RCS propulsion is declared on the attitude subsystem DTO but lives
            // on the core `Spacecraft` (the ADCS component reads it via
            // `spacecraft.propulsion()` for its RCS actuator suite and momentum
            // desaturation), so lower it onto the parent spacecraft here.
            let propulsion = attitude_dto
                .rcs
                .as_ref()
                .map(|rcs| crate::dto::adcs::rcs_into_core(rcs, &attitude_path))
                .transpose()?;
            let attitude =
                crate::dto::adcs::attitude_subsystem_into_core(&attitude_dto, &attitude_path)?;
            let spacecraft = spacecraft
                .with_attitude(attitude)
                .map_err(|e| CliError::from(e).at(&attitude_path))?;
            match propulsion {
                None => Ok(spacecraft),
                Some(propulsion) => spacecraft
                    .with_propulsion(propulsion)
                    .map_err(|e| CliError::from(e).at(&attitude_path)),
            }
        }
    }
}

/// Lower an attitude subsystem DTO into the validated core spacecraft subsystem.
///
/// This keeps non-JSON bindings on the same DTO-to-core path as config-driven
/// simulation specs, so attitude hardware has one transport schema and one
/// validation route.
pub fn attitude_subsystem_dto_into_core(
    dto: AttitudeSubsystemDto,
    path: &str,
) -> Result<AttitudeSubsystem, CliError> {
    crate::dto::adcs::attitude_subsystem_into_core(&dto, path)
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
pub fn state_into_core(dto: SpacecraftStateDto, path: &str) -> Result<SpacecraftState, CliError> {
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
        StateLayoutDto::RigidBody {
            coupled,
            has_mass,
            wheel_count,
            gimbal_count,
            translational_km,
            mass_kg,
            attitude_q_bi,
            angular_rate_rad_s,
            wheel_momenta_nms,
            gimbal_angles_rad,
        } => {
            let layout = RigidBodyLayout::new(coupled, has_mass, wheel_count, gimbal_count)
                .map_err(|e| CliError::from(e).at(&format!("{path}/layout")))?;
            let translational_km =
                translational_km.map(|state| (state.position_km, state.velocity_kms));
            SpacecraftState::rigid_body(
                time,
                frame,
                layout,
                translational_km,
                mass_kg,
                attitude_q_bi,
                angular_rate_rad_s,
                wheel_momenta_nms,
                gimbal_angles_rad,
            )
        }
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

/// Inspect a scenario for capabilities the analytic [`Backend::AnalyticOnly`]
/// backend cannot provide. Returns `Some(reason)` describing the first gap
/// found, or `None` if the scenario is safe to run analytically.
///
/// [`Backend::AnalyticOnly`]: crate::registry::Backend::AnalyticOnly
///
/// Two-body, CR3BP, and Hamiltonian dynamics integrate purely from the scenario
/// data (mu / system constants from the body registry), so they are always
/// allowed. N-body needs cross-body ephemeris; and any perturbation that reads
/// real frames, spherical-harmonics gravity coefficients, or an atmosphere model
/// needs the full environment. Zonal gravity is a closed-form expansion about the
/// central body and needs no ephemeris, so it is allowed analytically.
///
/// Shared by the `propagate` and `plan` operations so the backend-capability
/// policy lives in exactly one place.
pub(crate) fn scenario_analytic_backend_gap(scenario: &ScenarioSpecDto) -> Option<String> {
    if matches!(scenario.dynamics, DynamicsSpecDto::NBody) {
        return Some(
            "n-body dynamics require cross-body ephemerides from a real SPICE backend".to_string(),
        );
    }
    for pert in &scenario.perturbations {
        let reason = match pert {
            PerturbationSpecDto::SphericalHarmonics { body, .. } => Some(format!(
                "spherical-harmonics gravity for '{body}' requires gravity coefficients and a real SPICE backend"
            )),
            PerturbationSpecDto::Drag { body, .. } => Some(format!(
                "atmospheric drag for '{body}' requires an atmosphere model and a real SPICE backend"
            )),
            PerturbationSpecDto::Srp { body, .. } => Some(format!(
                "solar-radiation-pressure for '{body}' requires Sun ephemeris and a real SPICE backend"
            )),
            PerturbationSpecDto::ZonalGravity { .. } => None,
        };
        if reason.is_some() {
            return reason;
        }
    }
    None
}

/// Lower the shared [`Cr3bpSystemDto`] for a *scenario* dynamics block, re-rooting
/// its `/spec/system[...]` error paths under the scenario dynamics `path`.
///
/// The shared `Cr3bpSystemDto::into_core` reports failures under `/spec/system`
/// (the location used by the standalone `cr3bp-*` operations). For a scenario
/// dynamics block the system lives under the dynamics path instead, so any
/// `/spec/system` prefix is rewritten to that base to keep the JSON pointer
/// accurate.
fn scenario_cr3bp_into_core(
    dto: Cr3bpSystemDto,
    path: &str,
) -> Result<Cr3bpDynamicSystem, CliError> {
    dto.into_core().map_err(|mut err| {
        err.path = Some(match err.path {
            Some(p) => match p.strip_prefix("/spec/system") {
                Some(rest) => format!("{path}{rest}"),
                None => p,
            },
            None => path.to_string(),
        });
        err
    })
}

fn dynamics_into_core(dto: DynamicsSpecDto, path: &str) -> Result<DynamicsSpec, CliError> {
    match dto {
        DynamicsSpecDto::TwoBody => Ok(DynamicsSpec::TwoBody),
        DynamicsSpecDto::NBody => Ok(DynamicsSpec::NBody),
        DynamicsSpecDto::Cr3bp { system } => {
            let system = scenario_cr3bp_into_core(system, path)?;
            Ok(DynamicsSpec::Cr3bp { system })
        }
        DynamicsSpecDto::Hamiltonian { jac_h, clmo } => {
            Ok(DynamicsSpec::Hamiltonian { jac_h, clmo })
        }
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
        perturbations.push(perturbation_into_core(
            p,
            &format!("{path}/perturbations/{i}"),
        )?);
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
                return Err(
                    CliError::validation("t_eval_s linspace 'num' must be at least 2").at(path),
                );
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

/// Lower an [`IntegratorConfigDto`] into a validated [`IntegratorConfig`]
/// (shared by unified simulation options and component run blocks).
pub(crate) fn integrator_into_core(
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
pub fn maneuver_plan_into_core(dto: ManeuverPlanDto, path: &str) -> Result<ManeuverPlan, CliError> {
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

// ── Unified SimulationSpec ────────────────────────────────────────────────────

fn simulation_options_into_core(
    dto: SimulationOptionsDto,
    path: &str,
) -> Result<PropagationOptions, CliError> {
    options_into_core(dto.into_propagation_options(), path)
}

fn simulated_spacecraft_into_core(
    dto: SimulatedSpacecraftDto,
    path: &str,
) -> Result<SimulatedSpacecraft, CliError> {
    let id =
        SimulatedObjectId::new(dto.id).map_err(|e| CliError::from(e).at(&format!("{path}/id")))?;
    let spacecraft = spacecraft_into_core(dto.spacecraft, &format!("{path}/spacecraft"))?;
    let initial_state = state_into_core(dto.initial_state, &format!("{path}/initial_state"))?;
    let mut components = Vec::with_capacity(dto.components.len());
    for (i, component) in dto.components.into_iter().enumerate() {
        components.push(simulation_component_into_core(
            component,
            &format!("{path}/components/{i}"),
        )?);
    }
    validate_component_parent_spacecraft(&spacecraft, &components, &format!("{path}/spacecraft"))?;

    match dto.dynamics {
        None => SimulatedSpacecraft::new(id, spacecraft, initial_state, components)
            .map_err(|e| CliError::from(e).at(path)),
        Some(dynamics_dto) => {
            let dynamics_path = format!("{path}/dynamics");
            let dynamics = lane_dynamics_into_core(dynamics_dto, &dynamics_path)?;
            if components.is_empty() {
                // A component-free lane is only valid once its dynamics is
                // attached, so it must go through the single-validation
                // constructor (`new(...)` would reject the empty lane before
                // `with_dynamics` could run).
                SimulatedSpacecraft::new_with_dynamics(
                    id,
                    spacecraft,
                    initial_state,
                    components,
                    Some(dynamics),
                )
                .map_err(|e| CliError::from(e).at(path))
            } else {
                // Two-stage construction keeps error attribution precise:
                // base-lane rejections annotate at the lane path, and
                // dynamics-dependent rejections (e.g. the two-truth conflict)
                // annotate at the dynamics block.
                SimulatedSpacecraft::new(id, spacecraft, initial_state, components)
                    .map_err(|e| CliError::from(e).at(path))?
                    .with_dynamics(dynamics)
                    .map_err(|e| CliError::from(e).at(&dynamics_path))
            }
        }
    }
}

fn validate_component_parent_spacecraft(
    spacecraft: &Spacecraft,
    components: &[SpacecraftComponentSpec],
    spacecraft_path: &str,
) -> Result<(), CliError> {
    if components
        .iter()
        .any(|component| matches!(component.kind(), ComponentKind::Adcs | ComponentKind::Rpo))
        && spacecraft.attitude().is_none()
    {
        return Err(CliError::validation(
            "embedded ADCS/RPO components require parent spacecraft.attitude \
             hardware because component specs no longer carry private spacecraft models",
        )
        .at(spacecraft_path));
    }
    Ok(())
}

fn simulation_component_into_core(
    dto: SimulationComponentDto,
    path: &str,
) -> Result<SpacecraftComponentSpec, CliError> {
    match dto {
        SimulationComponentDto::Trajectory { id, maneuvers } => {
            let plan = match maneuvers {
                Some(plan_dto) => maneuver_plan_into_core(plan_dto, &format!("{path}/maneuvers"))?,
                None => ManeuverPlan::default(),
            };
            SpacecraftComponentSpec::trajectory(
                id.unwrap_or_else(|| "trajectory".to_string()),
                plan,
            )
            .map_err(|e| CliError::from(e).at(path))
        }
        SimulationComponentDto::Adcs { id, spec } => {
            let component_path = format!("{path}/spec");
            let config = adcs_component_config_from_dto(spec)
                .map_err(|e| rebase_component_error(e, component_path.as_str()))?;
            SpacecraftComponentSpec::adcs(id.unwrap_or_else(|| "adcs".to_string()), config)
                .map_err(|e| CliError::from(e).at(path))
        }
        SimulationComponentDto::Rpo { id, spec } => {
            let component_path = format!("{path}/spec");
            let config = rpo_component_config_from_dto(spec)
                .map_err(|e| rebase_component_error(e, component_path.as_str()))?;
            SpacecraftComponentSpec::rpo(id.unwrap_or_else(|| "rpo".to_string()), config)
                .map_err(|e| CliError::from(e).at(path))
        }
    }
}

fn rebase_component_error(mut err: CliError, component_path: &str) -> CliError {
    let Some(original) = err.path.clone() else {
        return err.at(component_path);
    };
    if original == "/spec" {
        err.path = Some(component_path.to_string());
    } else if let Some(suffix) = original.strip_prefix("/spec/") {
        err.path = Some(format!("{component_path}/{suffix}"));
    }
    err
}

/// Build a validated [`SimulationSpec`] from the unified [`SimulationDto`].
pub fn simulation_spec_from_dto(dto: SimulationDto) -> Result<Validated<SimulationSpec>, CliError> {
    let scenario = scenario_into_core(dto.scenario, "/spec/scenario")?;
    let options = simulation_options_into_core(dto.options, "/spec/options")?;

    let mut spacecraft = Vec::with_capacity(dto.spacecraft.len());
    for (i, object) in dto.spacecraft.into_iter().enumerate() {
        spacecraft.push(simulated_spacecraft_into_core(
            object,
            &format!("/spec/spacecraft/{i}"),
        )?);
    }

    SimulationSpec::new(scenario, spacecraft, options).map_err(|e| CliError::from(e).at("/spec"))
}

// ── Analysis propagation block ──────────────────────────────────────────────

/// Lower an [`AnalysisPropagationDto`] into a validated [`PropagationRequest`]
/// together with the validated [`ScenarioSpec`] it was built from.
///
/// The analysis services (access / coverage) need both a propagated trajectory
/// *and* the validated scenario that produced it. Rather than route through
/// [`propagation_request_from_dto`] (which consumes the scenario into the
/// request), this lowers the scenario once and shares it between the
/// propagation request and the returned handle via [`Arc`], avoiding a deep
/// copy of the spec (whose Hamiltonian variant owns large polynomial tables).
pub fn analysis_propagation_into_core(
    dto: AnalysisPropagationDto,
    base_path: &str,
) -> Result<(PropagationRequest, Arc<Validated<ScenarioSpec>>), CliError> {
    let spacecraft = spacecraft_into_core(dto.spacecraft, &format!("{base_path}/spacecraft"))?;
    let initial_state = state_into_core(dto.initial_state, &format!("{base_path}/initial_state"))?;
    let scenario = Arc::new(scenario_into_core(
        dto.scenario,
        &format!("{base_path}/scenario"),
    )?);
    let options = options_into_core(dto.options, &format!("{base_path}/options"))?;

    let request =
        PropagationRequest::new_shared(spacecraft, initial_state, Arc::clone(&scenario), options)
            .map_err(|e| CliError::from(e).at(base_path))?;

    Ok((request, scenario))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dto::state::{FrameSpecDto, RigidBodyTranslationalDto};

    fn j2000_frame() -> FrameSpecDto {
        FrameSpecDto {
            name: "J2000".to_string(),
            semantics: FrameSemanticsDto::PhysicalCartesian,
        }
    }

    #[test]
    fn rigid_body_state_dto_lowers_to_spacecraft_state() {
        let state = state_into_core(
            SpacecraftStateDto {
                time: TimeTagDto::EphemerisTime { epoch_et_s: 42.0 },
                frame: j2000_frame(),
                layout: StateLayoutDto::RigidBody {
                    coupled: true,
                    has_mass: true,
                    wheel_count: 2,
                    gimbal_count: 1,
                    translational_km: Some(RigidBodyTranslationalDto {
                        position_km: [7000.0, 1.0, 2.0],
                        velocity_kms: [0.0, 7.5, 0.1],
                    }),
                    mass_kg: Some(120.0),
                    attitude_q_bi: [1.0, 0.0, 0.0, 0.0],
                    angular_rate_rad_s: [0.01, 0.02, 0.03],
                    wheel_momenta_nms: vec![0.1, -0.2],
                    gimbal_angles_rad: vec![0.0],
                },
            },
            "/state",
        )
        .expect("rigid body state should lower");

        let StateLayout::RigidBody(layout) = state.state_layout() else {
            panic!("expected rigid body state layout");
        };
        assert!(layout.coupled());
        assert!(layout.has_mass());
        assert_eq!(layout.wheel_count(), 2);
        assert_eq!(layout.gimbal_count(), 1);
        assert_eq!(state.mass_kg(), Some(120.0));
        assert_eq!(
            state.translational_components().unwrap(),
            ([7000.0, 1.0, 2.0], [0.0, 7.5, 0.1])
        );
        assert_eq!(state.attitude(), Some([1.0, 0.0, 0.0, 0.0]));
        assert_eq!(state.angular_rate(), Some([0.01, 0.02, 0.03]));
        assert_eq!(state.additional_state(), &[0.1, -0.2, 0.0]);
    }

    #[test]
    fn coupled_rigid_body_state_requires_translational_block() {
        let err = state_into_core(
            SpacecraftStateDto {
                time: TimeTagDto::EphemerisTime { epoch_et_s: 0.0 },
                frame: j2000_frame(),
                layout: StateLayoutDto::RigidBody {
                    coupled: true,
                    has_mass: false,
                    wheel_count: 0,
                    gimbal_count: 0,
                    translational_km: None,
                    mass_kg: None,
                    attitude_q_bi: [1.0, 0.0, 0.0, 0.0],
                    angular_rate_rad_s: [0.0; 3],
                    wheel_momenta_nms: Vec::new(),
                    gimbal_angles_rad: Vec::new(),
                },
            },
            "/state",
        )
        .expect_err("coupled rigid body state requires translational_km");

        assert_eq!(err.path.as_deref(), Some("/state"));
        assert!(
            err.to_string()
                .contains("coupled RigidBody layouts require translational_km"),
            "unexpected error: {err}"
        );
    }

    /// A lane may carry EITHER an explicit trajectory component OR a lane
    /// dynamics block, never both: the K2 dynamics block synthesizes its own
    /// trajectory, so pairing it with an explicit trajectory component is two
    /// truth sources. The rejection is surfaced by the core validator and
    /// path-annotated at the lane's `dynamics` block.
    #[test]
    fn dynamics_block_and_trajectory_component_conflict_is_rejected() {
        // The `observer` spacecraft in the canonical simulate example already
        // carries a trajectory component and a purely translational state, so no
        // attitude hardware is needed to construct the conflict.
        let mut spec = crate::operations::simulate::example()["spec"].clone();
        spec["spacecraft"][0]["dynamics"] = serde_json::json!({
            "model": { "type": "two_body", "mu_km3_s2": 398600.4418 }
        });

        let dto: SimulationDto = serde_json::from_value(spec).expect("spec deserializes");
        let err = simulation_spec_from_dto(dto)
            .expect_err("a dynamics block plus a trajectory component must be rejected");
        assert!(
            err.message.contains("dynamics") && err.message.contains("trajectory"),
            "the conflict error must mention both truth sources: {}",
            err.message
        );
        assert_eq!(err.path.as_deref(), Some("/spec/spacecraft/0/dynamics"));
    }

    /// A component-free lane with a dynamics block is a valid dynamics-only
    /// lane: the dynamics must be attached BEFORE spacecraft-level validation
    /// runs (`new(...).with_dynamics(...)` would reject the empty lane first).
    #[test]
    fn dynamics_only_lane_with_empty_components_lowers() {
        let mut spec = crate::operations::simulate::example()["spec"].clone();
        spec["spacecraft"][0]["components"] = serde_json::json!([]);
        spec["spacecraft"][0]["dynamics"] = serde_json::json!({
            "model": { "type": "two_body", "mu_km3_s2": 398600.4418 }
        });

        let dto: SimulationDto = serde_json::from_value(spec).expect("spec deserializes");
        let translated = simulation_spec_from_dto(dto)
            .expect("a component-free lane with a dynamics block must lower successfully");
        let object = &translated.as_ref().spacecraft()[0];
        assert!(object.components().is_empty());
        assert!(object.dynamics().is_some());
    }
}
