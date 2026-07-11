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
        maneuvers::{
            guidance::{FixedGuidance, SharedGuidanceLaw, VelocityAlignedGuidance},
            types::{
                BurnFrame, BurnTrigger, CrossingDirection, EventBodyRef, EventCondition,
                EventTrigger, FiniteBurnDuration, FiniteBurnSpec, FrameOriginRef, FrameReference,
                ImpulsiveBurnSpec, ManeuverCommand, ManeuverPlan, ManeuverPlanWorkBudget,
                OrbitalEventFrameRef,
            },
        },
        propagation::{
            DiagnosticsOptions, EventOptions, NativeEventConfig, OutputSampling, PropagationOptions,
        },
    },
    math::polynomial::PolynomialSystem,
    mission::{
        attitude::AttitudeSubsystem,
        scenario::{
            AtmosphereModelId, BodyRegistryKey, DragPerturbationDecl, DynamicsSpec,
            GravityPerturbationDecl, PerturbationSpec, ScenarioSpec, ScenarioWorkBudget,
            SphericalHarmonicsPerturbationDecl, SrpPerturbationDecl,
        },
        spacecraft::{
            FrameSpec, FuelTank, PayloadSpec, PhysicalProperties, PropulsionSystem, Spacecraft,
            SpacecraftState, ThrusterSpec, TimeTag,
        },
    },
    runtime::{
        rigid_body_layout::RigidBodyLayout, state_layout::StateLayout, validation::Validated,
    },
    simulation::{
        AdcsOutputResources, ComponentClockRequirement, ComponentKind, LaneDynamicsSpec,
        RpoOutputResources, SimulatedObjectId, SimulatedSpacecraft, SimulationBudget,
        SimulationComponentOutputResources, SimulationComponentOutputWork,
        SimulationDiagnosticsOutputWork, SimulationLaneOutputResources, SimulationLaneOutputWork,
        SimulationSpec, SimulationWorkBudget, SpacecraftComponentSpec, integration_step_work,
    },
};

use crate::{
    dto::{
        adcs::{AttitudeSubsystemDto, GuidanceModeDto, adcs_component_config_from_dto},
        analysis::AnalysisPropagationDto,
        cr3bp::Cr3bpSystemDto,
        lane_dynamics::{LaneDynamicsModelDto, lane_dynamics_into_core},
        maneuvers::{
            BurnFrameDto, BurnTriggerDto, CrossingDirectionDto, EventBodyRefDto, EventConditionDto,
            FiniteBurnDto, FiniteBurnDurationDto, FiniteBurnGuidanceDto, FrameOriginRefDto,
            FrameReferenceDto, ImpulsiveBurnDto, ManeuverCommandDto, ManeuverPlanDto,
            OrbitalEventFrameRefDto,
        },
        options::{
            DiagnosticsOptionsDto, EventConfigDto, IntegratorConfigDto, OutputSamplingDto,
            PropagationOptionsDto, TEvalDto,
        },
        rpo::{
            SafetyConditionDto, TranslationalGuidanceDto, ViolationPolicyDto,
            rpo_component_config_from_dto,
        },
        scenario::{DynamicsSpecDto, PerturbationSpecDto, ScenarioSpecDto},
        simulation::{
            SimulatedSpacecraftDto, SimulationBudgetDto, SimulationComponentDto, SimulationDto,
            SimulationOptionsDto,
        },
        spacecraft::{PropulsionSystemDto, SpacecraftDto},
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

// ── BodyRegistryKey ─────────────────────────────────────────────────────────────

fn body_registry_key(name: String, path: &str) -> Result<BodyRegistryKey, CliError> {
    BodyRegistryKey::new(name).map_err(|e| CliError::from(e).at(path))
}

// ── Spacecraft ────────────────────────────────────────────────────────────────

/// Lower a [`SpacecraftDto`] into a validated [`Spacecraft`].
///
/// Propulsion, payload names, and attitude hardware all use validated core
/// constructors. An explicit propulsion block and `attitude.rcs` are mutually
/// exclusive because both occupy the same core propulsion slot.
pub fn spacecraft_into_core(dto: SpacecraftDto, path: &str) -> Result<Spacecraft, CliError> {
    let physical = PhysicalProperties::new(dto.mass_kg, dto.area_m2, dto.cd, dto.cr)
        .map_err(|e| CliError::from(e).at(path))?;
    let mut spacecraft = Spacecraft::new(physical).map_err(|e| CliError::from(e).at(path))?;

    let explicit_propulsion = dto
        .propulsion
        .map(|propulsion| {
            spacecraft_propulsion_into_core(propulsion, &format!("{path}/propulsion"))
        })
        .transpose()?;
    let rcs_propulsion = dto
        .attitude
        .as_ref()
        .map(|attitude| {
            crate::dto::adcs::attitude_rcs_propulsion_into_core(
                attitude,
                &format!("{path}/attitude"),
            )
        })
        .transpose()?
        .flatten();
    if explicit_propulsion.is_some() && rcs_propulsion.is_some() {
        return Err(CliError::validation(
            "spacecraft cannot define both propulsion and attitude.rcs",
        )
        .at(path));
    }
    if let Some(propulsion) = explicit_propulsion.or(rcs_propulsion) {
        spacecraft = spacecraft
            .with_propulsion(propulsion)
            .map_err(|e| CliError::from(e).at(&format!("{path}/propulsion")))?;
    }

    if let Some(attitude_dto) = dto.attitude {
        let attitude_path = format!("{path}/attitude");
        let attitude =
            crate::dto::adcs::attitude_subsystem_into_core(&attitude_dto, &attitude_path)?;
        spacecraft = spacecraft
            .with_attitude(attitude)
            .map_err(|e| CliError::from(e).at(&attitude_path))?;
    }

    if !dto.payloads.is_empty() {
        let payloads = dto
            .payloads
            .into_iter()
            .enumerate()
            .map(|(index, name)| {
                PayloadSpec::new(name)
                    .map_err(|e| CliError::from(e).at(&format!("{path}/payloads/{index}")))
            })
            .collect::<Result<Vec<_>, _>>()?;
        spacecraft = spacecraft
            .with_payloads(payloads)
            .map_err(|e| CliError::from(e).at(&format!("{path}/payloads")))?;
    }

    Ok(spacecraft)
}

/// Lower the canonical v1 propulsion transport shared by config and Python.
pub fn spacecraft_propulsion_into_core(
    dto: PropulsionSystemDto,
    path: &str,
) -> Result<PropulsionSystem, CliError> {
    let tanks = dto
        .tanks
        .into_iter()
        .enumerate()
        .map(|(index, tank)| {
            FuelTank::new(tank.name, tank.fuel_mass_kg)
                .map_err(|e| CliError::from(e).at(&format!("{path}/tanks/{index}")))
        })
        .collect::<Result<Vec<_>, _>>()?;
    let thrusters = dto
        .thrusters
        .into_iter()
        .enumerate()
        .map(|(index, thruster)| {
            ThrusterSpec::new(
                thruster.name,
                thruster.position_b,
                thruster.direction_b,
                thruster.max_thrust_n,
                thruster.isp_s,
            )
            .map_err(|e| CliError::from(e).at(&format!("{path}/thrusters/{index}")))
        })
        .collect::<Result<Vec<_>, _>>()?;
    PropulsionSystem::new(tanks, thrusters, dto.thruster_tank_map)
        .map_err(|e| CliError::from(e).at(path))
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
            PolynomialSystem::validate_runtime_data(&jac_h, &clmo)
                .map_err(|error| CliError::from(error).at(path))?;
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
                body: body_registry_key(body, path)?,
                degree,
            }))
        }
        PerturbationSpecDto::SphericalHarmonics {
            body,
            degree,
            order,
        } => SphericalHarmonicsPerturbationDecl::new(body_registry_key(body, path)?, degree, order)
            .map(PerturbationSpec::SphericalHarmonics)
            .map_err(|error| CliError::from(error).at(path)),
        PerturbationSpecDto::Drag {
            body,
            atmosphere_model,
        } => {
            let atmosphere_model = atmosphere_model_into_core(&atmosphere_model, path)?;
            Ok(PerturbationSpec::Drag(DragPerturbationDecl {
                body: body_registry_key(body, path)?,
                atmosphere_model,
            }))
        }
        PerturbationSpecDto::Srp {
            body,
            eclipse_model,
        } => {
            let eclipse_model = eclipse_model_into_core(&eclipse_model, path)?;
            Ok(PerturbationSpec::Srp(SrpPerturbationDecl {
                body: body_registry_key(body, path)?,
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
        Some(name) => Some(body_registry_key(name, &format!("{path}/central_body"))?),
        None => None,
    };

    let mut body_ids = Vec::with_capacity(dto.body_ids.len());
    for (i, name) in dto.body_ids.into_iter().enumerate() {
        body_ids.push(body_registry_key(name, &format!("{path}/body_ids/{i}"))?);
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
                return_torque_diagnostics: d.return_torque_diagnostics,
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

fn frame_origin_into_core(dto: FrameOriginRefDto, path: &str) -> Result<FrameOriginRef, CliError> {
    Ok(match dto {
        FrameOriginRefDto::IntegrationOrigin => FrameOriginRef::IntegrationOrigin,
        FrameOriginRefDto::CentralBody => FrameOriginRef::CentralBody,
        FrameOriginRefDto::Body { body } => {
            FrameOriginRef::Body(body_registry_key(body, &format!("{path}/body"))?)
        }
    })
}

fn frame_reference_into_core(
    dto: FrameReferenceDto,
    path: &str,
) -> Result<FrameReference, CliError> {
    Ok(FrameReference::new(
        burn_frame_into_core(dto.basis),
        frame_origin_into_core(dto.origin, &format!("{path}/origin"))?,
    ))
}

fn crossing_direction_into_core(dto: CrossingDirectionDto) -> CrossingDirection {
    match dto {
        CrossingDirectionDto::Either => CrossingDirection::Either,
        CrossingDirectionDto::Ascending => CrossingDirection::Ascending,
        CrossingDirectionDto::Descending => CrossingDirection::Descending,
    }
}

fn event_body_ref_into_core(dto: EventBodyRefDto, path: &str) -> Result<EventBodyRef, CliError> {
    Ok(match dto {
        EventBodyRefDto::Index { index } => EventBodyRef::Index(index),
        EventBodyRefDto::Name { name } => {
            EventBodyRef::Name(body_registry_key(name, &format!("{path}/name"))?)
        }
    })
}

fn orbital_event_frame_into_core(
    dto: OrbitalEventFrameRefDto,
    path: &str,
) -> Result<OrbitalEventFrameRef, CliError> {
    Ok(match dto {
        OrbitalEventFrameRefDto::CentralBody => OrbitalEventFrameRef::CentralBody,
        OrbitalEventFrameRefDto::Body { body } => {
            OrbitalEventFrameRef::Body(event_body_ref_into_core(body, &format!("{path}/body"))?)
        }
    })
}

/// Lower the event-condition vocabulary shared by maneuver commands and
/// planning objectives through one body-identity normalization authority.
pub(crate) fn event_condition_into_core(
    dto: EventConditionDto,
    path: &str,
) -> Result<EventCondition, CliError> {
    Ok(match dto {
        EventConditionDto::Periapsis => EventCondition::Periapsis,
        EventConditionDto::Apoapsis => EventCondition::Apoapsis,
        EventConditionDto::AscendingNode => EventCondition::AscendingNode,
        EventConditionDto::DescendingNode => EventCondition::DescendingNode,
        EventConditionDto::PlaneCrossing { normal } => EventCondition::PlaneCrossing { normal },
        EventConditionDto::TrueAnomaly { angle_deg } => EventCondition::TrueAnomaly { angle_deg },
        EventConditionDto::Radius {
            radius_km,
            direction,
        } => EventCondition::Radius {
            radius_km,
            direction: crossing_direction_into_core(direction),
        },
        EventConditionDto::ClosestApproach { body } => EventCondition::ClosestApproach {
            body: event_body_ref_into_core(body, &format!("{path}/body"))?,
        },
        EventConditionDto::SoiEntry { body } => EventCondition::SoiEntry {
            body: event_body_ref_into_core(body, &format!("{path}/body"))?,
        },
        EventConditionDto::SoiExit { body } => EventCondition::SoiExit {
            body: event_body_ref_into_core(body, &format!("{path}/body"))?,
        },
        EventConditionDto::EclipseEntry {
            occulting_body,
            sun,
        } => EventCondition::EclipseEntry {
            occulting_body: event_body_ref_into_core(
                occulting_body,
                &format!("{path}/occulting_body"),
            )?,
            sun: event_body_ref_into_core(sun, &format!("{path}/sun"))?,
        },
        EventConditionDto::EclipseExit {
            occulting_body,
            sun,
        } => EventCondition::EclipseExit {
            occulting_body: event_body_ref_into_core(
                occulting_body,
                &format!("{path}/occulting_body"),
            )?,
            sun: event_body_ref_into_core(sun, &format!("{path}/sun"))?,
        },
        EventConditionDto::InOrbitalFrame { condition, frame } => {
            event_condition_into_core(*condition, &format!("{path}/condition"))?
                .in_orbital_frame(orbital_event_frame_into_core(
                    frame,
                    &format!("{path}/frame"),
                )?)
                .map_err(|error| CliError::from(error).at(path))?
        }
    })
}

fn burn_trigger_into_core(dto: BurnTriggerDto, path: &str) -> Result<BurnTrigger, CliError> {
    Ok(match dto {
        BurnTriggerDto::Epoch { epoch_s } => BurnTrigger::Epoch(epoch_s),
        BurnTriggerDto::Event {
            condition,
            occurrence,
            window_s,
            offset_s,
        } => BurnTrigger::Event(EventTrigger {
            condition: event_condition_into_core(condition, &format!("{path}/condition"))?,
            occurrence,
            window: window_s,
            offset: offset_s,
        }),
    })
}

fn finite_duration_into_core(
    dto: FiniteBurnDurationDto,
    path: &str,
) -> Result<FiniteBurnDuration, CliError> {
    Ok(match dto {
        FiniteBurnDurationDto::FixedSeconds { seconds } => {
            FiniteBurnDuration::FixedSeconds(seconds)
        }
        FiniteBurnDurationDto::UntilEvent { condition } => FiniteBurnDuration::UntilEvent(
            event_condition_into_core(condition, &format!("{path}/condition"))?,
        ),
        FiniteBurnDurationDto::UntilDepletion => FiniteBurnDuration::UntilDepletion,
    })
}

fn finite_guidance_into_core(
    dto: FiniteBurnGuidanceDto,
    path: &str,
) -> Result<SharedGuidanceLaw, CliError> {
    match dto {
        FiniteBurnGuidanceDto::Fixed {
            direction,
            throttle,
        } => FixedGuidance::new(direction, throttle)
            .map(|guidance| Arc::new(guidance) as SharedGuidanceLaw)
            .map_err(|error| CliError::from(error).at(path)),
        FiniteBurnGuidanceDto::VelocityAligned { throttle } => {
            VelocityAlignedGuidance::new(throttle)
                .map(|guidance| Arc::new(guidance) as SharedGuidanceLaw)
                .map_err(|error| CliError::from(error).at(path))
        }
    }
}

fn impulsive_into_core(dto: ImpulsiveBurnDto, path: &str) -> Result<ManeuverCommand, CliError> {
    Ok(ManeuverCommand::Impulsive(ImpulsiveBurnSpec {
        trigger: burn_trigger_into_core(dto.trigger, &format!("{path}/trigger"))?,
        delta_v: dto.delta_v_kms,
        frame: frame_reference_into_core(dto.frame, &format!("{path}/frame"))?,
    }))
}

fn finite_into_core(dto: FiniteBurnDto, path: &str) -> Result<ManeuverCommand, CliError> {
    let thruster_throttles = dto
        .thruster_throttles
        .into_iter()
        .map(|selection| (selection.name, selection.throttle))
        .collect();
    Ok(ManeuverCommand::Finite(FiniteBurnSpec {
        thruster_throttles,
        trigger: burn_trigger_into_core(dto.trigger, &format!("{path}/trigger"))?,
        duration: finite_duration_into_core(dto.duration, &format!("{path}/duration"))?,
        frame: frame_reference_into_core(dto.frame, &format!("{path}/frame"))?,
        guidance: finite_guidance_into_core(dto.guidance, &format!("{path}/guidance"))?,
    }))
}

/// Lower a [`ManeuverPlanDto`] into a validated [`ManeuverPlan`], returning the
/// inner plain `ManeuverPlan` ready for a lane-dynamics specification.
pub fn maneuver_plan_into_core(dto: ManeuverPlanDto, path: &str) -> Result<ManeuverPlan, CliError> {
    ManeuverPlanWorkBudget
        .validate_command_count(dto.commands.len())
        .map_err(|error| CliError::from(error).at(path))?;
    let mut commands = Vec::with_capacity(dto.commands.len());
    for (i, cmd) in dto.commands.into_iter().enumerate() {
        let cmd_path = format!("{path}/commands/{i}");
        let command = match cmd {
            ManeuverCommandDto::Impulsive(burn) => impulsive_into_core(burn, &cmd_path)?,
            ManeuverCommandDto::Finite(burn) => finite_into_core(burn, &cmd_path)?,
        };
        commands.push(command);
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
    let (options, _) = dto.into_parts();
    options_into_core(options, path)
}

fn simulation_budget_into_core(
    dto: SimulationBudgetDto,
    path: &str,
) -> Result<SimulationBudget, CliError> {
    SimulationBudget::new(
        dto.max_aggregate_work,
        dto.max_retained_output_bytes,
        dto.max_maneuver_work,
    )
    .map_err(|error| CliError::from(error).at(path))
}

fn simulated_spacecraft_into_core(
    dto: SimulatedSpacecraftDto,
    path: &str,
    clock_span_s: (f64, f64),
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
            clock_span_s,
        )?);
    }
    validate_component_parent_spacecraft(&spacecraft, &components, &format!("{path}/spacecraft"))?;

    let dynamics_path = format!("{path}/dynamics");
    let dynamics = lane_dynamics_into_core(dto.dynamics, &dynamics_path)?;
    SimulatedSpacecraft::new(id, spacecraft, initial_state, components, dynamics)
        .map_err(|e| CliError::from(e).at(path))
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
    clock_span_s: (f64, f64),
) -> Result<SpacecraftComponentSpec, CliError> {
    match dto {
        SimulationComponentDto::Adcs { id, spec } => {
            let control_dt_s = spec.fsw.control_dt_s;
            let tick_count = spec.run.tick_count;
            let component_path = format!("{path}/spec");
            let config = adcs_component_config_from_dto(spec)
                .map_err(|e| rebase_component_error(e, component_path.as_str()))?;
            let component =
                SpacecraftComponentSpec::adcs(id.unwrap_or_else(|| "adcs".to_string()), config)
                    .map_err(|e| CliError::from(e).at(path))?;
            validate_component_clock_inputs(
                clock_span_s,
                control_dt_s,
                tick_count,
                &component_path,
            )?;
            Ok(component)
        }
        SimulationComponentDto::Rpo { id, spec } => {
            let control_dt_s = spec.chaser.fsw.control_dt_s;
            let tick_count = spec.run.tick_count;
            let component_path = format!("{path}/spec");
            let config = rpo_component_config_from_dto(spec)
                .map_err(|e| rebase_component_error(e, component_path.as_str()))?;
            let component =
                SpacecraftComponentSpec::rpo(id.unwrap_or_else(|| "rpo".to_string()), config)
                    .map_err(|e| CliError::from(e).at(path))?;
            validate_component_clock_inputs(
                clock_span_s,
                control_dt_s,
                tick_count,
                &component_path,
            )?;
            Ok(component)
        }
    }
}

fn validate_component_clock_inputs(
    (t_start_s, t_end_s): (f64, f64),
    control_dt_s: f64,
    tick_count: usize,
    component_path: &str,
) -> Result<(), CliError> {
    ComponentClockRequirement::resolve_for_span(t_start_s, t_end_s, control_dt_s, tick_count)
        .map(drop)
        .map_err(|error| CliError::from(error).at(&format!("{component_path}/run/tick_count")))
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
    let budget = simulation_budget_into_core(dto.options.budget, "/spec/options/budget")?;
    preflight_simulation_work(&dto, budget)?;
    let scenario = scenario_into_core(dto.scenario, "/spec/scenario")?;
    let options = simulation_options_into_core(dto.options, "/spec/options")?;
    let clock_span_s = (options.t_eval[0], options.t_eval[options.t_eval.len() - 1]);

    let mut spacecraft = Vec::with_capacity(dto.spacecraft.len());
    for (i, object) in dto.spacecraft.into_iter().enumerate() {
        spacecraft.push(simulated_spacecraft_into_core(
            object,
            &format!("/spec/spacecraft/{i}"),
            clock_span_s,
        )?);
    }

    SimulationSpec::new_with_budget(scenario, spacecraft, options, budget)
        .map_err(|e| CliError::from(e).at("/spec"))
}

fn preflight_simulation_work(
    dto: &SimulationDto,
    budget: SimulationBudget,
) -> Result<(), CliError> {
    let lane_count = dto.spacecraft.len();
    let component_count = dto
        .spacecraft
        .iter()
        .try_fold(lane_count, |count, object| {
            count.checked_add(object.components.len()).ok_or_else(|| {
                CliError::validation("simulation component-count arithmetic overflow").at("/spec")
            })
        })?;
    let state_scalars_per_sample = dto.spacecraft.iter().try_fold(0usize, |count, object| {
        count
            .checked_add(state_layout_dto_dimension(&object.initial_state.layout))
            .ok_or_else(|| {
                CliError::validation("simulation state-scalar-count arithmetic overflow")
                    .at("/spec")
            })
    })?;
    let requested_output_sample_count = match &dto.options.t_eval_s {
        TEvalDto::Explicit(samples) => samples.len(),
        TEvalDto::Linspace { num, .. } => *num,
    };
    let component_tick_count = dto
        .spacecraft
        .iter()
        .flat_map(|object| object.components.iter())
        .map(|component| match component {
            SimulationComponentDto::Adcs { spec, .. } => spec.run.tick_count,
            SimulationComponentDto::Rpo { spec, .. } => spec.run.tick_count,
        })
        .max();
    let execution_tick_count =
        component_tick_count.unwrap_or_else(|| requested_output_sample_count.saturating_sub(1));
    let output_sample_count = requested_output_sample_count;

    SimulationWorkBudget
        .validate_with_budget(
            budget,
            lane_count,
            component_count,
            execution_tick_count,
            output_sample_count,
            state_scalars_per_sample,
            0,
            0,
        )
        .map_err(|error| CliError::from(error).at("/spec"))?;

    let scenario_acceleration_terms = scenario_dto_force_term_count(&dto.scenario)?;
    let integrator =
        integrator_into_core(dto.options.integrator.clone(), "/spec/options/integrator")?;
    let diagnostics = dto.options.diagnostics.as_ref();
    let diagnostics_max_points = diagnostics
        .and_then(|options| options.max_points)
        .unwrap_or(native_core::dynamics::propagation::DEFAULT_ACCEL_DIAGNOSTIC_POINTS);
    let maneuver_estimates = dto
        .spacecraft
        .iter()
        .enumerate()
        .map(|(index, object)| {
            let path = format!("/spec/spacecraft/{index}/dynamics/maneuvers");
            let plan = match object.dynamics.maneuvers.as_ref() {
                Some(plan) => maneuver_plan_into_core(plan.clone(), &path)?,
                None => ManeuverPlan::default(),
            };
            let estimate = ManeuverPlanWorkBudget
                .estimate_execution(plan.commands(), execution_tick_count)
                .map_err(|error| CliError::from(error).at(&path))?;
            Ok(estimate)
        })
        .collect::<Result<Vec<_>, CliError>>()?;
    let armed_safety_split_segment_counts = dto
        .spacecraft
        .iter()
        .enumerate()
        .map(|(index, object)| {
            dto_armed_safety_split_segment_count(
                &object.components,
                &format!("/spec/spacecraft/{index}/components"),
            )
        })
        .collect::<Result<Vec<_>, CliError>>()?;
    let stages_per_step = integrator
        .method
        .stages_per_step(integrator.order)
        .map_err(|error| CliError::from(error).at("/spec/options/integrator"))?;
    let force_stage_items = dto
        .spacecraft
        .iter()
        .enumerate()
        .map(|(index, object)| {
            let acceleration_term_count = match &object.dynamics.model {
                LaneDynamicsModelDto::Scenario {} => scenario_acceleration_terms,
                LaneDynamicsModelDto::TwoBody { .. } => 1,
                LaneDynamicsModelDto::ReferenceOrbit { .. } => 0,
            };
            let force_term_count = acceleration_term_count
                .checked_add(object.dynamics.torques.len())
                .ok_or_else(|| {
                    CliError::validation(
                        "simulation lane aggregate force-term count arithmetic overflow",
                    )
                    .at(&format!("/spec/spacecraft/{index}/dynamics"))
                })?;
            ScenarioWorkBudget
                .validate_declaration(
                    dto.scenario.body_ids.len(),
                    dto.scenario.perturbations.len(),
                    force_term_count,
                )
                .map_err(|error| {
                    CliError::from(error).at(&format!("/spec/spacecraft/{index}/dynamics"))
                })?;
            let maximum_steps = integration_step_work(
                maneuver_estimates[index],
                integrator,
                armed_safety_split_segment_counts[index],
            )
            .map_err(|error| {
                CliError::from(error).at(&format!("/spec/spacecraft/{index}/dynamics"))
            })?;
            Ok((force_term_count, maximum_steps, stages_per_step, 1))
        })
        .collect::<Result<Vec<_>, CliError>>()?;
    ScenarioWorkBudget
        .validate_force_stage_work(force_stage_items)
        .map_err(|error| CliError::from(error).at("/spec"))?;
    let maneuver_execution_work = maneuver_estimates.iter().enumerate().try_fold(
        0usize,
        |aggregate, (index, estimate)| {
            let integration_work =
                integration_step_work(*estimate, integrator, 0).map_err(|error| {
                    CliError::from(error)
                        .at(&format!("/spec/spacecraft/{index}/dynamics/maneuvers"))
                })?;
            let work = ManeuverPlanWorkBudget
                .validate_execution_with_limit(
                    *estimate,
                    integration_work,
                    budget.max_maneuver_work(),
                )
                .map_err(|error| {
                    CliError::from(error)
                        .at(&format!("/spec/spacecraft/{index}/dynamics/maneuvers"))
                })?;
            aggregate.checked_add(work).ok_or_else(|| {
                CliError::validation("simulation maneuver execution-work arithmetic overflow")
                    .at("/spec")
            })
        },
    )?;
    budget
        .validate_maneuver_work(maneuver_execution_work)
        .map_err(|error| CliError::from(error).at("/spec"))?;
    let lane_outputs = dto
        .spacecraft
        .iter()
        .enumerate()
        .map(|(index, object)| {
            let path = format!("/spec/spacecraft/{index}");
            let attitude = object.spacecraft.attitude.as_ref();
            let wheel_count = attitude.map_or(0, |hardware| hardware.reaction_wheels.len());
            let attitude_actuator_count = match attitude {
                None => 0,
                Some(hardware) => hardware
                    .reaction_wheels
                    .len()
                    .checked_add(hardware.magnetorquers.len())
                    .and_then(|value| value.checked_add(hardware.cmgs.len()))
                    .ok_or_else(|| {
                        CliError::validation(
                            "simulation attitude actuator-count arithmetic overflow",
                        )
                        .at(&path)
                    })?,
            };
            let propulsion_thrusters = if let Some(propulsion) = &object.spacecraft.propulsion {
                propulsion.thrusters.len()
            } else {
                attitude
                    .and_then(|hardware| hardware.rcs.as_ref())
                    .map_or(0, |propulsion| propulsion.thrusters.len())
            };
            let actuator_scalar_count = attitude_actuator_count
                .checked_add(propulsion_thrusters)
                .ok_or_else(|| {
                CliError::validation("simulation actuator-count arithmetic overflow").at(&path)
            })?;
            let gyro_count = attitude.map_or(0, |hardware| hardware.gyros.len());
            let sensor_count = match attitude {
                None => 0,
                Some(hardware) => hardware
                    .gyros
                    .len()
                    .checked_add(hardware.star_trackers.len())
                    .and_then(|value| value.checked_add(hardware.magnetometers.len()))
                    .and_then(|value| value.checked_add(hardware.sun_sensors.len()))
                    .and_then(|value| {
                        value.checked_add(usize::from(hardware.orbit_knowledge.is_some()))
                    })
                    .ok_or_else(|| {
                        CliError::validation("simulation sensor-count arithmetic overflow")
                            .at(&path)
                    })?,
            };

            let component_work = object
                .components
                .iter()
                .map(|component| match component {
                    SimulationComponentDto::Adcs { id, spec } => {
                        let multiplicity = dto_gyro_multiplicity(attitude, spec.fsw.control_dt_s);
                        SimulationComponentOutputWork::adcs(AdcsOutputResources {
                            component: SimulationComponentOutputResources {
                                tick_count: spec.run.tick_count,
                                component_id_bytes: id.as_deref().unwrap_or("adcs").len(),
                                sensor_count,
                                gyro_count,
                                gyro_interior_multiplicity: multiplicity,
                            },
                            guidance_entry_count: spec.fsw.guidance.len(),
                            guidance_profile_point_count: spec
                                .fsw
                                .guidance
                                .iter()
                                .map(|entry| dto_guidance_profile_point_count(&entry.mode))
                                .sum(),
                        })
                    }
                    SimulationComponentDto::Rpo { id, spec } => {
                        let multiplicity =
                            dto_gyro_multiplicity(attitude, spec.chaser.fsw.control_dt_s);
                        let safety = spec.safety.as_ref();
                        SimulationComponentOutputWork::rpo(RpoOutputResources {
                            component: SimulationComponentOutputResources {
                                tick_count: spec.run.tick_count,
                                component_id_bytes: id.as_deref().unwrap_or("rpo").len(),
                                sensor_count,
                                gyro_count,
                                gyro_interior_multiplicity: multiplicity,
                            },
                            phase_count: spec.phases.len(),
                            exit_rule_count: spec.phases.iter().map(|phase| phase.exit.len()).sum(),
                            profile_point_count: spec
                                .phases
                                .iter()
                                .map(|phase| {
                                    dto_guidance_profile_point_count(&phase.attitude)
                                        + dto_translational_profile_point_count(
                                            &phase.translational,
                                        )
                                })
                                .sum::<usize>()
                                + safety.map_or(0, |config| {
                                    config
                                        .conditions
                                        .iter()
                                        .map(dto_safety_profile_point_count)
                                        .sum()
                                }),
                            safety_condition_count: safety
                                .map_or(0, |config| config.conditions.len()),
                            docking: spec.docking.is_some(),
                            passive_abort: safety
                                .and_then(|config| config.passive_abort.as_ref())
                                .is_some(),
                        })
                    }
                })
                .collect::<Vec<_>>();
            let acceleration_term_count = match &object.dynamics.model {
                LaneDynamicsModelDto::Scenario {} => scenario_acceleration_terms,
                LaneDynamicsModelDto::TwoBody { .. } => 1,
                LaneDynamicsModelDto::ReferenceOrbit { .. } => 0,
            };
            let maneuver = maneuver_estimates[index];
            SimulationLaneOutputWork::from_resources(SimulationLaneOutputResources {
                prepared_state_dimension: budgeted_state_layout_dto_dimension(
                    &object.initial_state.layout,
                ),
                execution_tick_count,
                output_sample_count,
                wheel_count,
                actuator_scalar_count,
                object_id_bytes: object.id.len(),
                event_enabled: dto.options.event.is_some(),
                maneuver,
                diagnostics: SimulationDiagnosticsOutputWork::new(
                    diagnostics.is_some_and(|options| options.return_accel_diagnostics),
                    diagnostics.is_some_and(|options| options.return_torque_diagnostics),
                    diagnostics_max_points,
                    acceleration_term_count,
                    object.dynamics.torques.len(),
                ),
                components: component_work,
            })
            .map_err(|error| CliError::from(error).at(&path))
        })
        .collect::<Result<Vec<_>, CliError>>()?;

    SimulationWorkBudget
        .validate_lane_outputs_with_budget(
            budget,
            lane_count,
            component_count,
            execution_tick_count,
            lane_outputs.into_iter().map(Ok),
            0,
            maneuver_execution_work,
        )
        .map_err(|error| CliError::from(error).at("/spec"))
}

fn scenario_dto_force_term_count(dto: &ScenarioSpecDto) -> Result<usize, CliError> {
    let base = match &dto.dynamics {
        DynamicsSpecDto::TwoBody => 1,
        DynamicsSpecDto::Cr3bp { .. } => 4,
        DynamicsSpecDto::NBody => dto.body_ids.len(),
        DynamicsSpecDto::Hamiltonian { .. } => 1,
    };
    base.checked_add(dto.perturbations.len()).ok_or_else(|| {
        CliError::validation("simulation scenario force-term count arithmetic overflow")
            .at("/spec/scenario")
    })
}

fn dto_gyro_multiplicity(attitude: Option<&AttitudeSubsystemDto>, control_dt_s: f64) -> usize {
    attitude
        .and_then(|hardware| {
            hardware
                .gyros
                .iter()
                .map(|gyro| gyro.sample_rate_hz)
                .max_by(f64::total_cmp)
        })
        .map_or(1, |sample_rate_hz| {
            if control_dt_s.is_finite() && control_dt_s > 0.0 {
                (sample_rate_hz * control_dt_s).round().max(1.0) as usize
            } else {
                100
            }
        })
}

fn dto_guidance_profile_point_count(mode: &GuidanceModeDto) -> usize {
    match mode {
        GuidanceModeDto::QuaternionProfile { times_s, .. } => times_s.len(),
        _ => 0,
    }
}

fn dto_translational_profile_point_count(mode: &TranslationalGuidanceDto) -> usize {
    match mode {
        TranslationalGuidanceDto::ProfiledApproach { knots, .. } => knots.len(),
        _ => 0,
    }
}

fn dto_safety_profile_point_count(condition: &SafetyConditionDto) -> usize {
    match condition {
        SafetyConditionDto::ClosingRateEnvelope { knots, .. } => knots.len(),
        _ => 0,
    }
}

fn dto_safety_condition_is_armable(condition: &SafetyConditionDto) -> bool {
    let policy = match condition {
        SafetyConditionDto::KeepOutZone { policy, .. }
        | SafetyConditionDto::ApproachCorridor { policy, .. }
        | SafetyConditionDto::ClosingRateEnvelope { policy, .. }
        | SafetyConditionDto::RangeCrossing { policy, .. } => policy,
    };
    matches!(
        policy,
        ViolationPolicyDto::Abort | ViolationPolicyDto::Terminate
    )
}

fn dto_armed_safety_split_segment_count(
    components: &[SimulationComponentDto],
    path: &str,
) -> Result<usize, CliError> {
    components.iter().try_fold(0usize, |total, component| {
        let SimulationComponentDto::Rpo { spec, .. } = component else {
            return Ok(total);
        };
        let armable_count = spec.safety.as_ref().map_or(0, |safety| {
            safety
                .conditions
                .iter()
                .filter(|condition| dto_safety_condition_is_armable(condition))
                .count()
        });
        // Runtime latches every Abort condition after its first located hit;
        // a Terminate hit ends the lane. Each armable condition can therefore
        // add at most one split dispatch over the complete run.
        total.checked_add(armable_count).ok_or_else(|| {
            CliError::validation("simulation armed safety split-segment count arithmetic overflow")
                .at(path)
        })
    })
}

fn budgeted_state_layout_dto_dimension(layout: &StateLayoutDto) -> usize {
    let dimension = state_layout_dto_dimension(layout);
    if matches!(layout, StateLayoutDto::Translational { .. }) {
        dimension.max(7)
    } else {
        dimension
    }
}

fn state_layout_dto_dimension(layout: &StateLayoutDto) -> usize {
    match layout {
        StateLayoutDto::Translational { .. } | StateLayoutDto::Hamiltonian { .. } => 6,
        StateLayoutDto::TranslationalMass { .. } => 7,
        StateLayoutDto::RigidBody {
            coupled,
            has_mass,
            wheel_count,
            gimbal_count,
            ..
        } => {
            usize::from(*coupled) * 6
                + usize::from(*has_mass)
                + 7
                + usize::from(*wheel_count)
                + usize::from(*gimbal_count)
        }
        StateLayoutDto::StateVector { state_vector, .. } => state_vector.len(),
    }
}

// ── External analysis simulation block ─────────────────────────────────────

/// Stable object id used when an external analysis payload becomes a
/// one-object [`SimulationSpec`].
pub const ANALYSIS_SPACECRAFT_ID: &str = "analysis-spacecraft";

/// Canonical lowering result for an external analysis truth request.
pub struct LoweredAnalysisSimulation {
    spec: Validated<SimulationSpec>,
    scenario: Arc<Validated<ScenarioSpec>>,
    object_id: SimulatedObjectId,
}

impl LoweredAnalysisSimulation {
    /// Borrow the exact validated scenario retained by this lowered request.
    /// Structural orchestrators can compare scenario invariants without
    /// executing or dismantling the simulation request.
    pub fn scenario(&self) -> &Validated<ScenarioSpec> {
        self.scenario.as_ref()
    }

    /// Split the lowering into the executable spec, retained scenario, and
    /// canonical object id used to resolve the resulting run trajectory.
    pub fn into_parts(
        self,
    ) -> (
        Validated<SimulationSpec>,
        Arc<Validated<ScenarioSpec>>,
        SimulatedObjectId,
    ) {
        (self.spec, self.scenario, self.object_id)
    }
}

/// Lower an [`AnalysisPropagationDto`] into a one-object validated
/// [`SimulationSpec`] together with the exact scenario handle it was built
/// from.
///
/// Access, coverage, ground-track, and comms all enter truth execution through
/// this function. The scenario is shared with the simulation spec so analysis
/// request construction after the run does not deep-copy Hamiltonian tables.
pub fn analysis_simulation_into_core(
    dto: AnalysisPropagationDto,
    base_path: &str,
) -> Result<LoweredAnalysisSimulation, CliError> {
    let spacecraft = spacecraft_into_core(dto.spacecraft, &format!("{base_path}/spacecraft"))?;
    let initial_state = state_into_core(dto.initial_state, &format!("{base_path}/initial_state"))?;
    let scenario = Arc::new(scenario_into_core(
        dto.scenario,
        &format!("{base_path}/scenario"),
    )?);
    let options = options_into_core(dto.options, &format!("{base_path}/options"))?;
    let object_id = SimulatedObjectId::new(ANALYSIS_SPACECRAFT_ID)
        .map_err(|error| CliError::from(error).at(base_path))?;
    let object = SimulatedSpacecraft::from_dynamics(
        object_id.clone(),
        spacecraft,
        initial_state,
        LaneDynamicsSpec::scenario(),
    )
    .map_err(|error| CliError::from(error).at(base_path))?;
    let spec = SimulationSpec::new_shared(Arc::clone(&scenario), vec![object], options)
        .map_err(|error| CliError::from(error).at(base_path))?;

    Ok(LoweredAnalysisSimulation {
        spec,
        scenario,
        object_id,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dto::{
        rpo::KozShapeDto,
        scenario::PerturbationSpecDto,
        state::{FrameSpecDto, RigidBodyTranslationalDto},
    };

    fn dto_koz_condition(policy: ViolationPolicyDto) -> SafetyConditionDto {
        SafetyConditionDto::KeepOutZone {
            shape: KozShapeDto::Sphere { radius_km: 1.0 },
            policy,
        }
    }

    #[test]
    fn config_armable_safety_count_excludes_log_policy() {
        let conditions = [
            dto_koz_condition(ViolationPolicyDto::Log),
            dto_koz_condition(ViolationPolicyDto::Abort),
            dto_koz_condition(ViolationPolicyDto::Terminate),
        ];

        assert_eq!(
            conditions
                .iter()
                .filter(|condition| dto_safety_condition_is_armable(condition))
                .count(),
            2
        );
    }

    fn lower_maneuver_plan(value: serde_json::Value) -> Result<ManeuverPlan, CliError> {
        let dto = serde_json::from_value(value).expect("maneuver fixture should deserialize");
        maneuver_plan_into_core(dto, "/plan")
    }

    #[test]
    fn event_impulse_lowering_normalizes_every_named_body_reference() {
        let plan = lower_maneuver_plan(serde_json::json!({
            "commands": [{
                "type": "impulsive",
                "trigger": {
                    "type": "event",
                    "condition": {
                        "type": "soi_entry",
                        "body": { "type": "name", "name": "  Mars   Barycenter " }
                    },
                    "occurrence": 2,
                    "window_s": [10.0, 20.0],
                    "offset_s": 3.0
                },
                "delta_v_kms": [0.0, 0.01, 0.0],
                "frame": {
                    "basis": "vnb",
                    "origin": { "type": "body", "body": " Earth   Moon " }
                }
            }]
        }))
        .expect("event-triggered impulse should lower");

        let ManeuverCommand::Impulsive(burn) = &plan.commands()[0] else {
            panic!("expected impulsive command");
        };
        let BurnTrigger::Event(trigger) = &burn.trigger else {
            panic!("expected event trigger");
        };
        let EventCondition::SoiEntry {
            body: EventBodyRef::Name(event_body),
        } = &trigger.condition
        else {
            panic!("expected named SOI-entry event");
        };
        let FrameOriginRef::Body(frame_body) = &burn.frame.origin else {
            panic!("expected named frame origin");
        };

        assert_eq!(event_body.as_str(), "mars_barycenter");
        assert_eq!(frame_body.as_str(), "earth_moon");
        assert_eq!(trigger.occurrence, 2);
        assert_eq!(trigger.window, Some([10.0, 20.0]));
        assert_eq!(trigger.offset, 3.0);
        assert_eq!(burn.frame.basis, BurnFrame::Vnb);
    }

    #[test]
    fn orbital_event_lowering_preserves_explicit_noncentral_body_frame() {
        let plan = lower_maneuver_plan(serde_json::json!({
            "commands": [{
                "type": "impulsive",
                "trigger": {
                    "type": "event",
                    "condition": {
                        "type": "in_orbital_frame",
                        "condition": { "type": "periapsis" },
                        "frame": {
                            "type": "body",
                            "body": { "type": "name", "name": " Moon " }
                        }
                    },
                    "occurrence": 1
                },
                "delta_v_kms": [0.0, 0.01, 0.0],
                "frame": {
                    "basis": "inertial",
                    "origin": { "type": "integration_origin" }
                }
            }]
        }))
        .expect("explicit lunar periapsis should lower");

        let ManeuverCommand::Impulsive(burn) = &plan.commands()[0] else {
            panic!("expected impulsive command");
        };
        let BurnTrigger::Event(trigger) = &burn.trigger else {
            panic!("expected event trigger");
        };
        let EventCondition::InOrbitalFrame { condition, frame } = &trigger.condition else {
            panic!("expected explicit orbital event frame");
        };
        assert_eq!(condition.as_ref(), &EventCondition::Periapsis);
        assert_eq!(
            frame,
            &OrbitalEventFrameRef::Body(EventBodyRef::Name("moon".into()))
        );
    }

    #[test]
    fn finite_lowering_covers_all_durations_and_builtin_guidance() {
        let plan = lower_maneuver_plan(serde_json::json!({
            "commands": [
                {
                    "type": "finite",
                    "thruster_throttles": [{ "name": "main", "throttle": 0.75 }],
                    "trigger": { "type": "epoch", "epoch_s": 10.0 },
                    "duration": { "type": "fixed_seconds", "seconds": 5.0 },
                    "frame": {
                        "basis": "inertial",
                        "origin": { "type": "integration_origin" }
                    },
                    "guidance": {
                        "type": "fixed",
                        "direction": [0.0, 2.0, 0.0],
                        "throttle": 0.5
                    }
                },
                {
                    "type": "finite",
                    "thruster_throttles": [{ "name": "main", "throttle": 1.0 }],
                    "trigger": {
                        "type": "event",
                        "condition": { "type": "periapsis" },
                        "occurrence": 1
                    },
                    "duration": {
                        "type": "until_event",
                        "condition": {
                            "type": "radius",
                            "radius_km": 7000.0,
                            "direction": "ascending"
                        }
                    },
                    "frame": {
                        "basis": "lvlh",
                        "origin": { "type": "central_body" }
                    },
                    "guidance": { "type": "velocity_aligned", "throttle": 0.25 }
                },
                {
                    "type": "finite",
                    "thruster_throttles": [{ "name": "main", "throttle": 1.0 }],
                    "trigger": { "type": "epoch", "epoch_s": 20.0 },
                    "duration": { "type": "until_depletion" },
                    "frame": {
                        "basis": "vnb",
                        "origin": { "type": "integration_origin" }
                    },
                    "guidance": { "type": "velocity_aligned", "throttle": 0.75 }
                }
            ]
        }))
        .expect("all finite-burn variants should lower");

        let ManeuverCommand::Finite(fixed) = &plan.commands()[0] else {
            panic!("expected fixed-duration finite burn");
        };
        assert_eq!(fixed.duration, FiniteBurnDuration::FixedSeconds(5.0));
        assert_eq!(
            fixed
                .guidance
                .evaluate(0.0, &[])
                .expect("fixed guidance should evaluate")
                .direction(),
            [0.0, 1.0, 0.0]
        );

        let ManeuverCommand::Finite(event) = &plan.commands()[1] else {
            panic!("expected until-event finite burn");
        };
        assert!(matches!(
            &event.duration,
            FiniteBurnDuration::UntilEvent(EventCondition::Radius {
                direction: CrossingDirection::Ascending,
                ..
            })
        ));

        let ManeuverCommand::Finite(depletion) = &plan.commands()[2] else {
            panic!("expected until-depletion finite burn");
        };
        assert_eq!(depletion.duration, FiniteBurnDuration::UntilDepletion);
        assert_eq!(
            depletion
                .guidance
                .evaluate(0.0, &[7000.0, 0.0, 0.0, 0.0, 7.5, 0.0])
                .expect("velocity guidance should evaluate")
                .throttle(),
            0.75
        );
    }

    #[test]
    fn negative_event_offset_is_rejected_by_core_plan_validation() {
        let error = lower_maneuver_plan(serde_json::json!({
            "commands": [{
                "type": "impulsive",
                "trigger": {
                    "type": "event",
                    "condition": { "type": "periapsis" },
                    "occurrence": 1,
                    "offset_s": -1.0
                },
                "delta_v_kms": [0.0, 0.01, 0.0],
                "frame": {
                    "basis": "inertial",
                    "origin": { "type": "integration_origin" }
                }
            }]
        }))
        .expect_err("negative event offset must fail core plan validation");

        assert_eq!(error.path.as_deref(), Some("/plan"));
        assert!(error.message.contains("offset"), "{error}");
    }

    #[test]
    fn zero_event_occurrence_is_rejected_by_core_plan_validation() {
        let error = lower_maneuver_plan(serde_json::json!({
            "commands": [{
                "type": "impulsive",
                "trigger": {
                    "type": "event",
                    "condition": { "type": "apoapsis" },
                    "occurrence": 0
                },
                "delta_v_kms": [0.0, 0.01, 0.0],
                "frame": {
                    "basis": "inertial",
                    "origin": { "type": "integration_origin" }
                }
            }]
        }))
        .expect_err("zero occurrence must fail core plan validation");

        assert_eq!(error.path.as_deref(), Some("/plan"));
        assert!(error.message.contains("occurrence"), "{error}");
    }

    #[test]
    fn reversed_event_window_is_rejected_by_core_plan_validation() {
        let error = lower_maneuver_plan(serde_json::json!({
            "commands": [{
                "type": "impulsive",
                "trigger": {
                    "type": "event",
                    "condition": { "type": "periapsis" },
                    "occurrence": 1,
                    "window_s": [20.0, 10.0]
                },
                "delta_v_kms": [0.0, 0.01, 0.0],
                "frame": {
                    "basis": "inertial",
                    "origin": { "type": "integration_origin" }
                }
            }]
        }))
        .expect_err("reversed event window must fail core plan validation");

        assert_eq!(error.path.as_deref(), Some("/plan"));
        assert!(error.message.contains("window"), "{error}");
    }

    #[test]
    fn invalid_fixed_guidance_is_rejected_at_guidance_path() {
        let error = lower_maneuver_plan(serde_json::json!({
            "commands": [{
                "type": "finite",
                "thruster_throttles": [{ "name": "main", "throttle": 1.0 }],
                "trigger": { "type": "epoch", "epoch_s": 10.0 },
                "duration": { "type": "fixed_seconds", "seconds": 5.0 },
                "frame": {
                    "basis": "inertial",
                    "origin": { "type": "integration_origin" }
                },
                "guidance": {
                    "type": "fixed",
                    "direction": [0.0, 0.0, 0.0],
                    "throttle": 0.5
                }
            }]
        }))
        .expect_err("zero fixed-guidance direction must fail at lowering");

        assert_eq!(error.path.as_deref(), Some("/plan/commands/0/guidance"));
        assert!(error.message.contains("direction"), "{error}");
    }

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

    #[test]
    fn config_spherical_harmonics_delegates_to_native_truncation_limits() {
        let error = perturbation_into_core(
            PerturbationSpecDto::SphericalHarmonics {
                body: "earth".to_string(),
                degree: 361,
                order: Some(8),
            },
            "/spec/scenario/perturbations/0",
        )
        .expect_err("config degree above the native ceiling must fail");

        assert!(
            error.to_string().contains("execution ceiling of 360")
                && error.to_string().contains("/spec/scenario/perturbations/0"),
            "unexpected error: {error}",
        );
    }

    #[test]
    fn config_spherical_harmonics_rejects_order_above_degree_without_clamping() {
        let error = perturbation_into_core(
            PerturbationSpecDto::SphericalHarmonics {
                body: "earth".to_string(),
                degree: 8,
                order: Some(9),
            },
            "/spec/scenario/perturbations/0",
        )
        .expect_err("config order above degree must fail");

        assert!(error.to_string().contains("order 9") && error.to_string().contains("degree 8"));
    }

    #[test]
    fn hamiltonian_config_rejects_malformed_polynomial_layout_during_lowering() {
        let error = dynamics_into_core(
            DynamicsSpecDto::Hamiltonian {
                jac_h: vec![vec![vec![0.0]]; 5],
                clmo: vec![vec![0]],
            },
            "/spec/scenario/dynamics",
        )
        .expect_err("config lowering must reject malformed polynomial runtime data");

        assert_eq!(error.path.as_deref(), Some("/spec/scenario/dynamics"));
        assert!(error.to_string().contains("must contain 6 variables"));
    }

    /// Trajectory truth is not part of the component DTO vocabulary; it is
    /// authored only through the required lane dynamics block.
    #[test]
    fn explicit_trajectory_component_dto_is_rejected() {
        let mut spec = crate::operations::simulate::example()["spec"].clone();
        spec["spacecraft"][0]["components"] = serde_json::json!([{ "type": "trajectory" }]);

        let err = serde_json::from_value::<SimulationDto>(spec)
            .expect_err("trajectory must not deserialize as a component");
        assert!(
            err.to_string().contains("trajectory"),
            "the closed component vocabulary rejection must name trajectory: {err}"
        );
    }

    /// A component-free lane with the required dynamics block is a valid
    /// dynamics-only lane.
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
        assert!(matches!(
            object.dynamics().model,
            native_core::simulation::LaneDynamicsModel::TwoBody { .. }
        ));
    }
}
