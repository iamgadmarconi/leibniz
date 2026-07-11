//! The planning operations: `plan` and `list-recipes`.
//!
//! Recipe (mirrors `propagate` / analysis): deserialize the envelope spec into
//! a [`PlanningDto`], lower it into core types through the core's *validated*
//! constructors, build a [`PlanningRequest`] (which needs a runtime
//! [`Context`] to prepare its planning context), call the planning service,
//! then shape the result into an [`OperationOutput`] from the result type's
//! public getters/fields.
//!
//! `list-recipes` is the cheap smoke-test path: it prepares the same request
//! and enumerates the applicable recipes. `plan` runs the full objective
//! solver.
//!
//! The objective planner integrates the scenario dynamics to prepare its
//! context and to replay any prior plan, so a scenario that needs real
//! ephemerides (n-body, or ephemeris-backed perturbations) requires a full
//! SPICE backend; the analytic `NullSpice` backend is rejected up front with an
//! actionable message (the same guard `propagate` applies).

mod raw_preflight;

use native_core::{
    dynamics::maneuvers::types::{
        BurnFrame, BurnTrigger, FrameOriginRef, ImpulsiveBurnSpec, ManeuverCommand, ManeuverPlan,
    },
    environment::bodies::BodyRegistryKey,
    mission::{
        objectives::{
            AltitudeOrRadius, ArrivalType, BurnTimingHint, C3OrVinf, CircularizeLocation,
            DepartureDirection, ElementRepr, ElementTarget, EpochRef, ManeuverObjective,
            ObjectiveConstraints, ObjectiveTreeBudget, OrbitalElement, PlanningRequest,
            PlanningResult, SolverStrategy, TimeWindow, TourLeg, WaitCondition,
        },
        recipes::types::RecipeInfo,
        scenario::ScenarioSpec,
        spacecraft::{Spacecraft, SpacecraftState},
    },
    runtime::{context::Context, validation::Validated},
};
use raw_preflight::preflight_planning_spec;
use serde::Serialize;
use serde_json::{Value, json};

use crate::{
    dto::planning::{
        AltitudeOrRadiusDto, ArrivalTypeDto, BurnTimingHintDto, C3OrVinfDto,
        CircularizeLocationDto, DepartureDirectionDto, ElementReprDto, ElementTargetDto,
        EpochRefDto, ManeuverObjectiveDto, ObjectiveConstraintsDto, OrbitalElementDto, PlanningDto,
        SolverStrategyDto, TimeWindowDto, TourLegDto, WaitConditionDto,
    },
    error::{CliError, deserialize_spec},
    registry::{Backend, OperationOutput, OutputProjection},
    translate::{
        event_condition_into_core, maneuver_plan_into_core, scenario_analytic_backend_gap,
        scenario_into_core, spacecraft_into_core, state_into_core,
    },
};

// ── Enum / value lowering ─────────────────────────────────────────────────────

fn solver_into_core(dto: SolverStrategyDto) -> SolverStrategy {
    match dto {
        SolverStrategyDto::Auto => SolverStrategy::Auto,
        SolverStrategyDto::Analytical => SolverStrategy::Analytical,
        SolverStrategyDto::Optimize => SolverStrategy::Local,
        SolverStrategyDto::Sample => SolverStrategy::Global,
        SolverStrategyDto::Hybrid => SolverStrategy::Hybrid,
    }
}

fn time_window_into_core(dto: TimeWindowDto) -> TimeWindow {
    TimeWindow {
        earliest: dto.earliest_s,
        latest: dto.latest_s,
    }
}

fn altitude_or_radius_into_core(dto: AltitudeOrRadiusDto) -> AltitudeOrRadius {
    match dto {
        AltitudeOrRadiusDto::Altitude { km } => AltitudeOrRadius::Altitude(km),
        AltitudeOrRadiusDto::Radius { km } => AltitudeOrRadius::Radius(km),
    }
}

fn circularize_into_core(dto: CircularizeLocationDto) -> CircularizeLocation {
    match dto {
        CircularizeLocationDto::Apoapsis => CircularizeLocation::Apoapsis,
        CircularizeLocationDto::Periapsis => CircularizeLocation::Periapsis,
        CircularizeLocationDto::Optimal => CircularizeLocation::Optimal,
    }
}

fn epoch_ref_into_core(dto: EpochRefDto) -> EpochRef {
    match dto {
        EpochRefDto::Fixed { epoch_et_s } => EpochRef::Fixed(epoch_et_s),
        EpochRefDto::AtManeuver => EpochRef::AtManeuver,
    }
}

fn c3_or_vinf_into_core(dto: C3OrVinfDto) -> C3OrVinf {
    match dto {
        C3OrVinfDto::C3 { km2_s2 } => C3OrVinf::C3(km2_s2),
        C3OrVinfDto::VInfinity { kms } => C3OrVinf::VInfinity(kms),
    }
}

fn element_repr_into_core(dto: ElementReprDto) -> ElementRepr {
    match dto {
        ElementReprDto::Keplerian => ElementRepr::Keplerian,
        ElementReprDto::Equinoctial => ElementRepr::Equinoctial,
    }
}

fn orbital_element_into_core(dto: OrbitalElementDto) -> OrbitalElement {
    match dto {
        OrbitalElementDto::SemiMajorAxis => OrbitalElement::SemiMajorAxis,
        OrbitalElementDto::Eccentricity => OrbitalElement::Eccentricity,
        OrbitalElementDto::Inclination => OrbitalElement::Inclination,
        OrbitalElementDto::Raan => OrbitalElement::Raan,
        OrbitalElementDto::ArgPeriapsis => OrbitalElement::ArgPeriapsis,
        OrbitalElementDto::TrueAnomaly => OrbitalElement::TrueAnomaly,
        OrbitalElementDto::SemiLatusRectum => OrbitalElement::SemiLatusRectum,
        OrbitalElementDto::H => OrbitalElement::H,
        OrbitalElementDto::K => OrbitalElement::K,
        OrbitalElementDto::P => OrbitalElement::P,
        OrbitalElementDto::Q => OrbitalElement::Q,
    }
}

fn element_target_into_core(dto: ElementTargetDto) -> ElementTarget {
    ElementTarget {
        element: orbital_element_into_core(dto.element),
        value: dto.value,
    }
}

fn element_targets_into_core(dtos: Vec<ElementTargetDto>) -> Vec<ElementTarget> {
    dtos.into_iter().map(element_target_into_core).collect()
}

fn departure_direction_into_core(dto: DepartureDirectionDto) -> DepartureDirection {
    DepartureDirection {
        declination_deg: dto.declination_deg,
        raan_deg: dto.raan_deg,
    }
}

fn arrival_into_core(dto: ArrivalTypeDto) -> ArrivalType {
    match dto {
        ArrivalTypeDto::Flyby { periapsis_km } => ArrivalType::Flyby { periapsis_km },
        ArrivalTypeDto::Rendezvous => ArrivalType::Rendezvous,
        ArrivalTypeDto::OrbitInsertion { orbit } => ArrivalType::OrbitInsertion {
            orbit: element_targets_into_core(orbit),
        },
    }
}

fn body_key(name: String, path: &str) -> Result<BodyRegistryKey, CliError> {
    BodyRegistryKey::new(name).map_err(|error| CliError::from(error).at(path))
}

fn tour_leg_into_core(dto: TourLegDto) -> Result<TourLeg, CliError> {
    Ok(TourLeg {
        body: body_key(dto.body, "/spec/objective/legs/body")?,
        arrival: arrival_into_core(dto.arrival),
        window: time_window_into_core(dto.window),
    })
}

fn wait_condition_into_core(dto: WaitConditionDto) -> Result<WaitCondition, CliError> {
    Ok(match dto {
        WaitConditionDto::Event { event, occurrence } => WaitCondition::Event {
            event: event_condition_into_core(event, "/spec/objective/condition/event")?,
            occurrence,
        },
        WaitConditionDto::Duration { seconds } => WaitCondition::Duration(seconds),
        WaitConditionDto::Epoch { epoch_s } => WaitCondition::Epoch(epoch_s),
    })
}

// ── Objective ─────────────────────────────────────────────────────────────────

fn objective_into_core(dto: ManeuverObjectiveDto) -> Result<ManeuverObjective, CliError> {
    validate_objective_dto_tree(&dto)?;
    lower_objective_into_core(dto)?
        .validated()
        .map_err(|error| CliError::from(error).at("/spec/objective"))
}

fn charge_objective_dto_target_payload(
    element_target_count: &mut usize,
    payload_count: usize,
    node_count: usize,
    leaf_work_count: usize,
    max_depth: usize,
) -> Result<(), CliError> {
    let to_cli_error = |error| CliError::from(error).at("/spec/objective");
    ObjectiveTreeBudget::validate_element_target_count(payload_count).map_err(&to_cli_error)?;
    *element_target_count = (*element_target_count)
        .checked_add(payload_count)
        .ok_or_else(|| {
            to_cli_error(native_core::runtime::errors::LeibnizError::validation(
                "objective DTO tree element-target count overflowed usize",
            ))
        })?;
    ObjectiveTreeBudget::try_new_with_work(
        node_count,
        leaf_work_count,
        max_depth,
        *element_target_count,
        0,
    )
    .map_err(to_cli_error)?;
    Ok(())
}

fn validate_objective_dto_tree(
    root: &ManeuverObjectiveDto,
) -> Result<ObjectiveTreeBudget, CliError> {
    let to_cli_error = |error| CliError::from(error).at("/spec/objective");
    let mut node_count = 0usize;
    let mut leaf_work_count = 0usize;
    let mut max_depth = 0usize;
    let mut element_target_count = 0usize;
    let mut pending = vec![(root, 1usize)];

    while let Some((objective, depth)) = pending.pop() {
        node_count = node_count.checked_add(1).ok_or_else(|| {
            to_cli_error(native_core::runtime::errors::LeibnizError::validation(
                "objective DTO tree node count overflowed usize",
            ))
        })?;
        max_depth = max_depth.max(depth);
        ObjectiveTreeBudget::try_new_with_work(
            node_count,
            leaf_work_count,
            max_depth,
            element_target_count,
            0,
        )
        .map_err(&to_cli_error)?;

        match objective {
            ManeuverObjectiveDto::Sequence { objectives } => {
                ObjectiveTreeBudget::validate_sequence_width(objectives.len())
                    .map_err(&to_cli_error)?;
                let child_depth = depth.checked_add(1).ok_or_else(|| {
                    to_cli_error(native_core::runtime::errors::LeibnizError::validation(
                        "objective DTO tree depth overflowed usize",
                    ))
                })?;
                let projected_nodes = node_count
                    .checked_add(pending.len())
                    .and_then(|count| count.checked_add(objectives.len()))
                    .ok_or_else(|| {
                        to_cli_error(native_core::runtime::errors::LeibnizError::validation(
                            "objective DTO tree pending node count overflowed usize",
                        ))
                    })?;
                ObjectiveTreeBudget::try_new_with_work(
                    projected_nodes,
                    leaf_work_count,
                    child_depth,
                    element_target_count,
                    0,
                )
                .map_err(&to_cli_error)?;
                pending.extend(
                    objectives
                        .iter()
                        .rev()
                        .map(|objective| (objective, child_depth)),
                );
            }
            ManeuverObjectiveDto::MultiBodyTour { legs } => {
                ObjectiveTreeBudget::validate_tour_width(legs.len()).map_err(&to_cli_error)?;
                leaf_work_count = leaf_work_count.checked_add(legs.len()).ok_or_else(|| {
                    to_cli_error(native_core::runtime::errors::LeibnizError::validation(
                        "objective DTO tree leaf work overflowed usize",
                    ))
                })?;
                for leg in legs {
                    if let ArrivalTypeDto::OrbitInsertion { orbit } = &leg.arrival {
                        charge_objective_dto_target_payload(
                            &mut element_target_count,
                            orbit.len(),
                            node_count,
                            leaf_work_count,
                            max_depth,
                        )?;
                    }
                }
            }
            ManeuverObjectiveDto::TargetOrbit { targets, .. } => {
                leaf_work_count = leaf_work_count.checked_add(1).ok_or_else(|| {
                    to_cli_error(native_core::runtime::errors::LeibnizError::validation(
                        "objective DTO tree leaf work overflowed usize",
                    ))
                })?;
                charge_objective_dto_target_payload(
                    &mut element_target_count,
                    targets.len(),
                    node_count,
                    leaf_work_count,
                    max_depth,
                )?;
            }
            ManeuverObjectiveDto::GeneralTransfer { target_orbit }
            | ManeuverObjectiveDto::OrbitInsertion { target_orbit, .. }
            | ManeuverObjectiveDto::Capture { target_orbit, .. } => {
                leaf_work_count = leaf_work_count.checked_add(1).ok_or_else(|| {
                    to_cli_error(native_core::runtime::errors::LeibnizError::validation(
                        "objective DTO tree leaf work overflowed usize",
                    ))
                })?;
                charge_objective_dto_target_payload(
                    &mut element_target_count,
                    target_orbit.len(),
                    node_count,
                    leaf_work_count,
                    max_depth,
                )?;
            }
            _ => {
                leaf_work_count = leaf_work_count.checked_add(1).ok_or_else(|| {
                    to_cli_error(native_core::runtime::errors::LeibnizError::validation(
                        "objective DTO tree leaf work overflowed usize",
                    ))
                })?;
                ObjectiveTreeBudget::try_new_with_work(
                    node_count,
                    leaf_work_count,
                    max_depth,
                    element_target_count,
                    0,
                )
                .map_err(&to_cli_error)?;
            }
        }
    }

    ObjectiveTreeBudget::try_new_with_work(
        node_count,
        leaf_work_count,
        max_depth,
        element_target_count,
        0,
    )
    .map_err(to_cli_error)
}

fn lower_objective_into_core(dto: ManeuverObjectiveDto) -> Result<ManeuverObjective, CliError> {
    let objective = match dto {
        ManeuverObjectiveDto::SetApoapsis { target } => ManeuverObjective::SetApoapsis {
            target: altitude_or_radius_into_core(target),
        },
        ManeuverObjectiveDto::SetPeriapsis { target } => ManeuverObjective::SetPeriapsis {
            target: altitude_or_radius_into_core(target),
        },
        ManeuverObjectiveDto::SetSemiMajorAxis { target_km } => {
            ManeuverObjective::SetSemiMajorAxis { target_km }
        }
        ManeuverObjectiveDto::SetEccentricity { target } => {
            ManeuverObjective::SetEccentricity { target }
        }
        ManeuverObjectiveDto::SetInclination { target_deg } => {
            ManeuverObjective::SetInclination { target_deg }
        }
        ManeuverObjectiveDto::SetRaan { target_deg } => ManeuverObjective::SetRaan { target_deg },
        ManeuverObjectiveDto::SetArgPeriapsis { target_deg } => {
            ManeuverObjective::SetArgPeriapsis { target_deg }
        }
        ManeuverObjectiveDto::SetPeriod { target_seconds } => {
            ManeuverObjective::SetPeriod { target_seconds }
        }
        ManeuverObjectiveDto::Circularize { at } => ManeuverObjective::Circularize {
            at: circularize_into_core(at),
        },
        ManeuverObjectiveDto::TargetOrbit { targets, repr } => ManeuverObjective::TargetOrbit {
            targets: element_targets_into_core(targets),
            repr: element_repr_into_core(repr),
        },
        ManeuverObjectiveDto::HohmannTransfer { target } => ManeuverObjective::HohmannTransfer {
            target: altitude_or_radius_into_core(target),
        },
        ManeuverObjectiveDto::BiEllipticTransfer {
            target,
            intermediate,
        } => ManeuverObjective::BiEllipticTransfer {
            target: altitude_or_radius_into_core(target),
            intermediate: altitude_or_radius_into_core(intermediate),
        },
        ManeuverObjectiveDto::PhasingManeuver {
            target_phase_deg,
            n_revs,
        } => ManeuverObjective::PhasingManeuver {
            target_phase_deg,
            n_revs,
        },
        ManeuverObjectiveDto::GeneralTransfer { target_orbit } => {
            ManeuverObjective::GeneralTransfer {
                target_orbit: element_targets_into_core(target_orbit),
            }
        }
        ManeuverObjectiveDto::MatchElement {
            body,
            element,
            epoch_ref,
        } => ManeuverObjective::MatchElement {
            body: body_key(body, "/spec/objective/body")?,
            element: orbital_element_into_core(element),
            epoch_ref: epoch_ref_into_core(epoch_ref),
        },
        ManeuverObjectiveDto::MatchPlane { body, epoch_ref } => ManeuverObjective::MatchPlane {
            body: body_key(body, "/spec/objective/body")?,
            epoch_ref: epoch_ref_into_core(epoch_ref),
        },
        ManeuverObjectiveDto::CoplanarTransfer { body, epoch_ref } => {
            ManeuverObjective::CoplanarTransfer {
                body: body_key(body, "/spec/objective/body")?,
                epoch_ref: epoch_ref_into_core(epoch_ref),
            }
        }
        ManeuverObjectiveDto::Rendezvous { body, window } => ManeuverObjective::Rendezvous {
            body: body_key(body, "/spec/objective/body")?,
            window: time_window_into_core(window),
        },
        ManeuverObjectiveDto::Flyby {
            body,
            periapsis_km,
            window,
        } => ManeuverObjective::Flyby {
            body: body_key(body, "/spec/objective/body")?,
            periapsis_km,
            window: time_window_into_core(window),
        },
        ManeuverObjectiveDto::OrbitInsertion {
            body,
            target_orbit,
            window,
        } => ManeuverObjective::OrbitInsertion {
            body: body_key(body, "/spec/objective/body")?,
            target_orbit: element_targets_into_core(target_orbit),
            window: time_window_into_core(window),
        },
        ManeuverObjectiveDto::Escape { energy, direction } => ManeuverObjective::Escape {
            energy: c3_or_vinf_into_core(energy),
            direction: direction.map(departure_direction_into_core),
        },
        ManeuverObjectiveDto::Capture { body, target_orbit } => ManeuverObjective::Capture {
            body: body_key(body, "/spec/objective/body")?,
            target_orbit: element_targets_into_core(target_orbit),
        },
        ManeuverObjectiveDto::WaitFor { condition } => ManeuverObjective::WaitFor {
            condition: wait_condition_into_core(condition)?,
        },
        ManeuverObjectiveDto::Sequence { objectives } => ManeuverObjective::Sequence {
            objectives: objectives
                .into_iter()
                .map(lower_objective_into_core)
                .collect::<Result<_, _>>()?,
        },
        ManeuverObjectiveDto::MultiBodyTour { legs } => ManeuverObjective::MultiBodyTour {
            legs: legs
                .into_iter()
                .map(tour_leg_into_core)
                .collect::<Result<_, _>>()?,
        },
    };
    Ok(objective)
}

// ── Constraints ───────────────────────────────────────────────────────────────

fn burn_timing_into_core(dto: BurnTimingHintDto) -> Result<BurnTimingHint, CliError> {
    Ok(match dto {
        BurnTimingHintDto::Free => BurnTimingHint::Free,
        BurnTimingHintDto::AtEvent { event } => BurnTimingHint::AtEvent(event_condition_into_core(
            event,
            "/spec/constraints/burn_timing/event",
        )?),
        BurnTimingHintDto::NearEpoch {
            epoch_s,
            tolerance_s,
        } => BurnTimingHint::NearEpoch {
            epoch: epoch_s,
            tolerance_s,
        },
        BurnTimingHintDto::WithinWindow { window } => {
            BurnTimingHint::WithinWindow(time_window_into_core(window))
        }
    })
}

fn constraints_into_core(dto: ObjectiveConstraintsDto) -> Result<ObjectiveConstraints, CliError> {
    ObjectiveConstraints {
        max_burns: dto.max_burns,
        max_total_dv_km_s: dto.max_total_dv_km_s,
        time_window: dto.time_window.map(time_window_into_core),
        burn_timing: burn_timing_into_core(dto.burn_timing)?,
        primer_refine: dto.primer_refine,
    }
    .validated()
    .map_err(|error| CliError::from(error).at("/spec/constraints"))
}

// ── Backend guard ─────────────────────────────────────────────────────────────

/// Determine whether a preflighted objective needs cross-body ephemerides.
///
/// The match remains exhaustive so a new objective variant requires an
/// explicit backend decision. The borrowed raw-value budget runs before this
/// typed walk, so its explicit stack is bounded and no recursion is involved.
fn objective_needs_full_backend(root: &ManeuverObjectiveDto) -> bool {
    let mut pending = vec![root];
    while let Some(objective) = pending.pop() {
        match objective {
            ManeuverObjectiveDto::MatchElement { .. }
            | ManeuverObjectiveDto::MatchPlane { .. }
            | ManeuverObjectiveDto::CoplanarTransfer { .. }
            | ManeuverObjectiveDto::Rendezvous { .. }
            | ManeuverObjectiveDto::Flyby { .. }
            | ManeuverObjectiveDto::OrbitInsertion { .. }
            | ManeuverObjectiveDto::Capture { .. }
            | ManeuverObjectiveDto::MultiBodyTour { .. } => return true,
            ManeuverObjectiveDto::Sequence { objectives } => {
                pending.extend(objectives.iter().rev());
            }
            ManeuverObjectiveDto::SetApoapsis { .. }
            | ManeuverObjectiveDto::SetPeriapsis { .. }
            | ManeuverObjectiveDto::SetSemiMajorAxis { .. }
            | ManeuverObjectiveDto::SetEccentricity { .. }
            | ManeuverObjectiveDto::SetInclination { .. }
            | ManeuverObjectiveDto::SetRaan { .. }
            | ManeuverObjectiveDto::SetArgPeriapsis { .. }
            | ManeuverObjectiveDto::SetPeriod { .. }
            | ManeuverObjectiveDto::Circularize { .. }
            | ManeuverObjectiveDto::TargetOrbit { .. }
            | ManeuverObjectiveDto::HohmannTransfer { .. }
            | ManeuverObjectiveDto::BiEllipticTransfer { .. }
            | ManeuverObjectiveDto::PhasingManeuver { .. }
            | ManeuverObjectiveDto::GeneralTransfer { .. }
            | ManeuverObjectiveDto::Escape { .. }
            | ManeuverObjectiveDto::WaitFor { .. } => {}
        }
    }
    false
}
// ── Request builder ───────────────────────────────────────────────────────────

/// Lower a [`PlanningDto`] into a validated [`PlanningRequest`].
///
/// Each component is lowered through its core validated constructor; the request
/// constructor `from_scenario_spec_with_spacecraft_state` prepares the runtime
/// planning context (integrating the scenario over the planning window), so it
/// requires the live [`Context`].
fn planning_request_from_dto(
    dto: PlanningDto,
    ctx: Context<'_>,
) -> Result<PlanningRequest, CliError> {
    let objective = objective_into_core(dto.objective)?;
    let constraints = constraints_into_core(dto.constraints)?;
    let strategy = solver_into_core(dto.solver);
    let spacecraft: Spacecraft = spacecraft_into_core(dto.spacecraft, "/spec/spacecraft")?;
    let initial_state: SpacecraftState = state_into_core(dto.initial_state, "/spec/initial_state")?;
    let scenario: Validated<ScenarioSpec> = scenario_into_core(dto.scenario, "/spec/scenario")?;
    let prior_plan: ManeuverPlan = match dto.prior_plan {
        Some(plan_dto) => maneuver_plan_into_core(plan_dto, "/spec/prior_plan")?,
        None => ManeuverPlan::default(),
    };

    PlanningRequest::from_scenario_spec_with_spacecraft_state(
        objective,
        constraints,
        strategy,
        scenario,
        spacecraft,
        initial_state,
        prior_plan,
        ctx,
    )
    .map_err(|e| CliError::from(e).at("/spec"))
}

// ── Output mirror DTOs ────────────────────────────────────────────────────────

/// Mirror of an impulsive burn in the produced plan.
#[derive(Debug, Serialize)]
struct BurnDto {
    /// Zero-based command index in the plan.
    index: usize,
    /// Explicit epoch (seconds) for epoch-triggered burns; `null` for
    /// event-triggered burns.
    epoch_s: Option<f64>,
    /// Delta-V vector (km/s) in `frame`.
    delta_v_kms: [f64; 3],
    /// Delta-V magnitude (km/s).
    magnitude_kms: f64,
    /// Frame basis the delta-V is expressed in.
    frame: &'static str,
    /// Frame origin reference.
    frame_origin: String,
    /// Trigger discriminant (`epoch` | `event`).
    trigger: &'static str,
}

fn burn_frame_str(frame: BurnFrame) -> &'static str {
    match frame {
        BurnFrame::Inertial => "inertial",
        BurnFrame::Lvlh => "lvlh",
        BurnFrame::Vnb => "vnb",
    }
}

fn frame_origin_str(origin: &FrameOriginRef) -> String {
    match origin {
        FrameOriginRef::IntegrationOrigin => "integration_origin".to_string(),
        FrameOriginRef::CentralBody => "central_body".to_string(),
        FrameOriginRef::Body(name) => format!("body:{name}"),
    }
}

fn burn_dto(index: usize, burn: &ImpulsiveBurnSpec) -> BurnDto {
    let (epoch_s, trigger) = match &burn.trigger {
        BurnTrigger::Epoch(epoch) => (Some(*epoch), "epoch"),
        BurnTrigger::Event(_) => (None, "event"),
    };
    BurnDto {
        index,
        epoch_s,
        delta_v_kms: burn.delta_v,
        magnitude_kms: burn.magnitude(),
        frame: burn_frame_str(burn.frame.basis),
        frame_origin: frame_origin_str(&burn.frame.origin),
        trigger,
    }
}

/// Collect the impulsive burns of a plan into row DTOs, and their total dv.
///
/// The plan may also contain finite burns; those are counted but not expanded
/// into delta-V rows because their achieved delta-V is an execution result.
/// `finite_count` reports how many were present.
fn plan_burn_rows(plan: &ManeuverPlan) -> (Vec<BurnDto>, f64, usize) {
    let mut rows = Vec::new();
    let mut total_dv = 0.0;
    let mut finite_count = 0usize;
    for (index, command) in plan.commands().iter().enumerate() {
        match command {
            ManeuverCommand::Impulsive(burn) => {
                total_dv += burn.magnitude();
                rows.push(burn_dto(index, burn));
            }
            ManeuverCommand::Finite(_) => finite_count += 1,
        }
    }
    (rows, total_dv, finite_count)
}

fn termination_str(
    reason: native_core::math::optimization::types::TerminationReason,
) -> &'static str {
    use native_core::math::optimization::types::TerminationReason;
    match reason {
        TerminationReason::Converged => "converged",
        TerminationReason::MaxIterations => "max_iterations",
        TerminationReason::StepTooSmall => "step_too_small",
        TerminationReason::NumericalFailure => "numerical_failure",
        TerminationReason::Stagnated => "stagnated",
    }
}

/// Build the `plan` output from a [`PlanningResult`]. Each impulsive burn in the
/// produced plan becomes an ndjson row; the top-level object carries the plan
/// summary and the planning report.
fn build_plan_output(
    result: PlanningResult,
    projection: OutputProjection,
) -> Result<OperationOutput, CliError> {
    let (burn_rows, total_dv_kms, finite_count) = plan_burn_rows(&result.plan);
    if projection == OutputProjection::NdjsonRows {
        let rows = burn_rows
            .into_iter()
            .map(|burn| serde_json::to_value(burn).map_err(CliError::from))
            .collect::<Result<Vec<_>, _>>()?;
        return Ok(OperationOutput::row_stream(true, rows));
    }

    let report = &result.report;

    let diagnostics = report.diagnostics.as_ref().map(|d| {
        json!({
            "iterations": d.iterations,
            "f_evals": d.f_evals,
            "termination": termination_str(d.termination),
            "constraint_violation": d.constraint_violation,
        })
    });

    let steps: Vec<Value> = report
        .steps_completed
        .iter()
        .map(|step| {
            json!({
                "label": step.label,
                "command_count": step.command_count(),
                "delta_v_kms": step.delta_v,
                "final_epoch_et_s": step.final_epoch,
            })
        })
        .collect();

    let burns = serde_json::to_value(&burn_rows).map_err(CliError::from)?;

    let json = json!({
        "ok": true,
        "operation": "plan",
        "converged": report.converged,
        "recipe_used": report.recipe_used,
        "primer_refined": report.primer_refined,
        "plan": {
            "command_count": result.plan.len(),
            "impulsive_burn_count": burn_rows.len(),
            "finite_burn_count": finite_count,
            "total_delta_v_kms": total_dv_kms,
            "burns": burns,
        },
        "report": {
            "diagnostics": diagnostics,
            "steps_completed": steps,
            "capture_body": report.capture_body.as_ref().map(BodyRegistryKey::as_str),
        },
    });

    Ok(OperationOutput::single(json))
}

/// Mirror of [`RecipeInfo`].
#[derive(Debug, Serialize)]
struct RecipeInfoDto {
    name: String,
    description: String,
    score: f64,
}

fn recipe_info_dto(info: &RecipeInfo) -> RecipeInfoDto {
    RecipeInfoDto {
        name: info.name.clone(),
        description: info.description.clone(),
        score: info.score,
    }
}

/// Build the `list-recipes` output. Each applicable recipe becomes an ndjson row.
fn build_recipes_output(
    recipes: Vec<RecipeInfo>,
    projection: OutputProjection,
) -> Result<OperationOutput, CliError> {
    let dtos: Vec<RecipeInfoDto> = recipes.iter().map(recipe_info_dto).collect();
    match projection {
        OutputProjection::CanonicalJson => {
            let count = dtos.len();
            let recipes = serde_json::to_value(dtos).map_err(CliError::from)?;
            Ok(OperationOutput::single(json!({
                "ok": true,
                "operation": "list-recipes",
                "count": count,
                "recipes": recipes,
            })))
        }
        OutputProjection::NdjsonRows => dtos
            .into_iter()
            .map(|recipe| serde_json::to_value(recipe).map_err(CliError::from))
            .collect::<Result<Vec<_>, _>>()
            .map(|rows| OperationOutput::row_stream(true, rows)),
    }
}

// ── Dispatch entry points ─────────────────────────────────────────────────────

/// Deserialize, lower, run, and shape a planning operation (`plan` or
/// `list-recipes`).
pub fn run(
    operation: &str,
    spec: Value,
    ctx: Context<'_>,
    backend: Backend,
) -> Result<OperationOutput, CliError> {
    run_with_projection(
        operation,
        spec,
        ctx,
        backend,
        OutputProjection::CanonicalJson,
    )
}

/// Run a planning operation while constructing only the selected output.
pub(crate) fn run_with_projection(
    operation: &str,
    spec: Value,
    ctx: Context<'_>,
    backend: Backend,
    projection: OutputProjection,
) -> Result<OperationOutput, CliError> {
    preflight_planning_spec(&spec)?;
    let dto: PlanningDto = deserialize_spec(spec)?;

    if !backend.is_full() {
        if let Some(reason) = scenario_analytic_backend_gap(&dto.scenario) {
            return Err(CliError::config(format!(
                "{reason}; the analytic backend cannot supply this. \
                 Pass --cspice <cspice-dll> together with --kernels-dir (or set LEIBNIZ_KERNELS / \
                 LEIBNIZ_DATA) to run with the real SPICE backend"
            ))
            .at("/spec/scenario"));
        }
        if objective_needs_full_backend(&dto.objective) {
            return Err(CliError::config(
                "body-relative objectives (match/coplanar/rendezvous/flyby/orbit-insertion/tour) \
                 resolve cross-body ephemerides and require a real SPICE backend; the analytic \
                 backend cannot supply this. Pass --cspice <cspice-dll> together with \
                 --kernels-dir (or set LEIBNIZ_KERNELS / LEIBNIZ_DATA)",
            )
            .at("/spec/objective"));
        }
    }

    let request = planning_request_from_dto(dto, ctx)?;

    match operation {
        "list-recipes" => {
            let recipes =
                native_core::mission::objectives::PlanningService::list_available_recipes(&request)
                    .map_err(CliError::from)?;
            build_recipes_output(recipes, projection)
        }
        "plan" => {
            let result = native_core::mission::objectives::PlanningService::plan(&request)
                .map_err(CliError::from)?;
            build_plan_output(result, projection)
        }
        other => Err(CliError::unsupported(format!(
            "planning dispatch received an unexpected operation '{other}'"
        ))),
    }
}

/// Validate a planning spec by running the full `into_core` lowering chain
/// *without* invoking the (expensive) solver.
///
/// Because [`PlanningRequest`] preparation needs a live [`Context`] (it resolves
/// the environment and integrates the planning window), this cannot lower to a
/// full request without the runtime. So validation here exercises deserialization
/// plus the cheap, context-free lowering of the objective / constraints / prior
/// plan (which runs the same core validated constructors those paths use),
/// leaving the environment-dependent preparation to `run`.
pub fn validate(operation: &str, spec: Value) -> Result<(), CliError> {
    if operation != "plan" && operation != "list-recipes" {
        return Err(CliError::unsupported(format!(
            "planning validation received an unexpected operation '{operation}'"
        )));
    }
    preflight_planning_spec(&spec)?;
    let dto: PlanningDto = deserialize_spec(spec)?;

    // Lower the context-free components through their core validated constructors.
    // Preserve the selected strategy so static validation charges the same
    // aggregate solver work that request construction and execution will use.
    let strategy = solver_into_core(dto.solver);
    let objective = objective_into_core(dto.objective)?;
    ObjectiveTreeBudget::for_objective_with_strategy(&objective, strategy)
        .map_err(|error| CliError::from(error).at("/spec/objective"))?;
    let _ = constraints_into_core(dto.constraints)?;
    let _ = spacecraft_into_core(dto.spacecraft, "/spec/spacecraft")?;
    let _ = state_into_core(dto.initial_state, "/spec/initial_state")?;
    let _ = scenario_into_core(dto.scenario, "/spec/scenario")?;
    if let Some(plan_dto) = dto.prior_plan {
        let _ = maneuver_plan_into_core(plan_dto, "/spec/prior_plan")?;
    }
    Ok(())
}

/// Canonical example envelopes for the planning operations.
pub fn example(operation: &str) -> Option<Value> {
    match operation {
        "plan" => Some(plan_example()),
        "list-recipes" => Some(list_recipes_example()),
        _ => None,
    }
}

/// A LEO spacecraft raising apoapsis to a target radius (single-burn objective).
fn plan_spec() -> Value {
    json!({
        "objective": {
            "type": "set_apoapsis",
            "target": { "type": "radius", "km": 42164.0 }
        },
        "constraints": {
            "max_burns": 2
        },
        "solver": "auto",
        "spacecraft": {
            "mass_kg": 500.0,
            "area_m2": 10.0,
            "cd": 2.2,
            "cr": 1.2
        },
        "initial_state": {
            "time": { "type": "ephemeris_time", "epoch_et_s": 0.0 },
            "frame": { "name": "J2000", "semantics": "physical_cartesian" },
            "layout": {
                "type": "translational",
                "position_km": [6678.0, 0.0, 0.0],
                "velocity_kms": [0.0, 7.72585, 0.0]
            }
        },
        "scenario": {
            "dynamics": { "type": "two_body" },
            "frame": "J2000",
            "epoch_et_s": 0.0,
            "central_body": "earth",
            "body_ids": ["earth"],
            "perturbations": []
        }
    })
}

fn plan_example() -> Value {
    json!({
        "schema_version": "1",
        "operation": "plan",
        "spec": plan_spec()
    })
}

fn list_recipes_example() -> Value {
    json!({
        "schema_version": "1",
        "operation": "list-recipes",
        "spec": {
            "objective": {
                "type": "circularize",
                "at": "optimal"
            },
            "spacecraft": {
                "mass_kg": 500.0,
                "area_m2": 10.0,
                "cd": 2.2,
                "cr": 1.2
            },
            "initial_state": {
                "time": { "type": "ephemeris_time", "epoch_et_s": 0.0 },
                "frame": { "name": "J2000", "semantics": "physical_cartesian" },
                "layout": {
                    "type": "translational",
                    "position_km": [7000.0, 0.0, 0.0],
                    "velocity_kms": [0.0, 8.5, 0.0]
                }
            },
            "scenario": {
                "dynamics": { "type": "two_body" },
                "frame": "J2000",
                "epoch_et_s": 0.0,
                "central_body": "earth",
                "body_ids": ["earth"],
                "perturbations": []
            }
        }
    })
}

#[cfg(test)]
mod tests {
    use native_core::{
        environment::{bodies::BodyRegistry, spice::SpiceBackend},
        runtime::errors::LeibnizResult,
    };

    use super::*;

    /// Analytic backend: identity frames, zero ephemeris. Adequate for two-body
    /// planning (mu / body radii come from the body registry, not SPICE).
    struct NullSpice;

    impl SpiceBackend for NullSpice {
        fn load_kernels(&self) -> LeibnizResult<()> {
            Ok(())
        }

        fn validate_body_fixed_frame(&self, body_name: &str) -> LeibnizResult<String> {
            Ok(format!("IAU_{}", body_name.to_ascii_uppercase()))
        }

        fn pxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 3]; 3]> {
            Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
        }

        fn sxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 6]; 6]> {
            Ok([
                [1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
                [0.0, 0.0, 0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
            ])
        }

        fn spkezr(
            &self,
            _target: &str,
            _et: f64,
            _frame: &str,
            _abcorr: &str,
            _observer: &str,
        ) -> LeibnizResult<[f64; 6]> {
            Ok([0.0; 6])
        }
    }

    fn plan_spec_value() -> Value {
        plan_example()["spec"].clone()
    }

    fn list_recipes_spec_value() -> Value {
        list_recipes_example()["spec"].clone()
    }

    #[test]
    fn raw_tree_preflight_runs_before_typed_planning_deserialization() {
        let children: Vec<Value> = (0..native_core::mission::objectives::MAX_OBJECTIVE_TREE_NODES)
            .map(|_| {
                json!({
                    "type": "set_apoapsis",
                    "target": {"type": "radius", "km": 7000.0}
                })
            })
            .collect();
        let spec = json!({
            "objective": {"type": "sequence", "objectives": children}
            // Every other required PlanningDto field is intentionally absent.
        });

        let error = validate("plan", spec)
            .expect_err("aggregate raw-tree rejection must precede missing DTO fields");
        assert_eq!(error.kind, crate::error::ErrorKind::Validation);
        assert_eq!(error.path.as_deref(), Some("/spec/objective"));
        assert!(error.message.contains("node count"), "{error}");
    }

    #[test]
    fn planning_lowering_uses_core_objective_and_constraint_invariants() {
        let objective_error = objective_into_core(ManeuverObjectiveDto::SetPeriod {
            target_seconds: -1.0,
        })
        .expect_err("negative period must fail during lowering");
        assert_eq!(objective_error.path.as_deref(), Some("/spec/objective"));

        let constraint_error = constraints_into_core(ObjectiveConstraintsDto {
            max_burns: Some(0),
            ..ObjectiveConstraintsDto::default()
        })
        .expect_err("zero max_burns must fail during lowering");
        assert_eq!(constraint_error.path.as_deref(), Some("/spec/constraints"));
    }

    #[test]
    fn planning_lowering_preflights_objective_depth_before_recursive_conversion() {
        let mut objective = ManeuverObjectiveDto::SetPeriod {
            target_seconds: 1.0,
        };
        for _ in 0..native_core::mission::objectives::MAX_OBJECTIVE_TREE_DEPTH {
            objective = ManeuverObjectiveDto::Sequence {
                objectives: vec![objective],
            };
        }

        let error = objective_into_core(objective)
            .expect_err("over-depth DTO tree must fail before recursive lowering");
        assert_eq!(error.path.as_deref(), Some("/spec/objective"));
        assert!(error.message.contains("objective tree depth"));
    }

    #[test]
    fn planning_lowering_preflights_element_payloads_before_conversion() {
        let objective = ManeuverObjectiveDto::TargetOrbit {
            targets: vec![
                ElementTargetDto {
                    element: OrbitalElementDto::Eccentricity,
                    value: 0.1,
                };
                native_core::mission::objectives::MAX_OBJECTIVE_ELEMENT_TARGETS + 1
            ],
            repr: ElementReprDto::Keplerian,
        };

        let error = objective_into_core(objective)
            .expect_err("oversized DTO payload must fail before element conversion");
        assert_eq!(error.path.as_deref(), Some("/spec/objective"));
        assert!(error.message.contains("element-target count"));
    }

    #[test]
    fn planning_lowering_preflights_tour_insertion_payloads() {
        let objective = ManeuverObjectiveDto::MultiBodyTour {
            legs: vec![TourLegDto {
                body: "mars".to_string(),
                arrival: ArrivalTypeDto::OrbitInsertion {
                    orbit: vec![
                        ElementTargetDto {
                            element: OrbitalElementDto::Eccentricity,
                            value: 0.1,
                        };
                        native_core::mission::objectives::MAX_OBJECTIVE_ELEMENT_TARGETS + 1
                    ],
                },
                window: TimeWindowDto {
                    earliest_s: 0.0,
                    latest_s: 1.0,
                },
            }],
        };

        let error = objective_into_core(objective)
            .expect_err("oversized tour insertion must fail before leg conversion");
        assert_eq!(error.path.as_deref(), Some("/spec/objective"));
        assert!(error.message.contains("element-target count"));
    }

    #[test]
    fn planning_lowering_aggregates_element_payloads_across_sequences() {
        let target_count = native_core::mission::objectives::MAX_OBJECTIVE_ELEMENT_TARGETS;
        let child_count =
            native_core::mission::objectives::MAX_OBJECTIVE_TREE_ELEMENT_TARGETS / target_count + 1;
        let child = || ManeuverObjectiveDto::TargetOrbit {
            targets: vec![
                ElementTargetDto {
                    element: OrbitalElementDto::Eccentricity,
                    value: 0.1,
                };
                target_count
            ],
            repr: ElementReprDto::Keplerian,
        };
        let objective = ManeuverObjectiveDto::Sequence {
            objectives: (0..child_count).map(|_| child()).collect(),
        };

        let error = objective_into_core(objective)
            .expect_err("sequence payloads must share one aggregate retained-data budget");
        assert_eq!(error.path.as_deref(), Some("/spec/objective"));
        assert!(
            error
                .message
                .contains("objective tree element-target count")
        );
    }

    #[test]
    fn objective_lowers_from_example() {
        let dto: PlanningDto =
            serde_json::from_value(plan_spec_value()).expect("example spec should deserialize");
        let objective = objective_into_core(dto.objective).expect("objective should lower");
        match objective {
            ManeuverObjective::SetApoapsis {
                target: AltitudeOrRadius::Radius(r),
            } => assert_eq!(r, 42164.0),
            other => panic!("expected SetApoapsis/Radius, got {other:?}"),
        }
    }

    #[test]
    fn canonical_solver_strategies_map_to_core() {
        assert!(matches!(
            solver_into_core(SolverStrategyDto::Optimize),
            SolverStrategy::Local
        ));
        assert!(matches!(
            solver_into_core(SolverStrategyDto::Sample),
            SolverStrategy::Global
        ));
        assert!(matches!(
            solver_into_core(SolverStrategyDto::Hybrid),
            SolverStrategy::Hybrid
        ));
    }

    #[test]
    fn retired_solver_aliases_are_rejected() {
        for alias in ["local", "global"] {
            let error = serde_json::from_value::<SolverStrategyDto>(json!(alias))
                .expect_err("retired solver aliases must not deserialize");
            assert!(
                error.to_string().contains("unknown variant"),
                "unexpected error for alias '{alias}': {error}",
            );
        }

        let optimize: SolverStrategyDto =
            serde_json::from_value(json!("optimize")).expect("canonical optimize strategy");
        assert!(matches!(solver_into_core(optimize), SolverStrategy::Local));

        let sample: SolverStrategyDto =
            serde_json::from_value(json!("sample")).expect("canonical sample strategy");
        assert!(matches!(solver_into_core(sample), SolverStrategy::Global));
    }

    #[test]
    fn validate_accepts_plan_example() {
        validate("plan", plan_spec_value()).expect("example plan spec should validate");
    }

    #[test]
    fn validate_accepts_list_recipes_example() {
        validate("list-recipes", list_recipes_spec_value())
            .expect("example list-recipes spec should validate");
    }

    #[test]
    fn validate_rejects_bad_spacecraft() {
        let mut spec = plan_spec_value();
        spec["spacecraft"]["mass_kg"] = json!(-1.0);
        let err = validate("plan", spec).expect_err("negative mass must be rejected");
        assert_eq!(err.kind, crate::error::ErrorKind::Validation);
    }

    #[test]
    fn static_validation_charges_the_selected_solver_strategy() {
        let mut spec = plan_spec_value();
        spec["solver"] = json!("hybrid");
        spec["objective"] = json!({
            "type": "sequence",
            "objectives": (0..489)
                .map(|_| json!({"type": "set_eccentricity", "target": 0.1}))
                .collect::<Vec<_>>()
        });

        let error = validate("plan", spec)
            .expect_err("hybrid aggregate work must fail during static validation");
        assert_eq!(error.path.as_deref(), Some("/spec/objective"));
        assert!(error.message.contains("aggregate solver work"), "{error}");
    }

    #[test]
    fn list_recipes_returns_applicable_recipes() {
        let spice = NullSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let out = run(
            "list-recipes",
            list_recipes_spec_value(),
            ctx.clone(),
            Backend::AnalyticOnly,
        )
        .expect("list-recipes should succeed under the analytic backend");
        assert_eq!(out.json["ok"], true);
        assert_eq!(out.json["operation"], "list-recipes");
        assert!(out.rows.is_none());
        let rows = run_with_projection(
            "list-recipes",
            list_recipes_spec_value(),
            ctx,
            Backend::AnalyticOnly,
            OutputProjection::NdjsonRows,
        )
        .expect("list-recipes rows should succeed")
        .rows
        .expect("list-recipes emits rows");
        assert!(
            !rows.is_empty(),
            "circularize should have applicable recipes"
        );
        assert!(rows[0]["name"].is_string());
    }

    #[test]
    fn plan_produces_a_maneuver_plan() {
        let spice = NullSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let out = run(
            "plan",
            plan_spec_value(),
            ctx.clone(),
            Backend::AnalyticOnly,
        )
        .expect("two-body apoapsis-raise plan should succeed under the analytic backend");
        assert_eq!(out.json["ok"], true);
        assert_eq!(out.json["operation"], "plan");
        assert!(out.json["plan"]["total_delta_v_kms"].as_f64().unwrap() > 0.0);
        assert!(out.rows.is_none());
        let rows = run_with_projection(
            "plan",
            plan_spec_value(),
            ctx,
            Backend::AnalyticOnly,
            OutputProjection::NdjsonRows,
        )
        .expect("plan rows should succeed")
        .rows
        .expect("plan emits burn rows");
        assert!(
            !rows.is_empty(),
            "apoapsis raise should require at least one burn"
        );
        assert!(rows[0]["delta_v_kms"].is_array());
    }

    #[test]
    fn nbody_scenario_rejected_under_analytic_backend() {
        let mut spec = plan_spec_value();
        spec["scenario"]["dynamics"] = json!({ "type": "n_body" });
        let spice = NullSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let err = run("plan", spec, ctx, Backend::AnalyticOnly)
            .expect_err("n-body must require full backend");
        assert_eq!(err.kind, crate::error::ErrorKind::Config);
    }

    #[test]
    fn body_relative_objective_rejected_under_analytic_backend() {
        let mut spec = plan_spec_value();
        spec["objective"] = json!({
            "type": "rendezvous",
            "body": "moon",
            "window": { "earliest_s": 3600.0, "latest_s": 86400.0 }
        });
        let spice = NullSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let err = run("plan", spec, ctx, Backend::AnalyticOnly)
            .expect_err("body-relative objective must require full backend");
        assert_eq!(err.kind, crate::error::ErrorKind::Config);
        assert_eq!(err.path.as_deref(), Some("/spec/objective"));
    }
}
