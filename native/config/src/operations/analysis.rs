//! The analysis operations: `access`, `coverage-grid`, and `ground-track`.
//!
//! Recipe: deserialize the envelope spec into a mirror DTO, lower the shared
//! `propagation` block into a one-object
//! [`SimulationSpec`](native_core::simulation::SimulationSpec), execute it through
//! [`Simulation::run`], resolve the trajectory through the run's validity-aware
//! adapter, build the analysis request, and shape the result.
//!
//! All three operations resolve real body ephemerides / rotations to prepare a
//! resolved environment, so they require a full SPICE backend; the analytic
//! `NullSpice` backend is rejected up front with an actionable message.

use std::sync::Arc;

use native_core::{
    analysis::{
        access::{
            AccessConfig, AccessConstraint, AccessEndpointSpec, AccessPass, AccessService,
            ConstraintWork, ElevationConstraint, LineOfSightConstraint, OcclusionConstraint,
            RangeConstraint, ScenarioAccessRequest, validate_occultation_clearance,
            validate_skimming_altitude_km,
        },
        budget::{AnalysisBudget, SampleGrid},
        coverage::{
            CoverageCell, CoverageGridRequest, CoverageGridSpec, CoverageResult, CoverageService,
            CoverageSummary, FovGeometry, GroundStationSpec, GroundTrack, GroundTrackRequest,
            PointingMode, SensorSpec, ValidatedSensorSpec,
        },
    },
    dynamics::trajectory::Trajectory,
    environment::frames::Frame,
    mission::scenario::{BodyRegistryKey, ScenarioSpec},
    runtime::{
        context::Context,
        validation::{Validatable, Validated},
    },
    simulation::Simulation,
};
use serde::Serialize;
use serde_json::{Value, json};

use crate::{
    dto::{
        analysis::{
            AccessConfigDto, AccessConstraintDto, AccessDto, AccessEndpointDto, AnalysisBudgetDto,
            AnalysisPropagationDto, CoverageGridDto, CoverageGridSpecDto, FovGeometryDto,
            GroundTrackDto, PointingModeDto, SensorDto,
        },
        options::TEvalDto,
    },
    error::{CliError, deserialize_spec},
    registry::{Backend, OperationOutput, OutputProjection},
    translate::{LoweredAnalysisSimulation, analysis_simulation_into_core},
};

// ── Shared: execute the truth simulation block ───────────────────────────────

/// Lower an external analysis truth block, run it through the sole public
/// simulation authority, and return its validity-checked trajectory together
/// with the exact validated scenario used for execution.
pub(crate) fn run_simulation_trajectory(
    dto: AnalysisPropagationDto,
    base_path: &str,
    ctx: Context<'_>,
) -> Result<(Trajectory, Validated<ScenarioSpec>), CliError> {
    let lowered = analysis_simulation_into_core(dto, base_path)?;
    run_lowered_simulation_trajectory(lowered, base_path, ctx)
}

/// Execute an already-lowered analysis simulation through the sole public
/// simulation authority. Callers that share one structural lowering between
/// static validation and execution use this entry point so running never
/// reconstructs the simulation request from its transport DTO.
pub(crate) fn run_lowered_simulation_trajectory(
    lowered: LoweredAnalysisSimulation,
    base_path: &str,
    ctx: Context<'_>,
) -> Result<(Trajectory, Validated<ScenarioSpec>), CliError> {
    let (spec, scenario, object_id) = lowered.into_parts();
    let run =
        Simulation::run(spec, ctx, None).map_err(|error| CliError::from(error).at(base_path))?;
    let trajectory = run
        .trajectory_analysis()
        .trajectory(object_id.as_str())
        .map_err(|error| CliError::from(error).at(base_path))?
        .clone();
    Ok((trajectory, Arc::unwrap_or_clone(scenario)))
}

/// Absolute `[start_et, end_et]` span of a trajectory (scenario epoch + times).
///
/// # Errors
///
/// Delegates to the core trajectory invariant and translates any invalid
/// epoch/span into a path-qualified [`CliError`].
pub(crate) fn absolute_trajectory_span(trajectory: &Trajectory) -> Result<(f64, f64), CliError> {
    trajectory
        .absolute_time_span()
        .map_err(|error| CliError::from(error).at("/spec/propagation"))
}

// ── Access ──────────────────────────────────────────────────────────────────

fn body_id(name: String, path: &str) -> Result<BodyRegistryKey, CliError> {
    BodyRegistryKey::new(name).map_err(|e| CliError::from(e).at(path))
}

/// Lower an access endpoint. `Trajectory` binds to the propagated spacecraft
/// trajectory; `Body` / `SurfacePoint` are resolved against the environment.
fn endpoint_into_core(
    dto: AccessEndpointDto,
    trajectory: &Trajectory,
    path: &str,
) -> Result<AccessEndpointSpec, CliError> {
    match dto {
        AccessEndpointDto::Trajectory => Ok(AccessEndpointSpec::Trajectory(trajectory.clone())),
        AccessEndpointDto::Body { body } => Ok(AccessEndpointSpec::Body(body_id(
            body,
            &format!("{path}/body"),
        )?)),
        AccessEndpointDto::SurfacePoint {
            body,
            lat_deg,
            lon_deg,
            alt_km,
        } => Ok(AccessEndpointSpec::SurfacePoint {
            body: body_id(body, &format!("{path}/body"))?,
            lat_deg,
            lon_deg,
            alt_km,
        }),
    }
}

pub(crate) fn access_config_into_core(
    dto: Option<AccessConfigDto>,
    path: &str,
) -> Result<AccessConfig, CliError> {
    access_config_into_core_with_budget(dto, AnalysisBudget::default(), path)
}

pub(crate) fn access_config_into_core_with_budget(
    dto: Option<AccessConfigDto>,
    budget: AnalysisBudget,
    path: &str,
) -> Result<AccessConfig, CliError> {
    let config = match dto {
        None => AccessConfig::default(),
        Some(c) => AccessConfig {
            brent_tol_s: c.brent_tol_s,
            brent_max_iter: c.brent_max_iter,
            tca_tol_s: c.tca_tol_s,
            tca_max_iter: c.tca_max_iter,
        },
    };
    config
        .validate_with_budget(budget)
        .map_err(|error| CliError::from(error).at(path))?;
    Ok(config)
}

pub(crate) fn analysis_budget_into_core(
    dto: Option<AnalysisBudgetDto>,
    path: &str,
) -> Result<AnalysisBudget, CliError> {
    let defaults = AnalysisBudget::default();
    let dto = dto.unwrap_or_default();
    AnalysisBudget::new(
        dto.max_samples.unwrap_or(defaults.max_samples()),
        dto.max_cells.unwrap_or(defaults.max_cells()),
        dto.max_total_work.unwrap_or(defaults.max_total_work()),
        dto.max_refinement_iterations
            .unwrap_or(defaults.max_refinement_iterations()),
    )
    .map_err(|error| CliError::from(error).at(path))
}

/// Reject a non-finite or non-positive constraint field, naming it and its
/// value in the error.
fn require_finite_positive_field(value: f64, field: &str, path: &str) -> Result<(), CliError> {
    if !value.is_finite() || value <= 0.0 {
        return Err(
            CliError::validation(format!("{field} must be finite and > 0, got {value}")).at(path),
        );
    }
    Ok(())
}

fn access_constraint_dto_work(constraints: &[AccessConstraintDto]) -> Result<usize, CliError> {
    let leaf_evaluations = constraints.iter().try_fold(0usize, |total, constraint| {
        let work = match constraint {
            AccessConstraintDto::Occlusion { bodies, .. } => bodies.len().max(1),
            AccessConstraintDto::Range { .. }
            | AccessConstraintDto::Elevation { .. }
            | AccessConstraintDto::LineOfSight { .. } => 1,
        };
        total.checked_add(work).ok_or_else(|| {
            CliError::validation("access constraint-work arithmetic overflow")
                .at("/spec/constraints")
        })
    })?;
    ConstraintWork::from_leaf_evaluations(leaf_evaluations)
        .map(ConstraintWork::leaf_evaluations)
        .map_err(|error| CliError::from(error).at("/spec/constraints"))
}

/// Context-free access constraint after transport lowering.
///
/// Body names are canonical identities and elevation station geometry has
/// already passed its core validator. Only caller-context membership and
/// registry-backed radius resolution remain for execution.
pub(crate) enum LoweredAccessConstraint {
    Range(RangeConstraint),
    Elevation {
        station: GroundStationSpec,
    },
    LineOfSight {
        body: BodyRegistryKey,
        body_radius_km: Option<f64>,
        skimming_altitude_km: f64,
    },
    Occlusion {
        bodies: Vec<BodyRegistryKey>,
        skimming_altitude_km: f64,
    },
}

/// Consume one transport constraint and produce its context-free domain form.
pub(crate) fn lower_access_constraint(
    dto: AccessConstraintDto,
    path: &str,
) -> Result<LoweredAccessConstraint, CliError> {
    match dto {
        AccessConstraintDto::Range { max_km } => {
            let constraint =
                RangeConstraint::new(max_km).map_err(|error| CliError::from(error).at(path))?;
            Ok(LoweredAccessConstraint::Range(constraint))
        }
        AccessConstraintDto::Elevation {
            station_id,
            lat_deg,
            lon_deg,
            alt_km,
            min_elevation_deg,
            body,
            body_radius_km,
        } => {
            let body = body_id(body, &format!("{path}/body"))?;
            let station = GroundStationSpec::new(
                station_id,
                lat_deg,
                lon_deg,
                alt_km,
                min_elevation_deg,
                body,
                body_radius_km,
            )
            .map_err(|error| CliError::from(error).at(path))?;
            Ok(LoweredAccessConstraint::Elevation { station })
        }
        AccessConstraintDto::LineOfSight {
            body,
            body_radius_km,
            skimming_altitude_km,
        } => {
            let body = body_id(body, &format!("{path}/body"))?;
            if let Some(radius) = body_radius_km {
                validate_occultation_clearance(radius, skimming_altitude_km)
                    .map_err(|error| CliError::from(error).at(path))?;
            } else {
                validate_skimming_altitude_km(skimming_altitude_km)
                    .map_err(|error| CliError::from(error).at(path))?;
            }
            Ok(LoweredAccessConstraint::LineOfSight {
                body,
                body_radius_km,
                skimming_altitude_km,
            })
        }
        AccessConstraintDto::Occlusion {
            bodies,
            skimming_altitude_km,
        } => {
            let bodies_path = format!("{path}/bodies");
            if bodies.is_empty() {
                return Err(
                    CliError::validation("occlusion requires at least one occluding body")
                        .at(&bodies_path),
                );
            }
            let bodies = bodies
                .into_iter()
                .map(|name| body_id(name, &bodies_path))
                .collect::<Result<_, _>>()?;
            validate_skimming_altitude_km(skimming_altitude_km)
                .map_err(|error| CliError::from(error).at(path))?;
            Ok(LoweredAccessConstraint::Occlusion {
                bodies,
                skimming_altitude_km,
            })
        }
    }
}

/// Lower and resolve one access constraint for callers that do not retain a
/// shared lowered request.
#[cfg(test)]
pub(crate) fn constraint_into_core(
    dto: AccessConstraintDto,
    central_body: Option<&BodyRegistryKey>,
    path: &str,
    ctx: &Context<'_>,
) -> Result<Box<dyn AccessConstraint>, CliError> {
    let constraint = lower_access_constraint(dto, path)?;
    let source_frame = central_body.map(Frame::body_j2000);
    resolve_lowered_constraint_into_core(constraint, source_frame.as_ref(), path, ctx)
}

/// Resolve a context-free constraint into the core trait object consumed by
/// access services. No transport type crosses this execution boundary.
pub(crate) fn resolve_lowered_constraint_into_core(
    constraint: LoweredAccessConstraint,
    source_frame: Option<&Frame>,
    path: &str,
    ctx: &Context<'_>,
) -> Result<Box<dyn AccessConstraint>, CliError> {
    match constraint {
        LoweredAccessConstraint::Range(constraint) => Ok(Box::new(constraint)),
        LoweredAccessConstraint::Elevation { station } => {
            let source_frame = source_frame.ok_or_else(|| {
                CliError::validation("elevation requires the explicit observer provider frame")
                    .at(path)
            })?;
            ElevationConstraint::new(&station, source_frame.clone())
                .map(|constraint| Box::new(constraint) as Box<dyn AccessConstraint>)
                .map_err(|error| CliError::from(error).at(path))
        }
        LoweredAccessConstraint::LineOfSight {
            body,
            body_radius_km,
            skimming_altitude_km,
        } => {
            // Resolve the body through the caller's registry exactly like the
            // occlusion arm: an unknown key would otherwise make the core
            // constraint's frame transform fail at every epoch, which the
            // fail-safe +infinity convention renders as a silently empty
            // window set instead of an error.
            let body_path = format!("{path}/body");
            let registry_body = ctx.bodies().get_by_key(&body).ok_or_else(|| {
                CliError::validation(format!(
                    "line_of_sight body '{}' not found in context body registry",
                    body.as_str()
                ))
                .at(&body_path)
            })?;
            let body_radius_km = match body_radius_km {
                Some(radius) => radius,
                None => registry_body.radius_km,
            };
            let source_frame = source_frame.ok_or_else(|| {
                CliError::validation("line_of_sight requires the explicit observer provider frame")
                    .at(path)
            })?;
            LineOfSightConstraint::new(
                &registry_body.key,
                body_radius_km,
                source_frame.clone(),
                skimming_altitude_km,
            )
            .map(|constraint| Box::new(constraint) as Box<dyn AccessConstraint>)
            .map_err(|error| CliError::from(error).at(path))
        }
        LoweredAccessConstraint::Occlusion {
            bodies,
            skimming_altitude_km,
        } => {
            let bodies_path = format!("{path}/bodies");
            let source_frame = source_frame.ok_or_else(|| {
                CliError::validation("occlusion requires the explicit observer provider frame")
                    .at(path)
            })?;
            let constraint = OcclusionConstraint::new_in(
                &bodies,
                source_frame.clone(),
                skimming_altitude_km,
                ctx,
            )
            .map_err(|e| CliError::from(e).at(&bodies_path))?;
            Ok(Box::new(constraint))
        }
    }
}

/// Validate the context-free shape of one access constraint.
///
/// Body identities are canonicalized here, but catalog membership and
/// catalog-backed radius defaults are deliberately deferred to the run path,
/// where a caller-supplied [`Context`] is available.
pub(crate) fn validate_constraint_dto(
    dto: &AccessConstraintDto,
    path: &str,
) -> Result<(), CliError> {
    lower_access_constraint(dto.clone(), path).map(drop)
}

// ── Grazing-degeneracy guard ─────────────────────────────────────────────────

/// A ground-anchored endpoint pinned to a body's surface (a `surface_point`
/// access endpoint or a comms ground station), described by its parent
/// body's canonical key and its distance from that body's center.
///
/// Used by [`check_grounded_endpoint_grazing`] to reject specs whose
/// endpoint sits exactly on (or inside) a blocking sphere.
pub(crate) struct GroundedEndpoint {
    /// Canonical (BodyRegistryKey) key of the parent body.
    pub body_key: BodyRegistryKey,
    /// Endpoint distance from the parent body's center, km.
    pub radius_from_center_km: f64,
    /// Human-readable endpoint description for error messages (names the
    /// JSON location and the altitude).
    pub label: String,
}

/// Describe a `surface_point` access endpoint for the grazing guard.
///
/// Returns `None` for non-surface endpoints. Surface bodies resolve against
/// the caller's context registry; an unknown identity fails loudly before
/// propagation. The radius mirrors the core `SurfacePoint` resolution:
/// registry body radius plus the endpoint altitude.
pub(crate) fn grounded_surface_endpoint(
    dto: &AccessEndpointDto,
    path: &str,
    ctx: &Context<'_>,
) -> Result<Option<GroundedEndpoint>, CliError> {
    let AccessEndpointDto::SurfacePoint { body, alt_km, .. } = dto else {
        return Ok(None);
    };
    let id = body_id(body.clone(), &format!("{path}/body"))?;
    let registry_body = ctx.bodies().get_by_key(&id).ok_or_else(|| {
        CliError::validation(format!(
            "surface point body '{}' not found in context body registry",
            id.as_str()
        ))
        .at(&format!("{path}/body"))
    })?;
    Ok(Some(GroundedEndpoint {
        body_key: registry_body.key.clone(),
        radius_from_center_km: registry_body.radius_km + alt_km,
        label: format!(
            "{path} (surface point on '{}' at alt_km {alt_km})",
            registry_body.key
        ),
    }))
}

/// Reject `occlusion` / `line_of_sight` constraints whose blocking sphere
/// reaches a ground-anchored endpoint on the same body.
///
/// When the endpoint sits exactly ON the blocking sphere (the default: a
/// zero-altitude ground point against its own parent body's registry
/// radius), the constraint's switching function is `g = 0` plus or minus
/// only floating-point rotation noise for the entire visible arc, and
/// `compute_access` requires strictly `g < 0` — the run silently returns
/// zero windows (exact rotations) or dozens of noise-fragmented slivers
/// (real SPICE rotations). An endpoint strictly INSIDE the sphere is
/// permanently blocked. Both are silently-wrong-output shapes, so they are
/// rejected here with an actionable message instead.
pub(crate) fn check_grounded_endpoint_grazing(
    constraint: &LoweredAccessConstraint,
    endpoints: &[GroundedEndpoint],
    path: &str,
    ctx: &Context<'_>,
) -> Result<(), CliError> {
    // Resolve the constraint's blocking spheres (canonical body key +
    // effective blocking radius) from the same caller context used by the
    // later access evaluation. Missing bodies fail loudly at this boundary.
    let blockers: Vec<(BodyRegistryKey, f64)> = match constraint {
        LoweredAccessConstraint::Occlusion {
            bodies,
            skimming_altitude_km,
        } => {
            let mut blockers = Vec::with_capacity(bodies.len());
            for body_key in bodies {
                let body = ctx.bodies().get_by_key(body_key).ok_or_else(|| {
                    CliError::validation(format!(
                        "occlusion body '{}' not found in context body registry",
                        body_key.as_str()
                    ))
                    .at(&format!("{path}/bodies"))
                })?;
                blockers.push((body.key.clone(), body.radius_km + skimming_altitude_km));
            }
            blockers
        }
        LoweredAccessConstraint::LineOfSight {
            body,
            body_radius_km,
            skimming_altitude_km,
        } => {
            let registry_body = ctx.bodies().get_by_key(body).ok_or_else(|| {
                CliError::validation(format!(
                    "line_of_sight body '{}' not found in context body registry",
                    body.as_str()
                ))
                .at(&format!("{path}/body"))
            })?;
            let radius_km = body_radius_km.unwrap_or(registry_body.radius_km);
            vec![(registry_body.key.clone(), radius_km + skimming_altitude_km)]
        }
        LoweredAccessConstraint::Range(_) | LoweredAccessConstraint::Elevation { .. } => {
            return Ok(());
        }
    };
    for endpoint in endpoints {
        for (body_key, blocking_radius_km) in &blockers {
            if body_key == &endpoint.body_key
                && endpoint.radius_from_center_km <= *blocking_radius_km
            {
                return Err(CliError::validation(format!(
                    "{} sits {} km from the center of '{body_key}', on or inside this \
                     constraint's blocking sphere ({blocking_radius_km} km): the switching \
                     function cannot go strictly negative there, so the search would silently \
                     return empty or noise-fragmented windows. Raise the endpoint altitude \
                     strictly above the blocking radius (alt_km > skimming_altitude_km for a \
                     same-body occluder) or remove '{body_key}' from this constraint",
                    endpoint.label, endpoint.radius_from_center_km
                ))
                .at(path));
            }
        }
    }
    Ok(())
}

/// Mirror of [`AccessPass`].
#[derive(Debug, Serialize)]
pub struct AccessWindowDto {
    /// Window start epoch (TDB seconds past J2000).
    pub start_epoch_et_s: f64,
    /// Window end epoch (TDB seconds past J2000).
    pub end_epoch_et_s: f64,
    /// Window duration (seconds).
    pub duration_s: f64,
    /// Epoch of closest approach within the window (TDB seconds past J2000).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub tca_epoch_et_s: Option<f64>,
    /// Observer-target range at closest approach (km).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub tca_range_km: Option<f64>,
    /// Maximum observed elevation over the window (radians), when defined by an
    /// elevation constraint.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub max_elevation_rad: Option<f64>,
    /// Observer endpoint identifier, when the observer resolves to a named body.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub observer_id: Option<String>,
    /// Target endpoint identifier, when the target resolves to a named body.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub target_id: Option<String>,
}

fn access_window_dto(w: &AccessPass) -> AccessWindowDto {
    AccessWindowDto {
        start_epoch_et_s: w.start_epoch_et(),
        end_epoch_et_s: w.end_epoch_et(),
        duration_s: w.duration_s(),
        tca_epoch_et_s: w.tca_epoch_et(),
        tca_range_km: w.tca_range_km(),
        max_elevation_rad: w.max_elevation_rad(),
        observer_id: w.observer_id().map(str::to_string),
        target_id: w.target_id().map(str::to_string),
    }
}

fn build_access_output(
    windows: &[AccessPass],
    projection: OutputProjection,
) -> Result<OperationOutput, CliError> {
    match projection {
        OutputProjection::CanonicalJson => Ok(OperationOutput::single(json!({
            "ok": true,
            "operation": "access",
            "window_count": windows.len(),
        }))),
        OutputProjection::NdjsonRows => windows
            .iter()
            .map(|window| serde_json::to_value(access_window_dto(window)).map_err(CliError::from))
            .collect::<Result<Vec<_>, _>>()
            .map(|rows| OperationOutput::row_stream(true, rows)),
    }
}

/// Deserialize, lower, run, and shape the `access` operation.
pub fn run_access(
    spec: Value,
    ctx: Context<'_>,
    _backend: Backend,
) -> Result<OperationOutput, CliError> {
    run_access_with_projection(spec, ctx, _backend, OutputProjection::CanonicalJson)
}

fn run_access_with_projection(
    spec: Value,
    ctx: Context<'_>,
    _backend: Backend,
    projection: OutputProjection,
) -> Result<OperationOutput, CliError> {
    let dto: AccessDto = deserialize_spec(spec)?;

    if dto.constraints.is_empty() {
        return Err(
            CliError::validation("access requires at least one constraint").at("/spec/constraints"),
        );
    }
    require_finite_positive_field(dto.sample_step_s, "sample_step_s", "/spec/sample_step_s")?;
    let budget = analysis_budget_into_core(dto.budget.clone(), "/spec/budget")?;
    let config = access_config_into_core_with_budget(dto.config.clone(), budget, "/spec/config")?;
    if let Some([start, end]) = dto.time_span_et_s {
        let sample_grid = SampleGrid::with_budget((start, end), dto.sample_step_s, budget)
            .map_err(|error| CliError::from(error).at("/spec/time_span_et_s"))?;
        let constraint_work = access_constraint_dto_work(&dto.constraints)?;
        budget
            .checked_total_work(&[
                ("samples", sample_grid.sample_count()),
                ("constraint leaf evaluations", constraint_work),
            ])
            .map_err(|error| CliError::from(error).at("/spec/time_span_et_s"))?;
    }
    let constraints = dto
        .constraints
        .into_iter()
        .enumerate()
        .map(|(index, constraint)| {
            lower_access_constraint(constraint, &format!("/spec/constraints/{index}"))
        })
        .collect::<Result<Vec<_>, _>>()?;

    // Reject grazing-degenerate endpoint/occluder pairings before doing any
    // (expensive) propagation: a ground endpoint on/inside a blocking sphere
    // yields silently empty or noise-fragmented windows.
    let grounded: Vec<GroundedEndpoint> = [
        grounded_surface_endpoint(&dto.observer, "/spec/observer", &ctx)?,
        grounded_surface_endpoint(&dto.target, "/spec/target", &ctx)?,
    ]
    .into_iter()
    .flatten()
    .collect();
    for (i, constraint) in constraints.iter().enumerate() {
        check_grounded_endpoint_grazing(
            constraint,
            &grounded,
            &format!("/spec/constraints/{i}"),
            &ctx,
        )?;
    }

    let (trajectory, scenario) =
        run_simulation_trajectory(dto.propagation, "/spec/propagation", ctx.clone())?;

    let observer = endpoint_into_core(dto.observer, &trajectory, "/spec/observer")?;
    let target = endpoint_into_core(dto.target, &trajectory, "/spec/target")?;
    let time_span = match dto.time_span_et_s {
        Some([start, end]) => (start, end),
        None => absolute_trajectory_span(&trajectory)?,
    };

    let source_frame = observer
        .output_frame(scenario.as_ref())
        .map_err(|error| CliError::from(error).at("/spec/observer"))?;
    let owned_constraints: Vec<Box<dyn AccessConstraint>> = constraints
        .into_iter()
        .enumerate()
        .map(|(i, constraint)| {
            resolve_lowered_constraint_into_core(
                constraint,
                Some(&source_frame),
                &format!("/spec/constraints/{i}"),
                &ctx,
            )
        })
        .collect::<Result<_, _>>()?;
    let constraint_refs: Vec<&dyn AccessConstraint> =
        owned_constraints.iter().map(|c| c.as_ref()).collect();

    let request = ScenarioAccessRequest {
        scenario,
        observer,
        target,
        time_span,
        sample_step_s: dto.sample_step_s,
        config,
    };

    let windows = AccessService::compute_with_budget(&request, &constraint_refs, budget, ctx)
        .map_err(CliError::from)?;
    build_access_output(&windows, projection)
}

// ── Sensor / FOV lowering (shared) ────────────────────────────────────────────

fn fov_into_core(dto: FovGeometryDto) -> FovGeometry {
    match dto {
        FovGeometryDto::Circular { half_angle_deg } => FovGeometry::Circular {
            half_angle_rad: half_angle_deg.to_radians(),
        },
        FovGeometryDto::Rectangular {
            cross_track_deg,
            along_track_deg,
        } => FovGeometry::Rectangular {
            cross_track_rad: cross_track_deg.to_radians(),
            along_track_rad: along_track_deg.to_radians(),
        },
    }
}

fn pointing_into_core(dto: Option<PointingModeDto>) -> PointingMode {
    match dto {
        None | Some(PointingModeDto::Nadir) => PointingMode::Nadir,
        Some(PointingModeDto::OffNadir {
            roll_deg,
            pitch_deg,
        }) => PointingMode::OffNadir {
            roll_rad: roll_deg.to_radians(),
            pitch_rad: pitch_deg.to_radians(),
        },
    }
}

/// Lower a [`SensorDto`] into a validated [`SensorSpec`].
fn sensor_into_core(dto: SensorDto, path: &str) -> Result<ValidatedSensorSpec, CliError> {
    let sensor = SensorSpec {
        id: dto.id,
        fov: fov_into_core(dto.fov),
        pointing: pointing_into_core(dto.pointing),
        constraints: Default::default(),
    };
    sensor.validate().map_err(|e| CliError::from(e).at(path))
}

// ── Coverage grid ─────────────────────────────────────────────────────────────

/// Lower a [`CoverageGridSpecDto`] into a validated [`CoverageGridSpec`].
fn coverage_grid_spec_into_core_with_budget(
    dto: CoverageGridSpecDto,
    budget: AnalysisBudget,
    path: &str,
) -> Result<CoverageGridSpec, CliError> {
    let spec = match dto {
        CoverageGridSpecDto::Global { resolution_deg } => CoverageGridSpec {
            lat_bounds_deg: [-90.0, 90.0],
            lon_bounds_deg: [-180.0, 180.0],
            resolution_deg,
        },
        CoverageGridSpecDto::Region {
            lat_min_deg,
            lat_max_deg,
            lon_min_deg,
            lon_max_deg,
            resolution_deg,
        } => CoverageGridSpec::region(
            lat_min_deg,
            lat_max_deg,
            lon_min_deg,
            lon_max_deg,
            resolution_deg,
        ),
    };
    Ok(spec
        .validate_with_budget(budget)
        .map_err(|e| CliError::from(e).at(path))?
        .into_inner())
}

/// Mirror of [`CoverageCell`].
#[derive(Debug, Serialize)]
pub struct CoverageCellDto {
    /// Cell-center latitude (degrees).
    pub lat_deg: f64,
    /// Cell-center longitude (degrees).
    pub lon_deg: f64,
    /// Number of covering passes over the cell.
    pub num_passes: u32,
    /// Total in-view dwell time across all passes (seconds).
    pub total_dwell_s: f64,
    /// Mean revisit interval between consecutive passes (seconds).
    pub mean_revisit_s: f64,
    /// Largest coverage gap between consecutive passes (seconds).
    pub max_gap_s: f64,
}

fn coverage_cell_dto(cell: &CoverageCell) -> CoverageCellDto {
    CoverageCellDto {
        lat_deg: cell.lat_deg,
        lon_deg: cell.lon_deg,
        num_passes: cell.num_passes,
        total_dwell_s: cell.total_dwell_s,
        mean_revisit_s: cell.mean_revisit_s,
        max_gap_s: cell.max_gap_s,
    }
}

/// Mirror of [`CoverageSummary`].
#[derive(Debug, Serialize)]
pub struct CoverageSummaryDto {
    /// Fraction of grid cells covered at least once (0..=1).
    pub coverage_fraction: f64,
    /// Mean revisit interval across all covered cells (seconds).
    pub mean_revisit_s: f64,
    /// Largest coverage gap across all covered cells (seconds).
    pub max_gap_s: f64,
    /// Total number of covering passes summed over all cells.
    pub total_passes: u32,
    /// Total number of cells in the grid.
    pub n_cells: usize,
    /// Number of cells covered at least once.
    pub n_covered_cells: usize,
}

fn coverage_summary_dto(s: &CoverageSummary) -> CoverageSummaryDto {
    CoverageSummaryDto {
        coverage_fraction: s.coverage_fraction,
        mean_revisit_s: s.mean_revisit_s,
        max_gap_s: s.max_gap_s,
        total_passes: s.total_passes,
        n_cells: s.n_cells,
        n_covered_cells: s.n_covered_cells,
    }
}

/// Build the `coverage-grid` output. Each grid cell becomes an ndjson row.
fn build_coverage_output(
    result: &CoverageResult,
    projection: OutputProjection,
) -> Result<OperationOutput, CliError> {
    match projection {
        OutputProjection::CanonicalJson => {
            let summary = serde_json::to_value(coverage_summary_dto(&result.summary))
                .map_err(CliError::from)?;
            Ok(OperationOutput::single(json!({
                "ok": true,
                "operation": "coverage-grid",
                "n_lat": result.n_lat,
                "n_lon": result.n_lon,
                "summary": summary,
            })))
        }
        OutputProjection::NdjsonRows => result
            .cells
            .iter()
            .map(|cell| serde_json::to_value(coverage_cell_dto(cell)).map_err(CliError::from))
            .collect::<Result<Vec<_>, _>>()
            .map(|rows| OperationOutput::row_stream(true, rows)),
    }
}

/// Deserialize, lower, run, and shape the `coverage-grid` operation.
pub fn run_coverage_grid(
    spec: Value,
    ctx: Context<'_>,
    _backend: Backend,
) -> Result<OperationOutput, CliError> {
    run_coverage_grid_with_projection(spec, ctx, _backend, OutputProjection::CanonicalJson)
}

fn run_coverage_grid_with_projection(
    spec: Value,
    ctx: Context<'_>,
    _backend: Backend,
    projection: OutputProjection,
) -> Result<OperationOutput, CliError> {
    let dto: CoverageGridDto = deserialize_spec(spec)?;

    let budget = analysis_budget_into_core(dto.budget.clone(), "/spec/budget")?;
    let sensor = sensor_into_core(dto.sensor, "/spec/sensor")?;
    let grid = coverage_grid_spec_into_core_with_budget(dto.grid, budget, "/spec/grid")?;
    require_finite_positive_field(dto.sample_step_s, "sample_step_s", "/spec/sample_step_s")?;
    let reference_body = match dto.reference_body {
        Some(name) => Some(body_id(name, "/spec/reference_body")?),
        None => None,
    };
    let time_span = dto.time_span_et_s.map(|[start, end]| (start, end));
    if let Some(span) = time_span {
        let sample_grid = SampleGrid::with_budget(span, dto.sample_step_s, budget)
            .map_err(|error| CliError::from(error).at("/spec/time_span_et_s"))?;
        let dimensions = grid
            .dimensions_with_budget(budget)
            .map_err(|error| CliError::from(error).at("/spec/grid"))?;
        budget
            .checked_total_work(&[
                ("samples", sample_grid.sample_count()),
                ("cells", dimensions.n_cells()),
                ("FOV and surface-horizon leaves", 2),
            ])
            .map_err(|error| CliError::from(error).at("/spec/time_span_et_s"))?;
    }

    let (trajectory, scenario) =
        run_simulation_trajectory(dto.propagation, "/spec/propagation", ctx.clone())?;

    let request = CoverageGridRequest {
        scenario,
        trajectory,
        sensor,
        reference_body,
        grid,
        time_span,
        sample_step_s: dto.sample_step_s,
    };

    let result = CoverageService::coverage_grid_with_budget(&request, budget, ctx)
        .map_err(CliError::from)?;
    build_coverage_output(&result, projection)
}

// ── Ground track ─────────────────────────────────────────────────────────────

/// Build the `ground-track` output. Each per-sample lat/lon/r triple becomes an
/// ndjson row.
fn build_ground_track_output(track: &GroundTrack, projection: OutputProjection) -> OperationOutput {
    let n = track.sc_lat.len();
    match projection {
        OutputProjection::CanonicalJson => OperationOutput::single(json!({
            "ok": true,
            "operation": "ground-track",
            "n_points": n,
            "lat_deg": track.sc_lat,
            "lon_deg": track.sc_lon,
            "r_km": track.sc_r,
        })),
        OutputProjection::NdjsonRows => OperationOutput::row_stream(
            true,
            (0..n)
                .map(|i| {
                    json!({
                        "i": i,
                        "lat_deg": track.sc_lat[i],
                        "lon_deg": track.sc_lon[i],
                        "r_km": track.sc_r[i],
                    })
                })
                .collect(),
        ),
    }
}

fn validate_ground_track_budget(
    propagation: &AnalysisPropagationDto,
    budget: AnalysisBudget,
) -> Result<(), CliError> {
    let sample_count = match &propagation.options.t_eval_s {
        TEvalDto::Explicit(samples) => samples.len(),
        TEvalDto::Linspace { num, .. } => *num,
    };
    budget
        .validate_sample_count(sample_count)
        .and_then(|()| {
            budget
                .checked_total_work(&[("ground-track samples", sample_count)])
                .map(|_| ())
        })
        .map_err(|error| CliError::from(error).at("/spec/propagation/options/t_eval_s"))
}

/// Deserialize, lower, run, and shape the `ground-track` operation.
pub fn run_ground_track(
    spec: Value,
    ctx: Context<'_>,
    _backend: Backend,
) -> Result<OperationOutput, CliError> {
    run_ground_track_with_projection(spec, ctx, _backend, OutputProjection::CanonicalJson)
}

fn run_ground_track_with_projection(
    spec: Value,
    ctx: Context<'_>,
    _backend: Backend,
    projection: OutputProjection,
) -> Result<OperationOutput, CliError> {
    let dto: GroundTrackDto = deserialize_spec(spec)?;
    let budget = analysis_budget_into_core(dto.budget.clone(), "/spec/budget")?;
    validate_ground_track_budget(&dto.propagation, budget)?;

    let reference_body = match dto.reference_body {
        Some(name) => Some(body_id(name, "/spec/reference_body")?),
        None => None,
    };

    let (trajectory, scenario) =
        run_simulation_trajectory(dto.propagation, "/spec/propagation", ctx.clone())?;

    let request = GroundTrackRequest {
        scenario,
        trajectory,
        reference_body,
    };

    let track =
        CoverageService::ground_track_with_budget(&request, budget, ctx).map_err(CliError::from)?;
    Ok(build_ground_track_output(&track, projection))
}

// ── Dispatch entry point ──────────────────────────────────────────────────────

/// Route an analysis operation by name.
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

/// Route an analysis operation while constructing only the selected output.
pub(crate) fn run_with_projection(
    operation: &str,
    spec: Value,
    ctx: Context<'_>,
    backend: Backend,
    projection: OutputProjection,
) -> Result<OperationOutput, CliError> {
    match operation {
        "access" => run_access_with_projection(spec, ctx, backend, projection),
        "coverage-grid" => run_coverage_grid_with_projection(spec, ctx, backend, projection),
        "ground-track" => run_ground_track_with_projection(spec, ctx, backend, projection),
        other => Err(CliError::unsupported(format!(
            "operation '{other}' is not an analysis operation"
        ))),
    }
}

// ── Validation ─────────────────────────────────────────────────────────────────

/// Validate an analysis spec by running the cheap part of the lowering chain
/// (deserialization + scenario / sensor / grid constructors) *without*
/// propagating or resolving the environment.
///
/// The propagation block's trajectory and the environment-resolution steps
/// require a live `Context` and the (expensive) propagation service, so they are
/// not exercised here — only the structural constructors that do not need a
/// backend.
pub fn validate(operation: &str, spec: Value) -> Result<(), CliError> {
    match operation {
        "access" => {
            let dto: AccessDto = deserialize_spec(spec)?;
            if dto.constraints.is_empty() {
                return Err(
                    CliError::validation("access requires at least one constraint")
                        .at("/spec/constraints"),
                );
            }
            require_finite_positive_field(
                dto.sample_step_s,
                "sample_step_s",
                "/spec/sample_step_s",
            )?;
            let budget = analysis_budget_into_core(dto.budget.clone(), "/spec/budget")?;
            access_config_into_core_with_budget(dto.config.clone(), budget, "/spec/config")?;
            if let Some([start, end]) = dto.time_span_et_s {
                let sample_grid = SampleGrid::with_budget((start, end), dto.sample_step_s, budget)
                    .map_err(|error| CliError::from(error).at("/spec/time_span_et_s"))?;
                let constraint_work = access_constraint_dto_work(&dto.constraints)?;
                budget
                    .checked_total_work(&[
                        ("samples", sample_grid.sample_count()),
                        ("constraint leaf evaluations", constraint_work),
                    ])
                    .map_err(|error| CliError::from(error).at("/spec/time_span_et_s"))?;
            }
            // Lower the scenario / options / spacecraft / state constructors.
            analysis_simulation_into_core(dto.propagation, "/spec/propagation")?;
            // Endpoint body ids canonicalize eagerly.
            validate_endpoint(&dto.observer, "/spec/observer")?;
            validate_endpoint(&dto.target, "/spec/target")?;
            // Catalog-independent validation only. Body membership, default
            // radii, and grazing checks require the run's explicit Context.
            for (i, constraint) in dto.constraints.iter().enumerate() {
                validate_constraint_dto(constraint, &format!("/spec/constraints/{i}"))?;
            }
            Ok(())
        }
        "coverage-grid" => {
            let dto: CoverageGridDto = deserialize_spec(spec)?;
            let budget = analysis_budget_into_core(dto.budget.clone(), "/spec/budget")?;
            sensor_into_core(dto.sensor, "/spec/sensor")?;
            let grid = coverage_grid_spec_into_core_with_budget(dto.grid, budget, "/spec/grid")?;
            require_finite_positive_field(
                dto.sample_step_s,
                "sample_step_s",
                "/spec/sample_step_s",
            )?;
            if let Some([start, end]) = dto.time_span_et_s {
                let sample_grid = SampleGrid::with_budget((start, end), dto.sample_step_s, budget)
                    .map_err(|error| CliError::from(error).at("/spec/time_span_et_s"))?;
                let dimensions = grid
                    .dimensions_with_budget(budget)
                    .map_err(|error| CliError::from(error).at("/spec/grid"))?;
                budget
                    .checked_total_work(&[
                        ("samples", sample_grid.sample_count()),
                        ("cells", dimensions.n_cells()),
                        ("FOV and surface-horizon leaves", 2),
                    ])
                    .map_err(|error| CliError::from(error).at("/spec/time_span_et_s"))?;
            }
            if let Some(name) = dto.reference_body {
                body_id(name, "/spec/reference_body")?;
            }
            analysis_simulation_into_core(dto.propagation, "/spec/propagation")?;
            Ok(())
        }
        "ground-track" => {
            let dto: GroundTrackDto = deserialize_spec(spec)?;
            let budget = analysis_budget_into_core(dto.budget.clone(), "/spec/budget")?;
            validate_ground_track_budget(&dto.propagation, budget)?;
            if let Some(name) = dto.reference_body {
                body_id(name, "/spec/reference_body")?;
            }
            analysis_simulation_into_core(dto.propagation, "/spec/propagation")?;
            Ok(())
        }
        other => Err(CliError::unsupported(format!(
            "operation '{other}' is not an analysis operation"
        ))),
    }
}

/// Validate an access endpoint's body id without a live context.
fn validate_endpoint(dto: &AccessEndpointDto, path: &str) -> Result<(), CliError> {
    match dto {
        AccessEndpointDto::Trajectory => Ok(()),
        AccessEndpointDto::Body { body } | AccessEndpointDto::SurfacePoint { body, .. } => {
            body_id(body.clone(), &format!("{path}/body")).map(|_| ())
        }
    }
}

// ── Examples ───────────────────────────────────────────────────────────────────

/// Canonical example envelopes for the analysis operations.
pub fn example(operation: &str) -> Option<Value> {
    match operation {
        "access" => Some(access_example()),
        "coverage-grid" => Some(coverage_grid_example()),
        "ground-track" => Some(ground_track_example()),
        _ => None,
    }
}

/// A LEO propagation block shared by the analysis (and comms) examples.
pub(crate) fn leo_propagation_block() -> Value {
    json!({
        "spacecraft": { "mass_kg": 500.0, "area_m2": 10.0, "cd": 2.2, "cr": 1.2 },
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
        },
        "options": {
            "t_eval_s": { "start": 0.0, "stop": 5400.0, "num": 181 },
            "integrator": {
                "method": "dop853", "order": 8, "rtol": 1e-9, "atol": 1e-9,
                "max_step": 60.0, "min_step": 1e-6, "max_steps": 100000
            }
        }
    })
}

fn access_example() -> Value {
    // Observer = the spacecraft trajectory (the ElevationConstraint
    // documents the observer as the spacecraft); target = a ground point
    // raised strictly above the Earth occluder's blocking sphere (a
    // zero-altitude point would sit exactly ON the sphere, which the
    // grazing guard rejects as silently-degenerate geometry).
    json!({
        "schema_version": "1",
        "operation": "access",
        "spec": {
            "propagation": leo_propagation_block(),
            "observer": { "type": "trajectory" },
            "target": {
                "type": "surface_point",
                "body": "earth",
                "lat_deg": 0.0,
                "lon_deg": 0.0,
                "alt_km": 0.5
            },
            "constraints": [
                { "type": "elevation", "lat_deg": 0.0, "lon_deg": 0.0, "alt_km": 0.5,
                  "min_elevation_deg": 5.0 },
                { "type": "occlusion", "bodies": ["earth"] }
            ],
            "sample_step_s": 30.0
        }
    })
}

fn coverage_grid_example() -> Value {
    json!({
        "schema_version": "1",
        "operation": "coverage-grid",
        "spec": {
            "propagation": leo_propagation_block(),
            "sensor": {
                "id": "cam",
                "fov": { "type": "circular", "half_angle_deg": 20.0 },
                "pointing": { "type": "nadir" }
            },
            "grid": {
                "type": "region",
                "lat_min_deg": -30.0, "lat_max_deg": 30.0,
                "lon_min_deg": -60.0, "lon_max_deg": 60.0,
                "resolution_deg": 5.0
            },
            "reference_body": "earth",
            "sample_step_s": 60.0
        }
    })
}

fn ground_track_example() -> Value {
    json!({
        "schema_version": "1",
        "operation": "ground-track",
        "spec": {
            "propagation": leo_propagation_block(),
            "reference_body": "earth"
        }
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    static TEST_SPICE: IdentitySpice = IdentitySpice;

    struct FailFrameSpice;

    impl native_core::environment::spice::SpiceBackend for FailFrameSpice {
        fn capabilities(&self) -> native_core::environment::spice::SpiceCapabilities {
            native_core::environment::spice::SpiceCapabilities::ALL
        }

        fn load_kernels(&self) -> native_core::runtime::errors::LeibnizResult<()> {
            Ok(())
        }

        fn validate_body_fixed_frame(
            &self,
            _body_name: &str,
        ) -> native_core::runtime::errors::LeibnizResult<String> {
            Err(native_core::runtime::errors::LeibnizError::runtime(
                "test frame infrastructure unavailable",
            ))
        }

        fn pxform(
            &self,
            _from: &str,
            _to: &str,
            _epoch_et: f64,
        ) -> native_core::runtime::errors::LeibnizResult<[[f64; 3]; 3]> {
            Err(native_core::runtime::errors::LeibnizError::runtime(
                "test frame infrastructure unavailable",
            ))
        }

        fn sxform(
            &self,
            _from: &str,
            _to: &str,
            _epoch_et: f64,
        ) -> native_core::runtime::errors::LeibnizResult<[[f64; 6]; 6]> {
            Err(native_core::runtime::errors::LeibnizError::runtime(
                "test frame infrastructure unavailable",
            ))
        }

        fn spkezr(
            &self,
            _target: &str,
            _epoch_et: f64,
            _frame: &str,
            _abcorr: &str,
            _observer: &str,
        ) -> native_core::runtime::errors::LeibnizResult<[f64; 6]> {
            Ok([0.0; 6])
        }
    }

    static FAIL_FRAME_SPICE: FailFrameSpice = FailFrameSpice;

    fn test_context() -> Context<'static> {
        Context::new(
            &TEST_SPICE,
            native_core::environment::bodies::global_body_registry(),
        )
    }

    fn constraint_into_core(
        dto: AccessConstraintDto,
        central_body: Option<&str>,
        path: &str,
    ) -> Result<Box<dyn AccessConstraint>, CliError> {
        let central_body = central_body
            .map(BodyRegistryKey::new)
            .transpose()
            .map_err(CliError::from)?;
        super::constraint_into_core(dto, central_body.as_ref(), path, &test_context())
    }

    fn check_grazing_in_spec(spec: Value) -> Result<(), CliError> {
        let dto: AccessDto = serde_json::from_value(spec).map_err(CliError::from)?;
        let ctx = test_context();
        let mut grounded = Vec::new();
        if let Some(endpoint) = grounded_surface_endpoint(&dto.observer, "/spec/observer", &ctx)? {
            grounded.push(endpoint);
        }
        if let Some(endpoint) = grounded_surface_endpoint(&dto.target, "/spec/target", &ctx)? {
            grounded.push(endpoint);
        }
        for (index, constraint) in dto.constraints.into_iter().enumerate() {
            let constraint =
                lower_access_constraint(constraint, &format!("/spec/constraints/{index}"))?;
            check_grounded_endpoint_grazing(
                &constraint,
                &grounded,
                &format!("/spec/constraints/{index}"),
                &ctx,
            )?;
        }
        Ok(())
    }

    fn access_spec() -> Value {
        access_example()["spec"].clone()
    }

    fn coverage_spec() -> Value {
        coverage_grid_example()["spec"].clone()
    }

    fn ground_track_spec() -> Value {
        ground_track_example()["spec"].clone()
    }

    #[test]
    fn access_example_validates() {
        validate("access", access_spec()).expect("access example should validate");
    }

    #[test]
    fn coverage_example_validates() {
        validate("coverage-grid", coverage_spec()).expect("coverage example should validate");
    }

    #[test]
    fn ground_track_budget_rejects_before_simulation_and_accepts_exact_declared_grid() {
        let mut low = ground_track_spec();
        low["budget"] = json!({ "max_samples": 180 });
        let ctx = Context::new(
            &FAIL_FRAME_SPICE,
            native_core::environment::bodies::global_body_registry(),
        );
        let error = run_ground_track(low, ctx, Backend::Full)
            .expect_err("the low ground-track budget must reject before propagation");
        assert_eq!(
            error.path.as_deref(),
            Some("/spec/propagation/options/t_eval_s")
        );

        let mut exact = ground_track_spec();
        exact["budget"] = json!({ "max_samples": 181 });
        validate("ground-track", exact)
            .expect("the exact declared ground-track sample budget must validate");
    }

    #[test]
    fn coverage_runtime_failure_is_not_serialized_as_zero_coverage() {
        let ctx = Context::new(
            &FAIL_FRAME_SPICE,
            native_core::environment::bodies::global_body_registry(),
        );
        let error = run_coverage_grid(coverage_spec(), ctx, Backend::Full).unwrap_err();
        assert!(
            error
                .message
                .contains("test frame infrastructure unavailable")
        );
    }

    #[test]
    fn coverage_completed_no_visibility_serializes_zero_coverage() {
        let mut spec = coverage_spec();
        spec["sensor"]["fov"]["half_angle_deg"] = json!(1.0);
        spec["grid"] = json!({
            "type": "region",
            "lat_min_deg": -1.0,
            "lat_max_deg": 1.0,
            "lon_min_deg": 179.0,
            "lon_max_deg": 180.0,
            "resolution_deg": 1.0
        });
        spec["time_span_et_s"] = json!([0.0, 60.0]);

        let canonical = run_coverage_grid(spec.clone(), test_context(), Backend::Full)
            .expect("canonical no-visibility coverage should succeed");
        assert!(canonical.rows.is_none());
        assert_eq!(canonical.json["operation"], "coverage-grid");

        let output = run_coverage_grid_with_projection(
            spec,
            test_context(),
            Backend::Full,
            OutputProjection::NdjsonRows,
        )
        .expect("valid no-visibility coverage should succeed");
        assert_eq!(output.json, json!({ "ok": true }));
        let rows = output
            .rows
            .expect("coverage output should contain cell rows");

        assert!(rows.iter().all(|row| row["num_passes"] == 0));
    }

    #[test]
    fn ground_track_example_validates() {
        validate("ground-track", ground_track_spec())
            .expect("ground-track example should validate");
    }

    #[test]
    fn access_requires_a_constraint() {
        let mut spec = access_spec();
        spec["constraints"] = json!([]);
        let err = validate("access", spec).expect_err("empty constraints must be rejected");
        assert_eq!(err.kind, crate::error::ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/constraints"));
    }

    #[test]
    fn coverage_rejects_bad_grid_resolution() {
        let mut spec = coverage_spec();
        spec["grid"]["resolution_deg"] = json!(0.0);
        let err = validate("coverage-grid", spec).expect_err("zero resolution must be rejected");
        assert_eq!(err.kind, crate::error::ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/grid"));
    }

    #[test]
    fn coverage_rejects_limit_plus_one_grid_cells() {
        let mut spec = coverage_spec();
        spec["grid"] = json!({
            "type": "region",
            "lat_min_deg": -62.5,
            "lat_max_deg": 62.5,
            "lon_min_deg": -62.5,
            "lon_max_deg": 62.625,
            "resolution_deg": 0.125
        });
        let err =
            validate("coverage-grid", spec).expect_err("a 1,001,000-cell grid must be rejected");
        assert_eq!(err.kind, crate::error::ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/grid"));
    }

    #[test]
    fn coverage_rejects_explicit_small_total_work_budget() {
        let mut spec = coverage_spec();
        spec["grid"] = json!({
            "type": "region",
            "lat_min_deg": -62.5,
            "lat_max_deg": 62.5,
            "lon_min_deg": -62.5,
            "lon_max_deg": 62.5,
            "resolution_deg": 0.125
        });
        spec["time_span_et_s"] = json!([0.0, 1_000.0]);
        spec["sample_step_s"] = json!(1.0);
        spec["budget"] = json!({ "max_total_work": 2_000_000_000_u64 });
        let err = validate("coverage-grid", spec)
            .expect_err("an explicit work cap below the checked request must be rejected");
        assert_eq!(err.kind, crate::error::ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/time_span_et_s"));
    }

    #[test]
    fn coverage_rejects_bad_sensor_half_angle() {
        let mut spec = coverage_spec();
        spec["sensor"]["fov"] = json!({ "type": "circular", "half_angle_deg": 0.0 });
        let err = validate("coverage-grid", spec).expect_err("zero half-angle must be rejected");
        assert_eq!(err.kind, crate::error::ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/sensor"));
    }

    #[test]
    fn access_rejects_invalid_and_unbounded_solver_controls() {
        let invalid = [
            AccessConfigDto {
                brent_tol_s: 0.0,
                brent_max_iter: 50,
                tca_tol_s: 1.0,
                tca_max_iter: 50,
            },
            AccessConfigDto {
                brent_tol_s: f64::NAN,
                brent_max_iter: 50,
                tca_tol_s: 1.0,
                tca_max_iter: 50,
            },
            AccessConfigDto {
                brent_tol_s: 1e-3,
                brent_max_iter: 50,
                tca_tol_s: f64::INFINITY,
                tca_max_iter: 50,
            },
            AccessConfigDto {
                brent_tol_s: 1e-3,
                brent_max_iter: native_core::analysis::budget::MAX_ACCESS_REFINEMENT_ITERATIONS + 1,
                tca_tol_s: 1.0,
                tca_max_iter: 50,
            },
        ];

        for config in invalid {
            let error = access_config_into_core(Some(config), "/spec/config")
                .expect_err("invalid access controls must not lower");
            assert_eq!(error.kind, crate::error::ErrorKind::Validation);
            assert_eq!(error.path.as_deref(), Some("/spec/config"));
        }
    }

    #[test]
    fn access_rejects_explicit_small_sample_budget() {
        let mut spec = access_spec();
        spec["time_span_et_s"] = json!([
            0.0,
            native_core::analysis::budget::MAX_ANALYSIS_SAMPLES as f64
        ]);
        spec["sample_step_s"] = json!(1.0);
        spec["budget"] = json!({ "max_samples": 250_000 });
        let err = validate("access", spec)
            .expect_err("an explicit sample cap below the request must reject before execution");
        assert_eq!(err.kind, crate::error::ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/time_span_et_s"));
    }

    #[test]
    fn default_budget_accepts_reference_access_and_coverage_profiles() {
        let mut access = access_spec();
        access["time_span_et_s"] = json!([0.0, 30.0 * 86_400.0]);
        access["sample_step_s"] = json!(10.0);
        validate("access", access).expect("30-day access at 10 seconds must validate by default");

        let mut coverage = coverage_spec();
        coverage["grid"] = json!({ "type": "global", "resolution_deg": 0.5 });
        coverage["time_span_et_s"] = json!([0.0, 30.0 * 86_400.0]);
        coverage["sample_step_s"] = json!(10.0);
        validate("coverage-grid", coverage)
            .expect("30-day global 0.5-degree coverage must validate by default");
    }

    #[test]
    fn explicit_budget_can_raise_a_default_grid_limit() {
        let mut spec = coverage_spec();
        spec["grid"] = json!({
            "type": "region",
            "lat_min_deg": -62.5,
            "lat_max_deg": 62.5,
            "lon_min_deg": -62.5,
            "lon_max_deg": 62.625,
            "resolution_deg": 0.125
        });
        spec["budget"] = json!({ "max_cells": 1_001_000 });
        validate("coverage-grid", spec)
            .expect("an explicit larger cell cap must reach the budgeted core validator");
    }

    #[test]
    fn zero_budget_override_is_rejected_at_the_budget_path() {
        let mut spec = access_spec();
        spec["budget"] = json!({ "max_samples": 0 });
        let error = validate("access", spec).expect_err("zero resource limits are invalid");
        assert_eq!(error.path.as_deref(), Some("/spec/budget"));
    }

    #[test]
    fn access_constraint_leaf_limit_is_identical_in_config_and_core() {
        let occluders = vec!["earth"; native_core::analysis::budget::MAX_OCCLUSION_BODIES];
        let mut exact = access_spec();
        exact["time_span_et_s"] = json!([0.0, 10.0]);
        exact["sample_step_s"] = json!(10.0);
        exact["constraints"] = json!([
            { "type": "occlusion", "bodies": occluders.clone() },
            { "type": "range", "max_km": 1_000.0 }
        ]);
        validate("access", exact.clone())
            .expect("3,999 occluders plus one leaf must meet the exact limit");

        exact["constraints"]
            .as_array_mut()
            .unwrap()
            .push(json!({ "type": "range", "max_km": 2_000.0 }));
        let error = validate("access", exact)
            .expect_err("3,999 occluders plus two leaves must exceed the limit");
        assert_eq!(error.path.as_deref(), Some("/spec/constraints"));
        assert!(error.message.contains("constraint leaf count 4001"));
    }

    #[test]
    fn access_lowers_range_and_elevation_constraints() {
        let range = constraint_into_core(
            AccessConstraintDto::Range { max_km: 1000.0 },
            None,
            "/spec/constraints/0",
        )
        .expect("range constraint should lower");
        assert_eq!(range.name(), "range");
        let elevation = constraint_into_core(
            AccessConstraintDto::Elevation {
                station_id: "s".into(),
                lat_deg: 10.0,
                lon_deg: 20.0,
                alt_km: 0.1,
                min_elevation_deg: 5.0,
                body: "earth".into(),
                body_radius_km: 6378.137,
            },
            Some("earth"),
            "/spec/constraints/1",
        )
        .expect("elevation constraint should lower");
        assert_eq!(elevation.name(), "elevation");
    }

    #[test]
    fn elevation_constraint_rejects_invalid_station_geometry() {
        // The station validator now runs during lowering, so invalid JSON
        // geometry fails at THIS constraint's pointer instead of silently
        // reaching `ElevationConstraint` with degenerate ENU geometry.
        // (`Box<dyn AccessConstraint>` is not `Debug`, so match on the Ok arm
        // rather than `expect_err`.)
        let lower = |lat_deg: f64, body_radius_km: f64, path: &str| {
            constraint_into_core(
                AccessConstraintDto::Elevation {
                    station_id: "s".into(),
                    lat_deg,
                    lon_deg: 20.0,
                    alt_km: 0.1,
                    min_elevation_deg: 5.0,
                    body: "earth".into(),
                    body_radius_km,
                },
                None,
                path,
            )
            .err()
            .map(|e| e.path)
        };

        // Out-of-range latitude, rejected at this constraint's pointer.
        assert_eq!(
            lower(100.0, 6378.137, "/spec/constraints/0"),
            Some(Some("/spec/constraints/0".to_string()))
        );
        // A non-positive body radius (site at the body center) is rejected too.
        assert_eq!(
            lower(10.0, 0.0, "/spec/constraints/2"),
            Some(Some("/spec/constraints/2".to_string()))
        );
    }

    /// MILESTONE KEY TEST (C2): the occlusion constraint round-trips through
    /// the JSON surface — it validates, lowers to the core constraint, and its
    /// structural error paths are rejected while catalog membership is
    /// deferred to lowering with an explicit context.
    #[test]
    fn occlusion_dto_roundtrip() {
        let mut spec = access_spec();
        spec["constraints"] = json!([{ "type": "occlusion", "bodies": ["earth", "moon"] }]);
        validate("access", spec.clone()).expect("occlusion access spec should validate");

        let occlusion = constraint_into_core(
            AccessConstraintDto::Occlusion {
                bodies: vec!["earth".into(), "moon".into()],
                skimming_altitude_km: 0.0,
            },
            Some("earth"),
            "/spec/constraints/0",
        )
        .expect("occlusion constraint should lower");
        assert_eq!(occlusion.name(), "occlusion");

        // deny_unknown_fields: a stray field inside the constraint object fails.
        let mut stray = spec.clone();
        stray["constraints"][0]["surprise"] = json!(1.0);
        let err = validate("access", stray).expect_err("unknown field must be rejected");
        assert_eq!(err.kind, crate::error::ErrorKind::Parse);

        // A canonical unknown identity is structurally valid, then fails when
        // lowered against a context that does not contain it.
        let mut unknown = spec.clone();
        unknown["constraints"][0]["bodies"] = json!(["krypton"]);
        validate("access", unknown).expect("static validation has no catalog context");
        let err = constraint_into_core(
            AccessConstraintDto::Occlusion {
                bodies: vec!["krypton".into()],
                skimming_altitude_km: 0.0,
            },
            Some("earth"),
            "/spec/constraints/0",
        )
        .map(|_| ())
        .expect_err("runtime lowering must resolve the caller context");
        assert_eq!(err.kind, crate::error::ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/constraints/0/bodies"));
        assert!(
            err.message.contains("krypton"),
            "message must name the unknown body: {}",
            err.message
        );

        // The trivially-true empty occluder list is core/bindings-only.
        let mut empty = spec;
        empty["constraints"][0]["bodies"] = json!([]);
        let err = validate("access", empty).expect_err("empty bodies must be rejected");
        assert_eq!(err.kind, crate::error::ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/constraints/0/bodies"));
        assert!(
            err.message.contains("occluding"),
            "message must mention the occluding-body requirement: {}",
            err.message
        );
    }

    #[test]
    fn line_of_sight_dto_lowers() {
        // A bare `{ "type": "line_of_sight" }` lowers using the serde defaults
        // (earth, registry radius, 0 km skim).
        let dto: AccessConstraintDto = serde_json::from_value(json!({ "type": "line_of_sight" }))
            .expect("defaults should deserialize");
        let los = constraint_into_core(dto, Some("earth"), "/spec/constraints/0")
            .expect("default line_of_sight should lower");
        assert_eq!(los.name(), "line_of_sight");

        // Non-positive explicit radius rejected, naming the field.
        for bad_radius in [0.0, -1.0] {
            let err = constraint_into_core(
                AccessConstraintDto::LineOfSight {
                    body: "earth".into(),
                    body_radius_km: Some(bad_radius),
                    skimming_altitude_km: 0.0,
                },
                None,
                "/spec/constraints/0",
            )
            .map(|_| ())
            .expect_err("non-positive body_radius_km must be rejected");
            assert_eq!(err.kind, crate::error::ErrorKind::Validation);
            assert_eq!(err.path.as_deref(), Some("/spec/constraints/0"));
            assert!(
                err.message.contains("body_radius_km"),
                "message must name the field: {}",
                err.message
            );
        }

        // Negative skimming altitude rejected, naming the field.
        let err = constraint_into_core(
            AccessConstraintDto::LineOfSight {
                body: "earth".into(),
                body_radius_km: Some(6378.137),
                skimming_altitude_km: -0.5,
            },
            None,
            "/spec/constraints/0",
        )
        .map(|_| ())
        .expect_err("negative skimming_altitude_km must be rejected");
        assert_eq!(err.kind, crate::error::ErrorKind::Validation);
        assert!(
            err.message.contains("skimming_altitude_km"),
            "message must name the field: {}",
            err.message
        );

        // The source frame is explicit domain authority, not an optional
        // central-body fallback.
        constraint_into_core(
            AccessConstraintDto::LineOfSight {
                body: "earth".into(),
                body_radius_km: Some(6378.137),
                skimming_altitude_km: 10.0,
            },
            Some("moon"),
            "/spec/constraints/0",
        )
        .expect("line_of_sight should lower with an explicit source frame");
        let error = constraint_into_core(
            AccessConstraintDto::LineOfSight {
                body: "earth".into(),
                body_radius_km: Some(6378.137),
                skimming_altitude_km: 10.0,
            },
            None,
            "/spec/constraints/0",
        )
        .map(|_| ())
        .expect_err("line_of_sight must reject absent source-frame authority");
        assert!(error.message.contains("explicit observer provider frame"));
    }

    /// Identity-rotation SPICE stub: body-fixed equals J2000, so the lowered
    /// line-of-sight switching function has a closed-form oracle.
    struct IdentitySpice;

    impl native_core::environment::spice::SpiceBackend for IdentitySpice {
        fn capabilities(&self) -> native_core::environment::spice::SpiceCapabilities {
            native_core::environment::spice::SpiceCapabilities::ALL
        }

        fn load_kernels(&self) -> native_core::runtime::errors::LeibnizResult<()> {
            Ok(())
        }
        fn validate_body_fixed_frame(
            &self,
            body_name: &str,
        ) -> native_core::runtime::errors::LeibnizResult<String> {
            Ok(format!("IAU_{}", body_name.to_ascii_uppercase()))
        }
        fn pxform(
            &self,
            _: &str,
            _: &str,
            _: f64,
        ) -> native_core::runtime::errors::LeibnizResult<[[f64; 3]; 3]> {
            Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
        }
        fn sxform(
            &self,
            _: &str,
            _: &str,
            _: f64,
        ) -> native_core::runtime::errors::LeibnizResult<[[f64; 6]; 6]> {
            let mut m = [[0.0; 6]; 6];
            for (i, row) in m.iter_mut().enumerate() {
                row[i] = 1.0;
            }
            Ok(m)
        }
        fn spkezr(
            &self,
            _: &str,
            _: f64,
            _: &str,
            _: &str,
            _: &str,
        ) -> native_core::runtime::errors::LeibnizResult<[f64; 6]> {
            Ok([0.0; 6])
        }
    }

    /// An omitted `body_radius_km` must resolve from the registry for the
    /// NAMED body — not silently fall back to an Earth-sized sphere. The
    /// oracle: a segment passing 3000 km from the Moon's center is CLEAR
    /// for the true lunar radius (1737.4 km) but BLOCKED by a phantom
    /// Earth radius (6378.137 km), so `g < 0` discriminates the fix.
    #[test]
    fn line_of_sight_resolves_registry_radius_when_omitted() {
        let spice = IdentitySpice;
        let bodies = native_core::environment::bodies::BodyRegistry::new();
        let ctx = native_core::runtime::context::Context::new(&spice, &bodies);

        // Segment from [3000, -1e5, 0] to [3000, +1e5, 0]: minimum distance
        // to the body center (origin under the identity rotation) is 3000 km.
        let observer = [3000.0, -1.0e5, 0.0, 0.0, 0.0, 0.0];
        let target = [3000.0, 1.0e5, 0.0, 0.0, 0.0, 0.0];

        let moon_dto: AccessConstraintDto =
            serde_json::from_value(json!({ "type": "line_of_sight", "body": "moon" }))
                .expect("moon line_of_sight should deserialize");
        let moon_los = constraint_into_core(moon_dto, Some("moon"), "/spec/constraints/0")
            .expect("moon line_of_sight should lower");
        let g_moon = moon_los
            .g(0.0, &observer, &target, &ctx)
            .expect("moon line-of-sight evaluation should succeed");
        assert!(
            g_moon < 0.0,
            "a 3000 km closest-approach segment must be CLEAR of the 1737.4 km \
             Moon; g = {g_moon} implies the phantom Earth-sized radius"
        );

        // Control: the same geometry against the earth default is blocked.
        let earth_dto: AccessConstraintDto =
            serde_json::from_value(json!({ "type": "line_of_sight" }))
                .expect("default line_of_sight should deserialize");
        let earth_los = constraint_into_core(earth_dto, Some("earth"), "/spec/constraints/0")
            .expect("default line_of_sight should lower");
        let g_earth = earth_los
            .g(0.0, &observer, &target, &ctx)
            .expect("earth line-of-sight evaluation should succeed");
        assert!(
            g_earth > 0.0,
            "the control segment must be BLOCKED by the 6378.137 km Earth, got g = {g_earth}"
        );
    }

    #[test]
    fn custom_body_constraints_resolve_from_caller_context() {
        use native_core::environment::bodies::{
            BodyRegistry, CustomBody, EphemerisSource, RegistrationPolicy,
        };

        let mut bodies = BodyRegistry::new();
        let probe_key = bodies
            .register_custom_body(
                CustomBody::new(
                    "Context Probe",
                    Some(9_345_678),
                    0.0,
                    100.0,
                    EphemerisSource::Spice,
                )
                .expect("custom body should be valid"),
                RegistrationPolicy::RejectExisting,
            )
            .expect("custom body should register");
        let spice = IdentitySpice;
        let ctx = Context::new(&spice, &bodies);

        let observer = [50.0, -200.0, 0.0, 0.0, 0.0, 0.0];
        let target = [50.0, 200.0, 0.0, 0.0, 0.0, 0.0];
        let los = super::constraint_into_core(
            AccessConstraintDto::LineOfSight {
                body: "context_probe".into(),
                body_radius_km: None,
                skimming_altitude_km: 0.0,
            },
            Some(&probe_key),
            "/spec/constraints/0",
            &ctx,
        )
        .expect("custom body radius should resolve from the caller context");
        assert!(
            los.g(0.0, &observer, &target, &ctx)
                .expect("custom-body line-of-sight evaluation should succeed")
                > 0.0,
            "the custom 100 km radius must block a segment passing at 50 km"
        );

        let occlusion = super::constraint_into_core(
            AccessConstraintDto::Occlusion {
                bodies: vec!["context_probe".into()],
                skimming_altitude_km: 0.0,
            },
            Some(&probe_key),
            "/spec/constraints/1",
            &ctx,
        )
        .expect("custom occluder should resolve from the caller context");
        assert_eq!(occlusion.name(), "occlusion");
    }

    /// An unknown / misspelled `line_of_sight` body must be rejected at
    /// runtime lowering: the core constraint fail-safes
    /// to +infinity on frame failures, which would render a typo as a
    /// silently empty window set at run time.
    #[test]
    fn line_of_sight_rejects_unknown_body() {
        // Direct lowering, radius omitted.
        let err = constraint_into_core(
            AccessConstraintDto::LineOfSight {
                body: "krypton".into(),
                body_radius_km: None,
                skimming_altitude_km: 0.0,
            },
            None,
            "/spec/constraints/0",
        )
        .map(|_| ())
        .expect_err("unknown line_of_sight body must be rejected");
        assert_eq!(err.kind, crate::error::ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/constraints/0/body"));
        assert!(
            err.message.contains("krypton"),
            "message must name the unknown body: {}",
            err.message
        );

        // A typo with an EXPLICIT radius is still rejected: the frame
        // transform would fail at every epoch regardless of the radius.
        let err = constraint_into_core(
            AccessConstraintDto::LineOfSight {
                body: "eargh".into(),
                body_radius_km: Some(6378.137),
                skimming_altitude_km: 0.0,
            },
            None,
            "/spec/constraints/0",
        )
        .map(|_| ())
        .expect_err("misspelled line_of_sight body must be rejected");
        assert_eq!(err.kind, crate::error::ErrorKind::Validation);
        assert!(
            err.message.contains("eargh"),
            "message must name the unknown body: {}",
            err.message
        );

        // Static validation canonicalizes the identity but cannot decide
        // membership without choosing a hidden registry.
        let mut spec = access_spec();
        spec["constraints"] = json!([{ "type": "line_of_sight", "body": "krypton" }]);
        validate("access", spec).expect("static validation has no catalog context");
    }

    /// Static validation accepts a canonical identity, while runtime lowering
    /// resolves it against the caller's context and fails loudly if absent.
    #[test]
    fn catalog_membership_is_deferred_to_runtime_context() {
        let mut spec = access_spec();
        spec["constraints"] = json!([{ "type": "occlusion", "bodies": ["not_a_body"] }]);
        validate("access", spec).expect("static validation has no catalog context");
        let err = constraint_into_core(
            AccessConstraintDto::Occlusion {
                bodies: vec!["not_a_body".into()],
                skimming_altitude_km: 0.0,
            },
            Some("earth"),
            "/spec/constraints/0",
        )
        .map(|_| ())
        .expect_err("runtime lowering must resolve the caller context");
        assert_eq!(err.kind, crate::error::ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/constraints/0/bodies"));
    }

    /// GRAZING GUARD: a zero-altitude surface point paired with an
    /// occlusion of its own parent body sits exactly ON the blocking
    /// sphere — the switching function is ~0 for the entire visible arc
    /// and the run silently returns empty or noise-fragmented windows, so
    /// runtime context-backed lowering must reject the pairing with an
    /// actionable error.
    #[test]
    fn grazing_surface_point_occlusion_rejected() {
        let mut spec = access_spec();
        spec["target"]["alt_km"] = json!(0.0);
        let err = check_grazing_in_spec(spec)
            .expect_err("zero-altitude surface point + same-body occlusion must be rejected");
        assert_eq!(err.kind, crate::error::ErrorKind::Validation);
        // The occlusion constraint is index 1 in the canonical example.
        assert_eq!(err.path.as_deref(), Some("/spec/constraints/1"));
        assert!(
            err.message.contains("blocking"),
            "message must explain the blocking-sphere degeneracy: {}",
            err.message
        );

        // A skimming altitude at or above the endpoint altitude is equally
        // degenerate (endpoint on/inside radius + skim).
        let mut spec = access_spec();
        spec["constraints"][1] =
            json!({ "type": "occlusion", "bodies": ["earth"], "skimming_altitude_km": 0.5 });
        let err = check_grazing_in_spec(spec)
            .expect_err("skimming altitude reaching the endpoint must be rejected");
        assert_eq!(err.kind, crate::error::ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/constraints/1"));

        // The same guard covers line_of_sight blocking spheres.
        let mut spec = access_spec();
        spec["constraints"][1] = json!({ "type": "line_of_sight", "skimming_altitude_km": 1.0 });
        let err = check_grazing_in_spec(spec)
            .expect_err("line_of_sight blocking sphere reaching the endpoint must be rejected");
        assert_eq!(err.kind, crate::error::ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/constraints/1"));

        // Control: a strictly-elevated endpoint against the plain occluder
        // passes (the canonical example, alt_km 0.5 vs skim 0).
        check_grazing_in_spec(access_spec())
            .expect("the elevated canonical example must pass the runtime guard");

        // Cross-body pairings are not degenerate: a Moon occluder never
        // grazes an Earth surface point.
        let mut spec = access_spec();
        spec["target"]["alt_km"] = json!(0.0);
        spec["constraints"][1] = json!({ "type": "occlusion", "bodies": ["moon"] });
        check_grazing_in_spec(spec).expect("a cross-body occluder must not trip the guard");
    }

    #[test]
    fn fov_lowering_converts_degrees_to_radians() {
        let fov = fov_into_core(FovGeometryDto::Circular {
            half_angle_deg: 90.0,
        });
        match fov {
            FovGeometry::Circular { half_angle_rad } => {
                assert!((half_angle_rad - std::f64::consts::FRAC_PI_2).abs() < 1e-12);
            }
            _ => panic!("expected circular fov"),
        }
    }

    #[test]
    fn coverage_global_grid_spans_full_body() {
        let grid = coverage_grid_spec_into_core_with_budget(
            CoverageGridSpecDto::Global {
                resolution_deg: 10.0,
            },
            AnalysisBudget::default(),
            "/spec/grid",
        )
        .expect("global grid should validate");
        assert_eq!(grid.lat_bounds_deg, [-90.0, 90.0]);
        assert_eq!(grid.lon_bounds_deg, [-180.0, 180.0]);
    }
}
