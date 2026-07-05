//! The analysis operations: `access`, `coverage-grid`, and `ground-track`.
//!
//! Recipe (mirrors `propagate` / transfers): deserialize the envelope spec into
//! a mirror DTO, lower the shared `propagation` block into a validated
//! [`PropagationRequest`] plus the validated scenario, run
//! [`PropagationService`] to obtain the trajectory, build the analysis request
//! from the trajectory + scenario through the core validated constructors, call
//! the analysis service, then shape the result into an [`OperationOutput`] from
//! the result type's public getters/fields.
//!
//! All three operations resolve real body ephemerides / rotations to prepare a
//! resolved environment, so they require a full SPICE backend; the analytic
//! `NullSpice` backend is rejected up front with an actionable message.

use std::sync::Arc;

use native_core::{
    analysis::{
        access::{
            AccessConfig, AccessConstraint, AccessEndpointSpec, AccessService, AccessWindow,
            ElevationConstraint, LineOfSightConstraint, OcclusionConstraint, RangeConstraint,
            ScenarioAccessRequest,
        },
        coverage::{
            CoverageCell, CoverageGridRequest, CoverageGridSpec, CoverageResult, CoverageService,
            CoverageSummary, FovGeometry, GroundStationSpec, GroundTrack, GroundTrackRequest,
            PointingMode, SensorSpec,
        },
    },
    dynamics::{propagation::PropagationService, trajectory::Trajectory},
    environment::{bodies::global_body_registry, frames::Frame},
    mission::scenario::{BodyId, ScenarioSpec},
    runtime::{
        context::Context,
        validation::{Validatable, Validated},
    },
};
use serde::Serialize;
use serde_json::{Value, json};

use crate::{
    dto::analysis::{
        AccessConfigDto, AccessConstraintDto, AccessDto, AccessEndpointDto, AnalysisPropagationDto,
        CoverageGridDto, CoverageGridSpecDto, FovGeometryDto, GroundTrackDto, PointingModeDto,
        SensorDto,
    },
    error::CliError,
    registry::{Backend, OperationOutput},
    translate::analysis_propagation_into_core,
};

// ── Backend guard ────────────────────────────────────────────────────────────

/// Reject the analytic backend for analysis operations, which resolve real body
/// ephemerides / rotations.
fn require_full_backend(operation: &str, backend: Backend) -> Result<(), CliError> {
    if backend.is_full() {
        return Ok(());
    }
    Err(CliError::config(format!(
        "operation '{operation}' resolves body ephemerides and rotations and requires a real \
         SPICE backend; the analytic backend cannot supply this. Pass --cspice <cspice-dll> \
         together with --kernels-dir (or set LEIBNIZ_KERNELS / LEIBNIZ_DATA)"
    ))
    .at("/spec"))
}

// ── Shared: run the propagation block ────────────────────────────────────────

/// Lower the shared `propagation` block, run it, and return the resulting
/// trajectory together with the validated scenario.
pub(crate) fn propagate_trajectory(
    dto: AnalysisPropagationDto,
    ctx: Context<'_>,
) -> Result<(Trajectory, Validated<ScenarioSpec>), CliError> {
    let (request, scenario) = analysis_propagation_into_core(dto, "/spec/propagation")?;
    let response = PropagationService::propagate(request, ctx).map_err(CliError::from)?;
    // `propagate` consumed the request (and with it the request's share of the
    // scenario), so this is the sole remaining handle: unwrapping the Arc
    // reclaims ownership without deep-copying the spec.
    Ok((response.trajectory, Arc::unwrap_or_clone(scenario)))
}

/// Absolute `[start_et, end_et]` span of a trajectory (scenario epoch + times).
///
/// # Errors
///
/// Returns a runtime [`CliError`] if the trajectory has no samples. The core
/// propagation service rejects `t_eval.len() < 2`, so a non-empty grid is the
/// established invariant; this guard turns any future violation (or an empty
/// runtime-accepted-steps grid) into a structured error instead of a panic.
pub(crate) fn absolute_trajectory_span(trajectory: &Trajectory) -> Result<(f64, f64), CliError> {
    let times = trajectory.times();
    let (Some(first), Some(last)) = (times.first(), times.last()) else {
        return Err(CliError::runtime(
            "propagated trajectory has no samples; cannot derive an access time span",
        )
        .at("/spec/propagation"));
    };
    let epoch = trajectory.metadata().epoch_et.unwrap_or(0.0);
    Ok((epoch + first, epoch + last))
}

// ── Access ──────────────────────────────────────────────────────────────────

fn body_id(name: String, path: &str) -> Result<BodyId, CliError> {
    BodyId::new(name).map_err(|e| CliError::from(e).at(path))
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

pub(crate) fn access_config_into_core(dto: Option<AccessConfigDto>) -> AccessConfig {
    match dto {
        None => AccessConfig::default(),
        Some(c) => AccessConfig {
            brent_tol_s: c.brent_tol_s,
            brent_max_iter: c.brent_max_iter,
            tca_tol_s: c.tca_tol_s,
            tca_max_iter: c.tca_max_iter,
        },
    }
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

/// Reject a non-finite or negative constraint field, naming it and its value
/// in the error.
fn require_finite_non_negative_field(value: f64, field: &str, path: &str) -> Result<(), CliError> {
    if !value.is_finite() || value < 0.0 {
        return Err(
            CliError::validation(format!("{field} must be finite and >= 0, got {value}")).at(path),
        );
    }
    Ok(())
}

/// Owned access constraint, boxed behind the trait object the service
/// consumes.
///
/// `central_body` is the scenario central body: the `line_of_sight` /
/// `occlusion` lowerings interpret the observer/target states in its J2000
/// frame (the core default assumes the occluding body *is* the state origin,
/// which is wrong as soon as the scenario is centered elsewhere; the bindings
/// inter-satellite path applies the same central-body-J2000 policy). When the
/// scenario has no central body the core defaults stand. `path` is the JSON
/// pointer of the constraint being lowered, attached to lowering errors.
pub(crate) fn constraint_into_core(
    dto: AccessConstraintDto,
    central_body: Option<&str>,
    path: &str,
) -> Result<Box<dyn AccessConstraint>, CliError> {
    match dto {
        AccessConstraintDto::Range { max_km } => Ok(Box::new(RangeConstraint::new(max_km))),
        AccessConstraintDto::Elevation {
            station_id,
            lat_deg,
            lon_deg,
            alt_km,
            min_elevation_deg,
            body,
            body_radius_km,
        } => {
            let station = GroundStationSpec::new(station_id, lat_deg, lon_deg)
                .with_altitude(alt_km)
                .with_min_elevation_deg(min_elevation_deg)
                .with_body(body, body_radius_km);
            // Validate the station geometry here so invalid JSON (e.g.
            // lat_deg 100 or a non-positive body_radius_km) is rejected at
            // this constraint's pointer instead of silently reaching
            // `ElevationConstraint` with degenerate ENU geometry.
            let station = station
                .validate()
                .map_err(|e| CliError::from(e).at(path))?
                .into_inner();
            Ok(Box::new(ElevationConstraint::new(&station)))
        }
        AccessConstraintDto::LineOfSight {
            body,
            body_radius_km,
            skimming_altitude_km,
        } => {
            // Resolve the body through the global registry exactly like the
            // occlusion arm: an unknown key would otherwise make the core
            // constraint's frame transform fail at every epoch, which the
            // fail-safe +infinity convention renders as a silently empty
            // window set instead of an error.
            let body_path = format!("{path}/body");
            let id = body_id(body, &body_path)?;
            let registry_body = global_body_registry().get(id.as_str()).ok_or_else(|| {
                CliError::validation(format!(
                    "line_of_sight body '{}' not found in registry",
                    id.as_str()
                ))
                .at(&body_path)
            })?;
            let body_radius_km = match body_radius_km {
                Some(radius) => {
                    require_finite_positive_field(radius, "body_radius_km", path)?;
                    radius
                }
                None => registry_body.radius_km,
            };
            require_finite_non_negative_field(skimming_altitude_km, "skimming_altitude_km", path)?;
            let mut constraint = LineOfSightConstraint::new(&registry_body.key, body_radius_km)
                .with_skimming_altitude(skimming_altitude_km);
            if let Some(name) = central_body {
                constraint = constraint.with_source_frame(Frame::body_j2000(name));
            }
            Ok(Box::new(constraint))
        }
        AccessConstraintDto::Occlusion {
            bodies,
            skimming_altitude_km,
        } => {
            let bodies_path = format!("{path}/bodies");
            if bodies.is_empty() {
                // The trivially-true empty form (never blocked) is a deliberate
                // core/bindings-only behavior; the JSON surface requires an
                // explicit occluder list.
                return Err(
                    CliError::validation("occlusion requires at least one occluding body")
                        .at(&bodies_path),
                );
            }
            require_finite_non_negative_field(skimming_altitude_km, "skimming_altitude_km", path)?;
            let ids: Vec<BodyId> = bodies
                .into_iter()
                .map(|name| body_id(name, &bodies_path))
                .collect::<Result<_, _>>()?;
            let mut constraint = OcclusionConstraint::new(&ids)
                .map_err(|e| CliError::from(e).at(&bodies_path))?
                .with_skimming_altitude(skimming_altitude_km);
            if let Some(name) = central_body {
                constraint = constraint.with_source_frame(Frame::body_j2000(name));
            }
            Ok(Box::new(constraint))
        }
    }
}

// ── Grazing-degeneracy guard ─────────────────────────────────────────────────

/// A ground-anchored endpoint pinned to a body's surface (a `surface_point`
/// access endpoint or a comms ground station), described by its parent
/// body's canonical key and its distance from that body's center.
///
/// Used by [`check_grounded_endpoint_grazing`] to reject specs whose
/// endpoint sits exactly on (or inside) a blocking sphere.
pub(crate) struct GroundedEndpoint {
    /// Canonical (BodyId) key of the parent body.
    pub body_key: String,
    /// Endpoint distance from the parent body's center, km.
    pub radius_from_center_km: f64,
    /// Human-readable endpoint description for error messages (names the
    /// JSON location and the altitude).
    pub label: String,
}

/// Describe a `surface_point` access endpoint for the grazing guard.
///
/// Returns `None` for non-surface endpoints and for bodies that do not
/// resolve in the global registry (the guard is best-effort; endpoint
/// resolution errors surface through the normal lowering). The radius
/// mirrors the core `SurfacePoint` resolution: registry body radius plus
/// the endpoint altitude.
pub(crate) fn grounded_surface_endpoint(
    dto: &AccessEndpointDto,
    path: &str,
) -> Option<GroundedEndpoint> {
    let AccessEndpointDto::SurfacePoint { body, alt_km, .. } = dto else {
        return None;
    };
    let id = BodyId::new(body.clone()).ok()?;
    let registry_body = global_body_registry().get(id.as_str())?;
    Some(GroundedEndpoint {
        body_key: registry_body.key.clone(),
        radius_from_center_km: registry_body.radius_km + alt_km,
        label: format!(
            "{path} (surface point on '{}' at alt_km {alt_km})",
            registry_body.key
        ),
    })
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
    constraint: &AccessConstraintDto,
    endpoints: &[GroundedEndpoint],
    path: &str,
) -> Result<(), CliError> {
    // Resolve the constraint's blocking spheres (canonical body key +
    // effective blocking radius). Unresolvable bodies are skipped here:
    // the lowering itself rejects them with the proper error.
    let blockers: Vec<(String, f64)> = match constraint {
        AccessConstraintDto::Occlusion {
            bodies,
            skimming_altitude_km,
        } => bodies
            .iter()
            .filter_map(|name| {
                let id = BodyId::new(name.clone()).ok()?;
                let body = global_body_registry().get(id.as_str())?;
                Some((body.key.clone(), body.radius_km + skimming_altitude_km))
            })
            .collect(),
        AccessConstraintDto::LineOfSight {
            body,
            body_radius_km,
            skimming_altitude_km,
        } => {
            let Some(id) = BodyId::new(body.clone()).ok() else {
                return Ok(());
            };
            let radius_km = match body_radius_km {
                Some(radius) => *radius,
                None => match global_body_registry().get(id.as_str()) {
                    Some(body) => body.radius_km,
                    None => return Ok(()),
                },
            };
            vec![(id.as_str().to_string(), radius_km + skimming_altitude_km)]
        }
        AccessConstraintDto::Range { .. } | AccessConstraintDto::Elevation { .. } => {
            return Ok(());
        }
    };
    for endpoint in endpoints {
        for (body_key, blocking_radius_km) in &blockers {
            if *body_key == endpoint.body_key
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

/// Mirror of [`AccessWindow`].
#[derive(Debug, Serialize)]
pub struct AccessWindowDto {
    /// Window start epoch (TDB seconds past J2000).
    pub start_epoch_et_s: f64,
    /// Window end epoch (TDB seconds past J2000).
    pub end_epoch_et_s: f64,
    /// Window duration (seconds).
    pub duration_s: f64,
    /// Epoch of closest approach within the window (TDB seconds past J2000).
    pub tca_epoch_et_s: f64,
    /// Observer-target range at closest approach (km).
    pub tca_range_km: f64,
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

fn access_window_dto(w: &AccessWindow) -> AccessWindowDto {
    AccessWindowDto {
        start_epoch_et_s: w.start_epoch_et,
        end_epoch_et_s: w.end_epoch_et,
        duration_s: w.duration_s,
        tca_epoch_et_s: w.tca_epoch_et,
        tca_range_km: w.tca_range_km,
        max_elevation_rad: w.max_elevation_rad,
        observer_id: w.observer_id.clone(),
        target_id: w.target_id.clone(),
    }
}

fn build_access_output(windows: &[AccessWindow]) -> Result<OperationOutput, CliError> {
    let rows: Vec<Value> = windows
        .iter()
        .map(|w| serde_json::to_value(access_window_dto(w)).map_err(CliError::from))
        .collect::<Result<_, _>>()?;
    // The per-window array is surfaced through `OperationOutput.rows` (for
    // ndjson); the top-level json carries only the count, mirroring the
    // transfer-porkchop / tisserand row convention (no duplicated vector).
    let json = json!({
        "ok": true,
        "operation": "access",
        "window_count": windows.len(),
    });
    Ok(OperationOutput {
        json,
        rows: Some(rows),
    })
}

/// Deserialize, lower, run, and shape the `access` operation.
pub fn run_access(
    spec: Value,
    ctx: Context<'_>,
    backend: Backend,
) -> Result<OperationOutput, CliError> {
    require_full_backend("access", backend)?;
    let dto: AccessDto = serde_json::from_value(spec).map_err(|e| CliError::from(e).at("/spec"))?;

    if dto.constraints.is_empty() {
        return Err(
            CliError::validation("access requires at least one constraint").at("/spec/constraints"),
        );
    }

    // Reject grazing-degenerate endpoint/occluder pairings before doing any
    // (expensive) propagation: a ground endpoint on/inside a blocking sphere
    // yields silently empty or noise-fragmented windows.
    let grounded: Vec<GroundedEndpoint> = [
        grounded_surface_endpoint(&dto.observer, "/spec/observer"),
        grounded_surface_endpoint(&dto.target, "/spec/target"),
    ]
    .into_iter()
    .flatten()
    .collect();
    for (i, constraint) in dto.constraints.iter().enumerate() {
        check_grounded_endpoint_grazing(constraint, &grounded, &format!("/spec/constraints/{i}"))?;
    }

    let (trajectory, scenario) = propagate_trajectory(dto.propagation, ctx)?;

    let observer = endpoint_into_core(dto.observer, &trajectory, "/spec/observer")?;
    let target = endpoint_into_core(dto.target, &trajectory, "/spec/target")?;
    let time_span = match dto.time_span_et_s {
        Some([start, end]) => (start, end),
        None => absolute_trajectory_span(&trajectory)?,
    };

    // Extract the central-body name before `scenario` moves into the
    // request: the constraint lowering needs it for default source frames.
    let central: Option<String> = scenario
        .central_body()
        .map(|body| body.as_str().to_string());
    let owned_constraints: Vec<Box<dyn AccessConstraint>> = dto
        .constraints
        .into_iter()
        .enumerate()
        .map(|(i, c)| {
            constraint_into_core(c, central.as_deref(), &format!("/spec/constraints/{i}"))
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
        config: access_config_into_core(dto.config),
    };

    let windows =
        AccessService::compute(&request, &constraint_refs, ctx).map_err(CliError::from)?;
    build_access_output(&windows)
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
fn sensor_into_core(dto: SensorDto, path: &str) -> Result<SensorSpec, CliError> {
    let sensor = SensorSpec {
        id: dto.id,
        fov: fov_into_core(dto.fov),
        pointing: pointing_into_core(dto.pointing),
        constraints: Default::default(),
    };
    Ok(sensor
        .validate()
        .map_err(|e| CliError::from(e).at(path))?
        .into_inner())
}

// ── Coverage grid ─────────────────────────────────────────────────────────────

/// Lower a [`CoverageGridSpecDto`] into a validated [`CoverageGridSpec`].
fn coverage_grid_spec_into_core(
    dto: CoverageGridSpecDto,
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
        .validate()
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
fn build_coverage_output(result: &CoverageResult) -> Result<OperationOutput, CliError> {
    let rows: Vec<Value> = result
        .cells
        .iter()
        .map(|c| serde_json::to_value(coverage_cell_dto(c)).map_err(CliError::from))
        .collect::<Result<_, _>>()?;
    let summary =
        serde_json::to_value(coverage_summary_dto(&result.summary)).map_err(CliError::from)?;
    // Cells go through `OperationOutput.rows`; the top-level json keeps the grid
    // dimensions and summary (no duplicated cell vector).
    let json = json!({
        "ok": true,
        "operation": "coverage-grid",
        "n_lat": result.n_lat,
        "n_lon": result.n_lon,
        "summary": summary,
    });
    Ok(OperationOutput {
        json,
        rows: Some(rows),
    })
}

/// Deserialize, lower, run, and shape the `coverage-grid` operation.
pub fn run_coverage_grid(
    spec: Value,
    ctx: Context<'_>,
    backend: Backend,
) -> Result<OperationOutput, CliError> {
    require_full_backend("coverage-grid", backend)?;
    let dto: CoverageGridDto =
        serde_json::from_value(spec).map_err(|e| CliError::from(e).at("/spec"))?;

    let sensor = sensor_into_core(dto.sensor, "/spec/sensor")?;
    let grid = coverage_grid_spec_into_core(dto.grid, "/spec/grid")?;
    let reference_body = match dto.reference_body {
        Some(name) => Some(body_id(name, "/spec/reference_body")?),
        None => None,
    };
    let time_span = dto.time_span_et_s.map(|[start, end]| (start, end));

    let (trajectory, scenario) = propagate_trajectory(dto.propagation, ctx)?;

    let request = CoverageGridRequest {
        scenario,
        trajectory,
        sensor,
        reference_body,
        grid,
        time_span,
        sample_step_s: dto.sample_step_s,
    };

    let result = CoverageService::coverage_grid(&request, ctx).map_err(CliError::from)?;
    build_coverage_output(&result)
}

// ── Ground track ─────────────────────────────────────────────────────────────

/// Build the `ground-track` output. Each per-sample lat/lon/r triple becomes an
/// ndjson row.
fn build_ground_track_output(track: &GroundTrack) -> Result<OperationOutput, CliError> {
    let n = track.sc_lat.len();
    let mut rows = Vec::with_capacity(n);
    for i in 0..n {
        rows.push(json!({
            "i": i,
            "lat_deg": track.sc_lat[i],
            "lon_deg": track.sc_lon[i],
            "r_km": track.sc_r[i],
        }));
    }
    let json = json!({
        "ok": true,
        "operation": "ground-track",
        "n_points": n,
        "lat_deg": track.sc_lat,
        "lon_deg": track.sc_lon,
        "r_km": track.sc_r,
    });
    Ok(OperationOutput {
        json,
        rows: Some(rows),
    })
}

/// Deserialize, lower, run, and shape the `ground-track` operation.
pub fn run_ground_track(
    spec: Value,
    ctx: Context<'_>,
    backend: Backend,
) -> Result<OperationOutput, CliError> {
    require_full_backend("ground-track", backend)?;
    let dto: GroundTrackDto =
        serde_json::from_value(spec).map_err(|e| CliError::from(e).at("/spec"))?;

    let reference_body = match dto.reference_body {
        Some(name) => Some(body_id(name, "/spec/reference_body")?),
        None => None,
    };

    let (trajectory, scenario) = propagate_trajectory(dto.propagation, ctx)?;

    let request = GroundTrackRequest {
        scenario,
        trajectory,
        reference_body,
    };

    let track = CoverageService::ground_track(&request, ctx).map_err(CliError::from)?;
    build_ground_track_output(&track)
}

// ── Dispatch entry point ──────────────────────────────────────────────────────

/// Route an analysis operation by name.
pub fn run(
    operation: &str,
    spec: Value,
    ctx: Context<'_>,
    backend: Backend,
) -> Result<OperationOutput, CliError> {
    match operation {
        "access" => run_access(spec, ctx, backend),
        "coverage-grid" => run_coverage_grid(spec, ctx, backend),
        "ground-track" => run_ground_track(spec, ctx, backend),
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
            let dto: AccessDto =
                serde_json::from_value(spec).map_err(|e| CliError::from(e).at("/spec"))?;
            if dto.constraints.is_empty() {
                return Err(
                    CliError::validation("access requires at least one constraint")
                        .at("/spec/constraints"),
                );
            }
            // The constraint lowering only needs the central-body *name*, so it
            // reads the raw DTO field (no Context: `OcclusionConstraint::new`
            // touches only the global body registry).
            let central: Option<String> = dto.propagation.scenario.central_body.clone();
            // Lower the scenario / options / spacecraft / state constructors.
            analysis_propagation_into_core(dto.propagation, "/spec/propagation")?;
            // Endpoint body ids canonicalize eagerly.
            validate_endpoint(&dto.observer, "/spec/observer")?;
            validate_endpoint(&dto.target, "/spec/target")?;
            // Reject grazing-degenerate endpoint/occluder pairings (a ground
            // endpoint on/inside a blocking sphere yields silently empty or
            // noise-fragmented windows at run time).
            let grounded: Vec<GroundedEndpoint> = [
                grounded_surface_endpoint(&dto.observer, "/spec/observer"),
                grounded_surface_endpoint(&dto.target, "/spec/target"),
            ]
            .into_iter()
            .flatten()
            .collect();
            for (i, constraint) in dto.constraints.iter().enumerate() {
                check_grounded_endpoint_grazing(
                    constraint,
                    &grounded,
                    &format!("/spec/constraints/{i}"),
                )?;
            }
            // Cheaply lower every constraint so unknown-registry-body and
            // empty-occluder-list errors surface at validate time.
            for (i, constraint) in dto.constraints.into_iter().enumerate() {
                constraint_into_core(
                    constraint,
                    central.as_deref(),
                    &format!("/spec/constraints/{i}"),
                )?;
            }
            Ok(())
        }
        "coverage-grid" => {
            let dto: CoverageGridDto =
                serde_json::from_value(spec).map_err(|e| CliError::from(e).at("/spec"))?;
            sensor_into_core(dto.sensor, "/spec/sensor")?;
            coverage_grid_spec_into_core(dto.grid, "/spec/grid")?;
            if let Some(name) = dto.reference_body {
                body_id(name, "/spec/reference_body")?;
            }
            analysis_propagation_into_core(dto.propagation, "/spec/propagation")?;
            Ok(())
        }
        "ground-track" => {
            let dto: GroundTrackDto =
                serde_json::from_value(spec).map_err(|e| CliError::from(e).at("/spec"))?;
            if let Some(name) = dto.reference_body {
                body_id(name, "/spec/reference_body")?;
            }
            analysis_propagation_into_core(dto.propagation, "/spec/propagation")?;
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
    fn coverage_rejects_bad_sensor_half_angle() {
        let mut spec = coverage_spec();
        spec["sensor"]["fov"] = json!({ "type": "circular", "half_angle_deg": 0.0 });
        let err = validate("coverage-grid", spec).expect_err("zero half-angle must be rejected");
        assert_eq!(err.kind, crate::error::ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/sensor"));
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
            None,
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
    /// error paths (unknown field, unknown registry body, empty occluder list)
    /// are rejected with the documented kinds and paths.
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
            None,
            "/spec/constraints/0",
        )
        .expect("occlusion constraint should lower");
        assert_eq!(occlusion.name(), "occlusion");

        // deny_unknown_fields: a stray field inside the constraint object fails.
        let mut stray = spec.clone();
        stray["constraints"][0]["surprise"] = json!(1.0);
        let err = validate("access", stray).expect_err("unknown field must be rejected");
        assert_eq!(err.kind, crate::error::ErrorKind::Parse);

        // Unknown registry body fails with the name in the message.
        let mut unknown = spec.clone();
        unknown["constraints"][0]["bodies"] = json!(["krypton"]);
        let err = validate("access", unknown).expect_err("unknown body must be rejected");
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
        let los = constraint_into_core(dto, None, "/spec/constraints/0")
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

        // The central-body source-frame override is structural: both Some and
        // None lower successfully (geometric correctness is covered by the
        // core constraint tests).
        for central in [Some("moon"), None] {
            constraint_into_core(
                AccessConstraintDto::LineOfSight {
                    body: "earth".into(),
                    body_radius_km: Some(6378.137),
                    skimming_altitude_km: 10.0,
                },
                central,
                "/spec/constraints/0",
            )
            .expect("line_of_sight should lower with and without a central body");
        }
    }

    /// Identity-rotation SPICE stub: body-fixed equals J2000, so the lowered
    /// line-of-sight switching function has a closed-form oracle.
    struct IdentitySpice;

    impl native_core::environment::spice::SpiceBackend for IdentitySpice {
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
        let moon_los = constraint_into_core(moon_dto, None, "/spec/constraints/0")
            .expect("moon line_of_sight should lower");
        let g_moon = moon_los.g(0.0, &observer, &target, &ctx);
        assert!(
            g_moon < 0.0,
            "a 3000 km closest-approach segment must be CLEAR of the 1737.4 km \
             Moon; g = {g_moon} implies the phantom Earth-sized radius"
        );

        // Control: the same geometry against the earth default is blocked.
        let earth_dto: AccessConstraintDto =
            serde_json::from_value(json!({ "type": "line_of_sight" }))
                .expect("default line_of_sight should deserialize");
        let earth_los = constraint_into_core(earth_dto, None, "/spec/constraints/0")
            .expect("default line_of_sight should lower");
        let g_earth = earth_los.g(0.0, &observer, &target, &ctx);
        assert!(
            g_earth > 0.0,
            "the control segment must be BLOCKED by the 6378.137 km Earth, got g = {g_earth}"
        );
    }

    /// An unknown / misspelled `line_of_sight` body must be rejected at
    /// lowering (and hence validate) time: the core constraint fail-safes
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

        // And the same protection holds through the full validate chain,
        // mirroring validate_surfaces_constraint_errors for occlusion.
        let mut spec = access_spec();
        spec["constraints"] = json!([{ "type": "line_of_sight", "body": "krypton" }]);
        let err = validate("access", spec).expect_err("validate must lower line_of_sight");
        assert_eq!(err.kind, crate::error::ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/constraints/0/body"));
    }

    /// `validate()` lowers constraints (not just `run`): an occlusion
    /// constraint naming an unknown body must fail at validate time.
    #[test]
    fn validate_surfaces_constraint_errors() {
        let mut spec = access_spec();
        spec["constraints"] = json!([{ "type": "occlusion", "bodies": ["not_a_body"] }]);
        let err = validate("access", spec).expect_err("validate must lower constraints");
        assert_eq!(err.kind, crate::error::ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/constraints/0/bodies"));
    }

    /// GRAZING GUARD: a zero-altitude surface point paired with an
    /// occlusion of its own parent body sits exactly ON the blocking
    /// sphere — the switching function is ~0 for the entire visible arc
    /// and the run silently returns empty or noise-fragmented windows, so
    /// validate must reject the pairing with an actionable error.
    #[test]
    fn grazing_surface_point_occlusion_rejected() {
        let mut spec = access_spec();
        spec["target"]["alt_km"] = json!(0.0);
        let err = validate("access", spec)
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
        let err = validate("access", spec)
            .expect_err("skimming altitude reaching the endpoint must be rejected");
        assert_eq!(err.kind, crate::error::ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/constraints/1"));

        // The same guard covers line_of_sight blocking spheres.
        let mut spec = access_spec();
        spec["constraints"][1] = json!({ "type": "line_of_sight", "skimming_altitude_km": 1.0 });
        let err = validate("access", spec)
            .expect_err("line_of_sight blocking sphere reaching the endpoint must be rejected");
        assert_eq!(err.kind, crate::error::ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/constraints/1"));

        // Control: a strictly-elevated endpoint against the plain occluder
        // passes (the canonical example, alt_km 0.5 vs skim 0).
        validate("access", access_spec()).expect("the elevated canonical example must validate");

        // Cross-body pairings are not degenerate: a Moon occluder never
        // grazes an Earth surface point.
        let mut spec = access_spec();
        spec["target"]["alt_km"] = json!(0.0);
        spec["constraints"][1] = json!({ "type": "occlusion", "bodies": ["moon"] });
        validate("access", spec).expect("a cross-body occluder must not trip the guard");
    }

    #[test]
    fn analytic_backend_is_rejected_for_analysis() {
        for op in ["access", "coverage-grid", "ground-track"] {
            let err = require_full_backend(op, Backend::AnalyticOnly)
                .expect_err("analytic backend must be rejected");
            assert_eq!(err.kind, crate::error::ErrorKind::Config);
        }
        for op in ["access", "coverage-grid", "ground-track"] {
            require_full_backend(op, Backend::Full).expect("full backend must be accepted");
        }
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
        let grid = coverage_grid_spec_into_core(
            CoverageGridSpecDto::Global {
                resolution_deg: 10.0,
            },
            "/spec/grid",
        )
        .expect("global grid should validate");
        assert_eq!(grid.lat_bounds_deg, [-90.0, 90.0]);
        assert_eq!(grid.lon_bounds_deg, [-180.0, 180.0]);
    }
}
