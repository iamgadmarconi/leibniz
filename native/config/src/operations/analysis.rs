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

use native_core::{
    analysis::{
        access::{
            AccessConfig, AccessConstraint, AccessEndpointSpec, AccessService, AccessWindow,
            ElevationConstraint, RangeConstraint, ScenarioAccessRequest,
        },
        coverage::{
            CoverageCell, CoverageGridRequest, CoverageGridSpec, CoverageResult, CoverageService,
            CoverageSummary, FovGeometry, GroundStationSpec, GroundTrack, GroundTrackRequest,
            PointingMode, SensorSpec,
        },
    },
    dynamics::{propagation::PropagationService, trajectory::Trajectory},
    mission::scenario::{BodyId, ScenarioSpec},
    runtime::{
        context::Context,
        validation::{Validatable, Validated},
    },
};
use std::sync::Arc;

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

fn access_config_into_core(dto: Option<AccessConfigDto>) -> AccessConfig {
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

/// Owned access constraint, boxed behind the trait object the service consumes.
fn constraint_into_core(dto: AccessConstraintDto) -> Box<dyn AccessConstraint> {
    match dto {
        AccessConstraintDto::Range { max_km } => Box::new(RangeConstraint::new(max_km)),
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
            Box::new(ElevationConstraint::new(&station))
        }
    }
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

    let (trajectory, scenario) = propagate_trajectory(dto.propagation, ctx)?;

    let observer = endpoint_into_core(dto.observer, &trajectory, "/spec/observer")?;
    let target = endpoint_into_core(dto.target, &trajectory, "/spec/target")?;
    let time_span = match dto.time_span_et_s {
        Some([start, end]) => (start, end),
        None => absolute_trajectory_span(&trajectory)?,
    };

    let owned_constraints: Vec<Box<dyn AccessConstraint>> = dto
        .constraints
        .into_iter()
        .map(constraint_into_core)
        .collect();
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
            // Lower the scenario / options / spacecraft / state constructors.
            analysis_propagation_into_core(dto.propagation, "/spec/propagation")?;
            // Endpoint body ids canonicalize eagerly.
            validate_endpoint(&dto.observer, "/spec/observer")?;
            validate_endpoint(&dto.target, "/spec/target")?;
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
    json!({
        "schema_version": "1",
        "operation": "access",
        "spec": {
            "propagation": leo_propagation_block(),
            "observer": {
                "type": "surface_point",
                "body": "earth",
                "lat_deg": 0.0,
                "lon_deg": 0.0,
                "alt_km": 0.0
            },
            "target": { "type": "trajectory" },
            "constraints": [
                { "type": "elevation", "lat_deg": 0.0, "lon_deg": 0.0, "min_elevation_deg": 5.0 }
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
        let range = constraint_into_core(AccessConstraintDto::Range { max_km: 1000.0 });
        assert_eq!(range.name(), "range");
        let elevation = constraint_into_core(AccessConstraintDto::Elevation {
            station_id: "s".into(),
            lat_deg: 10.0,
            lon_deg: 20.0,
            alt_km: 0.1,
            min_elevation_deg: 5.0,
            body: "earth".into(),
            body_radius_km: 6378.137,
        });
        assert_eq!(elevation.name(), "elevation");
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
