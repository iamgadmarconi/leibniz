//! The `transfer-*` operations: Lambert, porkchop, flyby, Tisserand, and MGA
//! sequence enumeration.
//!
//! Recipe (mirrors `propagate`): deserialize the envelope spec into a
//! [`TransferDto`], lower it into core types through the core's *validated*
//! constructors, call the core service, then shape the result into an
//! [`OperationOutput`] by reading the result type's public getters/fields.
//!
//! Lambert is fully analytic and routes straight through
//! [`LambertService::solve`]. The other strategies are named-body lookups that
//! require a real SPICE backend for ephemerides; they go through
//! [`TransferService::prepare_with_context`] + [`TransferService::run`]. MGA
//! sequence enumeration is purely combinatorial (it only reads the body
//! registry) and so runs under the analytic backend.

use native_core::{
    dynamics::transfers::{
        LambertRequest, LambertService, LambertSolution, LambertSpec, MultiRevBranch,
        TransferOutcome, TransferPath, TransferResult, TransferService, TransferSpec,
        flyby::types::FlybyResult,
        lambert::porkchop::LambertPorkchopSolution,
        tisserand::types::{TisserandContour, TisserandGrid},
    },
    runtime::context::Context,
};
use serde::Serialize;
use serde_json::{Value, json};

use crate::{
    dto::transfers::{
        FlybyDto, LambertDto, MgaEnumerationDto, MultiRevBranchDto, PorkchopDto, TisserandDto,
        TransferDto, TransferPathDto,
    },
    error::CliError,
    registry::{Backend, OperationOutput},
};

// ── Enum lowering ──────────────────────────────────────────────────────────

fn path_into_core(dto: TransferPathDto) -> TransferPath {
    match dto {
        TransferPathDto::ShortWay => TransferPath::ShortWay,
        TransferPathDto::LongWay => TransferPath::LongWay,
    }
}

fn branch_into_core(dto: MultiRevBranchDto) -> MultiRevBranch {
    match dto {
        MultiRevBranchDto::Left => MultiRevBranch::Left,
        MultiRevBranchDto::Right => MultiRevBranch::Right,
    }
}

// ── DTO -> core request ────────────────────────────────────────────────────

/// Lower a [`LambertDto`] into a validated [`LambertRequest`].
///
/// `LambertRequest::from_spec` runs the full structural validation (finite
/// vectors, positive tof/mu, non-zero endpoints).
fn lambert_request_from_dto(dto: LambertDto) -> Result<LambertRequest, CliError> {
    LambertRequest::from_spec(LambertSpec {
        r1: dto.r1_km,
        r2: dto.r2_km,
        tof_seconds: dto.tof_s,
        revolutions: dto.revolutions,
        mu: dto.mu_km3_s2,
        prograde: dto.prograde,
        path: path_into_core(dto.path),
        branch: branch_into_core(dto.branch),
    })
    .map_err(|e| CliError::from(e).at("/spec"))
}

fn porkchop_spec_from_dto(dto: PorkchopDto) -> TransferSpec {
    TransferSpec::lambert_porkchop_body_lookup(
        dto.departure_body,
        dto.arrival_body,
        dto.departure_epochs_et,
        dto.arrival_epochs_et,
        dto.central_body,
        dto.revolutions,
        dto.prograde,
        path_into_core(dto.path),
        branch_into_core(dto.branch),
    )
}

fn flyby_spec_from_dto(dto: FlybyDto) -> TransferSpec {
    TransferSpec::flyby_body_lookup(
        dto.body,
        dto.v_inf_in_kms,
        dto.periapsis_radius_km,
        dto.beta_rad,
    )
}

fn tisserand_spec_from_dto(dto: TisserandDto) -> TransferSpec {
    TransferSpec::tisserand_body_lookup(
        dto.body_names,
        dto.v_inf_range_kms,
        dto.n_vinf,
        dto.n_points,
    )
}

fn mga_enumeration_spec_from_dto(dto: MgaEnumerationDto) -> TransferSpec {
    TransferSpec::mga_sequence_enumeration(
        dto.departure_body,
        dto.arrival_body,
        dto.flyby_candidates,
        dto.max_flybys,
        dto.allow_resonant,
    )
}

// ── Output mirror DTOs ─────────────────────────────────────────────────────

/// Mirror of [`LambertSolution`].
#[derive(Debug, Serialize)]
pub struct LambertSolutionDto {
    /// Departure velocity vector (km/s).
    pub v1_kms: [f64; 3],
    /// Arrival velocity vector (km/s).
    pub v2_kms: [f64; 3],
    /// `[periapsis, apoapsis]` extremal radii of the transfer conic (km).
    pub extremal_distances_km: [f64; 2],
    /// Solver that produced the solution (`izzo` | `lancaster_blanchard`).
    pub solver: &'static str,
}

fn lambert_solution_dto(solution: &LambertSolution) -> LambertSolutionDto {
    LambertSolutionDto {
        v1_kms: solution.v1,
        v2_kms: solution.v2,
        extremal_distances_km: solution.extremal_distances,
        solver: solution.solver.as_str(),
    }
}

/// Build the `transfer-lambert` output from a [`LambertSolution`].
fn build_lambert_output(solution: LambertSolution) -> Result<OperationOutput, CliError> {
    let dto = json!({
        "ok": true,
        "operation": "transfer-lambert",
        "solution": lambert_solution_dto(&solution),
    });
    Ok(OperationOutput::single(dto))
}

/// Mirror of [`LambertPorkchopSolution`] plus the resolved central body / mu.
#[derive(Debug, Serialize)]
pub struct PorkchopDtoOut {
    /// Resolved central body the transfers are computed about.
    pub central_body: String,
    /// Gravitational parameter of the central body (km^3/s^2).
    pub mu_km3_s2: f64,
    /// Number of departure epochs in the grid.
    pub n_departures: usize,
    /// Number of arrival epochs in the grid.
    pub n_arrivals: usize,
    /// Count of feasible (finite-C3) grid cells.
    pub feasible_count: usize,
    /// Departure epochs (TDB seconds past J2000), one per grid column.
    pub departures_et: Vec<f64>,
    /// Arrival epochs (TDB seconds past J2000), one per grid row.
    pub arrivals_et: Vec<f64>,
    /// Departure-grid index of the best (minimum-C3) transfer, when one exists.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub best_departure_index: Option<usize>,
    /// Arrival-grid index of the best (minimum-C3) transfer, when one exists.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub best_arrival_index: Option<usize>,
    /// Departure C3 of the best transfer (km^2/s^2), when one exists.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub best_c3_departure: Option<f64>,
    /// Arrival v-infinity of the best transfer (km/s), when one exists.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub best_v_inf_arrival: Option<f64>,
    /// Time of flight of the best transfer (days), when one exists.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub best_tof_days: Option<f64>,
    /// Departure epoch of the best transfer (TDB seconds past J2000), when one exists.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub best_departure_epoch_et: Option<f64>,
    /// Arrival epoch of the best transfer (TDB seconds past J2000), when one exists.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub best_arrival_epoch_et: Option<f64>,
}

/// Build the `transfer-porkchop` output. Each feasible grid cell becomes a
/// row `{departure_index, arrival_index, departure_et, arrival_et, c3, v_inf, tof_days}`.
fn build_porkchop_output(
    solution: &LambertPorkchopSolution,
    central_body: String,
    mu: f64,
) -> Result<OperationOutput, CliError> {
    let n_dep = solution.n_departures;
    let mut rows = Vec::new();
    for arr_idx in 0..solution.n_arrivals {
        for dep_idx in 0..n_dep {
            let flat = arr_idx * n_dep + dep_idx;
            let c3 = solution.c3_departure_grid[flat];
            if !c3.is_finite() {
                continue;
            }
            rows.push(json!({
                "departure_index": dep_idx,
                "arrival_index": arr_idx,
                "departure_et": solution.departures[dep_idx],
                "arrival_et": solution.arrivals[arr_idx],
                "c3_departure": c3,
                "v_inf_arrival": solution.v_inf_arrival_grid[flat],
                "tof_days": solution.tof_days_grid[flat],
            }));
        }
    }

    let out = PorkchopDtoOut {
        central_body,
        mu_km3_s2: mu,
        n_departures: solution.n_departures,
        n_arrivals: solution.n_arrivals,
        feasible_count: solution.feasible_count,
        departures_et: solution.departures.clone(),
        arrivals_et: solution.arrivals.clone(),
        best_departure_index: solution.best_departure_index,
        best_arrival_index: solution.best_arrival_index,
        best_c3_departure: solution.best_c3_departure,
        best_v_inf_arrival: solution.best_v_inf_arrival,
        best_tof_days: solution.best_tof_days,
        best_departure_epoch_et: solution.best_departure_epoch,
        best_arrival_epoch_et: solution.best_arrival_epoch,
    };

    let json = serde_json::to_value(&out).map_err(CliError::from)?;
    let mut top = json!({ "ok": true, "operation": "transfer-porkchop" });
    merge(&mut top, json);
    Ok(OperationOutput {
        json: top,
        rows: Some(rows),
    })
}

/// Mirror of [`FlybyResult`] plus the body radius.
#[derive(Debug, Serialize)]
pub struct FlybyDtoOut {
    /// Outgoing hyperbolic-excess velocity vector (km/s).
    pub v_inf_out_kms: [f64; 3],
    /// Flyby turning angle between incoming and outgoing asymptotes (radians).
    pub turning_angle_rad: f64,
    /// Eccentricity of the hyperbolic flyby conic.
    pub eccentricity: f64,
    /// Semi-major axis of the flyby conic (km; negative for a hyperbola).
    pub semi_major_axis_km: f64,
    /// Periapsis radius of the flyby (km).
    pub periapsis_radius_km: f64,
    /// Impact parameter (aiming radius) of the flyby (km).
    pub impact_parameter_km: f64,
    /// Radius of the flyby body (km).
    pub body_radius_km: f64,
}

fn build_flyby_output(
    result: &FlybyResult,
    body_radius_km: f64,
) -> Result<OperationOutput, CliError> {
    let out = FlybyDtoOut {
        v_inf_out_kms: result.v_inf_out,
        turning_angle_rad: result.turning_angle,
        eccentricity: result.eccentricity,
        semi_major_axis_km: result.semi_major_axis,
        periapsis_radius_km: result.periapsis_radius,
        impact_parameter_km: result.impact_parameter,
        body_radius_km,
    };
    let json = serde_json::to_value(&out).map_err(CliError::from)?;
    let mut top = json!({ "ok": true, "operation": "transfer-flyby" });
    merge(&mut top, json);
    Ok(OperationOutput::single(top))
}

/// Build the `transfer-tisserand` output. Each contour of each body becomes a
/// row `{body_id, v_inf, r_p_au, r_a_au}`.
fn build_tisserand_output(grids: &[TisserandGrid]) -> Result<OperationOutput, CliError> {
    let mut rows = Vec::new();
    let grids_json: Vec<Value> = grids
        .iter()
        .map(|grid| {
            let contours: Vec<Value> = grid
                .contour_lines
                .iter()
                .map(|contour: &TisserandContour| {
                    let row = json!({
                        "body_id": grid.body_id,
                        "v_inf": contour.v_inf,
                        "r_p_au": contour.r_p_au,
                        "r_a_au": contour.r_a_au,
                    });
                    rows.push(row.clone());
                    row
                })
                .collect();
            json!({
                "body_id": grid.body_id,
                "v_inf_values": grid.v_inf_values,
                "contour_lines": contours,
            })
        })
        .collect();

    let json = json!({
        "ok": true,
        "operation": "transfer-tisserand",
        "grids": grids_json,
    });
    Ok(OperationOutput {
        json,
        rows: Some(rows),
    })
}

/// Build the `transfer-mga-enumeration` output. Each enumerated sequence
/// becomes a row `{index, sequence}`.
fn build_mga_enumeration_output(
    result: &native_core::dynamics::transfers::MgaSequenceEnumerationTransferResult,
) -> Result<OperationOutput, CliError> {
    let rows: Vec<Value> = result
        .sequences
        .iter()
        .enumerate()
        .map(|(i, seq)| json!({ "index": i, "sequence": seq }))
        .collect();
    let json = json!({
        "ok": true,
        "operation": "transfer-mga-enumeration",
        "departure_body": result.departure_body,
        "arrival_body": result.arrival_body,
        "flyby_candidates": result.flyby_candidates,
        "max_flybys": result.max_flybys,
        "allow_resonant": result.allow_resonant,
        "count": result.count,
    });
    Ok(OperationOutput {
        json,
        rows: Some(rows),
    })
}

/// Merge the fields of `extra` (a JSON object) into `into` (a JSON object).
fn merge(into: &mut Value, extra: Value) {
    if let (Value::Object(target), Value::Object(source)) = (into, extra) {
        for (k, v) in source {
            target.insert(k, v);
        }
    }
}

// ── Shared TransferService run path ────────────────────────────────────────

/// Prepare and run a [`TransferSpec`] through the core service, then shape the
/// resulting [`TransferResult`] into an [`OperationOutput`].
fn run_transfer_service(spec: TransferSpec, ctx: Context<'_>) -> Result<OperationOutput, CliError> {
    let request =
        native_core::dynamics::transfers::TransferRequest::from_spec_with_context(spec, ctx)
            .map_err(|e| CliError::from(e).at("/spec"))?;
    let prepared = TransferService::prepare_with_context(request, ctx).map_err(CliError::from)?;
    let result = TransferService::run(prepared).map_err(CliError::from)?;
    transfer_result_into_output(result)
}

fn transfer_result_into_output(result: TransferResult) -> Result<OperationOutput, CliError> {
    match result.outcome() {
        TransferOutcome::LambertPorkchopBodyLookup(payload) => {
            build_porkchop_output(&payload.solution, payload.central_body.clone(), payload.mu)
        }
        TransferOutcome::FlybyBodyLookup(payload) => {
            build_flyby_output(&payload.result, payload.body_radius_km)
        }
        TransferOutcome::TisserandBodyLookup(grids) => build_tisserand_output(grids),
        TransferOutcome::MgaSequenceEnumeration(payload) => build_mga_enumeration_output(payload),
        // The remaining outcomes are produced only by strategies this build does
        // not expose yet (named-body Lambert variants, MGA named-sequence /
        // propagation, manifold connections). Reaching them indicates a routing
        // bug rather than bad input.
        other => Err(CliError::runtime(format!(
            "internal error: transfer produced an unexpected outcome '{}'",
            outcome_name(other)
        ))),
    }
}

fn outcome_name(outcome: &TransferOutcome) -> &'static str {
    match outcome {
        TransferOutcome::ManifoldConnections => "manifold_connections",
        TransferOutcome::LambertBodyLookup(_) => "lambert_body_lookup",
        TransferOutcome::LambertTrajectoryLookup(_) => "lambert_trajectory_lookup",
        TransferOutcome::LambertPorkchopBodyLookup(_) => "lambert_porkchop_body_lookup",
        TransferOutcome::FlybyBodyLookup(_) => "flyby_body_lookup",
        TransferOutcome::TisserandBodyLookup(_) => "tisserand_body_lookup",
        TransferOutcome::MgaSequenceEnumeration(_) => "mga_sequence_enumeration",
        TransferOutcome::MgaNamedSequence(_) => "mga_named_sequence",
        TransferOutcome::MgaSolutionPropagation(_) => "mga_solution_propagation",
        TransferOutcome::LambertPropagationBodyLookup(_) => "lambert_propagation_body_lookup",
    }
}

// ── Backend guard ──────────────────────────────────────────────────────────

/// Operations that need a real SPICE backend (cross-body ephemerides). These
/// reject the analytic backend up front with an actionable message.
fn needs_full_backend(operation: &str) -> bool {
    matches!(
        operation,
        "transfer-porkchop" | "transfer-flyby" | "transfer-tisserand"
    )
}

fn backend_gap_error(operation: &str) -> CliError {
    CliError::config(format!(
        "operation '{operation}' resolves body ephemerides and requires a real SPICE backend; \
         the analytic backend cannot supply this. Pass --cspice <cspice-dll> together with \
         --kernels-dir (or set LEIBNIZ_KERNELS / LEIBNIZ_DATA)"
    ))
    .at("/spec")
}

// ── Dispatch entry points ──────────────────────────────────────────────────

/// Deserialize, lower, run, and shape a transfer operation. The concrete
/// strategy is taken from the spec's `type` tag; `operation` is the catalog
/// name the CLI selected and must match the spec discriminant.
pub fn run(
    operation: &str,
    spec: Value,
    ctx: Context<'_>,
    backend: Backend,
) -> Result<OperationOutput, CliError> {
    let dto: TransferDto =
        serde_json::from_value(spec).map_err(|e| CliError::from(e).at("/spec"))?;

    // Guard: the spec discriminant must match the routed operation name so a
    // `leibniz transfer` invocation with a `type` that disagrees with an
    // explicit operation cannot silently run the wrong strategy.
    if dto.operation() != operation {
        return Err(CliError::validation(format!(
            "transfer spec type '{}' does not match operation '{operation}'",
            dto.operation()
        ))
        .at("/spec/type"));
    }

    if needs_full_backend(operation) && !backend.is_full() {
        return Err(backend_gap_error(operation));
    }

    match dto {
        TransferDto::Lambert(lambert) => {
            let request = lambert_request_from_dto(lambert)?;
            let solution = LambertService::solve(request).map_err(CliError::from)?;
            build_lambert_output(solution)
        }
        TransferDto::Porkchop(porkchop) => {
            run_transfer_service(porkchop_spec_from_dto(porkchop), ctx)
        }
        TransferDto::Flyby(flyby) => run_transfer_service(flyby_spec_from_dto(flyby), ctx),
        TransferDto::Tisserand(tisserand) => {
            run_transfer_service(tisserand_spec_from_dto(tisserand), ctx)
        }
        TransferDto::MgaEnumeration(mga) => {
            run_transfer_service(mga_enumeration_spec_from_dto(mga), ctx)
        }
    }
}

/// Validate a transfer spec by running the cheap part of the lowering chain.
///
/// For Lambert this exercises the full `LambertRequest::from_spec` validation.
/// For the named-body strategies, structural validation is bound up with
/// ephemeris resolution inside `prepare_with_context` (which needs a live
/// `Context`), so validation here is limited to deserialization plus the
/// operation/spec discriminant check.
pub fn validate(operation: &str, spec: Value) -> Result<(), CliError> {
    let dto: TransferDto =
        serde_json::from_value(spec).map_err(|e| CliError::from(e).at("/spec"))?;
    if dto.operation() != operation {
        return Err(CliError::validation(format!(
            "transfer spec type '{}' does not match operation '{operation}'",
            dto.operation()
        ))
        .at("/spec/type"));
    }
    if let TransferDto::Lambert(lambert) = dto {
        lambert_request_from_dto(lambert)?;
    }
    Ok(())
}

/// Mark MGA named-sequence / propagation and manifold transfers as
/// structurally unsupported in this build.
///
/// TODO: the MGA named-sequence request mirrors a very large surface (nested
/// DE/SQP/MBH algorithm options, per-leg and per-flyby bounds matrices, custom
/// targets) and MGA solution propagation takes a full optimizer-produced
/// `MgaTransferSolution` (embedded `SpacecraftState`s) that is not realistically
/// hand-authorable as JSON. Manifold connections belong to the CR3BP domain.
/// Wire faithful DTOs for these once the surface is pinned down.
pub fn unsupported(operation: &str) -> CliError {
    let note = match operation {
        "transfer-mga-named" => {
            "the named-body MGA optimizer request (DE/SQP/MBH algorithm options plus per-leg / \
             per-flyby bounds matrices) is too large to mirror faithfully in this build"
        }
        "transfer-mga-propagation" => {
            "MGA solution propagation requires a full optimizer-produced MgaTransferSolution \
             (embedded spacecraft states) that is not hand-authorable as JSON"
        }
        "transfer-manifold" => {
            "manifold-connection transfers are part of the CR3BP domain and are not wired yet"
        }
        _ => "this transfer operation is not implemented in this build",
    };
    CliError::unsupported(format!("operation '{operation}' is not supported: {note}"))
}

/// Canonical example envelopes for the implemented transfer operations.
pub fn example(operation: &str) -> Option<Value> {
    match operation {
        "transfer-lambert" => Some(lambert_example()),
        "transfer-porkchop" => Some(porkchop_example()),
        "transfer-flyby" => Some(flyby_example()),
        "transfer-tisserand" => Some(tisserand_example()),
        "transfer-mga-enumeration" => Some(mga_enumeration_example()),
        _ => None,
    }
}

/// Earth-orbit Lambert reference case (single-rev, short way).
fn lambert_example() -> Value {
    json!({
        "schema_version": "1",
        "operation": "transfer-lambert",
        "spec": {
            "type": "lambert",
            "r1_km": [5000.0, 10000.0, 2100.0],
            "r2_km": [-14600.0, 2500.0, 7000.0],
            "tof_s": 3600.0,
            "mu_km3_s2": 398600.4418,
            "revolutions": 0,
            "prograde": true,
            "path": "short_way",
            "branch": "right"
        }
    })
}

fn porkchop_example() -> Value {
    json!({
        "schema_version": "1",
        "operation": "transfer-porkchop",
        "spec": {
            "type": "porkchop",
            "departure_body": "earth",
            "arrival_body": "mars",
            "departure_epochs_et": [0.0, 8.64e6, 1.728e7],
            "arrival_epochs_et": [1.5e7, 2.0e7, 2.5e7],
            "prograde": true,
            "path": "short_way",
            "branch": "right"
        }
    })
}

fn flyby_example() -> Value {
    json!({
        "schema_version": "1",
        "operation": "transfer-flyby",
        "spec": {
            "type": "flyby",
            "body": "jupiter",
            "v_inf_in_kms": [5.0, 0.0, 0.0],
            "beta_rad": 0.0
        }
    })
}

fn tisserand_example() -> Value {
    json!({
        "schema_version": "1",
        "operation": "transfer-tisserand",
        "spec": {
            "type": "tisserand",
            "body_names": ["venus", "earth", "mars"],
            "v_inf_range_kms": [2.0, 8.0],
            "n_vinf": 5,
            "n_points": 50
        }
    })
}

fn mga_enumeration_example() -> Value {
    json!({
        "schema_version": "1",
        "operation": "transfer-mga-enumeration",
        "spec": {
            "type": "mga_enumeration",
            "departure_body": "earth",
            "arrival_body": "jupiter",
            "flyby_candidates": ["venus", "earth", "mars"],
            "max_flybys": 2,
            "allow_resonant": false
        }
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn lambert_spec() -> Value {
        lambert_example()["spec"].clone()
    }

    /// Deserialize a Lambert spec (with its `type` tag) and extract the variant.
    fn lambert_dto(spec: Value) -> LambertDto {
        match serde_json::from_value::<TransferDto>(spec).expect("lambert spec should deserialize")
        {
            TransferDto::Lambert(dto) => dto,
            other => panic!("expected lambert variant, got {:?}", other.operation()),
        }
    }

    #[test]
    fn lambert_request_lowers_from_example() {
        let request = lambert_request_from_dto(lambert_dto(lambert_spec()))
            .expect("lambert DTO should lower");
        assert_eq!(request.r1, [5000.0, 10000.0, 2100.0]);
        assert_eq!(request.tof_seconds, 3600.0);
        assert_eq!(request.mu, 398600.4418);
        assert!(matches!(request.path, TransferPath::ShortWay));
        assert!(matches!(request.branch, MultiRevBranch::Right));
    }

    #[test]
    fn lambert_solves_reference_case() {
        let request = lambert_request_from_dto(lambert_dto(lambert_spec())).expect("lower");
        let solution = LambertService::solve(request).expect("reference Lambert should converge");
        // Reference departure velocity from the core service tests.
        let expected_v1 = [-5.992495020058077, 1.9253667141904018, 3.245638050488973];
        for (a, e) in solution.v1.into_iter().zip(expected_v1) {
            assert!((a - e).abs() < 1.0e-9, "v1 drifted: {a} vs {e}");
        }
    }

    #[test]
    fn lambert_output_envelope_is_ok() {
        let request = lambert_request_from_dto(lambert_dto(lambert_spec())).expect("lower");
        let solution = LambertService::solve(request).expect("solve");
        let out = build_lambert_output(solution).expect("output should build");
        assert_eq!(out.json["ok"], true);
        assert_eq!(out.json["operation"], "transfer-lambert");
        assert!(out.json["solution"]["v1_kms"].is_array());
        assert!(out.rows.is_none());
    }

    #[test]
    fn validate_accepts_lambert_example() {
        validate("transfer-lambert", lambert_spec()).expect("example lambert should validate");
    }

    #[test]
    fn validate_rejects_zero_tof_lambert() {
        let mut spec = lambert_spec();
        spec["tof_s"] = json!(0.0);
        let err = validate("transfer-lambert", spec).expect_err("zero tof must be rejected");
        assert_eq!(err.kind, crate::error::ErrorKind::Validation);
    }

    #[test]
    fn validate_rejects_type_operation_mismatch() {
        // A porkchop spec routed as transfer-lambert must be rejected.
        let spec = porkchop_example()["spec"].clone();
        let err =
            validate("transfer-lambert", spec).expect_err("type/operation mismatch must fail");
        assert_eq!(err.kind, crate::error::ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/type"));
    }

    #[test]
    fn transfer_dto_operation_names_match_catalog() {
        for spec_value in [
            lambert_example(),
            porkchop_example(),
            flyby_example(),
            tisserand_example(),
            mga_enumeration_example(),
        ] {
            let operation = spec_value["operation"].as_str().unwrap().to_string();
            let dto: TransferDto = serde_json::from_value(spec_value["spec"].clone())
                .expect("spec should deserialize");
            assert_eq!(dto.operation(), operation);
        }
    }

    #[test]
    fn porkchop_output_emits_one_row_per_feasible_cell() {
        // 2 departures x 1 arrival; one cell NaN (infeasible) -> one row.
        let solution = LambertPorkchopSolution {
            c3_departure_grid: vec![12.5, f64::NAN],
            v_inf_arrival_grid: vec![3.0, f64::NAN],
            tof_days_grid: vec![100.0, f64::NAN],
            n_departures: 2,
            n_arrivals: 1,
            feasible_count: 1,
            best_departure_index: Some(0),
            best_arrival_index: Some(0),
            best_c3_departure: Some(12.5),
            best_v_inf_arrival: Some(3.0),
            best_tof_days: Some(100.0),
            departures: vec![0.0, 8.64e6],
            arrivals: vec![1.5e7],
            best_departure_epoch: Some(0.0),
            best_arrival_epoch: Some(1.5e7),
        };
        let out = build_porkchop_output(&solution, "sun".to_string(), 1.327e11).expect("build");
        assert_eq!(out.json["ok"], true);
        assert_eq!(out.json["operation"], "transfer-porkchop");
        assert_eq!(out.json["central_body"], "sun");
        assert_eq!(out.json["feasible_count"], 1);
        let rows = out.rows.expect("porkchop emits rows");
        assert_eq!(rows.len(), 1, "only the finite cell becomes a row");
        assert_eq!(rows[0]["departure_index"], 0);
        assert_eq!(rows[0]["c3_departure"], 12.5);
    }

    #[test]
    fn flyby_output_mirrors_result_fields() {
        let result = FlybyResult {
            v_inf_out: [1.0, 2.0, 3.0],
            turning_angle: 0.5,
            eccentricity: 1.4,
            semi_major_axis: -50000.0,
            periapsis_radius: 71492.0,
            impact_parameter: 90000.0,
        };
        let out = build_flyby_output(&result, 71492.0).expect("build");
        assert_eq!(out.json["ok"], true);
        assert_eq!(out.json["operation"], "transfer-flyby");
        assert_eq!(out.json["v_inf_out_kms"][2], 3.0);
        assert_eq!(out.json["eccentricity"], 1.4);
        assert_eq!(out.json["body_radius_km"], 71492.0);
        assert!(out.rows.is_none());
    }

    #[test]
    fn tisserand_output_flattens_contours_to_rows() {
        let grids = vec![TisserandGrid {
            body_id: "earth".to_string(),
            v_inf_values: vec![2.0, 4.0],
            contour_lines: vec![
                TisserandContour {
                    v_inf: 2.0,
                    r_p_au: vec![0.5, 0.7],
                    r_a_au: vec![1.2, 1.5],
                },
                TisserandContour {
                    v_inf: 4.0,
                    r_p_au: vec![0.4],
                    r_a_au: vec![1.8],
                },
            ],
        }];
        let out = build_tisserand_output(&grids).expect("build");
        assert_eq!(out.json["operation"], "transfer-tisserand");
        let rows = out.rows.expect("tisserand emits rows");
        assert_eq!(rows.len(), 2, "one row per contour");
        assert_eq!(rows[0]["body_id"], "earth");
        assert_eq!(rows[0]["v_inf"], 2.0);
        assert_eq!(rows[1]["v_inf"], 4.0);
    }

    #[test]
    fn unsupported_carries_unsupported_kind() {
        for op in [
            "transfer-mga-named",
            "transfer-mga-propagation",
            "transfer-manifold",
        ] {
            assert_eq!(unsupported(op).kind, crate::error::ErrorKind::Unsupported);
        }
    }
}
