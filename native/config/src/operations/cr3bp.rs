//! The CR3BP (`cr3bp-*`) operations.
//!
//! Chunk A (foundational, analytic — the analytic `NullSpice` backend is
//! sufficient):
//!   * `cr3bp-libration-points` -> [`Cr3bpService::generate_libration_points`]
//!   * `cr3bp-initial-condition` -> [`Cr3bpService::generate_initial_condition`]
//!   * `cr3bp-orbit-family`      -> [`Cr3bpService::generate_orbit_family`]
//!
//! Recipe (mirrors `propagate` / `transfer`): deserialize the envelope spec into
//! a CR3BP DTO, lower it into a core request through the shared validated
//! constructors ([`crate::dto::cr3bp`]), call the core service, then shape the
//! result into an [`OperationOutput`] by reading the result type's public
//! fields. Family members and libration points are natural arrays and are
//! surfaced through `OperationOutput.rows` for ndjson.

use native_core::{
    dynamics::{
        center_manifold::{
            CenterManifoldMapPoint, CenterManifoldMapResult, PreparedCenterManifold,
        },
        cr3bp::{
            Cr3bpEquilibriumPoint, Cr3bpManifoldRequest, Cr3bpManifoldResult, NormalFormDegree,
            OrbitFamilySeedRequest, PreparedCr3bpCenterManifold,
            service::{
                Cr3bpCenterManifoldLiftRequest, Cr3bpCenterManifoldLiftResult,
                Cr3bpCenterManifoldMapRequest, Cr3bpCenterManifoldMapResult,
                Cr3bpCenterManifoldRequest, Cr3bpCenterManifoldResult,
                Cr3bpHeteroclinicConnectionsRequest, Cr3bpInitialConditionRequest,
                Cr3bpLibrationPointsRequest, Cr3bpOrbitFamilyMember, Cr3bpOrbitFamilyRequest,
                Cr3bpOrbitFamilyResult, Cr3bpService, Cr3bpStateGeometryRequest,
                Cr3bpStateGeometryResult,
            },
        },
        events::{CrossingDirection, StateProjection2},
        transfers::{TransferCandidate, TransferKind, TransferResult},
    },
    mission::spacecraft::SpacecraftState,
    runtime::context::Context,
};
use serde::Serialize;
use serde_json::{Value, json};

use crate::{
    dto::cr3bp::{
        Cr3bpCenterManifoldDto, Cr3bpCenterManifoldLiftDto, Cr3bpCenterManifoldMapDto,
        Cr3bpHeteroclinicDto, Cr3bpInitialConditionDto, Cr3bpLibrationPointsDto, Cr3bpManifoldDto,
        Cr3bpOrbitFamilyDto, Cr3bpStateGeometryDto, libration_point_from_index,
    },
    error::CliError,
    output::{
        ObjectStateFrameDto, TypedObjectStateDto, frame_semantics_str, time_tag_dto, trajectory_dto,
    },
    registry::{OperationOutput, OutputProjection},
};

// ── DTO -> core request ──────────────────────────────────────────────────────

fn libration_points_request_from_dto(
    dto: Cr3bpLibrationPointsDto,
) -> Result<Cr3bpLibrationPointsRequest, CliError> {
    Ok(Cr3bpLibrationPointsRequest {
        system: dto.system.into_core()?,
    })
}

fn initial_condition_request_from_dto(
    dto: Cr3bpInitialConditionDto,
) -> Result<Cr3bpInitialConditionRequest, CliError> {
    let system = dto.system.into_core()?;
    let libration_point = libration_point_from_index(dto.libration_point)?;
    Ok(Cr3bpInitialConditionRequest {
        system,
        family: dto.family.into_core(),
        libration_point,
        amplitude_x: dto.amplitude_x,
        amplitude_y: dto.amplitude_y,
        amplitude_z: dto.amplitude_z,
        zenith: dto.zenith.into_core(),
        target_jacobi: dto.target_jacobi,
        phi: dto.phi,
        psi: dto.psi,
    })
}

fn orbit_family_request_from_dto(
    dto: Cr3bpOrbitFamilyDto,
) -> Result<Cr3bpOrbitFamilyRequest, CliError> {
    let system = dto.system.into_core()?;
    let libration_point = libration_point_from_index(dto.libration_point)?;
    let seed = OrbitFamilySeedRequest {
        mu: system.mu.raw(),
        family: dto.family.into_core(),
        libration_point,
        amplitude_x: dto.amplitude_x,
        // The core seed request carries an amplitude_y slot, but the periodic
        // families derive it internally; the CLI exposes only the amplitudes
        // that drive the halo / lyapunov / vertical seeds (x and z).
        amplitude_y: None,
        amplitude_z: dto.amplitude_z,
        zenith: dto.zenith.into_core(),
        target_jacobi: dto.target_jacobi,
    };
    Ok(Cr3bpOrbitFamilyRequest {
        system,
        seed,
        target: dto.target.into_core(),
        target_parameter: dto.target_parameter,
        step_size: dto.step_size,
        max_members: dto.max_members,
        propagation_steps: dto.propagation_steps,
    })
}

fn manifold_request_from_dto(dto: Cr3bpManifoldDto) -> Result<Cr3bpManifoldRequest, CliError> {
    let system = dto.system.into_core()?;
    let libration_point = libration_point_from_index(dto.libration_point)?;
    Ok(Cr3bpManifoldRequest {
        system,
        family: dto.family.into_core(),
        libration_point,
        amplitude_x: dto.amplitude_x,
        amplitude_z: dto.amplitude_z,
        zenith: dto.zenith.into_core(),
        target_jacobi: dto.target_jacobi,
        stable: dto.stable,
        direction: dto.direction.into_core(),
        step: dto.step,
        integration_fraction: dto.integration_fraction,
        eigenvector_index: dto.eigenvector_index,
        displacement: dto.displacement,
        dt: dto.dt,
        method: dto.method.into_core(),
        order: dto.order,
        propagation_steps: dto.propagation_steps,
    })
}

fn state_geometry_request_from_dto(
    dto: Cr3bpStateGeometryDto,
) -> Result<Cr3bpStateGeometryRequest, CliError> {
    Ok(Cr3bpStateGeometryRequest {
        system: dto.system.into_core()?,
        state: dto.state,
    })
}

/// Re-root a nested branch error's `/spec/...` json-pointer under `branch`
/// (e.g. `/spec/system` -> `/spec/source/system`) so heteroclinic branch errors
/// point at the right sub-object.
fn reroot(mut err: CliError, branch: &str) -> CliError {
    err.path = Some(match err.path {
        Some(path) => match path.strip_prefix("/spec") {
            Some(rest) => format!("{branch}{rest}"),
            None => path,
        },
        None => branch.to_string(),
    });
    err
}

fn heteroclinic_request_from_dto(
    dto: Cr3bpHeteroclinicDto,
) -> Result<Cr3bpHeteroclinicConnectionsRequest, CliError> {
    let projection = StateProjection2::new(6, dto.projection)
        .map_err(|error| CliError::from(error).at("/spec/projection"))?;
    let section_direction = CrossingDirection::try_from(dto.section_direction.unwrap_or(0))
        .map_err(|error| CliError::from(error).at("/spec/section_direction"))?;
    // The nested manifold conversions attach their own `/spec/system/...`
    // paths; re-root them under the source / target branch for a precise
    // json-pointer.
    let source = manifold_request_from_dto(dto.source).map_err(|e| reroot(e, "/spec/source"))?;
    let target = manifold_request_from_dto(dto.target).map_err(|e| reroot(e, "/spec/target"))?;
    Ok(Cr3bpHeteroclinicConnectionsRequest {
        source,
        target,
        section_component: dto.section_component,
        projection,
        section_offset: dto.section_offset,
        section_direction,
        projection_labels: dto.projection_labels,
        delta_v_tol: dto.delta_v_tol,
        ballistic_tol: dto.ballistic_tol,
        eps2d: dto.eps2d,
    })
}

fn center_manifold_request_from_dto(
    dto: Cr3bpCenterManifoldDto,
) -> Result<Cr3bpCenterManifoldRequest, CliError> {
    let system = dto.system.into_core()?;
    let libration_point = libration_point_from_index(dto.libration_point)?;
    let degree = NormalFormDegree::new(dto.degree)
        .map_err(|error| CliError::from(error).at("/spec/degree"))?;
    Ok(Cr3bpCenterManifoldRequest {
        system,
        libration_point,
        degree,
        energy: dto.energy,
        section_coord: dto.section_coord.into_core(),
    })
}

fn center_manifold_map_request_from_dto(
    dto: Cr3bpCenterManifoldMapDto,
) -> Result<Cr3bpCenterManifoldMapRequest, CliError> {
    let system = dto.system.into_core()?;
    let libration_point = libration_point_from_index(dto.libration_point)?;
    let degree = NormalFormDegree::new(dto.degree)
        .map_err(|error| CliError::from(error).at("/spec/degree"))?;
    Ok(Cr3bpCenterManifoldMapRequest {
        system,
        libration_point,
        degree,
        energy: dto.energy,
        section_coord: dto.section_coord.into_core(),
        seeding_strategy: dto.seeding_strategy.map(|s| s.into_core()),
        n_seeds: dto.n_seeds,
        iterations: dto.iterations,
    })
}

fn center_manifold_lift_request_from_dto(
    dto: Cr3bpCenterManifoldLiftDto,
) -> Result<Cr3bpCenterManifoldLiftRequest, CliError> {
    let system = dto.system.into_core()?;
    let libration_point = libration_point_from_index(dto.libration_point)?;
    let degree = NormalFormDegree::new(dto.degree)
        .map_err(|error| CliError::from(error).at("/spec/degree"))?;
    Ok(Cr3bpCenterManifoldLiftRequest {
        system,
        libration_point,
        degree,
        energy: dto.energy,
        section_coord: dto.section_coord.into_core(),
        point: dto.point,
    })
}

// ── Output mirror DTOs ───────────────────────────────────────────────────────

/// Mirror of [`Cr3bpEquilibriumPoint`], with both nondimensional and
/// dimensionalized positions.
#[derive(Debug, Serialize)]
pub struct LibrationPointDto {
    /// Libration point label (`L1`..`L5`).
    pub label: &'static str,
    /// Libration point index (1..=5).
    pub index: usize,
    /// Position in the rotating frame (nondimensional).
    pub position_rot_nd: [f64; 3],
    /// Position in the rotating frame (km).
    pub position_rot_km: [f64; 3],
    /// Jacobi constant at the point.
    pub jacobi: f64,
    /// CR3BP energy at the point.
    pub energy: f64,
    /// Collinear-point ratio gamma, when applicable.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub gamma: Option<f64>,
    /// Linear modes characterizing local stability, when numerically available.
    pub linear_modes: Option<LibrationPointLinearModesDto>,
}

/// Available, finite linear modes for one libration point.
#[derive(Debug, Serialize)]
pub struct LibrationPointLinearModesDto {
    /// Real growth/decay rate for a hyperbolic mode, when one exists.
    pub real: Option<f64>,
    /// Two signed oscillatory modal frequencies.
    pub oscillatory: [f64; 2],
}

fn libration_point_dto(point: &Cr3bpEquilibriumPoint, distance_scale_km: f64) -> LibrationPointDto {
    LibrationPointDto {
        label: point.id.label(),
        index: point.id.index(),
        position_rot_nd: point.position_rot_nd,
        position_rot_km: point.position_rot_km(distance_scale_km),
        jacobi: point.jacobi,
        energy: point.energy,
        gamma: point.gamma,
        linear_modes: point
            .linear_modes
            .map(|modes| LibrationPointLinearModesDto {
                real: modes.real(),
                oscillatory: modes.oscillatory(),
            }),
    }
}

fn state_dto(state: &SpacecraftState) -> TypedObjectStateDto {
    TypedObjectStateDto {
        time: time_tag_dto(state.time()),
        frame: ObjectStateFrameDto {
            name: state.frame().name().to_string(),
            semantics: frame_semantics_str(state.frame().semantics()),
        },
        layout: state.state_layout().wire_tag(),
        state_vector: state.to_state_vector(),
    }
}

/// Mirror of a [`Cr3bpOrbitFamilyMember`].
#[derive(Debug, Serialize)]
pub struct OrbitFamilyMemberDto {
    /// Member id (e.g. `F1`).
    pub id: String,
    /// Nondimensional orbital period.
    pub period_nd: f64,
    /// Jacobi constant of the member.
    pub jacobi: f64,
    /// Stable convergence outcome carried by the accepted continuation point.
    pub convergence: &'static str,
    /// Reshaped member trajectory.
    pub trajectory: crate::output::TrajectoryDto,
}

fn orbit_family_member_dto(
    member: &Cr3bpOrbitFamilyMember,
    point: &native_core::dynamics::continuation::ContinuationPoint,
) -> Result<OrbitFamilyMemberDto, CliError> {
    Ok(OrbitFamilyMemberDto {
        id: member.id.clone(),
        period_nd: member.period_nd,
        jacobi: member.jacobi,
        convergence: point.convergence().stable_tag(),
        trajectory: trajectory_dto(&member.trajectory)?,
    })
}

// ── Output builders ──────────────────────────────────────────────────────────

fn build_libration_points_output(
    points: &[Cr3bpEquilibriumPoint],
    distance_scale_km: f64,
    projection: OutputProjection,
) -> Result<OperationOutput, CliError> {
    let rows: Vec<Value> = points
        .iter()
        .map(|p| serde_json::to_value(libration_point_dto(p, distance_scale_km)))
        .collect::<Result<_, _>>()
        .map_err(CliError::from)?;
    Ok(match projection {
        OutputProjection::CanonicalJson => OperationOutput::single(json!({
            "ok": true,
            "operation": "cr3bp-libration-points",
            "distance_scale_km": distance_scale_km,
            "points": Value::Array(rows),
        })),
        OutputProjection::NdjsonRows => OperationOutput::row_stream(true, rows),
    })
}

fn build_initial_condition_output(
    result: &native_core::dynamics::cr3bp::service::Cr3bpInitialConditionResult,
) -> Result<OperationOutput, CliError> {
    let json = json!({
        "ok": true,
        "operation": "cr3bp-initial-condition",
        "initial_state": state_dto(&result.initial_state),
        "period_nd": result.period_nd,
        "jacobi": result.jacobi,
    });
    Ok(OperationOutput::single(json))
}

fn build_orbit_family_output(
    result: &Cr3bpOrbitFamilyResult,
    projection: OutputProjection,
) -> Result<OperationOutput, CliError> {
    if result.members.len() != result.continuation.points.len() {
        return Err(CliError::runtime(format!(
            "CR3BP orbit-family output has {} propagated members for {} accepted continuation points",
            result.members.len(),
            result.continuation.points.len()
        )));
    }
    match projection {
        OutputProjection::CanonicalJson => {
            let members = result
                .members
                .iter()
                .zip(&result.continuation.points)
                .map(|(member, point)| orbit_family_member_dto(member, point))
                .map(|member| {
                    member.and_then(|member| serde_json::to_value(member).map_err(CliError::from))
                })
                .collect::<Result<Vec<_>, _>>()?;
            Ok(OperationOutput::single(json!({
                "ok": true,
                "operation": "cr3bp-orbit-family",
                "termination": result.continuation.termination().stable_tag(),
                "accepted_count": result.continuation.accepted_count,
                "rejected_count": result.continuation.rejected_count,
                "iterations": result.continuation.iterations,
                "success_rate": result.continuation.success_rate,
                "final_step": result.continuation.final_step,
                "member_count": members.len(),
                "members": members,
            })))
        }
        OutputProjection::NdjsonRows => Ok(OperationOutput::row_stream(
            true,
            result
                .members
                .iter()
                .zip(&result.continuation.points)
                .map(|(member, point)| {
                    json!({
                        "id": member.id,
                        "period_nd": member.period_nd,
                        "jacobi": member.jacobi,
                        "convergence": point.convergence().stable_tag(),
                        "termination": result.continuation.termination().stable_tag(),
                        "n_points": member.trajectory.n_points(),
                    })
                })
                .collect(),
        )),
    }
}

// ── cr3bp-manifold output ────────────────────────────────────────────────────

/// Mirror of the differentially-corrected seed orbit the manifold branches off
/// of (`native_core`'s `CorrectedInitialCondition`, which is not re-exported —
/// its public fields are read directly).
#[derive(Debug, Serialize)]
pub struct CorrectedOrbitDto {
    /// Corrected initial state (rotating-frame nondimensional).
    pub initial_state: [f64; 6],
    /// Nondimensional half-period.
    pub half_period: f64,
    /// Nondimensional full period.
    pub period_nd: f64,
    /// Jacobi constant.
    pub jacobi: f64,
}

fn corrected_orbit_dto(result: &Cr3bpManifoldResult) -> CorrectedOrbitDto {
    let corrected = &result.corrected_orbit;
    CorrectedOrbitDto {
        initial_state: corrected.initial_state,
        half_period: corrected.half_period,
        period_nd: corrected.period_nd,
        jacobi: corrected.jacobi,
    }
}

/// Human string for a [`native_core::dynamics::transfers::TrajectoryTimeDirection`].
fn time_direction_str(
    direction: native_core::dynamics::transfers::TrajectoryTimeDirection,
) -> &'static str {
    use native_core::dynamics::transfers::TrajectoryTimeDirection;
    match direction {
        TrajectoryTimeDirection::Forward => "forward",
        TrajectoryTimeDirection::Backward => "backward",
    }
}

fn build_manifold_output(
    result: &Cr3bpManifoldResult,
    projection: OutputProjection,
) -> Result<OperationOutput, CliError> {
    match projection {
        OutputProjection::CanonicalJson => {
            let trajectories = result
                .trajectories
                .iter()
                .map(trajectory_dto)
                .map(|trajectory| {
                    trajectory.and_then(|trajectory| {
                        serde_json::to_value(trajectory).map_err(CliError::from)
                    })
                })
                .collect::<Result<Vec<_>, _>>()?;
            Ok(OperationOutput::single(json!({
                "ok": true,
                "operation": "cr3bp-manifold",
                "corrected_orbit": corrected_orbit_dto(result),
                "time_direction": time_direction_str(result.time_direction),
                "integrator": result.integrator.as_str(),
                "success_rate": result.success_rate,
                "branch_count": trajectories.len(),
                "trajectories": trajectories,
            })))
        }
        OutputProjection::NdjsonRows => Ok(OperationOutput::row_stream(
            true,
            result
                .trajectories
                .iter()
                .enumerate()
                .map(|(branch, trajectory)| {
                    json!({
                        "branch": branch,
                        "n_points": trajectory.n_points(),
                        "dim": trajectory.dim(),
                    })
                })
                .collect(),
        )),
    }
}

// ── cr3bp-state-geometry output ──────────────────────────────────────────────

fn build_state_geometry_output(
    result: &Cr3bpStateGeometryResult,
) -> Result<OperationOutput, CliError> {
    let json = json!({
        "ok": true,
        "operation": "cr3bp-state-geometry",
        "x": result.x,
        "y": result.y,
        "z": result.z,
        "r1": result.r1,
        "r2": result.r2,
        "mu": result.mu,
        "primary_surface_radius": result.primary_surface_radius,
        "secondary_surface_radius": result.secondary_surface_radius,
        "inside_primary": result.inside_primary,
        "inside_secondary": result.inside_secondary,
    });
    Ok(OperationOutput::single(json))
}

// ── cr3bp-heteroclinic output ────────────────────────────────────────────────

/// Mirror of a [`native_core::dynamics::transfers::TransferArcSummary`].
#[derive(Debug, Serialize)]
pub struct TransferArcSummaryDto {
    /// State at the connection point.
    pub state: TypedObjectStateDto,
    /// Index of the source/target branch trajectory.
    pub trajectory_index: usize,
    /// Sample index within that trajectory, when resolved to a sample.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub sample_index: Option<usize>,
}

fn transfer_arc_summary_dto(
    summary: &native_core::dynamics::transfers::TransferArcSummary,
) -> TransferArcSummaryDto {
    TransferArcSummaryDto {
        state: state_dto(&summary.state),
        trajectory_index: summary.trajectory_index,
        sample_index: summary.sample_index,
    }
}

/// Mirror of a [`TransferCandidate`] (a single heteroclinic connection).
#[derive(Debug, Serialize)]
pub struct HeteroclinicConnectionDto {
    /// Connection kind (`ballistic` | `impulsive`).
    pub kind: &'static str,
    /// Delta-V magnitude at the connection.
    pub delta_v: f64,
    /// 2-D matching-plane coordinate, when the connection carries one.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub point2d: Option<[f64; 2]>,
    /// Source-branch arc summary.
    pub source: TransferArcSummaryDto,
    /// Target-branch arc summary.
    pub target: TransferArcSummaryDto,
}

fn transfer_kind_str(kind: TransferKind) -> &'static str {
    match kind {
        TransferKind::Ballistic => "ballistic",
        TransferKind::Impulsive => "impulsive",
    }
}

fn heteroclinic_connection_dto(candidate: &TransferCandidate) -> HeteroclinicConnectionDto {
    HeteroclinicConnectionDto {
        kind: transfer_kind_str(candidate.kind),
        delta_v: candidate.delta_v,
        point2d: candidate.point2d,
        source: transfer_arc_summary_dto(&candidate.source),
        target: transfer_arc_summary_dto(&candidate.target),
    }
}

fn build_heteroclinic_output(
    result: &TransferResult,
    projection: OutputProjection,
) -> Result<OperationOutput, CliError> {
    match projection {
        OutputProjection::CanonicalJson => {
            let connections = result
                .candidates
                .iter()
                .map(heteroclinic_connection_dto)
                .map(|connection| serde_json::to_value(connection).map_err(CliError::from))
                .collect::<Result<Vec<_>, _>>()?;
            let diagnostics: serde_json::Map<String, Value> = result
                .diagnostics
                .metadata
                .iter()
                .map(|(key, value)| (key.clone(), json!(value)))
                .collect();
            Ok(OperationOutput::single(json!({
                "ok": true,
                "operation": "cr3bp-heteroclinic",
                "strategy": result.strategy.as_str(),
                "connection_count": connections.len(),
                "connections": connections,
                "source_points2d": result.source_points2d,
                "target_points2d": result.target_points2d,
                "projection_labels": result.projection_labels,
                "diagnostics": Value::Object(diagnostics),
            })))
        }
        OutputProjection::NdjsonRows => Ok(OperationOutput::row_stream(
            true,
            result
                .candidates
                .iter()
                .enumerate()
                .map(|(index, candidate)| {
                    json!({
                        "index": index,
                        "kind": transfer_kind_str(candidate.kind),
                        "delta_v": candidate.delta_v,
                        "point2d": candidate.point2d,
                    })
                })
                .collect(),
        )),
    }
}

// ── cr3bp-center-manifold* output (chunk C) ──────────────────────────────────

/// A summary of the prepared CR3BP center-manifold normal form.
///
/// The underlying [`PreparedCr3bpCenterManifold`] carries a polynomial system
/// (`jac_h` / `clmo` tables) and a list of Lie-generating polynomials that are
/// not faithfully serializable as flat JSON. Rather than dump raw complex
/// coefficient tensors, this mirror surfaces the structural metadata that
/// characterizes the normal form: its truncation degree and the count of
/// generating-function terms.
#[derive(Debug, Serialize)]
pub struct NormalFormSummaryDto {
    /// Polynomial truncation degree of the reduced center-manifold Hamiltonian.
    pub degree: usize,
    /// Number of Lie-series generating functions produced by the reduction.
    pub generating_function_count: usize,
}

fn normal_form_summary_dto(prepared: &PreparedCr3bpCenterManifold) -> NormalFormSummaryDto {
    // `PreparedCenterManifold::tables().max_deg` is the polynomial truncation
    // degree; borrow it through the runtime accessor.
    let runtime: &PreparedCenterManifold = &prepared.runtime;
    NormalFormSummaryDto {
        degree: runtime.tables().max_deg,
        generating_function_count: prepared.generating_functions.len(),
    }
}

fn build_center_manifold_output(
    result: &Cr3bpCenterManifoldResult,
) -> Result<OperationOutput, CliError> {
    let json = json!({
        "ok": true,
        "operation": "cr3bp-center-manifold",
        "normal_form": normal_form_summary_dto(&result.prepared),
        "seed_state": state_dto(&result.seed_state),
    });
    Ok(OperationOutput::single(json))
}

/// Mirror of a [`CenterManifoldMapPoint`].
#[derive(Debug, Serialize)]
pub struct CenterManifoldMapPointDto {
    /// 2-D plane coordinate on the Poincare section.
    pub plane_point: [f64; 2],
    /// Full 4-D reduced center-manifold state `[q2, p2, q3, p3]`.
    pub reduced_state: [f64; 4],
    /// Nondimensional map time to reach this point.
    pub time: f64,
    /// 1-based map iteration this point belongs to.
    pub iteration: usize,
}

fn center_manifold_map_point_dto(point: &CenterManifoldMapPoint) -> CenterManifoldMapPointDto {
    CenterManifoldMapPointDto {
        plane_point: point.plane_point,
        reduced_state: point.reduced_state,
        time: point.time,
        iteration: point.iteration,
    }
}

fn build_center_manifold_map_output(
    result: &Cr3bpCenterManifoldMapResult,
    projection: OutputProjection,
) -> Result<OperationOutput, CliError> {
    let map: &CenterManifoldMapResult = &result.map;
    let points: Vec<Value> = map
        .points
        .iter()
        .map(center_manifold_map_point_dto)
        .map(|point| serde_json::to_value(point).map_err(CliError::from))
        .collect::<Result<_, _>>()?;
    Ok(match projection {
        OutputProjection::CanonicalJson => OperationOutput::single(json!({
            "ok": true,
            "operation": "cr3bp-center-manifold-map",
            "normal_form": normal_form_summary_dto(&result.prepared),
            "section_coord": map.section_coord.section_label(),
            "plane_labels": map.labels,
            "seed_count": map.seed_count,
            "iterations": map.iterations,
            "point_count": points.len(),
            "points": Value::Array(points),
        })),
        OutputProjection::NdjsonRows => OperationOutput::row_stream(true, points),
    })
}

fn build_center_manifold_lift_output(
    result: &Cr3bpCenterManifoldLiftResult,
) -> Result<OperationOutput, CliError> {
    let json = json!({
        "ok": true,
        "operation": "cr3bp-center-manifold-lift",
        "seed_state": state_dto(&result.seed_state),
    });
    Ok(OperationOutput::single(json))
}

// ── Dispatch entry points ────────────────────────────────────────────────────

/// Per-sub-operation descriptor: one entry wires the run, validate, and
/// example handlers for a `cr3bp-*` operation, so the three dispatch surfaces
/// below cannot list diverging operation sets.
struct Cr3bpOperation {
    /// Full catalog name (`cr3bp-<sub>`).
    name: &'static str,
    /// Deserialize, lower, run, and shape the operation.
    run: fn(Value, Context<'_>, OutputProjection) -> Result<OperationOutput, CliError>,
    /// Deserialize + lower without invoking the (expensive) service.
    validate: fn(Value) -> Result<(), CliError>,
    /// Canonical example envelope.
    example: fn() -> Value,
}

/// The CR3BP sub-operation table: each operation is defined exactly once.
static CR3BP_OPERATIONS: &[Cr3bpOperation] = &[
    Cr3bpOperation {
        name: "cr3bp-libration-points",
        run: run_libration_points,
        validate: validate_libration_points,
        example: libration_points_example,
    },
    Cr3bpOperation {
        name: "cr3bp-initial-condition",
        run: run_initial_condition,
        validate: validate_initial_condition,
        example: initial_condition_example,
    },
    Cr3bpOperation {
        name: "cr3bp-orbit-family",
        run: run_orbit_family,
        validate: validate_orbit_family,
        example: orbit_family_example,
    },
    Cr3bpOperation {
        name: "cr3bp-manifold",
        run: run_manifold,
        validate: validate_manifold,
        example: manifold_example,
    },
    Cr3bpOperation {
        name: "cr3bp-state-geometry",
        run: run_state_geometry,
        validate: validate_state_geometry,
        example: state_geometry_example,
    },
    Cr3bpOperation {
        name: "cr3bp-heteroclinic",
        run: run_heteroclinic,
        validate: validate_heteroclinic,
        example: heteroclinic_example,
    },
    Cr3bpOperation {
        name: "cr3bp-center-manifold",
        run: run_center_manifold,
        validate: validate_center_manifold,
        example: center_manifold_example,
    },
    Cr3bpOperation {
        name: "cr3bp-center-manifold-map",
        run: run_center_manifold_map,
        validate: validate_center_manifold_map,
        example: center_manifold_map_example,
    },
    Cr3bpOperation {
        name: "cr3bp-center-manifold-lift",
        run: run_center_manifold_lift,
        validate: validate_center_manifold_lift,
        example: center_manifold_lift_example,
    },
];

/// Look up a CR3BP sub-operation descriptor by its full catalog name.
fn find(operation: &str) -> Option<&'static Cr3bpOperation> {
    CR3BP_OPERATIONS.iter().find(|op| op.name == operation)
}

/// Deserialize an operation `spec` into its mirror DTO with an exact nested
/// JSON Pointer on failure.
fn spec_dto<T: serde::de::DeserializeOwned>(spec: Value) -> Result<T, CliError> {
    crate::error::deserialize_spec(spec)
}

// ── Per-sub-operation run handlers ───────────────────────────────────────────

fn run_libration_points(
    spec: Value,
    _ctx: Context<'_>,
    projection: OutputProjection,
) -> Result<OperationOutput, CliError> {
    let request = libration_points_request_from_dto(spec_dto(spec)?)?;
    // Capture the distance scale before the request is consumed so the
    // output can dimensionalize the libration-point positions.
    let distance_scale_km = request.system.distance_scale_km;
    let result = Cr3bpService::generate_libration_points(request).map_err(CliError::from)?;
    build_libration_points_output(&result.points, distance_scale_km, projection)
}

fn run_initial_condition(
    spec: Value,
    _ctx: Context<'_>,
    projection: OutputProjection,
) -> Result<OperationOutput, CliError> {
    let request = initial_condition_request_from_dto(spec_dto(spec)?)?;
    let result = Cr3bpService::generate_initial_condition(request).map_err(CliError::from)?;
    match projection {
        OutputProjection::CanonicalJson | OutputProjection::NdjsonRows => {
            build_initial_condition_output(&result)
        }
    }
}

fn run_orbit_family(
    spec: Value,
    ctx: Context<'_>,
    projection: OutputProjection,
) -> Result<OperationOutput, CliError> {
    let request = orbit_family_request_from_dto(spec_dto(spec)?)?;
    let result = Cr3bpService::generate_orbit_family(request, ctx).map_err(CliError::from)?;
    build_orbit_family_output(&result, projection)
}

fn run_manifold(
    spec: Value,
    _ctx: Context<'_>,
    projection: OutputProjection,
) -> Result<OperationOutput, CliError> {
    let request = manifold_request_from_dto(spec_dto(spec)?)?;
    let result = Cr3bpService::run_manifold(request).map_err(CliError::from)?;
    build_manifold_output(&result, projection)
}

fn run_state_geometry(
    spec: Value,
    ctx: Context<'_>,
    projection: OutputProjection,
) -> Result<OperationOutput, CliError> {
    let request = state_geometry_request_from_dto(spec_dto(spec)?)?;
    let result = Cr3bpService::state_geometry(request, ctx).map_err(CliError::from)?;
    match projection {
        OutputProjection::CanonicalJson | OutputProjection::NdjsonRows => {
            build_state_geometry_output(&result)
        }
    }
}

fn run_heteroclinic(
    spec: Value,
    ctx: Context<'_>,
    projection: OutputProjection,
) -> Result<OperationOutput, CliError> {
    let request = heteroclinic_request_from_dto(spec_dto(spec)?)?;
    let result =
        Cr3bpService::generate_heteroclinic_connections(request, ctx).map_err(CliError::from)?;
    build_heteroclinic_output(&result, projection)
}

fn run_center_manifold(
    spec: Value,
    _ctx: Context<'_>,
    projection: OutputProjection,
) -> Result<OperationOutput, CliError> {
    let request = center_manifold_request_from_dto(spec_dto(spec)?)?;
    let result = Cr3bpService::generate_center_manifold(request).map_err(CliError::from)?;
    match projection {
        OutputProjection::CanonicalJson | OutputProjection::NdjsonRows => {
            build_center_manifold_output(&result)
        }
    }
}

fn run_center_manifold_map(
    spec: Value,
    _ctx: Context<'_>,
    projection: OutputProjection,
) -> Result<OperationOutput, CliError> {
    let request = center_manifold_map_request_from_dto(spec_dto(spec)?)?;
    let result = Cr3bpService::generate_center_manifold_map(request).map_err(CliError::from)?;
    build_center_manifold_map_output(&result, projection)
}

fn run_center_manifold_lift(
    spec: Value,
    _ctx: Context<'_>,
    projection: OutputProjection,
) -> Result<OperationOutput, CliError> {
    let request = center_manifold_lift_request_from_dto(spec_dto(spec)?)?;
    let result = Cr3bpService::lift_center_manifold_point(request).map_err(CliError::from)?;
    match projection {
        OutputProjection::CanonicalJson | OutputProjection::NdjsonRows => {
            build_center_manifold_lift_output(&result)
        }
    }
}

// ── Per-sub-operation validate handlers ──────────────────────────────────────

fn validate_libration_points(spec: Value) -> Result<(), CliError> {
    libration_points_request_from_dto(spec_dto(spec)?).map(|_| ())
}

fn validate_initial_condition(spec: Value) -> Result<(), CliError> {
    initial_condition_request_from_dto(spec_dto(spec)?).map(|_| ())
}

fn validate_orbit_family(spec: Value) -> Result<(), CliError> {
    orbit_family_request_from_dto(spec_dto(spec)?).map(|_| ())
}

fn validate_manifold(spec: Value) -> Result<(), CliError> {
    manifold_request_from_dto(spec_dto(spec)?).map(|_| ())
}

fn validate_state_geometry(spec: Value) -> Result<(), CliError> {
    state_geometry_request_from_dto(spec_dto(spec)?).map(|_| ())
}

fn validate_heteroclinic(spec: Value) -> Result<(), CliError> {
    heteroclinic_request_from_dto(spec_dto(spec)?).map(|_| ())
}

fn validate_center_manifold(spec: Value) -> Result<(), CliError> {
    center_manifold_request_from_dto(spec_dto(spec)?).map(|_| ())
}

fn validate_center_manifold_map(spec: Value) -> Result<(), CliError> {
    center_manifold_map_request_from_dto(spec_dto(spec)?).map(|_| ())
}

fn validate_center_manifold_lift(spec: Value) -> Result<(), CliError> {
    center_manifold_lift_request_from_dto(spec_dto(spec)?).map(|_| ())
}

// ── Public dispatch surface ──────────────────────────────────────────────────

/// Deserialize, lower, run, and shape a CR3BP operation.
///
/// The concrete sub-operation is the full catalog name (`cr3bp-<sub>`) the CLI
/// selected. All Chunk A operations run under the analytic backend.
pub fn run(operation: &str, spec: Value, ctx: Context<'_>) -> Result<OperationOutput, CliError> {
    run_with_projection(operation, spec, ctx, OutputProjection::CanonicalJson)
}

/// Run a CR3BP operation while constructing only the selected output.
pub(crate) fn run_with_projection(
    operation: &str,
    spec: Value,
    ctx: Context<'_>,
    projection: OutputProjection,
) -> Result<OperationOutput, CliError> {
    match find(operation) {
        Some(op) => (op.run)(spec, ctx, projection),
        None => Err(unsupported(operation)),
    }
}

/// Validate a CR3BP spec by running the cheap part of the lowering chain
/// (deserialization + `into_core` request construction) without invoking the
/// (expensive) service.
pub fn validate(operation: &str, spec: Value) -> Result<(), CliError> {
    match find(operation) {
        Some(op) => (op.validate)(spec),
        None => Err(unsupported(operation)),
    }
}

/// Mark CR3BP operations not implemented in this build as structurally
/// unsupported.
pub fn unsupported(operation: &str) -> CliError {
    CliError::unsupported(format!(
        "operation '{operation}' is not supported: \
         this cr3bp operation is not implemented in this build"
    ))
}

/// Canonical example envelopes for the implemented CR3BP operations.
pub fn example(operation: &str) -> Option<Value> {
    Some((find(operation)?.example)())
}

fn libration_points_example() -> Value {
    json!({
        "schema_version": "1",
        "operation": "cr3bp-libration-points",
        "spec": {
            "system": { "name": "earth_moon" }
        }
    })
}

fn initial_condition_example() -> Value {
    json!({
        "schema_version": "1",
        "operation": "cr3bp-initial-condition",
        "spec": {
            "system": { "name": "earth_moon" },
            "family": "halo",
            "libration_point": 1,
            "amplitude_z": 0.01,
            "zenith": "northern"
        }
    })
}

fn orbit_family_example() -> Value {
    json!({
        "schema_version": "1",
        "operation": "cr3bp-orbit-family",
        "spec": {
            "system": { "name": "earth_moon" },
            "family": "lyapunov",
            "libration_point": 1,
            "amplitude_x": 0.01,
            "target": "auto",
            "step_size": 0.02,
            "max_members": 3,
            "propagation_steps": 32
        }
    })
}

fn manifold_example() -> Value {
    json!({
        "schema_version": "1",
        "operation": "cr3bp-manifold",
        "spec": {
            "system": { "name": "earth_moon" },
            "family": "lyapunov",
            "libration_point": 1,
            "amplitude_x": 0.01,
            "stable": false,
            "direction": "positive",
            "step": 0.5,
            "integration_fraction": 0.1,
            "eigenvector_index": 1,
            "displacement": 1.0e-6,
            "dt": 1.0e-2,
            "method": "adaptive",
            "order": 8,
            "propagation_steps": 1000
        }
    })
}

fn state_geometry_example() -> Value {
    json!({
        "schema_version": "1",
        "operation": "cr3bp-state-geometry",
        "spec": {
            "system": { "name": "earth_moon" },
            "state": [0.8, 0.0, 0.0, 0.0, 0.2, 0.0]
        }
    })
}

fn heteroclinic_example() -> Value {
    let branch = |stable: bool| {
        json!({
            "system": { "name": "earth_moon" },
            "family": "lyapunov",
            "libration_point": 1,
            "amplitude_x": 0.01,
            "stable": stable,
            "direction": "positive",
            "step": 0.5,
            "integration_fraction": 0.4,
            "eigenvector_index": 1,
            "displacement": 1.0e-6,
            "dt": 1.0e-2,
            "method": "adaptive",
            "order": 8,
            "propagation_steps": 1000
        })
    };
    json!({
        "schema_version": "1",
        "operation": "cr3bp-heteroclinic",
        "spec": {
            "source": branch(false),
            "target": branch(true),
            "section_component": 0,
            "projection": [1, 4],
            "section_offset": 0.8369,
            "projection_labels": ["y", "vy"],
            "delta_v_tol": 1.0e-3,
            "ballistic_tol": 1.0e-6,
            "eps2d": 1.0e-2
        }
    })
}

fn center_manifold_example() -> Value {
    json!({
        "schema_version": "1",
        "operation": "cr3bp-center-manifold",
        "spec": {
            "system": { "name": "earth_moon" },
            "libration_point": 1,
            "degree": 4,
            "energy": 0.01,
            "section_coord": "q3"
        }
    })
}

fn center_manifold_map_example() -> Value {
    json!({
        "schema_version": "1",
        "operation": "cr3bp-center-manifold-map",
        "spec": {
            "system": { "name": "earth_moon" },
            "libration_point": 1,
            "degree": 4,
            "energy": 0.01,
            "section_coord": "q3",
            "seeding_strategy": { "kind": "axis_aligned" },
            "n_seeds": 8,
            "iterations": 4
        }
    })
}

fn center_manifold_lift_example() -> Value {
    json!({
        "schema_version": "1",
        "operation": "cr3bp-center-manifold-lift",
        "spec": {
            "system": { "name": "earth_moon" },
            "libration_point": 1,
            "degree": 4,
            "energy": 0.01,
            "section_coord": "q3",
            "point": [0.0, 0.0]
        }
    })
}

#[cfg(test)]
mod tests {
    use native_core::{
        dynamics::cr3bp::Cr3bpManifoldIntegrator,
        mission::spacecraft::{FrameSpec, TimeTag},
    };

    use super::*;

    fn combine_projection_outputs(
        mut canonical: OperationOutput,
        rows: OperationOutput,
    ) -> OperationOutput {
        assert!(canonical.rows.is_none());
        assert_eq!(rows.json, json!({ "ok": true }));
        canonical.rows = rows.rows;
        canonical
    }

    fn libration_spec() -> Value {
        libration_points_example()["spec"].clone()
    }

    fn ic_spec() -> Value {
        initial_condition_example()["spec"].clone()
    }

    fn family_spec() -> Value {
        orbit_family_example()["spec"].clone()
    }

    #[test]
    fn libration_points_request_lowers_named_system() {
        let dto: Cr3bpLibrationPointsDto =
            serde_json::from_value(libration_spec()).expect("spec should deserialize");
        let request = libration_points_request_from_dto(dto).expect("named system should lower");
        assert_eq!(request.system.primary.as_str(), "earth");
        assert_eq!(request.system.secondary.as_str(), "moon");
    }

    #[test]
    fn typed_system_lowers_through_new() {
        let spec = json!({
            "system": {
                "primary": "earth",
                "secondary": "moon",
                "mu_primary": 398600.435507,
                "mu_secondary": 4902.800066,
                "distance_scale_km": 384400.0
            }
        });
        let dto: Cr3bpLibrationPointsDto =
            serde_json::from_value(spec).expect("typed spec should deserialize");
        let request = libration_points_request_from_dto(dto).expect("typed system should lower");
        assert!((request.system.mu.raw() - 0.012150585).abs() < 1e-6);
        assert_eq!(request.system.named_id, None);
    }

    #[test]
    fn system_rejects_named_and_typed_together() {
        let spec = json!({
            "system": { "name": "earth_moon", "primary": "earth" }
        });
        let dto: Cr3bpLibrationPointsDto =
            serde_json::from_value(spec).expect("spec should deserialize");
        let err = libration_points_request_from_dto(dto)
            .expect_err("mixing name and typed fields must fail");
        assert_eq!(err.kind, crate::error::ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/system"));
    }

    #[test]
    fn system_rejects_empty() {
        let spec = json!({ "system": {} });
        let dto: Cr3bpLibrationPointsDto =
            serde_json::from_value(spec).expect("spec should deserialize");
        let err = libration_points_request_from_dto(dto).expect_err("empty system must fail");
        assert_eq!(err.kind, crate::error::ErrorKind::Validation);
    }

    #[test]
    fn libration_point_index_out_of_range_is_validation_error() {
        let mut spec = ic_spec();
        spec["libration_point"] = json!(9);
        let err = validate("cr3bp-initial-condition", spec)
            .expect_err("libration point 9 must be rejected");
        assert_eq!(err.kind, crate::error::ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/libration_point"));
    }

    #[test]
    fn initial_condition_request_lowers_halo() {
        let dto: Cr3bpInitialConditionDto =
            serde_json::from_value(ic_spec()).expect("spec should deserialize");
        let request = initial_condition_request_from_dto(dto).expect("halo IC should lower");
        assert!(matches!(
            request.family,
            native_core::dynamics::cr3bp::service::Cr3bpInitialConditionFamily::Periodic(_)
        ));
        assert_eq!(request.amplitude_z, Some(0.01));
    }

    #[test]
    fn orbit_family_request_lowers_lyapunov() {
        let dto: Cr3bpOrbitFamilyDto =
            serde_json::from_value(family_spec()).expect("spec should deserialize");
        let request = orbit_family_request_from_dto(dto).expect("lyapunov family should lower");
        assert_eq!(request.max_members, 3);
        assert_eq!(request.propagation_steps, 32);
        assert_eq!(request.seed.amplitude_x, Some(0.01));
        // The seed mu is derived from the resolved system.
        assert!((request.seed.mu - request.system.mu.raw()).abs() < 1e-15);
    }

    #[test]
    fn validate_accepts_all_examples() {
        validate("cr3bp-libration-points", libration_spec()).expect("libration example valid");
        validate("cr3bp-initial-condition", ic_spec()).expect("ic example valid");
        validate("cr3bp-orbit-family", family_spec()).expect("family example valid");
    }

    #[test]
    fn libration_points_output_has_five_rows() {
        // Earth-Moon mu; compute directly through the service (analytic).
        let dto: Cr3bpLibrationPointsDto =
            serde_json::from_value(libration_spec()).expect("deserialize");
        let request = libration_points_request_from_dto(dto).expect("lower");
        let distance_scale_km = request.system.distance_scale_km;
        let result = Cr3bpService::generate_libration_points(request).expect("service");
        let out = combine_projection_outputs(
            build_libration_points_output(
                &result.points,
                distance_scale_km,
                OutputProjection::CanonicalJson,
            )
            .expect("canonical output"),
            build_libration_points_output(
                &result.points,
                distance_scale_km,
                OutputProjection::NdjsonRows,
            )
            .expect("row output"),
        );
        assert_eq!(out.json["ok"], true);
        assert_eq!(out.json["operation"], "cr3bp-libration-points");
        let rows = out.rows.expect("libration points emit rows");
        assert_eq!(rows.len(), 5, "five libration points");
        assert_eq!(rows[0]["label"], "L1");
        assert_eq!(rows[4]["label"], "L5");
        for row in rows {
            if let Some(modes) = row["linear_modes"].as_object() {
                assert!(modes["real"].is_null() || modes["real"].as_f64().unwrap().is_finite());
                assert!(
                    modes["oscillatory"]
                        .as_array()
                        .unwrap()
                        .iter()
                        .all(|value| value.as_f64().unwrap().is_finite())
                );
            } else {
                assert!(row["linear_modes"].is_null());
            }
        }
    }

    #[test]
    fn cr3bp_state_outputs_use_explicit_stable_time_frame_and_layout_wire_tags() {
        let state = SpacecraftState::translational(
            TimeTag::Nondimensional(0.25),
            FrameSpec::rotating_nondimensional("earth_moon_rotating"),
            [0.8, 0.0, 0.0],
            [0.0, 0.2, 0.0],
        )
        .expect("representative CR3BP state should validate");
        let value = serde_json::to_value(state_dto(&state)).expect("state DTO should serialize");

        assert_eq!(
            value["time"],
            json!({ "kind": "nondimensional", "value": 0.25 })
        );
        assert_eq!(
            value["frame"],
            json!({
                "name": "earth_moon_rotating",
                "semantics": "rotating_nondimensional"
            })
        );
        assert_eq!(value["layout"], "translational6");
        assert_eq!(value["state_vector"].as_array().unwrap().len(), 6);

        let encoded = serde_json::to_string(&value).unwrap();
        assert!(!encoded.contains("Nondimensional"));
        assert!(!encoded.contains("FrameSpec"));
        assert!(!encoded.contains("Translational6"));
    }

    // ── Chunk B (manifolds + geometry) ───────────────────────────────────────

    fn manifold_spec() -> Value {
        manifold_example()["spec"].clone()
    }

    fn state_geometry_spec() -> Value {
        state_geometry_example()["spec"].clone()
    }

    fn heteroclinic_spec() -> Value {
        heteroclinic_example()["spec"].clone()
    }

    /// Analytic backend for the geometry / heteroclinic service calls: identity
    /// frames and zero ephemeris. Body radii come from the body registry, not
    /// from SPICE, so state-geometry body-surface tests still work.
    struct NullSpice;

    impl native_core::environment::spice::SpiceBackend for NullSpice {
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
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> native_core::runtime::errors::LeibnizResult<[[f64; 3]; 3]> {
            Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
        }

        fn sxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> native_core::runtime::errors::LeibnizResult<[[f64; 6]; 6]> {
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
        ) -> native_core::runtime::errors::LeibnizResult<[f64; 6]> {
            Ok([0.0; 6])
        }
    }

    #[test]
    fn orbit_family_output_preserves_continuation_convergence_and_termination_tags() {
        use native_core::{environment::bodies::BodyRegistry, runtime::context::Context};

        let dto: Cr3bpOrbitFamilyDto = serde_json::from_value(family_spec()).expect("deserialize");
        let request = orbit_family_request_from_dto(dto).expect("lower");
        let spice = NullSpice;
        let bodies = BodyRegistry::default_solar_system();
        let result = Cr3bpService::generate_orbit_family(request, Context::new(&spice, &bodies))
            .expect("orbit-family service");
        let output = combine_projection_outputs(
            build_orbit_family_output(&result, OutputProjection::CanonicalJson)
                .expect("canonical orbit family"),
            build_orbit_family_output(&result, OutputProjection::NdjsonRows)
                .expect("orbit-family rows"),
        );

        assert_eq!(
            output.json["termination"],
            result.continuation.termination().stable_tag()
        );
        assert_eq!(
            output.json["accepted_count"],
            result.continuation.accepted_count
        );
        assert_eq!(
            output.json["members"][0]["convergence"],
            "corrector_converged"
        );
        for row in output.rows.expect("orbit-family rows") {
            assert_eq!(row["convergence"], "corrector_converged");
            assert_eq!(
                row["termination"],
                result.continuation.termination().stable_tag()
            );
        }
    }

    #[test]
    fn manifold_request_lowers_from_example() {
        let dto: Cr3bpManifoldDto =
            serde_json::from_value(manifold_spec()).expect("spec should deserialize");
        let request = manifold_request_from_dto(dto).expect("manifold spec should lower");
        assert_eq!(request.system.primary.as_str(), "earth");
        assert!(!request.stable);
        assert_eq!(request.method, Cr3bpManifoldIntegrator::Adaptive);
        assert_eq!(request.eigenvector_index, 1);
        assert_eq!(request.amplitude_x, Some(0.01));
    }

    #[test]
    fn manifold_dto_default_step_budget_has_adaptive_integration_margin() {
        let mut spec = manifold_spec();
        spec.as_object_mut()
            .expect("manifold spec should be an object")
            .remove("propagation_steps");
        let dto: Cr3bpManifoldDto =
            serde_json::from_value(spec).expect("defaulted spec should deserialize");

        assert_eq!(dto.propagation_steps, 10_000);
    }

    #[test]
    fn manifold_method_maps_to_integrator() {
        for (tag, expected) in [
            ("fixed", Cr3bpManifoldIntegrator::Fixed),
            ("adaptive", Cr3bpManifoldIntegrator::Adaptive),
            ("symplectic", Cr3bpManifoldIntegrator::Symplectic),
        ] {
            let mut spec = manifold_spec();
            spec["method"] = json!(tag);
            let dto: Cr3bpManifoldDto = serde_json::from_value(spec).expect("deserialize");
            let request = manifold_request_from_dto(dto).expect("lower");
            assert_eq!(request.method, expected);
        }
    }

    #[test]
    fn manifold_run_emits_branch_rows_and_corrected_orbit() {
        // `run_manifold` is fully analytic; no Context required.
        let dto: Cr3bpManifoldDto = serde_json::from_value(manifold_spec()).expect("deserialize");
        let request = manifold_request_from_dto(dto).expect("lower");
        let result = Cr3bpService::run_manifold(request).expect("manifold service");
        let out = combine_projection_outputs(
            build_manifold_output(&result, OutputProjection::CanonicalJson)
                .expect("canonical output"),
            build_manifold_output(&result, OutputProjection::NdjsonRows).expect("row output"),
        );
        assert_eq!(out.json["ok"], true);
        assert_eq!(out.json["operation"], "cr3bp-manifold");
        assert!(out.json["branch_count"].as_u64().unwrap() >= 1);
        assert_eq!(out.json["time_direction"], "forward");
        assert_eq!(out.json["integrator"], "dop853");
        let rows = out.rows.expect("manifold emits per-branch rows");
        assert!(!rows.is_empty());
        assert!(rows[0]["n_points"].as_u64().unwrap() >= 2);
        // The corrected seed orbit is surfaced with a finite period.
        assert!(out.json["corrected_orbit"]["period_nd"].as_f64().unwrap() > 0.0);
    }

    #[test]
    fn state_geometry_request_lowers_from_example() {
        let dto: Cr3bpStateGeometryDto =
            serde_json::from_value(state_geometry_spec()).expect("spec should deserialize");
        let request =
            state_geometry_request_from_dto(dto).expect("state-geometry spec should lower");
        assert_eq!(request.state[0], 0.8);
        assert_eq!(request.system.primary.as_str(), "earth");
    }

    #[test]
    fn state_geometry_run_reports_secondary_surface() {
        use native_core::{environment::bodies::BodyRegistry, runtime::context::Context};

        let spice = NullSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);

        // Place the state at the secondary (Moon) center so r2 == 0 and the
        // inside-secondary flag trips.
        let dto: Cr3bpStateGeometryDto =
            serde_json::from_value(state_geometry_spec()).expect("deserialize");
        let mut request = state_geometry_request_from_dto(dto).expect("lower");
        let mu = request.system.mu.raw();
        request.state = [1.0 - mu, 0.0, 0.0, 0.0, 0.0, 0.0];

        let result = Cr3bpService::state_geometry(request, ctx).expect("state-geometry service");
        let out = build_state_geometry_output(&result).expect("build output");
        assert_eq!(out.json["ok"], true);
        assert_eq!(out.json["operation"], "cr3bp-state-geometry");
        assert!(out.json["r2"].as_f64().unwrap().abs() < 1.0e-12);
        assert_eq!(out.json["inside_secondary"], true);
        assert!(out.json["secondary_surface_radius"].is_number());
        // A single object, no rows.
        assert!(out.rows.is_none());
    }

    #[test]
    fn heteroclinic_request_lowers_both_branches() {
        let dto: Cr3bpHeteroclinicDto =
            serde_json::from_value(heteroclinic_spec()).expect("spec should deserialize");
        let request = heteroclinic_request_from_dto(dto).expect("heteroclinic spec should lower");
        assert!(!request.source.stable, "source is the unstable branch");
        assert!(request.target.stable, "target is the stable branch");
        assert_eq!(request.section_component, 0);
        assert_eq!(request.projection.axes(), [1, 4]);
        assert_eq!(
            request.projection_labels,
            ("y".to_string(), "vy".to_string())
        );
    }

    #[test]
    fn heteroclinic_rejects_removed_labels_alias() {
        let mut spec = heteroclinic_spec();
        let object = spec
            .as_object_mut()
            .expect("heteroclinic fixture must be an object");
        object.remove("projection_labels");
        object.insert("labels".to_string(), json!(["legacy_u", "legacy_v"]));

        let error = serde_json::from_value::<Cr3bpHeteroclinicDto>(spec)
            .expect_err("removed labels alias must not bypass the canonical field name");
        assert!(error.to_string().contains("unknown field `labels`"));
    }

    #[test]
    fn heteroclinic_branch_error_is_rerooted_under_source() {
        let mut spec = heteroclinic_spec();
        // Break the source branch's system so its `/spec/system` error re-roots
        // under `/spec/source/system`.
        spec["source"]["system"] = json!({ "name": "earth_moon", "primary": "earth" });
        let err = validate("cr3bp-heteroclinic", spec)
            .expect_err("mixed named/typed source system must fail");
        assert_eq!(err.kind, crate::error::ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/source/system"));
    }

    #[test]
    fn heteroclinic_projection_is_validated_during_lowering() {
        let mut spec = heteroclinic_spec();
        spec["projection"] = json!([1, 1]);
        let error = validate("cr3bp-heteroclinic", spec)
            .expect_err("duplicate projection axes must fail validation");

        assert_eq!(error.path.as_deref(), Some("/spec/projection"));
    }

    #[test]
    fn heteroclinic_direction_is_validated_during_lowering() {
        let mut spec = heteroclinic_spec();
        spec["section_direction"] = json!(2);
        let error = validate("cr3bp-heteroclinic", spec)
            .expect_err("unknown crossing direction must fail validation");

        assert_eq!(error.path.as_deref(), Some("/spec/section_direction"));
    }

    #[test]
    fn validate_accepts_all_chunk_b_examples() {
        validate("cr3bp-manifold", manifold_spec()).expect("manifold example valid");
        validate("cr3bp-state-geometry", state_geometry_spec())
            .expect("state-geometry example valid");
        validate("cr3bp-heteroclinic", heteroclinic_spec()).expect("heteroclinic example valid");
    }

    #[test]
    fn manifold_step_out_of_range_is_validation_error() {
        // `step` bounds are enforced by the core `run_manifold` service (not the
        // cheap lowering path), so drive the full run to surface it.
        let mut spec = manifold_spec();
        spec["step"] = json!(2.0);
        let dto: Cr3bpManifoldDto = serde_json::from_value(spec).expect("deserialize");
        let request = manifold_request_from_dto(dto).expect("lower (bounds are core-side)");
        let err = Cr3bpService::run_manifold(request)
            .map_err(CliError::from)
            .expect_err("step > 1 must be rejected by the service");
        assert_eq!(err.kind, crate::error::ErrorKind::Validation);
    }

    #[test]
    fn unsupported_carries_unsupported_kind() {
        assert_eq!(
            unsupported("cr3bp-not-a-real-op").kind,
            crate::error::ErrorKind::Unsupported
        );
    }

    // ── Chunk C (center manifold) ────────────────────────────────────────────

    fn center_manifold_spec() -> Value {
        center_manifold_example()["spec"].clone()
    }

    fn center_manifold_map_spec() -> Value {
        center_manifold_map_example()["spec"].clone()
    }

    fn center_manifold_lift_spec() -> Value {
        center_manifold_lift_example()["spec"].clone()
    }

    #[test]
    fn center_manifold_request_lowers_from_example() {
        let dto: Cr3bpCenterManifoldDto =
            serde_json::from_value(center_manifold_spec()).expect("spec should deserialize");
        let request = center_manifold_request_from_dto(dto).expect("cm spec should lower");
        assert_eq!(request.system.primary.as_str(), "earth");
        assert_eq!(request.degree.get(), 4);
        assert_eq!(request.energy, 0.01);
        assert!(matches!(
            request.section_coord,
            native_core::dynamics::center_manifold::CenterSectionCoord::Q3
        ));
    }

    #[test]
    fn center_manifold_degree_is_validated_during_lowering() {
        let mut spec = center_manifold_spec();
        spec["degree"] = json!(13);
        let error = validate("cr3bp-center-manifold", spec)
            .expect_err("unsupported degree must fail before normal-form allocation");

        assert_eq!(error.kind, crate::error::ErrorKind::Validation);
        assert_eq!(error.path.as_deref(), Some("/spec/degree"));
    }

    #[test]
    fn center_manifold_map_seeding_strategy_lowers() {
        let mut spec = center_manifold_map_spec();
        spec["seeding_strategy"] = json!({ "kind": "single_axis", "axis": "p2" });
        let dto: Cr3bpCenterManifoldMapDto = serde_json::from_value(spec).expect("deserialize");
        let request = center_manifold_map_request_from_dto(dto).expect("lower");
        assert!(matches!(
            request.seeding_strategy,
            Some(
                native_core::dynamics::center_manifold::CenterManifoldSeedingStrategy::SingleAxis { .. }
            )
        ));
        assert_eq!(request.n_seeds, Some(8));
        assert_eq!(request.iterations, Some(4));
    }

    #[test]
    fn center_manifold_lift_request_lowers_point() {
        let dto: Cr3bpCenterManifoldLiftDto =
            serde_json::from_value(center_manifold_lift_spec()).expect("spec should deserialize");
        let request = center_manifold_lift_request_from_dto(dto).expect("lift spec should lower");
        assert_eq!(request.point, [0.0, 0.0]);
        assert_eq!(request.degree.get(), 4);
    }

    #[test]
    fn center_manifold_libration_index_out_of_range_is_validation_error() {
        let mut spec = center_manifold_spec();
        spec["libration_point"] = json!(9);
        let err = validate("cr3bp-center-manifold", spec)
            .expect_err("libration point 9 must be rejected");
        assert_eq!(err.kind, crate::error::ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/libration_point"));
    }

    #[test]
    fn validate_accepts_all_chunk_c_examples() {
        validate("cr3bp-center-manifold", center_manifold_spec())
            .expect("center-manifold example valid");
        validate("cr3bp-center-manifold-map", center_manifold_map_spec())
            .expect("center-manifold-map example valid");
        validate("cr3bp-center-manifold-lift", center_manifold_lift_spec())
            .expect("center-manifold-lift example valid");
    }

    #[test]
    fn center_manifold_run_surfaces_normal_form_and_seed_state() {
        // `generate_center_manifold` is fully analytic; no Context required.
        let dto: Cr3bpCenterManifoldDto =
            serde_json::from_value(center_manifold_spec()).expect("deserialize");
        let request = center_manifold_request_from_dto(dto).expect("lower");
        let result =
            Cr3bpService::generate_center_manifold(request).expect("center-manifold service");
        let out = build_center_manifold_output(&result).expect("build output");
        assert_eq!(out.json["ok"], true);
        assert_eq!(out.json["operation"], "cr3bp-center-manifold");
        assert_eq!(out.json["normal_form"]["degree"], 4);
        assert!(
            out.json["normal_form"]["generating_function_count"]
                .as_u64()
                .unwrap()
                >= 1
        );
        assert_eq!(
            out.json["seed_state"]["state_vector"]
                .as_array()
                .unwrap()
                .len(),
            6
        );
        assert!(out.rows.is_none());
    }

    #[test]
    fn center_manifold_map_run_emits_point_rows() {
        let dto: Cr3bpCenterManifoldMapDto =
            serde_json::from_value(center_manifold_map_spec()).expect("deserialize");
        let request = center_manifold_map_request_from_dto(dto).expect("lower");
        let result = Cr3bpService::generate_center_manifold_map(request)
            .expect("center-manifold-map service");
        let out = combine_projection_outputs(
            build_center_manifold_map_output(&result, OutputProjection::CanonicalJson)
                .expect("canonical output"),
            build_center_manifold_map_output(&result, OutputProjection::NdjsonRows)
                .expect("row output"),
        );
        assert_eq!(out.json["ok"], true);
        assert_eq!(out.json["operation"], "cr3bp-center-manifold-map");
        assert_eq!(out.json["section_coord"], "q3");
        assert_eq!(out.json["plane_labels"], json!(["q2", "p2"]));
        let rows = out.rows.expect("map emits per-point rows");
        assert_eq!(rows.len() as u64, out.json["point_count"].as_u64().unwrap());
        assert!(!rows.is_empty(), "map should produce at least one point");
        // Each row carries a 4D reduced state and an iteration index.
        assert_eq!(rows[0]["reduced_state"].as_array().unwrap().len(), 4);
        assert!(rows[0]["iteration"].as_u64().unwrap() >= 1);
    }

    #[test]
    fn center_manifold_lift_run_surfaces_seed_state() {
        let dto: Cr3bpCenterManifoldLiftDto =
            serde_json::from_value(center_manifold_lift_spec()).expect("deserialize");
        let request = center_manifold_lift_request_from_dto(dto).expect("lower");
        let result = Cr3bpService::lift_center_manifold_point(request)
            .expect("center-manifold-lift service");
        let out = build_center_manifold_lift_output(&result).expect("build output");
        assert_eq!(out.json["ok"], true);
        assert_eq!(out.json["operation"], "cr3bp-center-manifold-lift");
        assert_eq!(
            out.json["seed_state"]["state_vector"]
                .as_array()
                .unwrap()
                .len(),
            6
        );
        assert!(out.rows.is_none());
    }
}
