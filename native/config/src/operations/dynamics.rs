//! The dynamics-analysis operations `correct` and `continuation`.
//!
//! Recipe (mirrors `propagate` / `cr3bp`): deserialize the envelope spec into a
//! mirror DTO ([`crate::dto::dynamics`]), lower it into a core *spec* through
//! the DTO `into_core_spec`, hand the spec to the core validated constructor
//! (`CorrectionRequest::from_spec` / `ContinuationRequest::from_spec`) which
//! performs all structural validation, run the core service, then shape the
//! result into an [`OperationOutput`] by reading the result type's public
//! fields.
//!
//! Both operations are fully analytic (CR3BP periodic-orbit correction /
//! continuation integrate from the seed state and mass ratio alone), so no
//! SPICE backend is required. The natural array result — corrected family
//! members for `continuation` — is surfaced through `OperationOutput.rows` for
//! ndjson; `correct` produces a single corrected orbit.

use native_core::{
    dynamics::{
        continuation::{
            request::ContinuationRequest,
            service::ContinuationService,
            types::{
                ContinuationPoint, ContinuationPointConvergence, ContinuationPointDiagnostics,
                ContinuationResult, ContinuationSpec,
            },
        },
        correctors::{
            request::CorrectionRequest,
            service::CorrectionService,
            types::{CorrectionResult, CorrectionSpec},
        },
    },
    runtime::validation::Validatable,
};
use serde::Serialize;
use serde_json::{Value, json};

use crate::{
    dto::dynamics::{ContinuationDto, CorrectionDto},
    error::{CliError, deserialize_spec},
    registry::{OperationOutput, OutputProjection},
};

// ── DTO -> core request ──────────────────────────────────────────────────────

/// Lower a [`CorrectionDto`] into a validated [`CorrectionRequest`].
///
/// `CorrectionRequest::from_spec` runs the full structural validation
/// (mass-ratio range, finite state, tolerance bounds, fixed-step method,
/// attempt caps), so any invalid input surfaces here as a core error.
fn correction_request_from_dto(dto: CorrectionDto) -> Result<CorrectionRequest, CliError> {
    let spec = dto.into_core_spec()?;
    CorrectionRequest::from_spec(CorrectionSpec::Cr3bpPeriodicOrbit(spec))
        .map_err(|e| CliError::from(e).at("/spec"))
}

/// Lower a [`ContinuationDto`] into a validated [`ContinuationRequest`].
///
/// `ContinuationRequest::from_spec` runs the full structural validation
/// (parameter-dimension consistency, step / target bounds, pseudo-arclength
/// cross-field rules) including re-validating the embedded seed correction
/// request.
fn continuation_request_from_dto(dto: ContinuationDto) -> Result<ContinuationRequest, CliError> {
    let spec = dto.into_core_spec()?;
    ContinuationRequest::from_spec(ContinuationSpec::Cr3bpPeriodicOrbit(spec))
        .map_err(|e| CliError::from(e).at("/spec"))
}

// ── Output mirror DTOs ───────────────────────────────────────────────────────

/// Mirror of [`CorrectionResult`].
#[derive(Debug, Serialize)]
struct CorrectionResultDto {
    /// Corrected initial state (rotating-frame nondimensional).
    corrected_state: Vec<f64>,
    /// State at the half-period event crossing.
    event_state: Vec<f64>,
    /// Nondimensional half-period event time.
    event_time: f64,
    /// Nondimensional half-period.
    half_period: f64,
    /// Nondimensional full period (`2 * half_period`).
    full_period: f64,
    /// Newton iterations taken.
    iterations: usize,
    /// Final residual norm.
    residual_norm: f64,
    /// Final residual vector.
    residual: Vec<f64>,
}

fn correction_result_dto(result: &CorrectionResult) -> CorrectionResultDto {
    CorrectionResultDto {
        corrected_state: result.corrected_state.clone(),
        event_state: result.event_state.clone(),
        event_time: result.event_time,
        half_period: result.half_period,
        full_period: 2.0 * result.half_period,
        iterations: result.iterations,
        residual_norm: result.residual_norm,
        residual: result.residual.clone(),
    }
}

fn build_correction_output(result: &CorrectionResult) -> Result<OperationOutput, CliError> {
    let dto = correction_result_dto(result);
    let json = json!({
        "ok": true,
        "operation": "correct",
        "convergence": ContinuationPointConvergence::CorrectorConverged.stable_tag(),
        "result": serde_json::to_value(&dto).map_err(CliError::from)?,
    });
    Ok(OperationOutput::single(json))
}

/// Mirror of [`ContinuationPointDiagnostics`]. Complex arrays are flattened to
/// `[re, im]` pairs; the raw monodromy matrix is surfaced as a flat 36-element
/// row-major vector.
#[derive(Debug, Serialize)]
struct ContinuationPointDiagnosticsDto {
    /// Flattened 6x6 monodromy matrix (row-major, 36 elements), when requested.
    #[serde(skip_serializing_if = "Option::is_none")]
    monodromy: Option<Vec<f64>>,
    /// Three stability indices as `[re, im]` pairs, when requested.
    #[serde(skip_serializing_if = "Option::is_none")]
    stability_indices: Option<Vec<[f64; 2]>>,
    /// Six monodromy eigenvalues as `[re, im]` pairs, when requested.
    #[serde(skip_serializing_if = "Option::is_none")]
    eigenvalues: Option<Vec<[f64; 2]>>,
}

fn diagnostics_dto(diag: &ContinuationPointDiagnostics) -> ContinuationPointDiagnosticsDto {
    ContinuationPointDiagnosticsDto {
        monodromy: diag.monodromy.map(|m| m.to_vec()),
        stability_indices: diag
            .stability_indices
            .map(|s| s.iter().map(|z| [z.re, z.im]).collect()),
        eigenvalues: diag
            .eigenvalues
            .map(|e| e.iter().map(|z| [z.re, z.im]).collect()),
    }
}

/// Mirror of a [`ContinuationPoint`] (one accepted family member).
#[derive(Debug, Serialize)]
struct ContinuationPointDto {
    /// Corrected orbit state at this member (rotating-frame nondimensional).
    corrected_state: Vec<f64>,
    /// State at the member's half-period event crossing.
    event_state: Vec<f64>,
    /// Nondimensional half-period event time.
    event_time: f64,
    /// Nondimensional half-period.
    half_period: f64,
    /// Nondimensional full period.
    full_period: f64,
    /// Continuation-parameter values at this member.
    parameter_values: Vec<f64>,
    /// Norm of the correction delta that produced this member.
    correction_delta_norm: f64,
    /// Corrector residual norm at this member.
    corrector_residual_norm: f64,
    /// Corrector iterations at this member.
    iterations: usize,
    /// Stable convergence outcome carried from the successful corrector.
    convergence: &'static str,
    /// Optional per-member diagnostics (monodromy / stability).
    #[serde(skip_serializing_if = "Option::is_none")]
    diagnostics: Option<ContinuationPointDiagnosticsDto>,
}

fn continuation_point_dto(point: &ContinuationPoint) -> ContinuationPointDto {
    ContinuationPointDto {
        corrected_state: point.corrected_state.clone(),
        event_state: point.event_state.clone(),
        event_time: point.event_time,
        half_period: point.half_period,
        full_period: point.full_period,
        parameter_values: point.parameter_values.clone(),
        correction_delta_norm: point.correction_delta_norm,
        corrector_residual_norm: point.corrector_residual_norm,
        iterations: point.iterations,
        convergence: point.convergence().stable_tag(),
        diagnostics: point.diagnostics.as_ref().map(diagnostics_dto),
    }
}

fn build_continuation_output(
    result: &ContinuationResult,
    projection: OutputProjection,
) -> Result<OperationOutput, CliError> {
    match projection {
        OutputProjection::CanonicalJson => {
            let members: Vec<Value> = result
                .points
                .iter()
                .map(continuation_point_dto)
                .map(|point| serde_json::to_value(point).map_err(CliError::from))
                .collect::<Result<_, _>>()?;
            Ok(OperationOutput::single(json!({
                "ok": true,
                "operation": "continuation",
                "termination": result.termination().stable_tag(),
                "accepted_count": result.accepted_count,
                "rejected_count": result.rejected_count,
                "iterations": result.iterations,
                "success_rate": result.success_rate,
                "final_step": result.final_step,
                "member_count": members.len(),
                "members": members,
            })))
        }
        OutputProjection::NdjsonRows => Ok(OperationOutput::row_stream(
            true,
            result
                .points
                .iter()
                .enumerate()
                .map(|(index, point)| {
                    json!({
                        "index": index,
                        "parameter_values": point.parameter_values,
                        "full_period": point.full_period,
                        "convergence": point.convergence().stable_tag(),
                        "termination": result.termination().stable_tag(),
                        "iterations": point.iterations,
                    })
                })
                .collect(),
        )),
    }
}

// ── Dispatch entry points ────────────────────────────────────────────────────

/// Deserialize, lower, run, and shape a dynamics-analysis operation (`correct`
/// or `continuation`). Both are fully analytic and take no runtime context.
pub fn run(operation: &str, spec: Value) -> Result<OperationOutput, CliError> {
    run_with_projection(operation, spec, OutputProjection::CanonicalJson)
}

/// Run a dynamics operation while constructing only the selected output.
pub(crate) fn run_with_projection(
    operation: &str,
    spec: Value,
    projection: OutputProjection,
) -> Result<OperationOutput, CliError> {
    match operation {
        "correct" => {
            let dto: CorrectionDto = deserialize_spec(spec)?;
            let request = correction_request_from_dto(dto)?;
            let result = CorrectionService::run(request).map_err(CliError::from)?;
            build_correction_output(&result)
        }
        "continuation" => {
            let dto: ContinuationDto = deserialize_spec(spec)?;
            let request = continuation_request_from_dto(dto)?;
            let validated = request
                .validate()
                .map_err(|e| CliError::from(e).at("/spec"))?;
            let result = ContinuationService::run(validated).map_err(CliError::from)?;
            build_continuation_output(&result, projection)
        }
        other => Err(unsupported(other)),
    }
}

/// Validate a dynamics-analysis spec by running the full `into_core` lowering
/// chain (deserialization + the core validated `from_spec` constructor) without
/// invoking the (expensive) service. Because `from_spec` performs all
/// structural validation, this exercises the real validation path.
pub fn validate(operation: &str, spec: Value) -> Result<(), CliError> {
    match operation {
        "correct" => {
            let dto: CorrectionDto = deserialize_spec(spec)?;
            correction_request_from_dto(dto).map(|_| ())
        }
        "continuation" => {
            let dto: ContinuationDto = deserialize_spec(spec)?;
            continuation_request_from_dto(dto).map(|_| ())
        }
        other => Err(unsupported(other)),
    }
}

/// Mark a dynamics-analysis operation not handled here as structurally
/// unsupported.
pub fn unsupported(operation: &str) -> CliError {
    CliError::unsupported(format!(
        "operation '{operation}' is not supported by the dynamics-analysis handler"
    ))
}

/// Canonical example envelopes for the dynamics-analysis operations.
pub fn example(operation: &str) -> Option<Value> {
    match operation {
        "correct" => Some(correct_example()),
        "continuation" => Some(continuation_example()),
        _ => None,
    }
}

/// A halo-orbit differential correction near Earth-Moon L1.
///
/// The seed is the L1 x-abscissa (0.8369...) offset by +0.01 in x with a small
/// z-amplitude, the same simple guess the core corrector unit test converges
/// from.
fn correct_spec() -> Value {
    json!({
        "system": { "name": "earth_moon" },
        "family": "halo",
        "initial_state": [0.8469151258197125, 0.0, 0.01, 0.0, 0.0, 0.0]
    })
}

fn correct_example() -> Value {
    json!({
        "schema_version": "1",
        "operation": "correct",
        "spec": correct_spec()
    })
}

/// A natural-parameter continuation of a halo family near Earth-Moon L1,
/// continuing along the x state component from the corrector-convergent seed.
fn continuation_spec() -> Value {
    json!({
        "seed": {
            "system": { "name": "earth_moon" },
            "family": "halo",
            "initial_state": [0.8469151258197125, 0.0, 0.01, 0.0, 0.0, 0.0]
        },
        "parameter": { "kind": "state_indices", "indices": [0] },
        "predictor": "natural",
        "target": [[0.84], [0.86]],
        "step": [2.0e-3],
        "max_members": 5,
        "max_retries_per_step": 10,
        "step_min": 1.0e-4,
        "step_max": 0.1
    })
}

fn continuation_example() -> Value {
    json!({
        "schema_version": "1",
        "operation": "continuation",
        "spec": continuation_spec()
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn continuation_outputs(result: &ContinuationResult) -> OperationOutput {
        let mut canonical = build_continuation_output(result, OutputProjection::CanonicalJson)
            .expect("canonical output");
        let rows =
            build_continuation_output(result, OutputProjection::NdjsonRows).expect("row output");
        assert!(canonical.rows.is_none());
        canonical.rows = rows.rows;
        canonical
    }

    fn correct_spec_value() -> Value {
        correct_example()["spec"].clone()
    }

    fn continuation_spec_value() -> Value {
        continuation_example()["spec"].clone()
    }

    #[test]
    fn correction_request_lowers_from_example() {
        let dto: CorrectionDto =
            serde_json::from_value(correct_spec_value()).expect("spec should deserialize");
        let request = correction_request_from_dto(dto).expect("halo correction should lower");
        let CorrectionRequest::Cr3bpPeriodicOrbit(request) = request;
        assert!(matches!(
            request.spec.family,
            native_core::dynamics::correctors::types::Cr3bpPeriodicOrbitFamily::Halo
        ));
        // mu resolved from the earth_moon system.
        assert!((request.spec.mu - 0.0121505856).abs() < 1.0e-6);
        assert_eq!(
            request.spec.event_search.t0_offset,
            native_core::dynamics::poincare::singlehit::SingleHitSearchSpec::default().t0_offset,
            "omitted config options must preserve the core event-search branch",
        );
    }

    #[test]
    fn continuation_request_lowers_from_example() {
        let dto: ContinuationDto =
            serde_json::from_value(continuation_spec_value()).expect("spec should deserialize");
        let request = continuation_request_from_dto(dto).expect("lyapunov continuation lowers");
        let ContinuationRequest::Cr3bpPeriodicOrbit(request) = request;
        assert_eq!(request.spec.max_members, 5);
        assert_eq!(request.target_min, vec![0.84]);
        assert_eq!(request.target_max, vec![0.86]);
    }

    #[test]
    fn validate_accepts_examples() {
        validate("correct", correct_spec_value()).expect("correct example valid");
        validate("continuation", continuation_spec_value()).expect("continuation example valid");
    }

    #[test]
    fn correction_rejects_invalid_mu() {
        let spec = json!({
            "system": {
                "primary": "earth",
                "secondary": "moon",
                "mu_primary": 398600.435507,
                "mu_secondary": 4902.800066,
                "distance_scale_km": 384400.0
            },
            "family": "halo",
            "initial_state": [0.82, 0.0, 0.05, 0.0, 0.12, 0.0]
        });
        // NaN cannot round-trip through JSON, so drive the validation directly
        // on a NaN state built in Rust.
        let dto: CorrectionDto = serde_json::from_value(spec).expect("deserialize");
        let mut core_spec = dto.into_core_spec().expect("lower spec");
        core_spec.initial_state[0] = f64::NAN;
        let err = CorrectionRequest::from_spec(
            native_core::dynamics::correctors::types::CorrectionSpec::Cr3bpPeriodicOrbit(core_spec),
        )
        .map_err(CliError::from)
        .expect_err("non-finite initial state must be rejected");
        assert_eq!(err.kind, crate::error::ErrorKind::Validation);
    }

    #[test]
    fn continuation_rejects_empty_state_indices() {
        let mut spec = continuation_spec_value();
        spec["parameter"] = json!({ "kind": "state_indices", "indices": [] });
        let err = validate("continuation", spec).expect_err("empty state indices must be rejected");
        assert_eq!(err.kind, crate::error::ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec"));
    }

    #[test]
    fn correct_run_converges_on_halo_seed() {
        let dto: CorrectionDto = serde_json::from_value(correct_spec_value()).expect("deserialize");
        let request = correction_request_from_dto(dto).expect("lower");
        let result = CorrectionService::run(request).expect("correction service");
        let out = build_correction_output(&result).expect("build output");
        assert_eq!(out.json["ok"], true);
        assert_eq!(out.json["operation"], "correct");
        assert_eq!(out.json["convergence"], "corrector_converged");
        assert!(out.json.get("converged").is_none());
        assert!(out.json["result"]["full_period"].as_f64().unwrap() > 0.0);
        assert_eq!(
            out.json["result"]["corrected_state"]
                .as_array()
                .unwrap()
                .len(),
            6
        );
        assert!(out.rows.is_none());
    }

    #[test]
    fn continuation_run_emits_member_rows() {
        let dto: ContinuationDto =
            serde_json::from_value(continuation_spec_value()).expect("deserialize");
        let request = continuation_request_from_dto(dto).expect("lower");
        let validated = request.validate().expect("validate");
        let result = ContinuationService::run(validated).expect("continuation service");
        let out = continuation_outputs(&result);
        assert_eq!(out.json["ok"], true);
        assert_eq!(out.json["operation"], "continuation");
        let rows = out.rows.expect("continuation emits member rows");
        assert_eq!(
            rows.len() as u64,
            out.json["member_count"].as_u64().unwrap()
        );
        assert!(!rows.is_empty(), "continuation should produce members");
        assert!(rows[0]["parameter_values"].is_array());
        assert_eq!(rows[0]["convergence"], "corrector_converged");
        assert_eq!(rows[0]["termination"], result.termination().stable_tag());
        assert!(rows[0].get("converged").is_none());
        assert_eq!(
            out.json["members"][0]["corrected_state"]
                .as_array()
                .unwrap()
                .len(),
            6
        );
        assert_eq!(out.json["members"][0]["convergence"], "corrector_converged");
        assert!(out.json["members"][0].get("converged").is_none());
        assert_eq!(out.json["termination"], result.termination().stable_tag());
        assert!(out.json.get("converged").is_none());
        assert!(out.json.get("terminated_by_failure").is_none());
    }

    #[test]
    fn continuation_output_uses_stable_termination_vocabulary() {
        let dto: ContinuationDto =
            serde_json::from_value(continuation_spec_value()).expect("deserialize");
        let request = continuation_request_from_dto(dto).expect("lower");
        let result = ContinuationService::run(request.validate().expect("validate"))
            .expect("continuation service");
        let output = continuation_outputs(&result);
        assert_eq!(
            output.json["termination"],
            result.termination().stable_tag()
        );
        for row in output.rows.expect("continuation rows") {
            assert_eq!(row["termination"], result.termination().stable_tag());
            assert_eq!(row["convergence"], "corrector_converged");
        }
    }

    #[test]
    fn unsupported_carries_unsupported_kind() {
        assert_eq!(
            unsupported("not-a-real-op").kind,
            crate::error::ErrorKind::Unsupported
        );
    }
}
