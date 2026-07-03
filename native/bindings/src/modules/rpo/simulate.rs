//! `simulate_rpo` pyfunction (M9, owned by the rpo-python-facade package).
//!
//! Requests are marshaled as JSON strings through the SINGLE frozen
//! transport schema (`leibniz_config::dto::rpo::rpo_request_from_json`) —
//! never a parallel typed-wrapper tree — so the CLI, Python, and the
//! golden tests share exactly one RPO config schema. serde stays confined
//! to `leibniz-config`; this module only forwards strings.
//!
//! GIL INVARIANT (mirrors `modules/adcs/simulate.rs`): the M9 RPO
//! simulate path is pure Rust — there is no Python-callback seam — so
//! EVERY entry runs inside `py.detach` (GIL released).

use leibniz_config::{dto::rpo::rpo_request_from_json, error::CliError};
use native_core::{
    dynamics::rpo::{RpoSimulationRequest, RpoSimulationService},
    runtime::validation::Validatable,
};
use pyo3::{exceptions::PyValueError, prelude::*};

use crate::{support::py_errors::to_py_err, types::rpo::result::PyRpoResult};

/// Lower one JSON spec string through the single frozen transport schema
/// and run the core request-validation gate, mirroring the CLI
/// (`operations/rpo.rs::validate`). Any failure maps to `ValueError`
/// whose message carries the `CliError` kind, JSON-pointer path, and
/// message — exactly like `modules/adcs/simulate.rs::lower_spec`; the
/// core gate surfaces at the `/spec` pointer.
fn lower_spec(spec_json: &str) -> PyResult<RpoSimulationRequest> {
    let request =
        rpo_request_from_json(spec_json).map_err(|err| PyValueError::new_err(err.to_string()))?;
    request
        .validate()
        .map(|validated| validated.into_inner())
        .map_err(|err| PyValueError::new_err(CliError::from(err).at("/spec").to_string()))
}

/// Run one closed-loop RPO simulation from a JSON spec string (the frozen
/// `simulate-rpo` transport schema shared with the CLI,
/// `leibniz_config::dto::rpo`).
#[pyfunction]
#[pyo3(signature = (spec_json))]
pub(crate) fn simulate_rpo(py: Python<'_>, spec_json: &str) -> PyResult<PyRpoResult> {
    let request = lower_spec(spec_json)?;
    let response = py
        // Pure-Rust closed loop: run the whole simulation with the GIL
        // released (the frozen detach invariant; see the module docs).
        .detach(move || RpoSimulationService::simulate(request))
        .map_err(to_py_err)?;
    Ok(PyRpoResult::from_response(response))
}
