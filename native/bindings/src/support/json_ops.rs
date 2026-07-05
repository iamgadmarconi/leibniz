//! SINGLE HOME for the JSON-string operation runner behind the
//! JSON-marshaled pyfunctions (`assess_payload`,
//! `simulate_comms_network`): parse the spec string, dispatch the
//! `leibniz-config` operation runner with the GIL released, and
//! serialize the output envelope back to a compact JSON string.
//!
//! Error policy (aligned with `py_errors::to_py_err`, which maps
//! `LeibnizError::Runtime`/`Integration` to `RuntimeError` and the
//! caller-fixable kinds to `ValueError`): a [`CliError`] of kind
//! `Runtime` raises `RuntimeError`; `Validation`/`Parse`/`Config`/
//! `Unsupported` raise `ValueError`. Every message carries the full
//! `CliError` display — kind, JSON-pointer path (when located), and
//! message.

use leibniz_config::{CliError, ErrorKind, OperationOutput};
use pyo3::{
    exceptions::{PyRuntimeError, PyValueError},
    prelude::*,
};

/// Map a transport [`CliError`] onto the python exception type by kind
/// (the `to_py_err` policy restated over the config error enum):
/// `Runtime` -> `RuntimeError`, everything else -> `ValueError`. The
/// exception message is the full `CliError` display string.
pub(crate) fn cli_error_to_py_err(err: CliError) -> PyErr {
    let kind = err.kind;
    let message = err.to_string();
    match kind {
        ErrorKind::Runtime => PyRuntimeError::new_err(message),
        ErrorKind::Validation | ErrorKind::Parse | ErrorKind::Config | ErrorKind::Unsupported => {
            PyValueError::new_err(message)
        }
    }
}

/// Run one JSON-marshaled config operation with the GIL released:
/// parse `spec_json` (parse failures anchor at `/spec`), hand the value
/// to `run` (the operation dispatch), and serialize the resulting
/// envelope. `run` must be pure Rust — no python callback path may
/// exist inside it (the frozen `py.detach` GIL invariant).
pub(crate) fn run_json_operation<F>(py: Python<'_>, spec_json: &str, run: F) -> PyResult<String>
where
    F: FnOnce(serde_json::Value) -> Result<OperationOutput, CliError> + Send,
{
    py.detach(move || -> PyResult<String> {
        let value: serde_json::Value = serde_json::from_str(spec_json)
            .map_err(|e| cli_error_to_py_err(CliError::from(e).at("/spec")))?;
        let output = run(value).map_err(cli_error_to_py_err)?;
        serde_json::to_string(&output.json).map_err(|e| cli_error_to_py_err(CliError::from(e)))
    })
}
