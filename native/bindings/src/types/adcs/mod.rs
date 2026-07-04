//! Python-facing ADCS DTO types (owned by the adcs-bindings package).
//! Result wrappers (`PyAdcsResult`) live in `result.rs`; the
//! Python-callback controller seam (`PyControlInputs`,
//! `PyAttitudeControllerAdapter`) lives in `controller.rs`. Both classes
//! are registered by `crate::modules::adcs::register`.

pub(crate) mod controller;
pub(crate) mod result;
