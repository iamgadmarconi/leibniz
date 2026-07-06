//! Python-facing ADCS DTO types (owned by the adcs-bindings package).
//! Result wrappers (`PyAdcsResult`) live in `result.rs` and are registered
//! by `crate::modules::adcs::register`.

pub(crate) mod result;
