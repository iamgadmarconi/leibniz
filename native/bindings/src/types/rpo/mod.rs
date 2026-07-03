//! Python-facing RPO DTO types (M9, owned by the rpo-python-facade
//! package; wiring frozen by the M9 scaffold). Result wrappers
//! (`PyRpoResult`) live in `result.rs` and are registered by
//! `crate::modules::rpo::register`.

pub(crate) mod result;
