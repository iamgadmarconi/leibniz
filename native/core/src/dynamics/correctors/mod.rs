pub(crate) mod cr3bp;
pub(crate) mod cr3bp_operator;
pub(crate) mod newton;
pub(crate) mod operators;
pub mod request;
pub mod service;
pub(crate) mod step;
pub mod types;

pub use request::{CorrectionRequest, Cr3bpPeriodicOrbitCorrectionRequest};
pub use service::CorrectionService;
pub use types::{
    ConvergenceOptions, CorrectionResult, CorrectionSpec, Cr3bpPeriodicOrbitCorrectionSpec,
    Cr3bpPeriodicOrbitFamily, LineSearchOptions,
};
