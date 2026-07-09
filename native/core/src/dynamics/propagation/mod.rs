pub mod batch;
pub mod diagnostics;
pub(crate) mod event_dispatch;
pub mod events;
pub(crate) mod finite_burn;
pub mod options;
pub mod request;
pub(crate) mod response;
pub mod service;
mod shared_context;
pub(crate) mod time_axis;
pub use batch::{
    BatchItemResult, BatchPropagationResponse, BatchPropagationService, MAX_BATCH_SIZE,
};
pub use diagnostics::{
    DEFAULT_ACCEL_DIAGNOSTIC_POINTS, DiagnosticsOptions, MAX_ACCEL_DIAGNOSTIC_POINTS,
};
pub use events::{EventLocator, EventOptions, validate_direction, validate_event_tolerances};
pub use options::{OutputSampling, PropagationOptions};
pub use request::{
    MAX_INTEGRATOR_STEPS, MAX_T_EVAL_POINTS, NativeEventConfig, PropagationRequest, validate_t_eval,
};
pub use service::{
    ArmedTickEventSource, EventOutcome, ManeuverExecutionReport, ManeuverOutcome,
    ManeuverOutcomeKind, ManeuverOutcomeStatus, PreparedPropagation, PropagationLaneRuntime,
    PropagationResponse, PropagationService, PropagationTickInterval, PropagationTickSample,
};
pub(crate) use shared_context::SharedPropagationContext;

#[cfg(test)]
mod tests {
    #[test]
    fn shared_context_is_promoted_to_the_propagation_boundary_module() {
        let mod_source = include_str!("mod.rs");
        let production_mod_source = mod_source
            .split("#[cfg(test)]")
            .next()
            .unwrap_or(mod_source);
        let service_source = include_str!("service.rs");
        let production_service_source = service_source
            .split("#[cfg(test)]")
            .next()
            .unwrap_or(service_source);

        assert!(
            production_mod_source.contains("use shared_context::SharedPropagationContext;")
                || production_mod_source
                    .contains("pub(crate) use shared_context::SharedPropagationContext;")
                || production_mod_source
                    .contains("pub use shared_context::SharedPropagationContext;"),
            "propagation boundary should re-export SharedPropagationContext from propagation::mod"
        );
        assert!(
            !production_service_source.contains("pub(crate) struct SharedPropagationContext"),
            "SharedPropagationContext should no longer be defined inside propagation/service.rs"
        );
        assert!(
            !production_service_source.contains("impl SharedPropagationContext {"),
            "SharedPropagationContext implementation should no longer live inside propagation/service.rs"
        );
    }
}
