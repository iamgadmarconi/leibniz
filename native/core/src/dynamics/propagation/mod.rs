pub mod diagnostics;
mod environment_demand;
pub(crate) mod event_dispatch;
pub mod events;
pub(crate) mod finite_burn;
pub mod options;
pub(crate) mod request;
pub(crate) mod response;
pub(crate) mod service;
mod shared_context;
pub(crate) mod time_axis;
pub use diagnostics::{DEFAULT_ACCEL_DIAGNOSTIC_POINTS, DiagnosticsOptions, MAX_DIAGNOSTIC_POINTS};
pub(crate) use environment_demand::{EnvironmentDemand, ForceWorldDemand};
pub use events::{EventLocator, EventOptions, validate_direction, validate_event_tolerances};
pub use options::{OutputSampling, PropagationOptions};
pub(crate) use request::PropagationRequest;
pub use request::{MAX_INTEGRATOR_STEPS, MAX_T_EVAL_POINTS, NativeEventConfig, validate_t_eval};
pub(crate) use service::{
    ArmedTickEventSource, PropagationLaneRuntime, PropagationResponse, PropagationService,
    PropagationTickInterval, PropagationTickSample,
};
pub use service::{
    EventOutcome, ManeuverExecutionReport, ManeuverOutcome, ManeuverOutcomeKind,
    ManeuverOutcomeStatus,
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

#[cfg(test)]
mod tests_actuators_m3;

#[cfg(test)]
mod tests_rpo_rcs_burns_m10;
