pub(crate) mod event_search;
pub mod guidance;
pub(crate) mod segment;

pub mod event_conditions;
pub mod impulsive;
pub mod optimizer;
pub mod primer;
pub mod service;
pub mod types;

pub use guidance::{FixedGuidance, GuidanceLaw, SharedGuidanceLaw, VelocityAlignedGuidance};
pub use primer::{
    PrimerAnalysisResult, PrimerAnalysisSpec, PrimerOptimizationResult, PrimerOptimizationSpec,
    PrimerSample, PrimerViolation,
};
pub use service::ManeuverService;
pub use types::{
    BurnFrame, BurnTrigger, CrossingDirection, EventBodyRef, EventCondition, EventTrigger,
    FiniteBurnDuration, FiniteBurnSpec, FrameOriginRef, FrameReference, ImpulsiveBurnSpec,
    ManeuverCommand, ManeuverPlan,
};

#[cfg(test)]
mod tests {
    #[test]
    fn public_maneuvers_surface_uses_service_naming() {
        let source = include_str!("mod.rs");
        let production_surface = source.split("#[cfg(test)]").next().unwrap_or(source);

        assert!(
            production_surface.contains("pub use service::ManeuverService;"),
            "maneuvers should export the canonical ManeuverService seam"
        );
        assert!(
            !production_surface.contains("ManeuverOrchestrator"),
            "legacy maneuver orchestrator naming should not remain on the public surface"
        );
    }
}
