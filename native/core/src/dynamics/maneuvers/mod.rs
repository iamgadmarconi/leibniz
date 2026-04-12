pub(crate) mod event_search;
pub mod guidance;
pub(crate) mod impulsive;
pub(crate) mod optimizer;
pub(crate) mod segment;

pub mod event_conditions;
pub mod primer;
pub mod types;

pub use guidance::{FixedGuidance, GuidanceLaw, SharedGuidanceLaw, VelocityAlignedGuidance};
pub use primer::{
    PrimerAnalysisResult, PrimerAnalysisSpec, PrimerOptimizationResult, PrimerOptimizationSpec,
    PrimerSample, PrimerViolation,
};
pub use types::{
    BurnFrame, BurnTrigger, CrossingDirection, EventBodyRef, EventCondition, EventTrigger,
    FiniteBurnDuration, FiniteBurnSpec, FrameOriginRef, FrameReference, ImpulsiveBurnSpec,
    ManeuverCommand, ManeuverPlan,
};

#[cfg(test)]
mod tests {
    #[test]
    fn public_maneuvers_surface_hides_legacy_planning_seams() {
        let source = include_str!("mod.rs");
        let production_surface = source.split("#[cfg(test)]").next().unwrap_or(source);

        assert!(
            production_surface.contains("pub(crate) mod impulsive;"),
            "low-level impulsive planning helpers should stay crate-internal"
        );
        assert!(
            production_surface.contains("pub(crate) mod optimizer;"),
            "low-level maneuver optimizer helpers should stay crate-internal"
        );
        assert!(
            !production_surface.contains("pub mod impulsive;"),
            "legacy public impulsive planning seam should not remain on the maneuver surface"
        );
        assert!(
            !production_surface.contains("pub mod optimizer;"),
            "legacy public optimizer seam should not remain on the maneuver surface"
        );
        assert!(
            !production_surface.contains("pub mod service;"),
            "legacy public service module should not remain on the maneuver surface"
        );
        assert!(
            !production_surface.contains("pub use service::ManeuverService;"),
            "legacy public ManeuverService seam should not remain on the maneuver surface"
        );
    }
}
