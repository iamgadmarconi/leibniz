pub(crate) mod event_search;
pub mod guidance;
pub(crate) mod segment;

pub mod event_conditions;
pub mod primer;
pub mod types;

pub use guidance::{
    FixedGuidance, GuidanceCommand, GuidanceLaw, SharedGuidanceLaw, VelocityAlignedGuidance,
};
pub use primer::{
    PrimerAnalysisResult, PrimerAnalysisSpec, PrimerOptimizationResult, PrimerOptimizationSpec,
    PrimerSample, PrimerViolation,
};
pub use types::{
    BurnFrame, BurnTrigger, CrossingDirection, EventBodyRef, EventCondition, EventTrigger,
    FiniteBurnDuration, FiniteBurnSpec, FrameOriginRef, FrameReference, ImpulsiveBurnSpec,
    ManeuverCommand, ManeuverPlan, OrbitalEventFrameRef,
};

#[cfg(test)]
mod tests {
    #[test]
    fn speculative_maneuver_optimizer_is_deleted_until_executable_contract_exists() {
        let source = include_str!("mod.rs");
        let production_surface = source.split("#[cfg(test)]").next().unwrap_or(source);

        assert!(
            !production_surface.contains("mod optimizer;"),
            "maneuver optimization must remain behind the validated mission-planning authority"
        );
    }

    #[test]
    fn legacy_canonical_plane_impulsive_planners_are_absent_and_objective_solvers_remain_authoritative()
     {
        let source = include_str!("mod.rs");
        let production_surface = source.split("#[cfg(test)]").next().unwrap_or(source);

        assert!(
            !production_surface.contains("mod impulsive;"),
            "callerless canonical-plane maneuver planners must not coexist with objective solvers"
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
