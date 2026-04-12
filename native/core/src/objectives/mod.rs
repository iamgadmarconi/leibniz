mod coast;
pub mod planner;
pub mod problems;
pub mod request;
pub mod seeds;
pub mod service;
pub mod types;

pub use service::PlanningService;
pub use types::{
    AltitudeOrRadius, ArrivalType, BurnTimingHint, C3OrVinf, CircularizeLocation,
    DepartureDirection, DynamicsMode, ElementRepr, ElementTarget, EpochRef, ManeuverObjective,
    ObjectiveConstraints, OrbitalElement, PlanningContext, PlanningReport, PlanningResult,
    PreparedPlanningContext, SolverStrategy, TimeWindow, TourLeg, WaitCondition,
};

pub use self::request::PlanningRequest;

#[cfg(test)]
mod tests {
    #[test]
    fn public_objectives_surface_exports_only_planning_service_boundary() {
        let source = include_str!("mod.rs");
        let production_surface = source.split("#[cfg(test)]").next().unwrap_or(source);

        assert!(
            production_surface.contains("pub use service::PlanningService;"),
            "objectives should export PlanningService as the canonical public service seam"
        );
        assert!(
            !production_surface.contains("ObjectivePlanner"),
            "helper planners should not remain on the public objectives surface"
        );
    }
}
