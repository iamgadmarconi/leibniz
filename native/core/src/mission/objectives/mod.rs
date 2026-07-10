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
    DepartureDirection, DynamicsMode, ElementRepr, ElementTarget, EpochRef,
    MAX_OBJECTIVE_ELEMENT_TARGETS, MAX_OBJECTIVE_SOLVER_WORK, MAX_OBJECTIVE_TREE_DEPTH,
    MAX_OBJECTIVE_TREE_ELEMENT_TARGETS, MAX_OBJECTIVE_TREE_LEAVES, MAX_OBJECTIVE_TREE_NODES,
    ManeuverObjective, ObjectiveConstraints, ObjectiveTreeBudget, OrbitalElement, PlanningReport,
    PlanningResult, SolverStrategy, TimeWindow, TourLeg, WaitCondition,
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
        assert!(
            !production_surface.contains("PlanningContext"),
            "prepared planning context should stay behind the objectives service boundary"
        );
        assert!(
            !production_surface.contains("PreparedPlanningContext"),
            "prepared planning context should not be re-exported on the public objectives surface"
        );
    }
}
