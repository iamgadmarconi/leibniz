pub mod access;
pub mod burn;
pub mod constellation_result;
pub mod context;
pub mod coverage;
pub mod coverage_result;
pub mod cr3bp;
pub mod cr3bp_results;
pub mod frame_result;
pub mod frames;
pub mod integrator;
pub mod maneuver_command;
pub mod maneuver_plan;
pub mod objective_spec;
pub mod objectives;
pub mod propagation_options;
pub mod propagation_request;
pub mod result;
pub mod scenario_spec;
pub mod spacecraft;
pub mod spice_result;
pub mod trajectory;
pub mod transfer;

use pyo3::{prelude::*, types::PyModule};

pub fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_class::<context::PyContext>()?;
    m.add_class::<integrator::Integrator>()?;
    m.add_class::<integrator::IntegrationMethod>()?;
    m.add_class::<burn::PyImpulsiveBurn>()?;
    m.add_class::<burn::BurnFrame>()?;
    m.add_class::<burn::PyEventTrigger>()?;
    m.add_class::<burn::PyBurnTrigger>()?;
    m.add_class::<maneuver_command::PyManeuverCommand>()?;
    m.add_class::<maneuver_plan::PyManeuverPlan>()?;
    m.add_class::<objective_spec::PyManeuverObjective>()?;
    m.add_class::<objective_spec::PyObjectiveConstraints>()?;
    m.add_class::<objective_spec::PySolverStrategy>()?;
    m.add_class::<cr3bp::PyCr3bpSystem>()?;
    m.add_class::<cr3bp::OrbitFamily>()?;
    m.add_class::<cr3bp::Zenith>()?;
    m.add_class::<cr3bp::OrbitSeed>()?;
    m.add_class::<cr3bp::ManifoldConfig>()?;
    m.add_class::<cr3bp::HeteroclinicSectionConfig>()?;
    m.add_class::<cr3bp_results::Cr3bpSystemInfo>()?;
    m.add_class::<cr3bp_results::Cr3bpStateGeometry>()?;
    m.add_class::<cr3bp_results::Cr3bpLibrationPoint>()?;
    m.add_class::<cr3bp_results::Cr3bpLibrationPointSet>()?;
    m.add_class::<cr3bp_results::Cr3bpInitialConditionResult>()?;
    m.add_class::<cr3bp_results::Cr3bpOrbitFamilyResult>()?;
    m.add_class::<cr3bp_results::Cr3bpManifoldResult>()?;
    m.add_class::<cr3bp_results::Cr3bpCoefficientTerm>()?;
    m.add_class::<cr3bp_results::Cr3bpCenterManifoldResult>()?;
    m.add_class::<cr3bp_results::Cr3bpCenterManifoldMapResult>()?;
    m.add_class::<cr3bp_results::Cr3bpLiftPointResult>()?;
    m.add_class::<transfer::LambertPath>()?;
    m.add_class::<transfer::LambertBranch>()?;
    m.add_class::<transfer::LambertSolution>()?;
    m.add_class::<transfer::LambertTransferSolution>()?;
    m.add_class::<transfer::LambertTrajectoryTransferSolution>()?;
    m.add_class::<transfer::FlybyResult>()?;
    m.add_class::<transfer::TransferArcSummary>()?;
    m.add_class::<transfer::TransferCandidate>()?;
    m.add_class::<transfer::TransferDiagnostics>()?;
    m.add_class::<transfer::PyTransferResult>()?;
    m.add_class::<transfer::DeltaVResult>()?;
    m.add_class::<transfer::PorkchopResult>()?;
    m.add_class::<transfer::MgaSequenceEnumResult>()?;
    m.add_class::<transfer::MgaTransferPropagationResult>()?;
    m.add_class::<transfer::TisserandContour>()?;
    m.add_class::<transfer::TisserandBodyGrid>()?;
    m.add_class::<transfer::MgaDecisionVector>()?;
    m.add_class::<transfer::MgaLeg>()?;
    m.add_class::<transfer::MgaSolutionFlyby>()?;
    m.add_class::<transfer::MgaSolution>()?;
    m.add_class::<transfer::MgaOptimizeResult>()?;
    m.add_class::<transfer::MgaGlobalResult>()?;
    m.add_class::<frames::FrameType>()?;
    m.add_class::<objectives::PyPlanningResult>()?;
    m.add_class::<objectives::PlanningReport>()?;
    m.add_class::<objectives::PlanningStepResult>()?;
    m.add_class::<objectives::PlanningTransferMetadata>()?;
    m.add_class::<objectives::PlanningBPlaneInfo>()?;
    m.add_class::<objectives::PlanningDiagnostics>()?;
    m.add_class::<objectives::PlanningElementTarget>()?;
    m.add_class::<result::ManeuverOutcome>()?;
    m.add_class::<result::ManeuverExecutionReport>()?;
    m.add_class::<result::PyEventOutcome>()?;
    m.add_class::<result::PyCacheStats>()?;
    m.add_class::<result::PyProviderCacheStats>()?;
    m.add_class::<result::PropagationResponse>()?;
    m.add_class::<result::AccelerationDiagnostics>()?;
    m.add_class::<result::LeibnizErrorInfo>()?;
    m.add_class::<result::BatchItemResult>()?;
    m.add_class::<result::BatchPropagationResponse>()?;
    m.add_class::<result::TrajectoryQuantities>()?;
    m.add_class::<result::ModelInfo>()?;
    m.add_class::<result::ObjectiveRecipeInfo>()?;
    m.add_class::<propagation_options::DiagnosticsConfig>()?;
    m.add_class::<propagation_options::PyPropagationOptions>()?;
    m.add_class::<propagation_request::PyPropagationRequest>()?;
    m.add_class::<scenario_spec::PyDynamicsSpec>()?;
    m.add_class::<scenario_spec::PyScenarioSpec>()?;
    m.add_class::<scenario_spec::PyScenarioZonalHarmonics>()?;
    m.add_class::<scenario_spec::PyScenarioEgm2008>()?;
    m.add_class::<scenario_spec::PyScenarioAtmosphericDrag>()?;
    m.add_class::<scenario_spec::PyScenarioSolarRadiationPressure>()?;
    m.add_class::<spacecraft::PyThrusterSpec>()?;
    m.add_class::<spacecraft::PyFuelTankSpec>()?;
    m.add_class::<spacecraft::PyPropulsionSpec>()?;
    m.add_class::<spacecraft::PySpacecraftSpec>()?;
    m.add_class::<spacecraft::PySpacecraftState>()?;
    m.add_class::<coverage::Sensor>()?;
    m.add_class::<coverage::GroundStation>()?;
    m.add_class::<coverage::CoverageGrid>()?;
    m.add_class::<coverage_result::FootprintResult>()?;
    m.add_class::<coverage_result::FootprintSeriesResult>()?;
    m.add_class::<coverage_result::SwathResult>()?;
    m.add_class::<coverage_result::CoverageSummary>()?;
    m.add_class::<coverage_result::CoverageGridResult>()?;
    m.add_class::<coverage_result::CoverageBatchItemResult>()?;
    m.add_class::<coverage_result::CoverageBatchResult>()?;
    m.add_class::<access::PyStateProvider>()?;
    m.add_class::<access::PyAccessConstraint>()?;
    m.add_class::<access::PyAccessWindow>()?;
    m.add_class::<access::PyAccessConfig>()?;
    m.add_class::<constellation_result::WalkerCandidate>()?;
    m.add_class::<constellation_result::WalkerSizingResult>()?;
    m.add_class::<constellation_result::J2SecularRates>()?;
    m.add_class::<constellation_result::SubcycleEntry>()?;
    m.add_class::<constellation_result::RgtSmaResult>()?;
    m.add_class::<constellation_result::RgtParams>()?;
    m.add_class::<constellation_result::ConstellationScaling>()?;
    m.add_class::<constellation_result::CgtSizingResult>()?;
    m.add_class::<frame_result::TerminatorResult>()?;
    m.add_class::<frame_result::GroundTrackResult>()?;
    m.add_class::<frame_result::GroundTracksResult>()?;
    m.add_class::<frame_result::FrameOutputResult>()?;
    m.add_class::<frame_result::BatchFrameOutputResult>()?;
    m.add_class::<frame_result::FrameXyzBasisResult>()?;
    m.add_class::<frame_result::LvlhBasisResult>()?;
    m.add_class::<frame_result::FrameVectorsBundleResult>()?;
    m.add_class::<trajectory::Trajectory>()?;
    m.add_class::<trajectory::PyFrame>()?;
    m.add_class::<spice_result::SpiceBodyStates>()?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use pyo3::{prelude::*, types::PyModule};

    use super::register;

    #[test]
    fn register_exports_maneuver_command_type() {
        Python::initialize();
        Python::attach(|py| {
            let module = PyModule::new(py, "_test_types").expect("module should build");
            register(&module).expect("type registration should succeed");

            assert!(
                module.getattr("PyManeuverCommand").is_ok(),
                "types::register should export PyManeuverCommand"
            );
        });
    }

    #[test]
    fn register_exports_symbolic_maneuver_dtos() {
        Python::initialize();
        Python::attach(|py| {
            let module =
                PyModule::new(py, "_test_symbolic_maneuvers").expect("module should build");
            register(&module).expect("type registration should succeed");

            assert!(
                module.getattr("PyEventTrigger").is_ok(),
                "types::register should export the canonical event-trigger DTO"
            );
            assert!(
                module.getattr("PyBurnTrigger").is_ok(),
                "types::register should export the canonical burn-trigger DTO"
            );
            assert!(
                module.getattr("PyImpulsiveBurn").is_ok(),
                "types::register should export the canonical impulsive-burn DTO"
            );
        });
    }
}
