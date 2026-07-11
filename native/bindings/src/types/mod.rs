//! Python-facing DTO types exposed by the native bindings.
//!
//! Each submodule wraps a family of core (`native_core`) structures in
//! `#[pyclass]` data-transfer objects and provides the [`register`] entry point
//! that adds every DTO class to the extension module. These types are pure
//! request/response payloads (getters, `to_dict`, `__repr__`) that carry data
//! across the Python/Rust boundary; the compute entry points live in
//! [`crate::modules`].

use native_core::{
    analysis::adcs::MAX_ATTITUDE_SOURCE_SAMPLES,
    comms::{
        MAX_GAIN_PATTERN_POINTS, MAX_MODEM_MODCODS, MAX_RF_CHAIN_GAIN_POINTS,
        MAX_RF_COMPONENTS_PER_KIND, MAX_RF_COMPONENTS_TOTAL,
    },
};

pub(crate) mod adcs;
pub mod analysis;
pub mod comms;
pub mod dynamics;
pub mod environment;
pub mod mission;
pub(crate) mod power;
pub(crate) mod rpo;
pub mod runtime;
pub mod simulation;

use pyo3::{prelude::*, types::PyModule};

pub fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    // Canonical transport-shape limits used by the pure-Python facade to
    // reject before lowering nested children. Values remain owned by core.
    m.add("MAX_MODEM_MODCODS", MAX_MODEM_MODCODS)?;
    m.add("MAX_RF_COMPONENTS_PER_KIND", MAX_RF_COMPONENTS_PER_KIND)?;
    m.add("MAX_RF_COMPONENTS_TOTAL", MAX_RF_COMPONENTS_TOTAL)?;
    m.add("MAX_GAIN_PATTERN_POINTS", MAX_GAIN_PATTERN_POINTS)?;
    m.add("MAX_RF_CHAIN_GAIN_POINTS", MAX_RF_CHAIN_GAIN_POINTS)?;
    m.add("MAX_ATTITUDE_SOURCE_SAMPLES", MAX_ATTITUDE_SOURCE_SAMPLES)?;
    m.add_class::<runtime::context::PyContext>()?;
    m.add_class::<dynamics::integrator::Integrator>()?;
    m.add_class::<dynamics::burn::PyImpulsiveBurn>()?;
    m.add_class::<dynamics::burn::BurnFrame>()?;
    m.add_class::<dynamics::burn::PyEventTrigger>()?;
    m.add_class::<dynamics::burn::PyBurnTrigger>()?;
    m.add_class::<mission::maneuver_command::PyManeuverCommand>()?;
    m.add_class::<mission::maneuver_plan::PyManeuverPlan>()?;
    m.add_class::<mission::objective_spec::PyManeuverObjective>()?;
    m.add_class::<mission::objective_spec::PyObjectiveConstraints>()?;
    m.add_class::<mission::objective_spec::PySolverStrategy>()?;
    m.add_class::<mission::objective_spec::PyTourLeg>()?;
    m.add_class::<dynamics::cr3bp::PyCr3bpSystem>()?;
    m.add_class::<dynamics::cr3bp::OrbitFamily>()?;
    m.add_class::<dynamics::cr3bp::Zenith>()?;
    m.add_class::<dynamics::cr3bp::OrbitSeed>()?;
    m.add_class::<dynamics::cr3bp::ManifoldConfig>()?;
    m.add_class::<dynamics::cr3bp::HeteroclinicSectionConfig>()?;
    m.add_class::<dynamics::cr3bp_results::Cr3bpSystemInfo>()?;
    m.add_class::<dynamics::cr3bp_results::Cr3bpStateGeometry>()?;
    m.add_class::<dynamics::cr3bp_results::Cr3bpLibrationPoint>()?;
    m.add_class::<dynamics::cr3bp_results::Cr3bpLibrationPointSet>()?;
    m.add_class::<dynamics::cr3bp_results::Cr3bpInitialConditionResult>()?;
    m.add_class::<dynamics::cr3bp_results::Cr3bpOrbitFamilyResult>()?;
    m.add_class::<dynamics::cr3bp_results::Cr3bpManifoldResult>()?;
    m.add_class::<dynamics::cr3bp_results::Cr3bpCoefficientTerm>()?;
    m.add_class::<dynamics::cr3bp_results::Cr3bpCenterManifoldResult>()?;
    m.add_class::<dynamics::cr3bp_results::Cr3bpCenterManifoldMapResult>()?;
    m.add_class::<dynamics::cr3bp_results::Cr3bpLiftPointResult>()?;
    m.add_class::<dynamics::transfer::LambertPath>()?;
    m.add_class::<dynamics::transfer::LambertBranch>()?;
    m.add_class::<dynamics::transfer::LambertSolution>()?;
    m.add_class::<dynamics::transfer::LambertTransferSolution>()?;
    m.add_class::<dynamics::transfer::LambertTrajectoryTransferSolution>()?;
    m.add_class::<dynamics::transfer::FlybyResult>()?;
    m.add_class::<dynamics::transfer::TransferArcSummary>()?;
    m.add_class::<dynamics::transfer::TransferCandidate>()?;
    m.add_class::<dynamics::transfer::TransferDiagnostics>()?;
    m.add_class::<dynamics::transfer::PyTransferResult>()?;
    m.add_class::<dynamics::transfer::DeltaVResult>()?;
    m.add_class::<dynamics::transfer::PorkchopResult>()?;
    m.add_class::<dynamics::transfer::MgaSequenceEnumResult>()?;
    m.add_class::<dynamics::transfer::MgaTransferPropagationResult>()?;
    m.add_class::<dynamics::transfer::LambertTransferPropagationResult>()?;
    m.add_class::<dynamics::transfer::TisserandContour>()?;
    m.add_class::<dynamics::transfer::TisserandBodyGrid>()?;
    m.add_class::<dynamics::transfer::MgaDecisionVector>()?;
    m.add_class::<dynamics::transfer::MgaLeg>()?;
    m.add_class::<dynamics::transfer::MgaSolutionFlyby>()?;
    m.add_class::<dynamics::transfer::MgaSolution>()?;
    m.add_class::<dynamics::transfer::MgaOptimizeResult>()?;
    m.add_class::<dynamics::transfer::MgaSequenceConfig>()?;
    m.add_class::<dynamics::transfer::MgaBoundsConfig>()?;
    m.add_class::<dynamics::transfer::MgaMissionConfig>()?;
    m.add_class::<dynamics::transfer::MgaOptimizerOptions>()?;
    m.add_class::<environment::frames::FrameType>()?;
    m.add_class::<mission::objectives::PyPlanningResult>()?;
    m.add_class::<mission::objectives::PlanningReport>()?;
    m.add_class::<mission::objectives::PlanningStepResult>()?;
    m.add_class::<mission::objectives::PlanningTransferMetadata>()?;
    m.add_class::<mission::objectives::PlanningCaptureTargetProvenance>()?;
    m.add_class::<mission::objectives::PlanningBPlaneInfo>()?;
    m.add_class::<mission::objectives::PlanningDiagnostics>()?;
    m.add_class::<mission::objectives::PlanningElementTarget>()?;
    m.add_class::<runtime::result::ManeuverOutcome>()?;
    m.add_class::<runtime::result::ManeuverExecutionReport>()?;
    m.add_class::<runtime::result::PyEventOutcome>()?;
    m.add_class::<runtime::result::AccelerationDiagnostics>()?;
    m.add_class::<runtime::result::RigidBodyTorqueDiagnostics>()?;
    m.add_class::<runtime::result::TrajectoryQuantities>()?;
    m.add_class::<runtime::result::ModelInfo>()?;
    m.add_class::<runtime::result::ObjectiveRecipeInfo>()?;
    m.add_class::<simulation::SimulationComponentSpec>()?;
    m.add_class::<simulation::SimulationSpacecraft>()?;
    m.add_class::<simulation::SimulationComponentOutput>()?;
    m.add_class::<simulation::SimulationStateRecord>()?;
    m.add_class::<simulation::SimulationObjectStateSample>()?;
    m.add_class::<simulation::SpacecraftSimulationResult>()?;
    m.add_class::<simulation::SimulationRun>()?;
    m.add_class::<dynamics::propagation_options::DiagnosticsConfig>()?;
    m.add_class::<dynamics::propagation_options::PyPropagationOptions>()?;
    m.add_class::<mission::scenario_spec::PyDynamicsSpec>()?;
    m.add_class::<mission::scenario_spec::PyScenarioSpec>()?;
    m.add_class::<mission::scenario_spec::PyScenarioZonalHarmonics>()?;
    m.add_class::<mission::scenario_spec::PyScenarioSphericalHarmonics>()?;
    m.add_class::<mission::scenario_spec::PyScenarioAtmosphericDrag>()?;
    m.add_class::<mission::scenario_spec::PyScenarioSolarRadiationPressure>()?;
    m.add_class::<mission::spacecraft::PyThrusterSpec>()?;
    m.add_class::<mission::spacecraft::PyFuelTankSpec>()?;
    m.add_class::<mission::spacecraft::PyPropulsionSpec>()?;
    m.add_class::<mission::spacecraft::PySpacecraftSpec>()?;
    m.add_class::<mission::spacecraft::PySpacecraftState>()?;
    m.add_class::<analysis::coverage::Sensor>()?;
    m.add_class::<analysis::coverage::GroundStation>()?;
    m.add_class::<analysis::coverage::CoverageGrid>()?;
    m.add_class::<analysis::coverage_result::FootprintResult>()?;
    m.add_class::<analysis::coverage_result::FootprintSeriesResult>()?;
    m.add_class::<analysis::coverage_result::SwathResult>()?;
    m.add_class::<analysis::coverage_result::CoverageSummary>()?;
    m.add_class::<analysis::coverage_result::CoverageGridResult>()?;
    m.add_class::<analysis::coverage_result::CoverageBatchItemResult>()?;
    m.add_class::<analysis::coverage_result::CoverageBatchResult>()?;
    m.add_class::<analysis::access::PyStateProvider>()?;
    m.add_class::<analysis::access::PyAccessConstraint>()?;
    m.add_class::<analysis::access::PyAccessWindow>()?;
    m.add_class::<analysis::access::PyAccessConfig>()?;
    m.add_class::<analysis::budget::PyAnalysisBudget>()?;
    m.add_class::<mission::constellation_result::WalkerCandidate>()?;
    m.add_class::<mission::constellation_result::WalkerSizingResult>()?;
    m.add_class::<mission::constellation_result::J2SecularRates>()?;
    m.add_class::<mission::constellation_result::SubcycleEntry>()?;
    m.add_class::<mission::constellation_result::RgtSmaResult>()?;
    m.add_class::<mission::constellation_result::RgtParams>()?;
    m.add_class::<mission::constellation_result::ConstellationScaling>()?;
    m.add_class::<mission::constellation_result::CgtSizingResult>()?;
    m.add_class::<environment::frame_result::TerminatorResult>()?;
    m.add_class::<environment::frame_result::GroundTrackResult>()?;
    m.add_class::<environment::frame_result::GroundTracksResult>()?;
    m.add_class::<environment::frame_result::FrameOutputResult>()?;
    m.add_class::<environment::frame_result::BatchFrameOutputResult>()?;
    m.add_class::<environment::frame_result::FrameXyzBasisResult>()?;
    m.add_class::<environment::frame_result::LvlhBasisResult>()?;
    m.add_class::<environment::frame_result::FrameVectorsBundleResult>()?;
    m.add_class::<dynamics::trajectory::Trajectory>()?;
    m.add_class::<dynamics::trajectory::PyFrame>()?;
    m.add_class::<environment::spice_result::SpiceBodyStates>()?;
    m.add_class::<comms::specs::GainPattern>()?;
    m.add_class::<comms::specs::Antenna>()?;
    m.add_class::<comms::specs::Transmitter>()?;
    m.add_class::<comms::specs::Receiver>()?;
    m.add_class::<comms::specs::Transponder>()?;
    m.add_class::<comms::specs::CommsSubsystem>()?;
    m.add_class::<comms::specs::GroundTerminal>()?;
    m.add_class::<comms::specs::LinkSelection>()?;
    m.add_class::<comms::specs::RfPropagation>()?;
    m.add_class::<comms::specs::AttitudeTelemetry>()?;
    m.add_class::<comms::specs::ScheduleSpacecraft>()?;
    m.add_class::<comms::modem::TrackingLimits>()?;
    m.add_class::<comms::modem::Acm>()?;
    m.add_class::<comms::modem::Modem>()?;
    m.add_class::<comms::results::CommsLinkBudgetResult>()?;
    m.add_class::<comms::results::CommsContactsResult>()?;
    m.add_class::<comms::results::ScheduledContact>()?;
    m.add_class::<comms::results::RejectedOpportunity>()?;
    m.add_class::<comms::results::StationUtilization>()?;
    m.add_class::<comms::results::CommsScheduleResult>()?;
    m.add_class::<power::specs::SolarArray>()?;
    m.add_class::<power::specs::Battery>()?;
    m.add_class::<power::specs::PowerLoads>()?;
    m.add_class::<power::specs::SolarCell>()?;
    m.add_class::<power::specs::ArrayCircuit>()?;
    m.add_class::<power::specs::ArrayThermal>()?;
    m.add_class::<power::specs::BatteryCell>()?;
    m.add_class::<power::specs::BatteryPack>()?;
    m.add_class::<power::specs::Eps>()?;
    m.add_class::<power::specs::ElectricalPower>()?;
    m.add_class::<power::specs::PowerSubsystem>()?;
    m.add_class::<power::specs::Panel>()?;
    m.add_class::<power::specs::PanelArray>()?;
    m.add_class::<power::specs::PowerLoad>()?;
    m.add_class::<power::specs::ArrayDegradation>()?;
    m.add_class::<power::specs::BatteryDegradation>()?;
    m.add_class::<power::specs::PowerDegradation>()?;
    m.add_class::<power::results::PowerSimulationResult>()?;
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

    #[test]
    fn register_omits_scalar_execution_dtos() {
        const REMOVED_NAMES: &[&[&str]] = &[
            &["Propagation", "Request"],
            &["Propagation", "Response"],
            &["Batch", "Propagation", "Response"],
            &["Batch", "Item", "Result"],
            &["Leibniz", "Error", "Info"],
        ];

        Python::initialize();
        Python::attach(|py| {
            let module =
                PyModule::new(py, "_test_removed_scalar_types").expect("module should build");
            register(&module).expect("type registration should succeed");

            for parts in REMOVED_NAMES {
                let name = parts.concat();
                assert!(
                    module.getattr(&name).is_err(),
                    "types::register unexpectedly exported removed scalar DTO '{name}'"
                );
            }
        });
    }

    #[test]
    fn register_exports_comms_dtos() {
        // FROZEN C10 python names: every comms DTO class must be
        // registered on the extension module.
        const EXPECTED_COMMS_NAMES: &[&str] = &[
            // specs
            "GainPattern",
            "Antenna",
            "Transmitter",
            "Receiver",
            "Transponder",
            "CommsSubsystem",
            "GroundTerminal",
            "LinkSelection",
            "RfPropagation",
            "AttitudeTelemetry",
            "ScheduleSpacecraft",
            // modem
            "TrackingLimits",
            "Acm",
            "Modem",
            // results
            "CommsLinkBudgetResult",
            "CommsContactsResult",
            "ScheduledContact",
            "RejectedOpportunity",
            "StationUtilization",
            "CommsScheduleResult",
        ];

        Python::initialize();
        Python::attach(|py| {
            let module = PyModule::new(py, "_test_comms_types").expect("module should build");
            register(&module).expect("type registration should succeed");

            for name in EXPECTED_COMMS_NAMES {
                assert!(
                    module.getattr(name).is_ok(),
                    "types::register should export the comms DTO '{name}'"
                );
            }
        });
    }

    #[test]
    fn register_exports_power_dtos() {
        // FROZEN P8 python names: every power DTO class must be
        // registered on the extension module.
        const EXPECTED_POWER_NAMES: &[&str] = &[
            // specs
            "SolarArray",
            "Battery",
            "PowerLoads",
            "SolarCell",
            "ArrayCircuit",
            "ArrayThermal",
            "BatteryCell",
            "BatteryPack",
            "Eps",
            "ElectricalPower",
            "PowerSubsystem",
            "Panel",
            "PanelArray",
            "PowerLoad",
            "PowerDegradation",
            "ArrayDegradation",
            "BatteryDegradation",
            // results
            "PowerSimulationResult",
        ];

        Python::initialize();
        Python::attach(|py| {
            let module = PyModule::new(py, "_test_power_types").expect("module should build");
            register(&module).expect("type registration should succeed");

            for name in EXPECTED_POWER_NAMES {
                assert!(
                    module.getattr(name).is_ok(),
                    "types::register should export the power DTO '{name}'"
                );
            }
        });
    }
}
