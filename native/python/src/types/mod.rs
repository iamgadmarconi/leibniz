pub mod burn;
pub mod coverage;
pub mod cr3bp;
pub mod frames;
pub mod integrator;
pub mod objectives;
pub mod perturbation;
pub mod result;
pub mod trajectory;
pub mod transfer;

use pyo3::{prelude::*, types::PyModule};

pub fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    // Integrator types
    m.add_class::<integrator::Integrator>()?;
    m.add_class::<integrator::IntegrationMethod>()?;

    // Perturbation types
    m.add_class::<perturbation::ZonalHarmonics>()?;
    m.add_class::<perturbation::AtmosphericDrag>()?;
    m.add_class::<perturbation::SolarRadiationPressure>()?;
    m.add_class::<perturbation::Egm2008>()?;
    m.add_class::<perturbation::EclipseModel>()?;

    // Burn types
    m.add_class::<burn::ImpulsiveBurn>()?;
    m.add_class::<burn::EventTrigger>()?;
    m.add_class::<burn::BurnFrame>()?;
    m.add_class::<burn::EventCondition>()?;

    // CR3BP types
    m.add_class::<cr3bp::OrbitFamily>()?;
    m.add_class::<cr3bp::Zenith>()?;
    m.add_class::<cr3bp::OrbitSeed>()?;
    m.add_class::<cr3bp::ManifoldConfig>()?;
    m.add_class::<cr3bp::HeteroclinicSectionConfig>()?;

    // Transfer types
    m.add_class::<transfer::LambertPath>()?;
    m.add_class::<transfer::LambertBranch>()?;
    m.add_class::<transfer::LambertSolution>()?;
    m.add_class::<transfer::FlybyResult>()?;
    m.add_class::<transfer::DeltaVResult>()?;
    m.add_class::<transfer::PorkchopResult>()?;
    m.add_class::<transfer::KeplerArcSample>()?;
    m.add_class::<transfer::MgaSequenceEnumResult>()?;
    m.add_class::<transfer::MgaPropagationResult>()?;
    m.add_class::<transfer::TisserandContour>()?;
    m.add_class::<transfer::TisserandBodyGrid>()?;
    m.add_class::<transfer::MgaDecisionVector>()?;
    m.add_class::<transfer::MgaLeg>()?;
    m.add_class::<transfer::MgaSolutionFlyby>()?;
    m.add_class::<transfer::MgaSolution>()?;
    m.add_class::<transfer::MgaOptimizeResult>()?;
    m.add_class::<transfer::MgaGlobalResult>()?;

    // Frame types
    m.add_class::<frames::FrameType>()?;

    // Objective result types
    m.add_class::<objectives::ObjectivePlanResult>()?;
    m.add_class::<objectives::ObjectiveBurnResult>()?;
    m.add_class::<objectives::ObjectiveStepResult>()?;

    // Result types
    m.add_class::<result::PropagationResult>()?;
    m.add_class::<result::ManeuverResult>()?;
    m.add_class::<result::AccelerationDiagnostics>()?;

    // Coverage types
    m.add_class::<coverage::Sensor>()?;
    m.add_class::<coverage::GroundStation>()?;
    m.add_class::<coverage::CoverageGrid>()?;

    // Trajectory type
    m.add_class::<trajectory::Trajectory>()?;

    Ok(())
}
