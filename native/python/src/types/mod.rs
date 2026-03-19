pub mod burn;
pub mod cr3bp;
pub mod frames;
pub mod integrator;
pub mod perturbation;
pub mod result;
pub mod transfer;

use pyo3::prelude::*;
use pyo3::types::PyModule;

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

    // Frame types
    m.add_class::<frames::FrameType>()?;

    // Result types
    m.add_class::<result::PropagationResult>()?;
    m.add_class::<result::ManeuverResult>()?;
    m.add_class::<result::AccelerationDiagnostics>()?;

    Ok(())
}
