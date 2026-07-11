use native_core::{
    dynamics::{
        cr3bp::{
            Cr3bpDynamicSystem, Cr3bpLibrationPointId, Cr3bpManifoldDirection,
            Cr3bpManifoldIntegrator, Cr3bpPeriodicOrbitFamily, Cr3bpZenith, OrbitFamilySeedRequest,
        },
        events::{CrossingDirection, StateProjection2},
    },
    environment::bodies::BodyRegistryKey,
    runtime::units::GravitationalParameterKm3S2,
};
use pyo3::{exceptions::PyValueError, prelude::*};

#[pyclass(name = "Cr3bpSystem", from_py_object)]
#[derive(Debug, Clone, PartialEq)]
pub struct PyCr3bpSystem {
    pub(crate) inner: Cr3bpDynamicSystem,
}

#[pymethods]
impl PyCr3bpSystem {
    #[new]
    #[pyo3(signature = (primary, secondary, *, mu_primary, mu_secondary, distance_scale_km))]
    fn new(
        primary: &str,
        secondary: &str,
        mu_primary: f64,
        mu_secondary: f64,
        distance_scale_km: f64,
    ) -> PyResult<Self> {
        let mu_primary = GravitationalParameterKm3S2::new(mu_primary)
            .map_err(|err| PyValueError::new_err(err.to_string()))?;
        let mu_secondary = GravitationalParameterKm3S2::new(mu_secondary)
            .map_err(|err| PyValueError::new_err(err.to_string()))?;
        let primary =
            BodyRegistryKey::new(primary).map_err(|err| PyValueError::new_err(err.to_string()))?;
        let secondary = BodyRegistryKey::new(secondary)
            .map_err(|err| PyValueError::new_err(err.to_string()))?;
        Ok(Self {
            inner: Cr3bpDynamicSystem::new(
                primary,
                secondary,
                mu_primary,
                mu_secondary,
                distance_scale_km,
            )
            .map_err(|err| PyValueError::new_err(err.to_string()))?,
        })
    }

    #[staticmethod]
    fn named(system_id: &str) -> PyResult<Self> {
        Ok(Self {
            inner: Cr3bpDynamicSystem::named(system_id)
                .map_err(|err| PyValueError::new_err(err.to_string()))?,
        })
    }

    #[getter]
    fn key(&self) -> String {
        self.inner.key()
    }

    #[getter]
    fn primary(&self) -> &str {
        self.inner.primary.as_str()
    }

    #[getter]
    fn secondary(&self) -> &str {
        self.inner.secondary.as_str()
    }

    #[getter]
    fn named_id(&self) -> Option<&str> {
        self.inner.named_id.map(|id| id.as_str())
    }

    #[getter]
    fn mu_primary(&self) -> f64 {
        self.inner.mu_primary.raw()
    }

    #[getter]
    fn mu_secondary(&self) -> f64 {
        self.inner.mu_secondary.raw()
    }

    #[getter]
    fn mu(&self) -> f64 {
        self.inner.mu.raw()
    }

    #[getter]
    fn distance_scale_km(&self) -> f64 {
        self.inner.distance_scale_km
    }

    #[getter]
    fn time_scale_s(&self) -> f64 {
        self.inner.time_scale_s()
    }

    #[getter]
    fn velocity_scale_km_s(&self) -> f64 {
        self.inner.velocity_scale_km_s()
    }

    fn __repr__(&self) -> String {
        format!(
            "Cr3bpSystem(key='{}', primary='{}', secondary='{}')",
            self.inner.key(),
            self.inner.primary,
            self.inner.secondary,
        )
    }
}

#[derive(Debug, Clone, FromPyObject)]
pub(crate) enum PyCr3bpSystemInput {
    Named(String),
    Typed(PyCr3bpSystem),
}

impl PyCr3bpSystemInput {
    pub(crate) fn to_core(&self) -> PyResult<Cr3bpDynamicSystem> {
        match self {
            Self::Named(value) => Cr3bpDynamicSystem::named(value)
                .map_err(|err| PyValueError::new_err(err.to_string())),
            Self::Typed(system) => Ok(system.inner.clone()),
        }
    }
}

#[pyclass(eq, eq_int, from_py_object)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OrbitFamily {
    Halo = 0,
    Lyapunov = 1,
    Vertical = 2,
}

impl OrbitFamily {
    pub(crate) fn to_core(self) -> Cr3bpPeriodicOrbitFamily {
        match self {
            Self::Halo => Cr3bpPeriodicOrbitFamily::Halo,
            Self::Lyapunov => Cr3bpPeriodicOrbitFamily::Lyapunov,
            Self::Vertical => Cr3bpPeriodicOrbitFamily::Vertical,
        }
    }
}

#[pyclass(eq, eq_int, from_py_object)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Zenith {
    Northern = 0,
    Southern = 1,
}

impl Zenith {
    pub(crate) fn to_core(self) -> Cr3bpZenith {
        match self {
            Self::Northern => Cr3bpZenith::Northern,
            Self::Southern => Cr3bpZenith::Southern,
        }
    }
}

#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct OrbitSeed {
    pub(crate) family: OrbitFamily,
    pub(crate) libration_point: usize,
    pub(crate) amplitude_x: Option<f64>,
    pub(crate) amplitude_y: Option<f64>,
    pub(crate) amplitude_z: Option<f64>,
    pub(crate) zenith: Zenith,
    pub(crate) target_jacobi: Option<f64>,
}

#[pymethods]
impl OrbitSeed {
    #[new]
    #[pyo3(signature = (family, libration_point, amplitude_x=None, amplitude_y=None, amplitude_z=None, zenith=Zenith::Northern, target_jacobi=None))]
    fn new(
        family: OrbitFamily,
        libration_point: usize,
        amplitude_x: Option<f64>,
        amplitude_y: Option<f64>,
        amplitude_z: Option<f64>,
        zenith: Zenith,
        target_jacobi: Option<f64>,
    ) -> Self {
        Self {
            family,
            libration_point,
            amplitude_x,
            amplitude_y,
            amplitude_z,
            zenith,
            target_jacobi,
        }
    }

    #[getter]
    fn family(&self) -> OrbitFamily {
        self.family
    }
    #[getter]
    fn libration_point(&self) -> usize {
        self.libration_point
    }
    #[getter]
    fn amplitude_x(&self) -> Option<f64> {
        self.amplitude_x
    }
    #[getter]
    fn amplitude_y(&self) -> Option<f64> {
        self.amplitude_y
    }
    #[getter]
    fn amplitude_z(&self) -> Option<f64> {
        self.amplitude_z
    }
    #[getter]
    fn zenith(&self) -> Zenith {
        self.zenith
    }
    #[getter]
    fn target_jacobi(&self) -> Option<f64> {
        self.target_jacobi
    }

    fn __repr__(&self) -> String {
        format!(
            "OrbitSeed(family={:?}, L{})",
            self.family, self.libration_point
        )
    }
}

impl OrbitSeed {
    pub(crate) fn to_seed_request(
        &self,
        system: &Cr3bpDynamicSystem,
    ) -> PyResult<OrbitFamilySeedRequest> {
        let libration_point = Cr3bpLibrationPointId::parse(self.libration_point)
            .map_err(|e| PyValueError::new_err(e.to_string()))?;
        Ok(OrbitFamilySeedRequest {
            mu: system.mu.raw(),
            family: self.family.to_core(),
            libration_point,
            amplitude_x: self.amplitude_x,
            amplitude_y: self.amplitude_y,
            amplitude_z: self.amplitude_z,
            zenith: self.zenith.to_core(),
            target_jacobi: self.target_jacobi,
        })
    }
}

#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct ManifoldConfig {
    pub(crate) stable: bool,
    pub(crate) direction: String,
    pub(crate) step: f64,
    pub(crate) integration_fraction: f64,
    pub(crate) eigenvector_index: usize,
    pub(crate) displacement: f64,
    pub(crate) dt: f64,
    pub(crate) method: String,
    pub(crate) order: u8,
    pub(crate) propagation_steps: usize,
}

#[pymethods]
impl ManifoldConfig {
    #[new]
    #[pyo3(signature = (stable=true, direction="positive", step=0.02, integration_fraction=0.75, eigenvector_index=1, displacement=1e-6, dt=1e-3, method="adaptive", order=8, propagation_steps=10_000))]
    #[expect(
        clippy::too_many_arguments,
        reason = "The Python-visible signature is a stable transport contract and keeps each validated field explicit."
    )]
    fn new(
        stable: bool,
        direction: &str,
        step: f64,
        integration_fraction: f64,
        eigenvector_index: usize,
        displacement: f64,
        dt: f64,
        method: &str,
        order: u8,
        propagation_steps: usize,
    ) -> Self {
        Self {
            stable,
            direction: direction.to_string(),
            step,
            integration_fraction,
            eigenvector_index,
            displacement,
            dt,
            method: method.to_string(),
            order,
            propagation_steps,
        }
    }

    fn __repr__(&self) -> String {
        format!(
            "ManifoldConfig(stable={}, direction='{}')",
            self.stable, self.direction
        )
    }
}

impl ManifoldConfig {
    pub(crate) fn parse_direction(&self) -> PyResult<Cr3bpManifoldDirection> {
        match self.direction.to_ascii_lowercase().as_str() {
            "positive" => Ok(Cr3bpManifoldDirection::Positive),
            "negative" => Ok(Cr3bpManifoldDirection::Negative),
            _ => Err(PyValueError::new_err(
                "direction must be 'positive' or 'negative'",
            )),
        }
    }

    pub(crate) fn manifold_integrator(&self) -> PyResult<Cr3bpManifoldIntegrator> {
        match self.method.to_ascii_lowercase().as_str() {
            "fixed" => Ok(Cr3bpManifoldIntegrator::Fixed),
            "adaptive" => Ok(Cr3bpManifoldIntegrator::Adaptive),
            "symplectic" => Ok(Cr3bpManifoldIntegrator::Symplectic),
            _ => Err(PyValueError::new_err(
                "method must be 'fixed', 'adaptive', or 'symplectic'",
            )),
        }
    }
}

#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct HeteroclinicSectionConfig {
    pub(crate) section_axis: String,
    pub(crate) section_component: usize,
    pub(crate) section_offset: Option<f64>,
    pub(crate) projection: StateProjection2,
    pub(crate) projection_labels: (String, String),
    pub(crate) section_direction: CrossingDirection,
    pub(crate) delta_v_tol: f64,
    pub(crate) ballistic_tol: f64,
    pub(crate) eps2d: f64,
}

#[pymethods]
impl HeteroclinicSectionConfig {
    #[new]
    #[pyo3(signature = (section_axis, plane_coord0, plane_coord1, delta_v_tol=0.01, ballistic_tol=0.001, eps2d=0.01, section_offset=None, section_direction=None))]
    #[expect(
        clippy::too_many_arguments,
        reason = "The Python-visible signature is a stable transport contract and keeps each validated field explicit."
    )]
    fn new(
        section_axis: &str,
        plane_coord0: &str,
        plane_coord1: &str,
        delta_v_tol: f64,
        ballistic_tol: f64,
        eps2d: f64,
        section_offset: Option<f64>,
        section_direction: Option<i8>,
    ) -> PyResult<Self> {
        let section_component = cr3bp_state_component(section_axis)?;
        let projection = StateProjection2::new(
            6,
            [
                cr3bp_state_component(plane_coord0)?,
                cr3bp_state_component(plane_coord1)?,
            ],
        )
        .map_err(|error| PyValueError::new_err(error.to_string()))?;
        let section_direction = CrossingDirection::try_from(section_direction.unwrap_or(0))
            .map_err(|error| PyValueError::new_err(error.to_string()))?;
        if section_offset.is_some_and(|value| !value.is_finite()) {
            return Err(PyValueError::new_err(
                "section_offset must be finite when provided",
            ));
        }
        if !delta_v_tol.is_finite() || delta_v_tol <= 0.0 {
            return Err(PyValueError::new_err(
                "delta_v_tol must be finite and positive",
            ));
        }
        if !ballistic_tol.is_finite() || ballistic_tol <= 0.0 || ballistic_tol > delta_v_tol {
            return Err(PyValueError::new_err(
                "ballistic_tol must be finite, positive, and no greater than delta_v_tol",
            ));
        }
        if !eps2d.is_finite() || eps2d <= 0.0 {
            return Err(PyValueError::new_err("eps2d must be finite and positive"));
        }
        Ok(Self {
            section_axis: section_axis.to_ascii_lowercase(),
            section_component,
            section_offset,
            projection,
            projection_labels: (
                plane_coord0.to_ascii_lowercase(),
                plane_coord1.to_ascii_lowercase(),
            ),
            section_direction,
            delta_v_tol,
            ballistic_tol,
            eps2d,
        })
    }

    fn __repr__(&self) -> String {
        format!(
            "HeteroclinicSectionConfig(axis='{}', coords=[{}, {}])",
            self.section_axis, self.projection_labels.0, self.projection_labels.1
        )
    }
}

fn cr3bp_state_component(label: &str) -> PyResult<usize> {
    match label.to_ascii_lowercase().as_str() {
        "x" => Ok(0),
        "y" => Ok(1),
        "z" => Ok(2),
        "vx" => Ok(3),
        "vy" => Ok(4),
        "vz" => Ok(5),
        _ => Err(PyValueError::new_err(
            "coordinate must be one of x, y, z, vx, vy, vz",
        )),
    }
}

#[cfg(test)]
mod tests {
    use super::PyCr3bpSystem;

    #[test]
    fn python_system_adapter_rejects_nonfinite_gravitational_parameter() {
        assert!(PyCr3bpSystem::new("earth", "moon", f64::NAN, 4_902.800_066, 384_400.0).is_err());
    }

    #[test]
    fn python_system_adapter_rejects_reversed_primary_secondary_order() {
        assert!(PyCr3bpSystem::new("earth", "moon", 1.0, 2.0, 384_400.0).is_err());
    }

    #[test]
    fn python_system_adapter_round_trip_preserves_quantities() {
        let system = PyCr3bpSystem::new("earth", "moon", 398_600.435_507, 4_902.800_066, 384_400.0)
            .expect("Earth-Moon quantities should validate");

        assert_eq!(system.mu_primary().to_bits(), 398_600.435_507_f64.to_bits());
        assert_eq!(system.mu_secondary().to_bits(), 4_902.800_066_f64.to_bits());
        assert_eq!(
            system.mu().to_bits(),
            (4_902.800_066_f64 / (398_600.435_507 + 4_902.800_066)).to_bits()
        );
    }
}
