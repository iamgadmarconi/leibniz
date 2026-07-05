use native_core::dynamics::cr3bp::{
    Cr3bpDynamicSystem, Cr3bpLibrationPointId, Cr3bpManifoldDirection, Cr3bpManifoldIntegrator,
    Cr3bpPeriodicOrbitFamily, Cr3bpZenith, OrbitFamilySeedRequest,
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
        &self.inner.primary
    }

    #[getter]
    fn secondary(&self) -> &str {
        &self.inner.secondary
    }

    #[getter]
    fn named_id(&self) -> Option<&str> {
        self.inner.named_id.map(|id| id.as_str())
    }

    #[getter]
    fn mu_primary(&self) -> f64 {
        self.inner.mu_primary
    }

    #[getter]
    fn mu_secondary(&self) -> f64 {
        self.inner.mu_secondary
    }

    #[getter]
    fn mu(&self) -> f64 {
        self.inner.mu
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
            mu: system.mu,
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
    #[pyo3(signature = (stable=true, direction="positive", step=0.02, integration_fraction=0.75, eigenvector_index=1, displacement=1e-6, dt=1e-3, method="adaptive", order=8, propagation_steps=1000))]
    #[expect(clippy::too_many_arguments)]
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

    pub(crate) fn manifold_integrator(&self) -> Cr3bpManifoldIntegrator {
        match self.method.as_str() {
            "fixed" => Cr3bpManifoldIntegrator::Fixed,
            "symplectic" => Cr3bpManifoldIntegrator::Symplectic,
            _ => Cr3bpManifoldIntegrator::Adaptive,
        }
    }
}

#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct HeteroclinicSectionConfig {
    pub(crate) section_axis: String,
    pub(crate) section_offset: Option<f64>,
    pub(crate) plane_coord0: String,
    pub(crate) plane_coord1: String,
    pub(crate) section_direction: Option<i8>,
    pub(crate) delta_v_tol: f64,
    pub(crate) ballistic_tol: f64,
    pub(crate) eps2d: f64,
}

#[pymethods]
impl HeteroclinicSectionConfig {
    #[new]
    #[pyo3(signature = (section_axis, plane_coord0, plane_coord1, delta_v_tol=0.01, ballistic_tol=0.001, eps2d=0.01, section_offset=None, section_direction=None))]
    #[expect(clippy::too_many_arguments)]
    fn new(
        section_axis: &str,
        plane_coord0: &str,
        plane_coord1: &str,
        delta_v_tol: f64,
        ballistic_tol: f64,
        eps2d: f64,
        section_offset: Option<f64>,
        section_direction: Option<i8>,
    ) -> Self {
        Self {
            section_axis: section_axis.to_string(),
            section_offset,
            plane_coord0: plane_coord0.to_string(),
            plane_coord1: plane_coord1.to_string(),
            section_direction,
            delta_v_tol,
            ballistic_tol,
            eps2d,
        }
    }

    fn __repr__(&self) -> String {
        format!(
            "HeteroclinicSectionConfig(axis='{}', coords=[{}, {}])",
            self.section_axis, self.plane_coord0, self.plane_coord1
        )
    }
}
