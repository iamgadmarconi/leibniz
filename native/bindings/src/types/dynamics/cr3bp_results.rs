use pyo3::{
    prelude::*,
    types::{PyDict, PyList},
};

use super::trajectory::Trajectory;
use crate::types::mission::spacecraft::PySpacecraftState;

// ---------------------------------------------------------------------------
// 1. System info
// ---------------------------------------------------------------------------

#[pyclass(frozen, from_py_object)]
#[derive(Debug, Clone)]
pub struct Cr3bpSystemInfo {
    pub(crate) key: String,
    pub(crate) primary: String,
    pub(crate) secondary: String,
    pub(crate) mu_primary: f64,
    pub(crate) mu_secondary: f64,
    pub(crate) mu_total: f64,
    pub(crate) mu: f64,
    pub(crate) distance_scale_km: f64,
    pub(crate) time_scale_s: f64,
    pub(crate) velocity_scale_km_s: f64,
}

#[pymethods]
impl Cr3bpSystemInfo {
    #[getter]
    fn key(&self) -> &str {
        &self.key
    }
    #[getter]
    fn primary(&self) -> &str {
        &self.primary
    }
    #[getter]
    fn secondary(&self) -> &str {
        &self.secondary
    }
    #[getter]
    fn mu_primary(&self) -> f64 {
        self.mu_primary
    }
    #[getter]
    fn mu_secondary(&self) -> f64 {
        self.mu_secondary
    }
    #[getter]
    fn mu_total(&self) -> f64 {
        self.mu_total
    }
    #[getter]
    fn mu(&self) -> f64 {
        self.mu
    }
    #[getter]
    fn distance_scale_km(&self) -> f64 {
        self.distance_scale_km
    }
    #[getter]
    fn time_scale_s(&self) -> f64 {
        self.time_scale_s
    }
    #[getter]
    fn velocity_scale_km_s(&self) -> f64 {
        self.velocity_scale_km_s
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("key", &self.key)?;
        d.set_item("primary", &self.primary)?;
        d.set_item("secondary", &self.secondary)?;
        d.set_item("mu_primary", self.mu_primary)?;
        d.set_item("mu_secondary", self.mu_secondary)?;
        d.set_item("mu_total", self.mu_total)?;
        d.set_item("mu", self.mu)?;
        d.set_item("distance_scale_km", self.distance_scale_km)?;
        d.set_item("time_scale_s", self.time_scale_s)?;
        d.set_item("velocity_scale_km_s", self.velocity_scale_km_s)?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!("Cr3bpSystemInfo(key='{}', mu={:.6e})", self.key, self.mu)
    }
}

// ---------------------------------------------------------------------------
// 2. State geometry
// ---------------------------------------------------------------------------

#[pyclass(frozen, from_py_object)]
#[derive(Debug, Clone)]
pub struct Cr3bpStateGeometry {
    pub(crate) x: f64,
    pub(crate) y: f64,
    pub(crate) z: f64,
    pub(crate) r1: f64,
    pub(crate) r2: f64,
    pub(crate) mu: f64,
    pub(crate) primary_surface_radius: Option<f64>,
    pub(crate) secondary_surface_radius: Option<f64>,
    pub(crate) inside_primary: Option<bool>,
    pub(crate) inside_secondary: Option<bool>,
}

#[pymethods]
impl Cr3bpStateGeometry {
    #[getter]
    fn x(&self) -> f64 {
        self.x
    }
    #[getter]
    fn y(&self) -> f64 {
        self.y
    }
    #[getter]
    fn z(&self) -> f64 {
        self.z
    }
    #[getter]
    fn r1(&self) -> f64 {
        self.r1
    }
    #[getter]
    fn r2(&self) -> f64 {
        self.r2
    }
    #[getter]
    fn mu(&self) -> f64 {
        self.mu
    }
    #[getter]
    fn primary_surface_radius(&self) -> Option<f64> {
        self.primary_surface_radius
    }
    #[getter]
    fn secondary_surface_radius(&self) -> Option<f64> {
        self.secondary_surface_radius
    }
    #[getter]
    fn inside_primary(&self) -> Option<bool> {
        self.inside_primary
    }
    #[getter]
    fn inside_secondary(&self) -> Option<bool> {
        self.inside_secondary
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("x", self.x)?;
        d.set_item("y", self.y)?;
        d.set_item("z", self.z)?;
        d.set_item("r1", self.r1)?;
        d.set_item("r2", self.r2)?;
        d.set_item("mu", self.mu)?;
        if let Some(v) = self.primary_surface_radius {
            d.set_item("primary_surface_radius", v)?;
        }
        if let Some(v) = self.secondary_surface_radius {
            d.set_item("secondary_surface_radius", v)?;
        }
        if let Some(v) = self.inside_primary {
            d.set_item("inside_primary", v)?;
        }
        if let Some(v) = self.inside_secondary {
            d.set_item("inside_secondary", v)?;
        }
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "Cr3bpStateGeometry(x={:.4}, y={:.4}, z={:.4}, r1={:.4}, r2={:.4})",
            self.x, self.y, self.z, self.r1, self.r2
        )
    }
}

// ---------------------------------------------------------------------------
// 3. Libration point (individual)
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// 4. Libration point set
// ---------------------------------------------------------------------------

#[pyclass(frozen, from_py_object)]
#[derive(Debug, Clone)]
pub struct Cr3bpLibrationPoint {
    pub(crate) id: usize,
    pub(crate) index: usize,
    pub(crate) position_rot_nd: Vec<f64>,
    pub(crate) position_rot_km: Vec<f64>,
    pub(crate) jacobi: Option<f64>,
}

#[pymethods]
impl Cr3bpLibrationPoint {
    #[getter]
    fn id(&self) -> usize {
        self.id
    }
    #[getter]
    fn index(&self) -> usize {
        self.index
    }
    #[getter]
    fn position_rot_nd(&self) -> Vec<f64> {
        self.position_rot_nd.clone()
    }
    #[getter]
    fn position_rot_km(&self) -> Vec<f64> {
        self.position_rot_km.clone()
    }
    #[getter]
    fn jacobi(&self) -> Option<f64> {
        self.jacobi
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("id", self.id)?;
        d.set_item("index", self.index)?;
        d.set_item("position_rot_nd", self.position_rot_nd.clone())?;
        d.set_item("position_rot_km", self.position_rot_km.clone())?;
        d.set_item("jacobi", self.jacobi)?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!("Cr3bpLibrationPoint(L{})", self.index)
    }
}

// ---------------------------------------------------------------------------
// 5. Initial condition
// ---------------------------------------------------------------------------

#[pyclass(frozen, from_py_object)]
#[derive(Debug, Clone)]
pub struct Cr3bpLibrationPointSet {
    pub(crate) system: String,
    pub(crate) primary: String,
    pub(crate) secondary: String,
    pub(crate) mu: f64,
    pub(crate) points: Vec<Cr3bpLibrationPoint>,
}

#[pymethods]
impl Cr3bpLibrationPointSet {
    #[getter]
    fn system(&self) -> &str {
        &self.system
    }
    #[getter]
    fn primary(&self) -> &str {
        &self.primary
    }
    #[getter]
    fn secondary(&self) -> &str {
        &self.secondary
    }
    #[getter]
    fn mu(&self) -> f64 {
        self.mu
    }
    #[getter]
    fn points(&self) -> Vec<Cr3bpLibrationPoint> {
        self.points.clone()
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("system", &self.system)?;
        d.set_item("primary", &self.primary)?;
        d.set_item("secondary", &self.secondary)?;
        d.set_item("mu", self.mu)?;
        let pts: Vec<_> = self
            .points
            .iter()
            .map(|p| p.to_dict(py))
            .collect::<PyResult<_>>()?;
        d.set_item("points", pts)?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "Cr3bpLibrationPointSet(system='{}', n_points={})",
            self.system,
            self.points.len()
        )
    }
}

// ---------------------------------------------------------------------------
// 6. Orbit family result
// ---------------------------------------------------------------------------

#[pyclass(frozen, from_py_object)]
#[derive(Debug, Clone)]
pub struct Cr3bpInitialConditionResult {
    pub(crate) system: String,
    pub(crate) family: String,
    pub(crate) libration_point: usize,
    pub(crate) mu: f64,
    pub(crate) initial_state: PySpacecraftState,
    pub(crate) period_nd: Option<f64>,
    pub(crate) jacobi: Option<f64>,
}

#[pymethods]
impl Cr3bpInitialConditionResult {
    #[getter]
    fn system(&self) -> &str {
        &self.system
    }
    #[getter]
    fn family(&self) -> &str {
        &self.family
    }
    #[getter]
    fn libration_point(&self) -> usize {
        self.libration_point
    }
    #[getter]
    fn mu(&self) -> f64 {
        self.mu
    }
    #[getter]
    fn initial_state(&self) -> PySpacecraftState {
        self.initial_state.clone()
    }
    #[getter]
    fn initial_state_vector(&self) -> Vec<f64> {
        self.initial_state.state_vector()
    }
    #[getter]
    fn period_nd(&self) -> Option<f64> {
        self.period_nd
    }
    #[getter]
    fn jacobi(&self) -> Option<f64> {
        self.jacobi
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("system", &self.system)?;
        d.set_item("family", &self.family)?;
        d.set_item("libration_point", self.libration_point)?;
        d.set_item("mu", self.mu)?;
        d.set_item("initial_state", self.initial_state.clone())?;
        d.set_item("initial_state_vector", self.initial_state.state_vector())?;
        d.set_item("period_nd", self.period_nd)?;
        d.set_item("jacobi", self.jacobi)?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "Cr3bpInitialConditionResult(family='{}', L{})",
            self.family, self.libration_point
        )
    }
}

// ---------------------------------------------------------------------------
// 7. Manifold result
// ---------------------------------------------------------------------------

#[pyclass(frozen, from_py_object)]
#[derive(Debug, Clone)]
pub struct Cr3bpOrbitFamilyResult {
    pub(crate) system: String,
    pub(crate) family: String,
    pub(crate) libration_point: usize,
    pub(crate) accepted_count: usize,
    pub(crate) rejected_count: usize,
    pub(crate) success_rate: f64,
    pub(crate) iterations: usize,
    pub(crate) termination: String,
    pub(crate) member_convergence: Vec<String>,
    pub(crate) trajectories: Vec<Trajectory>,
}

#[pymethods]
impl Cr3bpOrbitFamilyResult {
    fn serialized_trajectories<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyList>> {
        let trajectories = PyList::empty(py);
        for trajectory in &self.trajectories {
            trajectories.append(trajectory.to_dict(py)?)?;
        }
        Ok(trajectories)
    }

    #[getter]
    fn system(&self) -> &str {
        &self.system
    }
    #[getter]
    fn family(&self) -> &str {
        &self.family
    }
    #[getter]
    fn libration_point(&self) -> usize {
        self.libration_point
    }
    #[getter]
    fn accepted_count(&self) -> usize {
        self.accepted_count
    }
    #[getter]
    fn rejected_count(&self) -> usize {
        self.rejected_count
    }
    #[getter]
    fn success_rate(&self) -> f64 {
        self.success_rate
    }
    #[getter]
    fn iterations(&self) -> usize {
        self.iterations
    }
    #[getter]
    fn termination(&self) -> &str {
        &self.termination
    }
    #[getter]
    fn member_convergence(&self) -> Vec<String> {
        self.member_convergence.clone()
    }
    #[getter]
    fn trajectories(&self) -> Vec<Trajectory> {
        self.trajectories.clone()
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("system", &self.system)?;
        d.set_item("family", &self.family)?;
        d.set_item("libration_point", self.libration_point)?;
        d.set_item("accepted_count", self.accepted_count)?;
        d.set_item("rejected_count", self.rejected_count)?;
        d.set_item("success_rate", self.success_rate)?;
        d.set_item("iterations", self.iterations)?;
        d.set_item("termination", &self.termination)?;
        d.set_item("member_convergence", self.member_convergence.clone())?;
        d.set_item("trajectories", self.serialized_trajectories(py)?)?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "Cr3bpOrbitFamilyResult(family='{}', L{}, n_members={})",
            self.family,
            self.libration_point,
            self.trajectories.len()
        )
    }
}

// ---------------------------------------------------------------------------
// 8. Coefficient term (center manifold normal form)
// ---------------------------------------------------------------------------

#[pyclass(frozen, from_py_object)]
#[derive(Debug, Clone)]
pub struct Cr3bpManifoldResult {
    pub(crate) system: String,
    pub(crate) family: String,
    pub(crate) libration_point: usize,
    pub(crate) stable: bool,
    pub(crate) direction: String,
    pub(crate) integrator: String,
    pub(crate) success_rate: f64,
    pub(crate) trajectories: Vec<Trajectory>,
}

#[pymethods]
impl Cr3bpManifoldResult {
    fn serialized_trajectories<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyList>> {
        let trajectories = PyList::empty(py);
        for trajectory in &self.trajectories {
            trajectories.append(trajectory.to_dict(py)?)?;
        }
        Ok(trajectories)
    }

    #[getter]
    fn system(&self) -> &str {
        &self.system
    }
    #[getter]
    fn family(&self) -> &str {
        &self.family
    }
    #[getter]
    fn libration_point(&self) -> usize {
        self.libration_point
    }
    #[getter]
    fn stable(&self) -> bool {
        self.stable
    }
    #[getter]
    fn direction(&self) -> &str {
        &self.direction
    }
    #[getter]
    fn integrator(&self) -> &str {
        &self.integrator
    }
    #[getter]
    fn success_rate(&self) -> f64 {
        self.success_rate
    }
    #[getter]
    fn trajectories(&self) -> Vec<Trajectory> {
        self.trajectories.clone()
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("system", &self.system)?;
        d.set_item("family", &self.family)?;
        d.set_item("libration_point", self.libration_point)?;
        d.set_item("stable", self.stable)?;
        d.set_item("direction", &self.direction)?;
        d.set_item("integrator", &self.integrator)?;
        d.set_item("success_rate", self.success_rate)?;
        d.set_item("trajectories", self.serialized_trajectories(py)?)?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "Cr3bpManifoldResult(family='{}', L{}, stable={}, n_branches={})",
            self.family,
            self.libration_point,
            self.stable,
            self.trajectories.len()
        )
    }
}

// ---------------------------------------------------------------------------
// 9. Center manifold result
// ---------------------------------------------------------------------------

#[pyclass(frozen, from_py_object)]
#[derive(Debug, Clone)]
pub struct Cr3bpCoefficientTerm {
    pub(crate) term: String,
    pub(crate) value: String,
}

#[pymethods]
impl Cr3bpCoefficientTerm {
    #[getter]
    fn term(&self) -> &str {
        &self.term
    }
    #[getter]
    fn value(&self) -> &str {
        &self.value
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("term", &self.term)?;
        d.set_item("value", &self.value)?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "Cr3bpCoefficientTerm(term='{}', value='{}')",
            self.term, self.value
        )
    }
}

// ---------------------------------------------------------------------------
// 10. Center manifold map result
// ---------------------------------------------------------------------------

#[pyclass(frozen, from_py_object)]
#[derive(Debug, Clone)]
pub struct Cr3bpCenterManifoldResult {
    pub(crate) system: String,
    pub(crate) libration_point: usize,
    pub(crate) degree: usize,
    pub(crate) energy: f64,
    pub(crate) section_coord: String,
    pub(crate) seed_state: PySpacecraftState,
    pub(crate) coefficients: Vec<Cr3bpCoefficientTerm>,
}

#[pymethods]
impl Cr3bpCenterManifoldResult {
    #[getter]
    fn system(&self) -> &str {
        &self.system
    }
    #[getter]
    fn libration_point(&self) -> usize {
        self.libration_point
    }
    #[getter]
    fn degree(&self) -> usize {
        self.degree
    }
    #[getter]
    fn energy(&self) -> f64 {
        self.energy
    }
    #[getter]
    fn section_coord(&self) -> &str {
        &self.section_coord
    }
    #[getter]
    fn seed_state(&self) -> PySpacecraftState {
        self.seed_state.clone()
    }
    #[getter]
    fn seed_state_vector(&self) -> Vec<f64> {
        self.seed_state.state_vector()
    }
    #[getter]
    fn coefficients(&self) -> Vec<Cr3bpCoefficientTerm> {
        self.coefficients.clone()
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("system", &self.system)?;
        d.set_item("libration_point", self.libration_point)?;
        d.set_item("degree", self.degree)?;
        d.set_item("energy", self.energy)?;
        d.set_item("section_coord", &self.section_coord)?;
        d.set_item("seed_state", self.seed_state.clone())?;
        d.set_item("seed_state_vector", self.seed_state.state_vector())?;
        let coeffs: Vec<_> = self
            .coefficients
            .iter()
            .map(|c| c.to_dict(py))
            .collect::<PyResult<_>>()?;
        d.set_item("coefficients", coeffs)?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "Cr3bpCenterManifoldResult(L{}, degree={}, energy={:.4})",
            self.libration_point, self.degree, self.energy
        )
    }
}

// ---------------------------------------------------------------------------
// 11. Lift point result
// ---------------------------------------------------------------------------

#[pyclass(frozen, from_py_object)]
#[derive(Debug, Clone)]
pub struct Cr3bpCenterManifoldMapResult {
    pub(crate) system: String,
    pub(crate) libration_point: usize,
    pub(crate) degree: usize,
    pub(crate) energy: f64,
    pub(crate) section_coord: String,
    pub(crate) labels: Vec<String>,
    pub(crate) points: Vec<Vec<f64>>,
    pub(crate) coefficients: Vec<Cr3bpCoefficientTerm>,
}

#[pymethods]
impl Cr3bpCenterManifoldMapResult {
    #[getter]
    fn system(&self) -> &str {
        &self.system
    }
    #[getter]
    fn libration_point(&self) -> usize {
        self.libration_point
    }
    #[getter]
    fn degree(&self) -> usize {
        self.degree
    }
    #[getter]
    fn energy(&self) -> f64 {
        self.energy
    }
    #[getter]
    fn section_coord(&self) -> &str {
        &self.section_coord
    }
    #[getter]
    fn labels(&self) -> Vec<String> {
        self.labels.clone()
    }
    #[getter]
    fn points(&self) -> Vec<Vec<f64>> {
        self.points.clone()
    }
    #[getter]
    fn coefficients(&self) -> Vec<Cr3bpCoefficientTerm> {
        self.coefficients.clone()
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("system", &self.system)?;
        d.set_item("libration_point", self.libration_point)?;
        d.set_item("degree", self.degree)?;
        d.set_item("energy", self.energy)?;
        d.set_item("section_coord", &self.section_coord)?;
        d.set_item("labels", self.labels.clone())?;
        d.set_item("points", self.points.clone())?;
        let coeffs: Vec<_> = self
            .coefficients
            .iter()
            .map(|c| c.to_dict(py))
            .collect::<PyResult<_>>()?;
        d.set_item("coefficients", coeffs)?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "Cr3bpCenterManifoldMapResult(L{}, n_points={})",
            self.libration_point,
            self.points.len()
        )
    }
}

// ---------------------------------------------------------------------------
// 11. Lift point result
// ---------------------------------------------------------------------------

#[pyclass(frozen, from_py_object)]
#[derive(Debug, Clone)]
pub struct Cr3bpLiftPointResult {
    pub(crate) system: String,
    pub(crate) libration_point: usize,
    pub(crate) degree: usize,
    pub(crate) energy: f64,
    pub(crate) section_coord: String,
    pub(crate) point: Vec<f64>,
    pub(crate) seed_state: PySpacecraftState,
}

#[pymethods]
impl Cr3bpLiftPointResult {
    #[getter]
    fn system(&self) -> &str {
        &self.system
    }
    #[getter]
    fn libration_point(&self) -> usize {
        self.libration_point
    }
    #[getter]
    fn degree(&self) -> usize {
        self.degree
    }
    #[getter]
    fn energy(&self) -> f64 {
        self.energy
    }
    #[getter]
    fn section_coord(&self) -> &str {
        &self.section_coord
    }
    #[getter]
    fn point(&self) -> Vec<f64> {
        self.point.clone()
    }
    #[getter]
    fn seed_state(&self) -> PySpacecraftState {
        self.seed_state.clone()
    }
    #[getter]
    fn seed_state_vector(&self) -> Vec<f64> {
        self.seed_state.state_vector()
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("system", &self.system)?;
        d.set_item("libration_point", self.libration_point)?;
        d.set_item("degree", self.degree)?;
        d.set_item("energy", self.energy)?;
        d.set_item("section_coord", &self.section_coord)?;
        d.set_item("point", self.point.clone())?;
        d.set_item("seed_state", self.seed_state.clone())?;
        d.set_item("seed_state_vector", self.seed_state.state_vector())?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "Cr3bpLiftPointResult(L{}, degree={})",
            self.libration_point, self.degree
        )
    }
}
