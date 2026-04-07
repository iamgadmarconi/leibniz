use native_core::frames::Frame;
use numpy::PyArray1;
use pyo3::{prelude::*, types::PyDict};

use super::trajectory::PyFrame;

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
// 3. Converted output (rotating → inertial)
// ---------------------------------------------------------------------------

#[pyclass(frozen, from_py_object)]
#[derive(Debug, Clone)]
pub struct Cr3bpConvertedOutput {
    pub(crate) times_s: Vec<f64>,
    pub(crate) states_km: Vec<Vec<f64>>,
    pub(crate) frame: Frame,
    pub(crate) primary_name: String,
    pub(crate) secondary_name: String,
    pub(crate) primary_positions_km: Vec<Vec<f64>>,
    pub(crate) secondary_positions_km: Vec<Vec<f64>>,
}

#[pymethods]
impl Cr3bpConvertedOutput {
    #[getter]
    fn times<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        PyArray1::from_vec(py, self.times_s.clone())
    }

    #[getter]
    fn states(&self) -> Vec<Vec<f64>> {
        self.states_km.clone()
    }

    #[getter]
    fn frame(&self) -> PyFrame {
        PyFrame {
            inner: self.frame.clone(),
        }
    }

    /// Body ephemeris as a dict keyed by body name, matching the original API.
    fn body_ephem<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item(&self.primary_name, self.primary_positions_km.clone())?;
        d.set_item(&self.secondary_name, self.secondary_positions_km.clone())?;
        Ok(d)
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("times", self.times(py))?;
        d.set_item("states", self.states())?;
        d.set_item("frame", self.frame.to_string())?;
        d.set_item("body_ephem", self.body_ephem(py)?)?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!("Cr3bpConvertedOutput(n_points={})", self.times_s.len())
    }
}

// ---------------------------------------------------------------------------
// 4. Libration point (individual)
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
// 5. Libration point set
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
// 6. Initial condition
// ---------------------------------------------------------------------------

#[pyclass(frozen, from_py_object)]
#[derive(Debug, Clone)]
pub struct Cr3bpInitialConditionResult {
    pub(crate) system: String,
    pub(crate) family: String,
    pub(crate) libration_point: usize,
    pub(crate) mu: f64,
    pub(crate) initial_state: Vec<f64>,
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
    fn initial_state(&self) -> Vec<f64> {
        self.initial_state.clone()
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
// 7. Trajectory overlay (used inside family/manifold results)
// ---------------------------------------------------------------------------

#[pyclass(frozen, from_py_object)]
#[derive(Debug, Clone)]
pub struct Cr3bpTrajectoryOverlay {
    pub(crate) id: String,
    pub(crate) states_rot_km: Vec<Vec<f64>>,
    pub(crate) frame: Frame,
    pub(crate) period_nd: Option<f64>,
    pub(crate) jacobi: Option<f64>,
}

#[pymethods]
impl Cr3bpTrajectoryOverlay {
    #[getter]
    fn id(&self) -> &str {
        &self.id
    }
    #[getter]
    fn states_rot_km(&self) -> Vec<Vec<f64>> {
        self.states_rot_km.clone()
    }
    #[getter]
    fn frame(&self) -> PyFrame {
        PyFrame {
            inner: self.frame.clone(),
        }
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
        d.set_item("id", &self.id)?;
        d.set_item("states_rot_km", self.states_rot_km.clone())?;
        d.set_item("frame", self.frame.to_string())?;
        d.set_item("period_nd", self.period_nd)?;
        d.set_item("jacobi", self.jacobi)?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "Cr3bpTrajectoryOverlay(id='{}', n_states={})",
            self.id,
            self.states_rot_km.len()
        )
    }
}

// ---------------------------------------------------------------------------
// 8. Orbit family result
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
    pub(crate) trajectories: Vec<Cr3bpTrajectoryOverlay>,
}

#[pymethods]
impl Cr3bpOrbitFamilyResult {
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
    fn trajectories(&self) -> Vec<Cr3bpTrajectoryOverlay> {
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
        let trajs: Vec<_> = self
            .trajectories
            .iter()
            .map(|t| t.to_dict(py))
            .collect::<PyResult<_>>()?;
        d.set_item("trajectories", trajs)?;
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
// 9. Manifold result
// ---------------------------------------------------------------------------

#[pyclass(frozen, from_py_object)]
#[derive(Debug, Clone)]
pub struct Cr3bpManifoldResult {
    pub(crate) system: String,
    pub(crate) family: String,
    pub(crate) libration_point: usize,
    pub(crate) stable: bool,
    pub(crate) direction: String,
    pub(crate) success_rate: f64,
    pub(crate) trajectories: Vec<Cr3bpTrajectoryOverlay>,
}

#[pymethods]
impl Cr3bpManifoldResult {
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
    fn success_rate(&self) -> f64 {
        self.success_rate
    }
    #[getter]
    fn trajectories(&self) -> Vec<Cr3bpTrajectoryOverlay> {
        self.trajectories.clone()
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("system", &self.system)?;
        d.set_item("family", &self.family)?;
        d.set_item("libration_point", self.libration_point)?;
        d.set_item("stable", self.stable)?;
        d.set_item("direction", &self.direction)?;
        d.set_item("success_rate", self.success_rate)?;
        let trajs: Vec<_> = self
            .trajectories
            .iter()
            .map(|t| t.to_dict(py))
            .collect::<PyResult<_>>()?;
        d.set_item("trajectories", trajs)?;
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
// 10. Coefficient term (center manifold normal form)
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
// 11. Center manifold result
// ---------------------------------------------------------------------------

#[pyclass(frozen, from_py_object)]
#[derive(Debug, Clone)]
pub struct Cr3bpCenterManifoldResult {
    pub(crate) system: String,
    pub(crate) libration_point: usize,
    pub(crate) degree: usize,
    pub(crate) energy: f64,
    pub(crate) section_coord: String,
    pub(crate) seed_state: Vec<f64>,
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
    fn seed_state(&self) -> Vec<f64> {
        self.seed_state.clone()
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
// 12. Center manifold map result
// ---------------------------------------------------------------------------

#[pyclass(frozen, from_py_object)]
#[derive(Debug, Clone)]
pub struct Cr3bpCenterManifoldMapResult {
    pub(crate) system: String,
    pub(crate) libration_point: usize,
    pub(crate) degree: usize,
    pub(crate) energy: f64,
    pub(crate) section_coord: String,
    pub(crate) axis_x: String,
    pub(crate) axis_y: String,
    pub(crate) valid_axes: Vec<String>,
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
    fn axis_x(&self) -> &str {
        &self.axis_x
    }
    #[getter]
    fn axis_y(&self) -> &str {
        &self.axis_y
    }
    #[getter]
    fn valid_axes(&self) -> Vec<String> {
        self.valid_axes.clone()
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
        d.set_item("axis_x", &self.axis_x)?;
        d.set_item("axis_y", &self.axis_y)?;
        d.set_item("valid_axes", self.valid_axes.clone())?;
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
// 13. Lift point result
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
    pub(crate) seed_state: Vec<f64>,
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
    fn seed_state(&self) -> Vec<f64> {
        self.seed_state.clone()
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
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "Cr3bpLiftPointResult(L{}, degree={})",
            self.libration_point, self.degree
        )
    }
}

// ---------------------------------------------------------------------------
// 14. Connection candidate (heteroclinic)
// ---------------------------------------------------------------------------

#[pyclass(frozen, from_py_object)]
#[derive(Debug, Clone)]
pub struct Cr3bpConnectionCandidate {
    pub(crate) id: String,
    pub(crate) kind: String,
    pub(crate) delta_v: f64,
    pub(crate) point2d: Vec<f64>,
    pub(crate) state_u: Vec<f64>,
    pub(crate) state_s: Vec<f64>,
    pub(crate) index_u: usize,
    pub(crate) index_s: usize,
    pub(crate) trajectory_index_u: usize,
    pub(crate) trajectory_index_s: usize,
}

#[pymethods]
impl Cr3bpConnectionCandidate {
    #[getter]
    fn id(&self) -> &str {
        &self.id
    }
    #[getter]
    fn kind(&self) -> &str {
        &self.kind
    }
    #[getter]
    fn delta_v(&self) -> f64 {
        self.delta_v
    }
    #[getter]
    fn point2d(&self) -> Vec<f64> {
        self.point2d.clone()
    }
    #[getter]
    fn state_u(&self) -> Vec<f64> {
        self.state_u.clone()
    }
    #[getter]
    fn state_s(&self) -> Vec<f64> {
        self.state_s.clone()
    }
    #[getter]
    fn index_u(&self) -> usize {
        self.index_u
    }
    #[getter]
    fn index_s(&self) -> usize {
        self.index_s
    }
    #[getter]
    fn trajectory_index_u(&self) -> usize {
        self.trajectory_index_u
    }
    #[getter]
    fn trajectory_index_s(&self) -> usize {
        self.trajectory_index_s
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("id", &self.id)?;
        d.set_item("kind", &self.kind)?;
        d.set_item("delta_v", self.delta_v)?;
        d.set_item("point2d", self.point2d.clone())?;
        d.set_item("state_u", self.state_u.clone())?;
        d.set_item("state_s", self.state_s.clone())?;
        d.set_item("index_u", self.index_u)?;
        d.set_item("index_s", self.index_s)?;
        d.set_item("trajectory_index_u", self.trajectory_index_u)?;
        d.set_item("trajectory_index_s", self.trajectory_index_s)?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "Cr3bpConnectionCandidate(id='{}', kind='{}', dv={:.6})",
            self.id, self.kind, self.delta_v
        )
    }
}

// ---------------------------------------------------------------------------
// 15. Heteroclinic connections result
// ---------------------------------------------------------------------------

#[pyclass(frozen, from_py_object)]
#[derive(Debug, Clone)]
pub struct Cr3bpHeteroclinicConnectionsResult {
    pub(crate) system: String,
    pub(crate) section_axis: String,
    pub(crate) section_offset: f64,
    pub(crate) plane_coords: Vec<String>,
    pub(crate) direction: Option<i8>,
    pub(crate) points_src: Vec<Vec<f64>>,
    pub(crate) points_tgt: Vec<Vec<f64>>,
    pub(crate) labels: Vec<String>,
    pub(crate) connections: Vec<Cr3bpConnectionCandidate>,
    pub(crate) connection_count: usize,
    pub(crate) ballistic_count: usize,
    pub(crate) impulsive_count: usize,
    pub(crate) best_delta_v: Option<f64>,
}

#[pymethods]
impl Cr3bpHeteroclinicConnectionsResult {
    #[getter]
    fn system(&self) -> &str {
        &self.system
    }
    #[getter]
    fn section_axis(&self) -> &str {
        &self.section_axis
    }
    #[getter]
    fn section_offset(&self) -> f64 {
        self.section_offset
    }
    #[getter]
    fn plane_coords(&self) -> Vec<String> {
        self.plane_coords.clone()
    }
    #[getter]
    fn direction(&self) -> Option<i8> {
        self.direction
    }
    #[getter]
    fn points_src(&self) -> Vec<Vec<f64>> {
        self.points_src.clone()
    }
    #[getter]
    fn points_tgt(&self) -> Vec<Vec<f64>> {
        self.points_tgt.clone()
    }
    #[getter]
    fn labels(&self) -> Vec<String> {
        self.labels.clone()
    }
    #[getter]
    fn connections(&self) -> Vec<Cr3bpConnectionCandidate> {
        self.connections.clone()
    }
    #[getter]
    fn connection_count(&self) -> usize {
        self.connection_count
    }
    #[getter]
    fn ballistic_count(&self) -> usize {
        self.ballistic_count
    }
    #[getter]
    fn impulsive_count(&self) -> usize {
        self.impulsive_count
    }
    #[getter]
    fn best_delta_v(&self) -> Option<f64> {
        self.best_delta_v
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("system", &self.system)?;
        d.set_item("section_axis", &self.section_axis)?;
        d.set_item("section_offset", self.section_offset)?;
        d.set_item("plane_coords", self.plane_coords.clone())?;
        d.set_item("direction", self.direction)?;
        d.set_item("points_src", self.points_src.clone())?;
        d.set_item("points_tgt", self.points_tgt.clone())?;
        d.set_item("labels", self.labels.clone())?;
        let conns: Vec<_> = self
            .connections
            .iter()
            .map(|c| c.to_dict(py))
            .collect::<PyResult<_>>()?;
        d.set_item("connections", conns)?;
        d.set_item("connection_count", self.connection_count)?;
        d.set_item("ballistic_count", self.ballistic_count)?;
        d.set_item("impulsive_count", self.impulsive_count)?;
        d.set_item("best_delta_v", self.best_delta_v)?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "Cr3bpHeteroclinicConnectionsResult(n_connections={}, best_dv={:?})",
            self.connection_count, self.best_delta_v
        )
    }
}
