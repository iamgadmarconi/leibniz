use pyo3::{prelude::*, types::PyDict};

#[pyclass(eq, eq_int, from_py_object)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LambertPath {
    Short = 0,
    Long = 1,
}

#[pyclass(eq, eq_int, from_py_object)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LambertBranch {
    Right = 0,
    Left = 1,
}

// ---------------------------------------------------------------------------
// Result types returned from transfer bindings
// ---------------------------------------------------------------------------

#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct LambertSolution {
    pub(crate) v1: [f64; 3],
    pub(crate) v2: [f64; 3],
    pub(crate) extremal_distances: [f64; 2],
    pub(crate) solver: String,
    pub(crate) prograde: bool,
    pub(crate) path: String,
    pub(crate) branch: String,
    pub(crate) revolutions: usize,
}

#[pymethods]
impl LambertSolution {
    #[getter]
    fn v1(&self) -> Vec<f64> {
        self.v1.to_vec()
    }
    #[getter]
    fn v2(&self) -> Vec<f64> {
        self.v2.to_vec()
    }
    #[getter]
    fn extremal_distances(&self) -> Vec<f64> {
        self.extremal_distances.to_vec()
    }
    #[getter]
    fn solver(&self) -> &str {
        &self.solver
    }
    #[getter]
    fn prograde(&self) -> bool {
        self.prograde
    }
    #[getter]
    fn path(&self) -> &str {
        &self.path
    }
    #[getter]
    fn branch(&self) -> &str {
        &self.branch
    }
    #[getter]
    fn revolutions(&self) -> usize {
        self.revolutions
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("v1", self.v1.to_vec())?;
        d.set_item("v2", self.v2.to_vec())?;
        d.set_item("extremal_distances", self.extremal_distances.to_vec())?;
        d.set_item("solver", &self.solver)?;
        d.set_item("prograde", self.prograde)?;
        d.set_item("path", &self.path)?;
        d.set_item("branch", &self.branch)?;
        d.set_item("revolutions", self.revolutions)?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "LambertSolution(solver={}, path={}, branch={}, revs={})",
            self.solver, self.path, self.branch, self.revolutions,
        )
    }
}

#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct FlybyResult {
    pub(crate) v_inf_mag: f64,
    pub(crate) v_inf_out: [f64; 3],
    pub(crate) turning_angle_rad: f64,
    pub(crate) turning_angle_deg: f64,
    pub(crate) eccentricity: f64,
    pub(crate) semi_major_axis_km: f64,
    pub(crate) periapsis_radius_km: f64,
    pub(crate) impact_parameter_km: f64,
}

#[pymethods]
impl FlybyResult {
    #[getter]
    fn v_inf_mag(&self) -> f64 {
        self.v_inf_mag
    }
    #[getter]
    fn v_inf_out(&self) -> Vec<f64> {
        self.v_inf_out.to_vec()
    }
    #[getter]
    fn turning_angle_rad(&self) -> f64 {
        self.turning_angle_rad
    }
    #[getter]
    fn turning_angle_deg(&self) -> f64 {
        self.turning_angle_deg
    }
    #[getter]
    fn eccentricity(&self) -> f64 {
        self.eccentricity
    }
    #[getter]
    fn semi_major_axis_km(&self) -> f64 {
        self.semi_major_axis_km
    }
    #[getter]
    fn periapsis_radius_km(&self) -> f64 {
        self.periapsis_radius_km
    }
    #[getter]
    fn impact_parameter_km(&self) -> f64 {
        self.impact_parameter_km
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("v_inf_mag", self.v_inf_mag)?;
        d.set_item("v_inf_out", self.v_inf_out.to_vec())?;
        d.set_item("turning_angle_rad", self.turning_angle_rad)?;
        d.set_item("turning_angle_deg", self.turning_angle_deg)?;
        d.set_item("eccentricity", self.eccentricity)?;
        d.set_item("semi_major_axis_km", self.semi_major_axis_km)?;
        d.set_item("periapsis_radius_km", self.periapsis_radius_km)?;
        d.set_item("impact_parameter_km", self.impact_parameter_km)?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "FlybyResult(v_inf={:.3} km/s, turn={:.2} deg)",
            self.v_inf_mag, self.turning_angle_deg,
        )
    }
}

#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct DeltaVResult {
    pub(crate) delta_v: f64,
    pub(crate) v_inf: f64,
    pub(crate) c3: Option<f64>,
    pub(crate) v_circular: f64,
    pub(crate) v_escape: Option<f64>,
    pub(crate) v_approach: Option<f64>,
    pub(crate) orbit_radius_km: f64,
}

#[pymethods]
impl DeltaVResult {
    #[getter]
    fn delta_v(&self) -> f64 {
        self.delta_v
    }
    #[getter]
    fn v_inf(&self) -> f64 {
        self.v_inf
    }
    #[getter]
    fn c3(&self) -> Option<f64> {
        self.c3
    }
    #[getter]
    fn v_circular(&self) -> f64 {
        self.v_circular
    }
    #[getter]
    fn v_escape(&self) -> Option<f64> {
        self.v_escape
    }
    #[getter]
    fn v_approach(&self) -> Option<f64> {
        self.v_approach
    }
    #[getter]
    fn orbit_radius_km(&self) -> f64 {
        self.orbit_radius_km
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("delta_v", self.delta_v)?;
        d.set_item("v_inf", self.v_inf)?;
        d.set_item("c3", self.c3)?;
        d.set_item("v_circular", self.v_circular)?;
        d.set_item("v_escape", self.v_escape)?;
        d.set_item("v_approach", self.v_approach)?;
        d.set_item("orbit_radius_km", self.orbit_radius_km)?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "DeltaVResult(dv={:.4} km/s, v_inf={:.4} km/s)",
            self.delta_v, self.v_inf,
        )
    }
}
