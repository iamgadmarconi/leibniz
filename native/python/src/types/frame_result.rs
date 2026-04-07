use native_core::{
    frames::{self, BatchFrameItemResult, BatchFrameResponse},
    coverage::groundtrack::GroundTrack,
    coverage::terminator::Terminator,
};
use numpy::{
    IntoPyArray, PyArray1, PyArray2, PyArray3,
    ndarray::{Array2, Array3},
};
use pyo3::{exceptions::PyValueError, prelude::*, types::PyDict};

// ---------------------------------------------------------------------------
// Helpers (internal, same as frame_output.rs)
// ---------------------------------------------------------------------------

fn rows_to_array2(rows: &[Vec<f64>], label: &str) -> Result<Array2<f64>, String> {
    let n_rows = rows.len();
    let n_cols = rows.first().map_or(0, Vec::len);
    if rows.iter().any(|row| row.len() != n_cols) {
        return Err(format!("{label} must be a rectangular 2D array"));
    }
    let mut flat = Vec::with_capacity(n_rows * n_cols);
    for row in rows {
        flat.extend_from_slice(row);
    }
    Array2::from_shape_vec((n_rows, n_cols), flat).map_err(|e| e.to_string())
}

fn ephemeris_bundle_to_flat(
    body_ephemeris: &frames::FrameBundle,
) -> Result<(Vec<String>, Vec<f64>, usize, usize), String> {
    let body_names = body_ephemeris.body_names();
    let n_bodies = body_names.len();
    let n_times = if let Some(first_name) = body_names.first() {
        body_ephemeris
            .body_positions(first_name)
            .ok_or_else(|| format!("missing body '{}'", first_name))?
            .len()
    } else {
        0
    };

    let mut flat = Vec::with_capacity(n_bodies * n_times * 3);
    for name in &body_names {
        let positions = body_ephemeris
            .body_positions(name)
            .ok_or_else(|| format!("missing body '{}'", name))?;
        if positions.len() != n_times {
            return Err(format!(
                "body '{}' length {} != expected {}",
                name,
                positions.len(),
                n_times
            ));
        }
        for position in positions {
            flat.extend_from_slice(position);
        }
    }
    Ok((body_names, flat, n_bodies, n_times))
}

// ---------------------------------------------------------------------------
// Terminator
// ---------------------------------------------------------------------------

#[pyclass(frozen, from_py_object)]
#[derive(Debug, Clone)]
pub struct TerminatorResult {
    pub(crate) lon: Vec<Vec<f64>>,
    pub(crate) lat: Vec<Vec<f64>>,
    pub(crate) subsolar_lon: Vec<f64>,
    pub(crate) subsolar_lat: Vec<f64>,
}

#[pymethods]
impl TerminatorResult {
    #[getter]
    fn lon<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyArray2<f64>>> {
        rows_to_array2(&self.lon, "lon")
            .map(|a| a.into_pyarray(py))
            .map_err(|e| PyValueError::new_err(e))
    }
    #[getter]
    fn lat<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyArray2<f64>>> {
        rows_to_array2(&self.lat, "lat")
            .map(|a| a.into_pyarray(py))
            .map_err(|e| PyValueError::new_err(e))
    }
    #[getter]
    fn subsolar_lon<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        PyArray1::from_vec(py, self.subsolar_lon.clone())
    }
    #[getter]
    fn subsolar_lat<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        PyArray1::from_vec(py, self.subsolar_lat.clone())
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("lon", self.lon(py)?)?;
        d.set_item("lat", self.lat(py)?)?;
        d.set_item("subsolar_lon", self.subsolar_lon(py))?;
        d.set_item("subsolar_lat", self.subsolar_lat(py))?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!("TerminatorResult(n_times={})", self.subsolar_lon.len())
    }
}

impl TerminatorResult {
    pub(crate) fn from_core(t: &Terminator) -> Self {
        Self {
            lon: t.lon.clone(),
            lat: t.lat.clone(),
            subsolar_lon: t.subsolar_lon.clone(),
            subsolar_lat: t.subsolar_lat.clone(),
        }
    }
}

// ---------------------------------------------------------------------------
// Ground track
// ---------------------------------------------------------------------------

#[pyclass(frozen, from_py_object)]
#[derive(Debug, Clone)]
pub struct GroundTrackResult {
    pub(crate) sc_lat: Vec<f64>,
    pub(crate) sc_lon: Vec<f64>,
    pub(crate) sc_r: Vec<f64>,
}

#[pymethods]
impl GroundTrackResult {
    #[getter]
    fn sc_lat<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        PyArray1::from_vec(py, self.sc_lat.clone())
    }
    #[getter]
    fn sc_lon<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        PyArray1::from_vec(py, self.sc_lon.clone())
    }
    #[getter]
    fn sc_r<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        PyArray1::from_vec(py, self.sc_r.clone())
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("sc_lat", self.sc_lat(py))?;
        d.set_item("sc_lon", self.sc_lon(py))?;
        d.set_item("sc_r", self.sc_r(py))?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!("GroundTrackResult(n_points={})", self.sc_lat.len())
    }
}

impl GroundTrackResult {
    pub(crate) fn from_core(g: &GroundTrack) -> Self {
        Self {
            sc_lat: g.sc_lat.clone(),
            sc_lon: g.sc_lon.clone(),
            sc_r: g.sc_r.clone(),
        }
    }
}

// ---------------------------------------------------------------------------
// Ground tracks (batch wrapper)
// ---------------------------------------------------------------------------

#[pyclass(frozen, from_py_object)]
#[derive(Debug, Clone)]
pub struct GroundTracksResult {
    pub(crate) ground_tracks: Vec<Option<GroundTrackResult>>,
}

#[pymethods]
impl GroundTracksResult {
    #[getter]
    fn ground_tracks(&self) -> Vec<Option<GroundTrackResult>> {
        self.ground_tracks.clone()
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let list = pyo3::types::PyList::empty(py);
        for gt in &self.ground_tracks {
            match gt {
                Some(g) => list.append(g.to_dict(py)?)?,
                None => list.append(py.None())?,
            }
        }
        let d = PyDict::new(py);
        d.set_item("ground_tracks", list)?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!("GroundTracksResult(n={})", self.ground_tracks.len())
    }
}

// ---------------------------------------------------------------------------
// Frame output result (single transform)
// ---------------------------------------------------------------------------

#[pyclass(frozen, from_py_object)]
#[derive(Debug, Clone)]
pub struct FrameOutputResult {
    pub(crate) body_names: Vec<String>,
    pub(crate) ephemeris_flat: Vec<f64>,
    pub(crate) n_bodies: usize,
    pub(crate) n_times: usize,
    pub(crate) trajectory_states: Option<Vec<Vec<f64>>>,
}

#[pymethods]
impl FrameOutputResult {
    #[getter]
    fn body_names(&self) -> Vec<String> {
        self.body_names.clone()
    }

    #[getter]
    fn body_ephemeris<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyArray3<f64>>> {
        let arr = Array3::from_shape_vec(
            (self.n_bodies, self.n_times, 3),
            self.ephemeris_flat.clone(),
        )
        .map_err(|e| PyValueError::new_err(e.to_string()))?;
        Ok(arr.into_pyarray(py))
    }

    #[getter]
    fn trajectory_states<'py>(&self, py: Python<'py>) -> PyResult<Py<PyAny>> {
        match &self.trajectory_states {
            Some(states) => {
                let arr = rows_to_array2(states, "trajectory_states")
                    .map_err(|e| PyValueError::new_err(e))?;
                Ok(arr.into_pyarray(py).into_any().unbind())
            }
            None => Ok(py.None()),
        }
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("body_names", self.body_names.clone())?;
        d.set_item("body_ephemeris", self.body_ephemeris(py)?)?;
        d.set_item("trajectory_states", self.trajectory_states(py)?)?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "FrameOutputResult(bodies={}, times={})",
            self.n_bodies, self.n_times
        )
    }
}

impl FrameOutputResult {
    pub(crate) fn from_core(result: frames::FrameResult) -> PyResult<Self> {
        let (body_names, flat, n_bodies, n_times) =
            ephemeris_bundle_to_flat(&result.body_ephemeris)
                .map_err(|e| PyValueError::new_err(e))?;
        Ok(Self {
            body_names,
            ephemeris_flat: flat,
            n_bodies,
            n_times,
            trajectory_states: result.trajectory_states,
        })
    }
}

// ---------------------------------------------------------------------------
// Batch frame output result
// ---------------------------------------------------------------------------

#[pyclass(frozen, from_py_object)]
#[derive(Debug, Clone)]
pub struct BatchFrameOutputResult {
    pub(crate) body_names: Vec<String>,
    pub(crate) ephemeris_flat: Vec<f64>,
    pub(crate) n_bodies: usize,
    pub(crate) n_times: usize,
    pub(crate) trajectory_states_list: Vec<Option<Vec<Vec<f64>>>>,
    pub(crate) errors: Vec<Option<String>>,
    pub(crate) wall_time_ms: u64,
    pub(crate) success_count: usize,
    pub(crate) failure_count: usize,
}

#[pymethods]
impl BatchFrameOutputResult {
    #[getter]
    fn body_names(&self) -> Vec<String> {
        self.body_names.clone()
    }

    #[getter]
    fn body_ephemeris<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyArray3<f64>>> {
        let arr = Array3::from_shape_vec(
            (self.n_bodies, self.n_times, 3),
            self.ephemeris_flat.clone(),
        )
        .map_err(|e| PyValueError::new_err(e.to_string()))?;
        Ok(arr.into_pyarray(py))
    }

    #[getter]
    fn trajectory_states_list<'py>(
        &self,
        py: Python<'py>,
    ) -> PyResult<Bound<'py, pyo3::types::PyList>> {
        let list = pyo3::types::PyList::empty(py);
        for item in &self.trajectory_states_list {
            match item {
                Some(states) => {
                    let arr = rows_to_array2(states, "trajectory_states")
                        .map_err(|e| PyValueError::new_err(e))?;
                    list.append(arr.into_pyarray(py))?;
                }
                None => list.append(py.None())?,
            }
        }
        Ok(list)
    }

    #[getter]
    fn errors(&self) -> Vec<Option<String>> {
        self.errors.clone()
    }

    #[getter]
    fn wall_time_ms(&self) -> u64 {
        self.wall_time_ms
    }
    #[getter]
    fn success_count(&self) -> usize {
        self.success_count
    }
    #[getter]
    fn failure_count(&self) -> usize {
        self.failure_count
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("body_names", self.body_names.clone())?;
        d.set_item("body_ephemeris", self.body_ephemeris(py)?)?;
        d.set_item("trajectory_states_list", self.trajectory_states_list(py)?)?;
        d.set_item("errors", self.errors.clone())?;
        d.set_item("wall_time_ms", self.wall_time_ms)?;
        d.set_item("success_count", self.success_count)?;
        d.set_item("failure_count", self.failure_count)?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "BatchFrameOutputResult(success={}, failure={})",
            self.success_count, self.failure_count
        )
    }
}

impl BatchFrameOutputResult {
    pub(crate) fn from_core(response: BatchFrameResponse) -> PyResult<Self> {
        let (body_names, flat, n_bodies, n_times) =
            ephemeris_bundle_to_flat(&response.body_ephemeris)
                .map_err(|e| PyValueError::new_err(e))?;

        let mut traj_list = Vec::with_capacity(response.trajectory_results.len());
        let mut errors = Vec::with_capacity(response.trajectory_results.len());
        let mut success_count = 0usize;
        let mut failure_count = 0usize;

        for item in &response.trajectory_results {
            match item {
                BatchFrameItemResult::Ok(states) => {
                    traj_list.push(states.clone());
                    errors.push(None);
                    success_count += 1;
                }
                BatchFrameItemResult::Err(e) => {
                    traj_list.push(None);
                    errors.push(Some(e.to_string()));
                    failure_count += 1;
                }
            }
        }

        Ok(Self {
            body_names,
            ephemeris_flat: flat,
            n_bodies,
            n_times,
            trajectory_states_list: traj_list,
            errors,
            wall_time_ms: response.wall_time_ms,
            success_count,
            failure_count,
        })
    }
}

// ---------------------------------------------------------------------------
// Frame XYZ basis
// ---------------------------------------------------------------------------

#[pyclass(frozen, from_py_object)]
#[derive(Debug, Clone)]
pub struct FrameXyzBasisResult {
    pub(crate) frame_type: String,
    pub(crate) basis_flat: Vec<f64>,
    pub(crate) n_times: usize,
}

#[pymethods]
impl FrameXyzBasisResult {
    #[getter]
    fn frame_type(&self) -> &str {
        &self.frame_type
    }

    #[getter]
    fn basis<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyArray3<f64>>> {
        let arr = Array3::from_shape_vec((self.n_times, 3, 3), self.basis_flat.clone())
            .map_err(|e| PyValueError::new_err(e.to_string()))?;
        Ok(arr.into_pyarray(py))
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("frame_type", &self.frame_type)?;
        d.set_item("basis", self.basis(py)?)?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "FrameXyzBasisResult(frame='{}', n_times={})",
            self.frame_type, self.n_times
        )
    }
}

impl FrameXyzBasisResult {
    pub(crate) fn from_basis(frame_type: String, basis: &[[[f64; 3]; 3]]) -> Self {
        let n = basis.len();
        let mut flat = Vec::with_capacity(n * 9);
        for b in basis {
            for row in b {
                flat.extend_from_slice(row);
            }
        }
        Self {
            frame_type,
            basis_flat: flat,
            n_times: n,
        }
    }
}

// ---------------------------------------------------------------------------
// LVLH basis
// ---------------------------------------------------------------------------

#[pyclass(frozen, from_py_object)]
#[derive(Debug, Clone)]
pub struct LvlhBasisResult {
    pub(crate) basis_flat: Vec<f64>,
    pub(crate) n_times: usize,
}

#[pymethods]
impl LvlhBasisResult {
    #[getter]
    fn basis<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyArray3<f64>>> {
        let arr = Array3::from_shape_vec((self.n_times, 3, 3), self.basis_flat.clone())
            .map_err(|e| PyValueError::new_err(e.to_string()))?;
        Ok(arr.into_pyarray(py))
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("basis", self.basis(py)?)?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!("LvlhBasisResult(n_times={})", self.n_times)
    }
}

impl LvlhBasisResult {
    pub(crate) fn from_basis(basis: &[[[f64; 3]; 3]]) -> Self {
        let n = basis.len();
        let mut flat = Vec::with_capacity(n * 9);
        for b in basis {
            for row in b {
                flat.extend_from_slice(row);
            }
        }
        Self {
            basis_flat: flat,
            n_times: n,
        }
    }
}

// ---------------------------------------------------------------------------
// Frame vectors bundle (xyz + optional lvlh)
// ---------------------------------------------------------------------------

#[pyclass(frozen, from_py_object)]
#[derive(Debug, Clone)]
pub struct FrameVectorsBundleResult {
    pub(crate) frame_type: String,
    pub(crate) frame_xyz_flat: Vec<f64>,
    pub(crate) n_times: usize,
    pub(crate) lvlh_flat: Option<Vec<f64>>,
    pub(crate) lvlh_n_times: usize,
}

#[pymethods]
impl FrameVectorsBundleResult {
    #[getter]
    fn frame_type(&self) -> &str {
        &self.frame_type
    }

    #[getter]
    fn frame_xyz<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyArray3<f64>>> {
        let arr = Array3::from_shape_vec((self.n_times, 3, 3), self.frame_xyz_flat.clone())
            .map_err(|e| PyValueError::new_err(e.to_string()))?;
        Ok(arr.into_pyarray(py))
    }

    #[getter]
    fn lvlh<'py>(&self, py: Python<'py>) -> PyResult<Py<PyAny>> {
        match &self.lvlh_flat {
            Some(flat) => {
                let arr = Array3::from_shape_vec((self.lvlh_n_times, 3, 3), flat.clone())
                    .map_err(|e| PyValueError::new_err(e.to_string()))?;
                Ok(arr.into_pyarray(py).into_any().unbind())
            }
            None => Ok(py.None()),
        }
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("frame_type", &self.frame_type)?;
        d.set_item("frame_xyz", self.frame_xyz(py)?)?;
        d.set_item("lvlh", self.lvlh(py)?)?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "FrameVectorsBundleResult(frame='{}', n_times={}, has_lvlh={})",
            self.frame_type,
            self.n_times,
            self.lvlh_flat.is_some()
        )
    }
}

impl FrameVectorsBundleResult {
    pub(crate) fn from_bundle(bundle: &native_core::frames::vectors::FrameVectorsBundle) -> Self {
        let n = bundle.frame_xyz.basis.len();
        let mut frame_flat = Vec::with_capacity(n * 9);
        for b in &bundle.frame_xyz.basis {
            for row in b {
                frame_flat.extend_from_slice(row);
            }
        }

        let (lvlh_flat, lvlh_n) = match &bundle.lvlh {
            Some(lvlh) => {
                let ln = lvlh.basis.len();
                let mut flat = Vec::with_capacity(ln * 9);
                for b in &lvlh.basis {
                    for row in b {
                        flat.extend_from_slice(row);
                    }
                }
                (Some(flat), ln)
            }
            None => (None, 0),
        };

        Self {
            frame_type: bundle.frame_xyz.frame_type.clone(),
            frame_xyz_flat: frame_flat,
            n_times: n,
            lvlh_flat,
            lvlh_n_times: lvlh_n,
        }
    }
}
