use native_core::coverage::{
    batch::{CoverageBatchItemResult as CoreBatchItemResult, CoverageItemResponse},
    grid::{CoverageResult, CoverageSummary as CoreSummary},
    types::{AccessWindow, FootprintSeries, SwathStrip},
};
use numpy::{PyArray1, PyArray2};
use pyo3::{
    exceptions::PyValueError,
    prelude::*,
    types::{PyDict, PyList},
};

// ---------------------------------------------------------------------------
// Access windows
// ---------------------------------------------------------------------------

#[pyclass(frozen, from_py_object)]
#[derive(Debug, Clone)]
pub struct AccessWindowResult {
    pub(crate) station_id: String,
    pub(crate) aos_s: f64,
    pub(crate) los_s: f64,
    pub(crate) tca_s: f64,
    pub(crate) duration_s: f64,
    pub(crate) max_elevation_deg: f64,
    pub(crate) aos_azimuth_deg: f64,
    pub(crate) los_azimuth_deg: f64,
    pub(crate) tca_range_km: f64,
}

#[pymethods]
impl AccessWindowResult {
    #[getter]
    fn station_id(&self) -> &str {
        &self.station_id
    }
    #[getter]
    fn aos_s(&self) -> f64 {
        self.aos_s
    }
    #[getter]
    fn los_s(&self) -> f64 {
        self.los_s
    }
    #[getter]
    fn tca_s(&self) -> f64 {
        self.tca_s
    }
    #[getter]
    fn duration_s(&self) -> f64 {
        self.duration_s
    }
    #[getter]
    fn max_elevation_deg(&self) -> f64 {
        self.max_elevation_deg
    }
    #[getter]
    fn aos_azimuth_deg(&self) -> f64 {
        self.aos_azimuth_deg
    }
    #[getter]
    fn los_azimuth_deg(&self) -> f64 {
        self.los_azimuth_deg
    }
    #[getter]
    fn tca_range_km(&self) -> f64 {
        self.tca_range_km
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("station_id", &self.station_id)?;
        d.set_item("aos_s", self.aos_s)?;
        d.set_item("los_s", self.los_s)?;
        d.set_item("tca_s", self.tca_s)?;
        d.set_item("duration_s", self.duration_s)?;
        d.set_item("max_elevation_deg", self.max_elevation_deg)?;
        d.set_item("aos_azimuth_deg", self.aos_azimuth_deg)?;
        d.set_item("los_azimuth_deg", self.los_azimuth_deg)?;
        d.set_item("tca_range_km", self.tca_range_km)?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "AccessWindowResult(station='{}', max_el={:.1}°, dur={:.1}s)",
            self.station_id, self.max_elevation_deg, self.duration_s
        )
    }
}

impl AccessWindowResult {
    pub(crate) fn from_core(w: &AccessWindow) -> Self {
        Self {
            station_id: w.station_id.clone(),
            aos_s: w.aos_epoch_s,
            los_s: w.los_epoch_s,
            tca_s: w.tca_epoch_s,
            duration_s: w.duration_s(),
            max_elevation_deg: w.max_elevation_rad.to_degrees(),
            aos_azimuth_deg: w.aos_azimuth_rad.to_degrees(),
            los_azimuth_deg: w.los_azimuth_rad.to_degrees(),
            tca_range_km: w.tca_range_km,
        }
    }
}

// ---------------------------------------------------------------------------
// Footprint (single)
// ---------------------------------------------------------------------------

#[pyclass(frozen, from_py_object)]
#[derive(Debug, Clone)]
pub struct FootprintResult {
    pub(crate) epoch_s: f64,
    pub(crate) center_lat_deg: f64,
    pub(crate) center_lon_deg: f64,
    pub(crate) area_km2: f64,
    pub(crate) boundary_lat_deg: Vec<f64>,
    pub(crate) boundary_lon_deg: Vec<f64>,
}

#[pymethods]
impl FootprintResult {
    #[getter]
    fn epoch_s(&self) -> f64 {
        self.epoch_s
    }
    #[getter]
    fn center_lat_deg(&self) -> f64 {
        self.center_lat_deg
    }
    #[getter]
    fn center_lon_deg(&self) -> f64 {
        self.center_lon_deg
    }
    #[getter]
    fn area_km2(&self) -> f64 {
        self.area_km2
    }
    #[getter]
    fn boundary_lat_deg<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        PyArray1::from_vec(py, self.boundary_lat_deg.clone())
    }
    #[getter]
    fn boundary_lon_deg<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        PyArray1::from_vec(py, self.boundary_lon_deg.clone())
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("epoch_s", self.epoch_s)?;
        d.set_item("center_lat_deg", self.center_lat_deg)?;
        d.set_item("center_lon_deg", self.center_lon_deg)?;
        d.set_item("area_km2", self.area_km2)?;
        d.set_item("boundary_lat_deg", self.boundary_lat_deg(py))?;
        d.set_item("boundary_lon_deg", self.boundary_lon_deg(py))?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "FootprintResult(center=({:.2}°, {:.2}°), area={:.1} km²)",
            self.center_lat_deg, self.center_lon_deg, self.area_km2
        )
    }
}

// ---------------------------------------------------------------------------
// Footprint series
// ---------------------------------------------------------------------------

#[pyclass(frozen, from_py_object)]
#[derive(Debug, Clone)]
pub struct FootprintSeriesResult {
    pub(crate) epochs: Vec<f64>,
    pub(crate) centers_lat_deg: Vec<f64>,
    pub(crate) centers_lon_deg: Vec<f64>,
    pub(crate) areas_km2: Vec<f64>,
    pub(crate) boundaries_lat_deg: Vec<Vec<f64>>,
    pub(crate) boundaries_lon_deg: Vec<Vec<f64>>,
    pub(crate) boundaries_ecl_km: Option<Vec<Vec<[f64; 3]>>>,
}

#[pymethods]
impl FootprintSeriesResult {
    #[getter]
    fn epochs<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        PyArray1::from_vec(py, self.epochs.clone())
    }
    #[getter]
    fn centers_lat_deg<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        PyArray1::from_vec(py, self.centers_lat_deg.clone())
    }
    #[getter]
    fn centers_lon_deg<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        PyArray1::from_vec(py, self.centers_lon_deg.clone())
    }
    #[getter]
    fn areas_km2<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        PyArray1::from_vec(py, self.areas_km2.clone())
    }
    #[getter]
    fn boundaries_lat_deg<'py>(&self, py: Python<'py>) -> Bound<'py, PyList> {
        let list = PyList::empty(py);
        for v in &self.boundaries_lat_deg {
            let _ = list.append(PyArray1::from_vec(py, v.clone()));
        }
        list
    }
    #[getter]
    fn boundaries_lon_deg<'py>(&self, py: Python<'py>) -> Bound<'py, PyList> {
        let list = PyList::empty(py);
        for v in &self.boundaries_lon_deg {
            let _ = list.append(PyArray1::from_vec(py, v.clone()));
        }
        list
    }
    #[getter]
    fn boundaries_ecl_km<'py>(&self, py: Python<'py>) -> PyResult<Py<PyAny>> {
        match &self.boundaries_ecl_km {
            Some(ecl) => {
                let list = PyList::empty(py);
                for pts in ecl {
                    let arr = PyArray2::from_vec2(
                        py,
                        &pts.iter().map(|p| p.to_vec()).collect::<Vec<_>>(),
                    )
                    .map_err(|e| PyValueError::new_err(format!("ecl array: {e}")))?;
                    list.append(arr)?;
                }
                Ok(list.into_any().unbind())
            }
            None => Ok(py.None()),
        }
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("epochs", self.epochs(py))?;
        d.set_item("centers_lat_deg", self.centers_lat_deg(py))?;
        d.set_item("centers_lon_deg", self.centers_lon_deg(py))?;
        d.set_item("areas_km2", self.areas_km2(py))?;
        d.set_item("boundaries_lat_deg", self.boundaries_lat_deg(py))?;
        d.set_item("boundaries_lon_deg", self.boundaries_lon_deg(py))?;
        d.set_item("boundaries_ecl_km", self.boundaries_ecl_km(py)?)?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!("FootprintSeriesResult(n_epochs={})", self.epochs.len())
    }
}

impl FootprintSeriesResult {
    pub(crate) fn from_core(s: FootprintSeries) -> Self {
        Self {
            epochs: s.epochs,
            centers_lat_deg: s.centers_lat_deg,
            centers_lon_deg: s.centers_lon_deg,
            areas_km2: s.areas_km2,
            boundaries_lat_deg: s.boundaries_lat_deg,
            boundaries_lon_deg: s.boundaries_lon_deg,
            boundaries_ecl_km: s.boundaries_ecl_km,
        }
    }
}

// ---------------------------------------------------------------------------
// Swath strip
// ---------------------------------------------------------------------------

fn to_degrees_vec(radians: Vec<f64>) -> Vec<f64> {
    radians.into_iter().map(f64::to_degrees).collect()
}

#[pyclass(frozen, from_py_object)]
#[derive(Debug, Clone)]
pub struct SwathResult {
    pub(crate) epochs: Vec<f64>,
    pub(crate) center_lat_deg: Vec<f64>,
    pub(crate) center_lon_deg: Vec<f64>,
    pub(crate) left_lat_deg: Vec<f64>,
    pub(crate) left_lon_deg: Vec<f64>,
    pub(crate) right_lat_deg: Vec<f64>,
    pub(crate) right_lon_deg: Vec<f64>,
    pub(crate) swath_width_km: Vec<f64>,
}

#[pymethods]
impl SwathResult {
    #[getter]
    fn epochs<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        PyArray1::from_vec(py, self.epochs.clone())
    }
    #[getter]
    fn center_lat_deg<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        PyArray1::from_vec(py, self.center_lat_deg.clone())
    }
    #[getter]
    fn center_lon_deg<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        PyArray1::from_vec(py, self.center_lon_deg.clone())
    }
    #[getter]
    fn left_lat_deg<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        PyArray1::from_vec(py, self.left_lat_deg.clone())
    }
    #[getter]
    fn left_lon_deg<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        PyArray1::from_vec(py, self.left_lon_deg.clone())
    }
    #[getter]
    fn right_lat_deg<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        PyArray1::from_vec(py, self.right_lat_deg.clone())
    }
    #[getter]
    fn right_lon_deg<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        PyArray1::from_vec(py, self.right_lon_deg.clone())
    }
    #[getter]
    fn swath_width_km<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        PyArray1::from_vec(py, self.swath_width_km.clone())
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("epochs", self.epochs(py))?;
        d.set_item("center_lat_deg", self.center_lat_deg(py))?;
        d.set_item("center_lon_deg", self.center_lon_deg(py))?;
        d.set_item("left_lat_deg", self.left_lat_deg(py))?;
        d.set_item("left_lon_deg", self.left_lon_deg(py))?;
        d.set_item("right_lat_deg", self.right_lat_deg(py))?;
        d.set_item("right_lon_deg", self.right_lon_deg(py))?;
        d.set_item("swath_width_km", self.swath_width_km(py))?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!("SwathResult(n_points={})", self.epochs.len())
    }
}

impl SwathResult {
    pub(crate) fn from_core(s: SwathStrip) -> Self {
        Self {
            epochs: s.epochs,
            center_lat_deg: to_degrees_vec(s.center_lat),
            center_lon_deg: to_degrees_vec(s.center_lon),
            left_lat_deg: to_degrees_vec(s.left_lat),
            left_lon_deg: to_degrees_vec(s.left_lon),
            right_lat_deg: to_degrees_vec(s.right_lat),
            right_lon_deg: to_degrees_vec(s.right_lon),
            swath_width_km: s.swath_width_km,
        }
    }
}

// ---------------------------------------------------------------------------
// Coverage grid
// ---------------------------------------------------------------------------

#[pyclass(frozen, from_py_object)]
#[derive(Debug, Clone)]
pub struct CoverageSummary {
    pub(crate) coverage_fraction: f64,
    pub(crate) mean_revisit_s: f64,
    pub(crate) max_gap_s: f64,
    pub(crate) total_passes: u32,
    pub(crate) n_cells: usize,
    pub(crate) n_covered_cells: usize,
}

#[pymethods]
impl CoverageSummary {
    #[getter]
    fn coverage_fraction(&self) -> f64 {
        self.coverage_fraction
    }
    #[getter]
    fn mean_revisit_s(&self) -> f64 {
        self.mean_revisit_s
    }
    #[getter]
    fn max_gap_s(&self) -> f64 {
        self.max_gap_s
    }
    #[getter]
    fn total_passes(&self) -> u32 {
        self.total_passes
    }
    #[getter]
    fn n_cells(&self) -> usize {
        self.n_cells
    }
    #[getter]
    fn n_covered_cells(&self) -> usize {
        self.n_covered_cells
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("coverage_fraction", self.coverage_fraction)?;
        d.set_item("mean_revisit_s", self.mean_revisit_s)?;
        d.set_item("max_gap_s", self.max_gap_s)?;
        d.set_item("total_passes", self.total_passes)?;
        d.set_item("n_cells", self.n_cells)?;
        d.set_item("n_covered_cells", self.n_covered_cells)?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "CoverageSummary(coverage={:.1}%, passes={})",
            self.coverage_fraction * 100.0,
            self.total_passes
        )
    }
}

impl CoverageSummary {
    pub(crate) fn from_core(s: &CoreSummary) -> Self {
        Self {
            coverage_fraction: s.coverage_fraction,
            mean_revisit_s: s.mean_revisit_s,
            max_gap_s: s.max_gap_s,
            total_passes: s.total_passes,
            n_cells: s.n_cells,
            n_covered_cells: s.n_covered_cells,
        }
    }
}

#[pyclass(frozen, from_py_object)]
#[derive(Debug, Clone)]
pub struct CoverageGridResult {
    pub(crate) n_lat: usize,
    pub(crate) n_lon: usize,
    pub(crate) lat_deg: Vec<f64>,
    pub(crate) lon_deg: Vec<f64>,
    pub(crate) num_passes: Vec<u32>,
    pub(crate) total_dwell_s: Vec<f64>,
    pub(crate) mean_revisit_s: Vec<f64>,
    pub(crate) max_gap_s: Vec<f64>,
    pub(crate) summary: CoverageSummary,
}

#[pymethods]
impl CoverageGridResult {
    #[getter]
    fn n_lat(&self) -> usize {
        self.n_lat
    }
    #[getter]
    fn n_lon(&self) -> usize {
        self.n_lon
    }
    #[getter]
    fn lat_deg<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        PyArray1::from_vec(py, self.lat_deg.clone())
    }
    #[getter]
    fn lon_deg<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        PyArray1::from_vec(py, self.lon_deg.clone())
    }
    #[getter]
    fn num_passes<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<u32>> {
        PyArray1::from_vec(py, self.num_passes.clone())
    }
    #[getter]
    fn total_dwell_s<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        PyArray1::from_vec(py, self.total_dwell_s.clone())
    }
    #[getter]
    fn mean_revisit_s<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        PyArray1::from_vec(py, self.mean_revisit_s.clone())
    }
    #[getter]
    fn max_gap_s<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        PyArray1::from_vec(py, self.max_gap_s.clone())
    }
    #[getter]
    fn summary(&self) -> CoverageSummary {
        self.summary.clone()
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let cells = PyDict::new(py);
        cells.set_item("lat_deg", self.lat_deg(py))?;
        cells.set_item("lon_deg", self.lon_deg(py))?;
        cells.set_item("num_passes", self.num_passes(py))?;
        cells.set_item("total_dwell_s", self.total_dwell_s(py))?;
        cells.set_item("mean_revisit_s", self.mean_revisit_s(py))?;
        cells.set_item("max_gap_s", self.max_gap_s(py))?;

        let d = PyDict::new(py);
        d.set_item("cells", cells)?;
        d.set_item("n_lat", self.n_lat)?;
        d.set_item("n_lon", self.n_lon)?;
        d.set_item("summary", self.summary.to_dict(py)?)?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "CoverageGridResult({}x{}, coverage={:.1}%)",
            self.n_lat,
            self.n_lon,
            self.summary.coverage_fraction * 100.0
        )
    }
}

impl CoverageGridResult {
    pub(crate) fn from_core(r: &CoverageResult) -> Self {
        let n = r.cells.len();
        let mut lat_deg = Vec::with_capacity(n);
        let mut lon_deg = Vec::with_capacity(n);
        let mut num_passes = Vec::with_capacity(n);
        let mut total_dwell_s = Vec::with_capacity(n);
        let mut mean_revisit_s = Vec::with_capacity(n);
        let mut max_gap_s = Vec::with_capacity(n);

        for cell in &r.cells {
            lat_deg.push(cell.lat_deg);
            lon_deg.push(cell.lon_deg);
            num_passes.push(cell.num_passes);
            total_dwell_s.push(cell.total_dwell_s);
            mean_revisit_s.push(cell.mean_revisit_s);
            max_gap_s.push(cell.max_gap_s);
        }

        Self {
            n_lat: r.n_lat,
            n_lon: r.n_lon,
            lat_deg,
            lon_deg,
            num_passes,
            total_dwell_s,
            mean_revisit_s,
            max_gap_s,
            summary: CoverageSummary::from_core(&r.summary),
        }
    }
}

// ---------------------------------------------------------------------------
// Batch coverage
// ---------------------------------------------------------------------------

#[pyclass(frozen, from_py_object)]
#[derive(Debug, Clone)]
pub struct CoverageBatchItemResult {
    pub(crate) footprint_series: FootprintSeriesResult,
    pub(crate) grid: Option<CoverageGridResult>,
}

#[pymethods]
impl CoverageBatchItemResult {
    #[getter]
    fn footprint_series(&self) -> FootprintSeriesResult {
        self.footprint_series.clone()
    }
    #[getter]
    fn grid(&self) -> Option<CoverageGridResult> {
        self.grid.clone()
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("footprint_series", self.footprint_series.to_dict(py)?)?;
        match &self.grid {
            Some(g) => d.set_item("grid", g.to_dict(py)?)?,
            None => d.set_item("grid", py.None())?,
        }
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!("CoverageBatchItemResult(has_grid={})", self.grid.is_some())
    }
}

impl CoverageBatchItemResult {
    pub(crate) fn from_core(r: &CoverageItemResponse) -> Self {
        Self {
            footprint_series: FootprintSeriesResult::from_core(r.footprint_series.clone()),
            grid: r.grid.as_ref().map(CoverageGridResult::from_core),
        }
    }
}

#[pyclass(frozen, from_py_object)]
#[derive(Debug, Clone)]
pub struct CoverageBatchResult {
    pub(crate) results: Vec<Option<CoverageBatchItemResult>>,
    pub(crate) errors: Vec<Option<String>>,
    pub(crate) wall_time_ms: f64,
    pub(crate) success_count: usize,
    pub(crate) failure_count: usize,
}

#[pymethods]
impl CoverageBatchResult {
    #[getter]
    fn results(&self) -> Vec<Option<CoverageBatchItemResult>> {
        self.results.clone()
    }
    #[getter]
    fn errors(&self) -> Vec<Option<String>> {
        self.errors.clone()
    }
    #[getter]
    fn wall_time_ms(&self) -> f64 {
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
        let results_list = PyList::empty(py);
        for r in &self.results {
            match r {
                Some(item) => results_list.append(item.to_dict(py)?)?,
                None => results_list.append(py.None())?,
            }
        }
        let errors_list = PyList::empty(py);
        for e in &self.errors {
            match e {
                Some(s) => errors_list.append(s)?,
                None => errors_list.append(py.None())?,
            }
        }
        let d = PyDict::new(py);
        d.set_item("results", results_list)?;
        d.set_item("errors", errors_list)?;
        d.set_item("wall_time_ms", self.wall_time_ms)?;
        d.set_item("success_count", self.success_count)?;
        d.set_item("failure_count", self.failure_count)?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "CoverageBatchResult(success={}, failure={})",
            self.success_count, self.failure_count
        )
    }
}

impl CoverageBatchResult {
    pub(crate) fn from_batch(results: &[CoreBatchItemResult], wall_time_ms: f64) -> Self {
        let mut typed_results = Vec::with_capacity(results.len());
        let mut errors = Vec::with_capacity(results.len());
        let mut success_count = 0usize;
        let mut failure_count = 0usize;

        for item in results {
            match item {
                CoreBatchItemResult::Ok(resp) => {
                    typed_results.push(Some(CoverageBatchItemResult::from_core(resp)));
                    errors.push(None);
                    success_count += 1;
                }
                CoreBatchItemResult::Err(e) => {
                    typed_results.push(None);
                    errors.push(Some(e.to_string()));
                    failure_count += 1;
                }
            }
        }

        Self {
            results: typed_results,
            errors,
            wall_time_ms,
            success_count,
            failure_count,
        }
    }
}
