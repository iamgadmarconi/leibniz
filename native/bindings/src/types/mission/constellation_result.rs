use native_core::mission::constellation::{
    cgt::{self, ConstellationScaling as CoreScaling, RgtParams as CoreRgtParams},
    walker,
};
use pyo3::{prelude::*, types::PyDict};

// ---------------------------------------------------------------------------
// Walker / SOC
// ---------------------------------------------------------------------------

#[pyclass(frozen, from_py_object)]
#[derive(Debug, Clone)]
pub struct WalkerCandidate {
    pub(crate) t: usize,
    pub(crate) p: usize,
    pub(crate) f: usize,
    pub(crate) s: usize,
}

#[pymethods]
impl WalkerCandidate {
    #[getter]
    fn t(&self) -> usize {
        self.t
    }
    #[getter]
    fn p(&self) -> usize {
        self.p
    }
    #[getter]
    fn f(&self) -> usize {
        self.f
    }
    #[getter]
    fn s(&self) -> usize {
        self.s
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("t", self.t)?;
        d.set_item("p", self.p)?;
        d.set_item("f", self.f)?;
        d.set_item("s", self.s)?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "WalkerCandidate(t={}, p={}, f={}, s={})",
            self.t, self.p, self.f, self.s
        )
    }
}

impl WalkerCandidate {
    pub(crate) fn from_core(c: &walker::WalkerCandidate) -> Self {
        Self {
            t: c.t,
            p: c.p,
            f: c.f,
            s: c.s,
        }
    }
}

#[pyclass(frozen, from_py_object)]
#[derive(Debug, Clone)]
pub struct WalkerSizingResult {
    pub(crate) theta_deg: f64,
    pub(crate) theta_street_deg: f64,
    pub(crate) min_s: usize,
    pub(crate) min_p: usize,
    pub(crate) min_t: usize,
    pub(crate) candidates: Vec<WalkerCandidate>,
}

#[pymethods]
impl WalkerSizingResult {
    #[getter]
    fn theta_deg(&self) -> f64 {
        self.theta_deg
    }
    #[getter]
    fn theta_street_deg(&self) -> f64 {
        self.theta_street_deg
    }
    #[getter]
    fn min_s(&self) -> usize {
        self.min_s
    }
    #[getter]
    fn min_p(&self) -> usize {
        self.min_p
    }
    #[getter]
    fn min_t(&self) -> usize {
        self.min_t
    }
    #[getter]
    fn candidates(&self) -> Vec<WalkerCandidate> {
        self.candidates.clone()
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("theta_deg", self.theta_deg)?;
        d.set_item("theta_street_deg", self.theta_street_deg)?;
        d.set_item("min_s", self.min_s)?;
        d.set_item("min_p", self.min_p)?;
        d.set_item("min_t", self.min_t)?;
        let cands: Vec<_> = self
            .candidates
            .iter()
            .map(|c| c.to_dict(py))
            .collect::<PyResult<_>>()?;
        d.set_item("candidates", cands)?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "WalkerSizingResult(theta={:.2}°, min_t={}, candidates={})",
            self.theta_deg,
            self.min_t,
            self.candidates.len()
        )
    }
}

impl WalkerSizingResult {
    pub(crate) fn from_core(r: &walker::WalkerSizingResult) -> Self {
        Self {
            theta_deg: r.theta_deg,
            theta_street_deg: r.theta_street_deg,
            min_s: r.min_s,
            min_p: r.min_p,
            min_t: r.min_t,
            candidates: r
                .candidates
                .iter()
                .map(WalkerCandidate::from_core)
                .collect(),
        }
    }
}

// ---------------------------------------------------------------------------
// J2 secular rates
// ---------------------------------------------------------------------------

#[pyclass(frozen, from_py_object)]
#[derive(Debug, Clone)]
pub struct J2SecularRates {
    pub(crate) d_raan_rad_s: f64,
    pub(crate) d_aop_rad_s: f64,
    pub(crate) d_m0_rad_s: f64,
    pub(crate) d_raan_deg_day: f64,
    pub(crate) d_aop_deg_day: f64,
    pub(crate) d_m0_deg_day: f64,
}

#[pymethods]
impl J2SecularRates {
    #[getter]
    fn d_raan_rad_s(&self) -> f64 {
        self.d_raan_rad_s
    }
    #[getter]
    fn d_aop_rad_s(&self) -> f64 {
        self.d_aop_rad_s
    }
    #[getter]
    fn d_m0_rad_s(&self) -> f64 {
        self.d_m0_rad_s
    }
    #[getter]
    fn d_raan_deg_day(&self) -> f64 {
        self.d_raan_deg_day
    }
    #[getter]
    fn d_aop_deg_day(&self) -> f64 {
        self.d_aop_deg_day
    }
    #[getter]
    fn d_m0_deg_day(&self) -> f64 {
        self.d_m0_deg_day
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("d_raan_rad_s", self.d_raan_rad_s)?;
        d.set_item("d_aop_rad_s", self.d_aop_rad_s)?;
        d.set_item("d_m0_rad_s", self.d_m0_rad_s)?;
        d.set_item("d_raan_deg_day", self.d_raan_deg_day)?;
        d.set_item("d_aop_deg_day", self.d_aop_deg_day)?;
        d.set_item("d_m0_deg_day", self.d_m0_deg_day)?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "J2SecularRates(RAAN={:.4}°/day, AOP={:.4}°/day)",
            self.d_raan_deg_day, self.d_aop_deg_day
        )
    }
}

impl J2SecularRates {
    pub(crate) fn from_rates(d_omega: f64, d_aop: f64, d_m0: f64) -> Self {
        let rad_s_to_deg_day = 86400.0 * 180.0 / std::f64::consts::PI;
        Self {
            d_raan_rad_s: d_omega,
            d_aop_rad_s: d_aop,
            d_m0_rad_s: d_m0,
            d_raan_deg_day: d_omega * rad_s_to_deg_day,
            d_aop_deg_day: d_aop * rad_s_to_deg_day,
            d_m0_deg_day: d_m0 * rad_s_to_deg_day,
        }
    }
}

// ---------------------------------------------------------------------------
// CGT / Repeat Ground Track
// ---------------------------------------------------------------------------

#[pyclass(frozen, from_py_object)]
#[derive(Debug, Clone)]
pub struct SubcycleEntry {
    pub(crate) k: u32,
    pub(crate) days: u32,
    pub(crate) spacing_deg: f64,
}

#[pymethods]
impl SubcycleEntry {
    #[getter]
    fn k(&self) -> u32 {
        self.k
    }
    #[getter]
    fn days(&self) -> u32 {
        self.days
    }
    #[getter]
    fn spacing_deg(&self) -> f64 {
        self.spacing_deg
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("k", self.k)?;
        d.set_item("days", self.days)?;
        d.set_item("spacing_deg", self.spacing_deg)?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "SubcycleEntry(k={}, days={}, spacing={:.3}°)",
            self.k, self.days, self.spacing_deg
        )
    }
}

impl SubcycleEntry {
    pub(crate) fn from_core(e: &cgt::SubcycleEntry) -> Self {
        Self {
            k: e.k,
            days: e.days,
            spacing_deg: e.spacing_deg,
        }
    }
}

#[pyclass(frozen, from_py_object)]
#[derive(Debug, Clone)]
pub struct RgtSmaResult {
    pub(crate) sma_km: f64,
    pub(crate) altitude_km: f64,
    pub(crate) nodal_period_s: f64,
    pub(crate) nodal_day_s: f64,
    pub(crate) converged: bool,
    pub(crate) keplerian_sma_km: f64,
    pub(crate) j2_correction_km: f64,
}

#[pymethods]
impl RgtSmaResult {
    #[getter]
    fn sma_km(&self) -> f64 {
        self.sma_km
    }
    #[getter]
    fn altitude_km(&self) -> f64 {
        self.altitude_km
    }
    #[getter]
    fn nodal_period_s(&self) -> f64 {
        self.nodal_period_s
    }
    #[getter]
    fn nodal_day_s(&self) -> f64 {
        self.nodal_day_s
    }
    #[getter]
    fn converged(&self) -> bool {
        self.converged
    }
    #[getter]
    fn keplerian_sma_km(&self) -> f64 {
        self.keplerian_sma_km
    }
    #[getter]
    fn j2_correction_km(&self) -> f64 {
        self.j2_correction_km
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("sma_km", self.sma_km)?;
        d.set_item("altitude_km", self.altitude_km)?;
        d.set_item("nodal_period_s", self.nodal_period_s)?;
        d.set_item("nodal_day_s", self.nodal_day_s)?;
        d.set_item("converged", self.converged)?;
        d.set_item("keplerian_sma_km", self.keplerian_sma_km)?;
        d.set_item("j2_correction_km", self.j2_correction_km)?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "RgtSmaResult(sma={:.3} km, alt={:.3} km, converged={})",
            self.sma_km, self.altitude_km, self.converged
        )
    }
}

impl RgtSmaResult {
    pub(crate) fn from_core(r: &cgt::RgtSmaResult) -> Self {
        Self {
            sma_km: r.sma_km,
            altitude_km: r.altitude_km,
            nodal_period_s: r.nodal_period_s,
            nodal_day_s: r.nodal_day_s,
            converged: r.converged,
            keplerian_sma_km: r.keplerian_sma_km,
            j2_correction_km: r.j2_correction_km,
        }
    }
}

#[pyclass(frozen, from_py_object)]
#[derive(Debug, Clone)]
pub struct RgtParams {
    pub(crate) r: u32,
    pub(crate) d: u32,
    pub(crate) q: f64,
    pub(crate) k: u32,
    pub(crate) k_prime: u32,
}

#[pymethods]
impl RgtParams {
    #[getter]
    fn r(&self) -> u32 {
        self.r
    }
    #[getter]
    fn d(&self) -> u32 {
        self.d
    }
    #[getter]
    fn q(&self) -> f64 {
        self.q
    }
    #[getter]
    fn k(&self) -> u32 {
        self.k
    }
    #[getter]
    fn k_prime(&self) -> u32 {
        self.k_prime
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("r", self.r)?;
        d.set_item("d", self.d)?;
        d.set_item("q", self.q)?;
        d.set_item("k", self.k)?;
        d.set_item("k_prime", self.k_prime)?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "RgtParams(r={}, d={}, q={:.4}, k={}, k'={})",
            self.r, self.d, self.q, self.k, self.k_prime
        )
    }
}

impl RgtParams {
    pub(crate) fn from_core(r: &CoreRgtParams) -> Self {
        Self {
            r: r.r,
            d: r.d,
            q: r.q,
            k: r.k,
            k_prime: r.k_prime,
        }
    }
}

#[pyclass(frozen, from_py_object)]
#[derive(Debug, Clone)]
pub struct ConstellationScaling {
    pub(crate) n_sat: u32,
    pub(crate) effective_spacing_deg: f64,
    pub(crate) achieved_revisit_days: f64,
}

#[pymethods]
impl ConstellationScaling {
    #[getter]
    fn n_sat(&self) -> u32 {
        self.n_sat
    }
    #[getter]
    fn effective_spacing_deg(&self) -> f64 {
        self.effective_spacing_deg
    }
    #[getter]
    fn achieved_revisit_days(&self) -> f64 {
        self.achieved_revisit_days
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("n_sat", self.n_sat)?;
        d.set_item("effective_spacing_deg", self.effective_spacing_deg)?;
        d.set_item("achieved_revisit_days", self.achieved_revisit_days)?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "ConstellationScaling(n_sat={}, revisit={:.2} days)",
            self.n_sat, self.achieved_revisit_days
        )
    }
}

impl ConstellationScaling {
    pub(crate) fn from_core(s: &CoreScaling) -> Self {
        Self {
            n_sat: s.n_sat,
            effective_spacing_deg: s.effective_spacing_deg,
            achieved_revisit_days: s.achieved_revisit_days,
        }
    }
}

#[pyclass(frozen, from_py_object)]
#[derive(Debug, Clone)]
pub struct CgtSizingResult {
    pub(crate) rgt_parameters: RgtParams,
    pub(crate) sma: RgtSmaResult,
    pub(crate) ground_track_spacing_deg: f64,
    pub(crate) subcycle_table: Vec<SubcycleEntry>,
    pub(crate) n_tracks_covered: u32,
    pub(crate) single_sat_revisit_days: Option<f64>,
    pub(crate) constellation_scaling: Option<ConstellationScaling>,
}

#[pymethods]
impl CgtSizingResult {
    #[getter]
    fn rgt_parameters(&self) -> RgtParams {
        self.rgt_parameters.clone()
    }
    #[getter]
    fn sma(&self) -> RgtSmaResult {
        self.sma.clone()
    }
    #[getter]
    fn ground_track_spacing_deg(&self) -> f64 {
        self.ground_track_spacing_deg
    }
    #[getter]
    fn subcycle_table(&self) -> Vec<SubcycleEntry> {
        self.subcycle_table.clone()
    }
    #[getter]
    fn n_tracks_covered(&self) -> u32 {
        self.n_tracks_covered
    }
    #[getter]
    fn single_sat_revisit_days(&self) -> Option<f64> {
        self.single_sat_revisit_days
    }
    #[getter]
    fn constellation_scaling(&self) -> Option<ConstellationScaling> {
        self.constellation_scaling.clone()
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("rgt_parameters", self.rgt_parameters.to_dict(py)?)?;
        d.set_item("sma", self.sma.to_dict(py)?)?;
        d.set_item("ground_track_spacing_deg", self.ground_track_spacing_deg)?;
        let subcycles: Vec<_> = self
            .subcycle_table
            .iter()
            .map(|e| e.to_dict(py))
            .collect::<PyResult<_>>()?;
        d.set_item("subcycle_table", subcycles)?;
        d.set_item("n_tracks_covered", self.n_tracks_covered)?;
        d.set_item("single_sat_revisit_days", self.single_sat_revisit_days)?;
        match &self.constellation_scaling {
            Some(s) => d.set_item("constellation_scaling", s.to_dict(py)?)?,
            None => d.set_item("constellation_scaling", py.None())?,
        }
        Ok(d)
    }

    fn __repr__(&self) -> String {
        let revisit = self
            .single_sat_revisit_days
            .map(|days| format!("{days:.1} days"))
            .unwrap_or_else(|| "undefined".to_owned());
        format!(
            "CgtSizingResult(spacing={:.3}°, n_tracks={}, revisit={})",
            self.ground_track_spacing_deg, self.n_tracks_covered, revisit
        )
    }
}

impl CgtSizingResult {
    pub(crate) fn from_core(r: &cgt::CgtSizingResult) -> Self {
        Self {
            rgt_parameters: RgtParams::from_core(&r.rgt),
            sma: RgtSmaResult::from_core(&r.sma),
            ground_track_spacing_deg: r.ground_track_spacing_deg,
            subcycle_table: r
                .subcycle_table
                .iter()
                .map(SubcycleEntry::from_core)
                .collect(),
            n_tracks_covered: r.n_tracks_covered,
            single_sat_revisit_days: r.single_sat_revisit_days,
            constellation_scaling: r
                .constellation_scaling
                .as_ref()
                .map(ConstellationScaling::from_core),
        }
    }
}
