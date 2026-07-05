//! Comms result DTOs (C10): frozen (`#[pyclass(frozen)]`) result classes
//! wrapping the core comms responses, built via `pub(crate) from_core`
//! constructors consumed by `crate::modules::comms::compute`.
//!
//! FROZEN conventions carried by every getter here:
//! - margin sign: `margin_db = achieved - required`; a link closes iff
//!   `margin_db >= closure_threshold_db`;
//! - Doppler sign: `f_rx = f_tx * (1 - range_rate/c)` with positive
//!   range rate = opening;
//! - time is TDB `et` seconds past J2000 everywhere;
//! - per-sample channels export as numpy float64 1-D arrays (bool
//!   channels as numpy bool arrays), parallel to the time channel;
//! - optional channels follow the core empty-means-absent convention:
//!   an absent channel getter returns `None`, never an empty array.

use native_core::comms::{
    ContactResult, RejectedOpportunity as CoreRejectedOpportunity, Schedule, ScheduleMetrics,
    ScheduledContact as CoreScheduledContact, StationUtilization as CoreStationUtilization,
    link::{LinkBudgetSamplePoint, LinkBudgetSeries},
    simulation::CommsSimulationResponse,
};
use numpy::PyArray1;
use pyo3::prelude::*;

use crate::types::analysis::access::PyAccessWindow;

/// Collect one per-sample f64 channel into a numpy float64 array.
fn f64_array<'py>(py: Python<'py>, values: Vec<f64>) -> Bound<'py, PyArray1<f64>> {
    PyArray1::from_vec(py, values)
}

/// Collect one per-sample bool channel into a numpy bool array.
fn bool_array<'py>(py: Python<'py>, values: Vec<bool>) -> Bound<'py, PyArray1<bool>> {
    PyArray1::from_vec(py, values)
}

/// Static link-budget series result (wraps
/// `native_core::comms::link::LinkBudgetSeries`).
///
/// FROZEN conventions: `margin_db = achieved - required` (the link
/// closes iff `margin_db >= closure_threshold_db`); Doppler
/// `f_rx = f_tx * (1 - range_rate/c)` with positive range rate =
/// opening; times are absolute TDB `et` seconds past J2000; angles rad.
/// The modem channels (`selected_modcod`, `achieved_info_rate_bps`) are
/// `None` when the request carried no modem block. The margin summary
/// (`min_margin_db`/`max_margin_db`) covers only samples at or above the
/// station's elevation mask and is `None` when the pass never rises
/// above it (both getters delegate to the single core home
/// `LinkBudgetSeries::margin_summary_db`, shared with the
/// `comms-link-budget` transport output).
#[pyclass(frozen, skip_from_py_object)]
#[derive(Debug, Clone)]
pub struct CommsLinkBudgetResult {
    pub(crate) inner: LinkBudgetSeries,
}

impl CommsLinkBudgetResult {
    /// Wrap the core series.
    pub(crate) fn from_core(inner: LinkBudgetSeries) -> Self {
        Self { inner }
    }

    /// Collect one per-sample channel into a numpy float64 array.
    fn channel<'py>(
        &self,
        py: Python<'py>,
        f: impl Fn(&LinkBudgetSamplePoint) -> f64,
    ) -> Bound<'py, PyArray1<f64>> {
        f64_array(py, self.inner.samples.iter().map(f).collect())
    }

    /// Whether the modem layer was present on this run (the service
    /// fills the modem columns at EVERY sample when a modem block is
    /// configured and at none otherwise).
    fn modem_present(&self) -> bool {
        self.inner
            .samples
            .first()
            .is_some_and(|s| s.selected_modcod.is_some())
    }
}

#[pymethods]
impl CommsLinkBudgetResult {
    /// Sample times, absolute TDB `et` seconds past J2000 (numpy).
    #[getter]
    fn times_et_s<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        self.channel(py, |s| s.t_et_s)
    }

    /// Azimuth from North toward East, rad, in `[0, 2*pi)` (numpy).
    #[getter]
    fn azimuth_rad<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        self.channel(py, |s| s.azimuth_rad)
    }

    /// Elevation above the station's local horizon, rad (numpy).
    #[getter]
    fn elevation_rad<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        self.channel(py, |s| s.elevation_rad)
    }

    /// Slant range, km (numpy).
    #[getter]
    fn range_km<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        self.channel(py, |s| s.range_km)
    }

    /// Range rate, km/s (FROZEN sign: positive = opening) (numpy).
    #[getter]
    fn range_rate_km_s<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        self.channel(py, |s| s.range_rate_km_s)
    }

    /// First-order Doppler shift `f_rx - f_tx`, Hz (FROZEN sign:
    /// `f_rx = f_tx * (1 - range_rate/c)`, negative while opening)
    /// (numpy).
    #[getter]
    fn doppler_hz<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        self.channel(py, |s| s.doppler_hz)
    }

    /// Doppler rate `d(f_rx - f_tx)/dt`, Hz/s (numpy).
    #[getter]
    fn doppler_rate_hz_s<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        self.channel(py, |s| s.doppler_rate_hz_s)
    }

    /// Transmit power, dBW (numpy).
    #[getter]
    fn tx_power_dbw<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        self.channel(py, |s| s.breakdown.tx_power_dbw)
    }

    /// Transmit line loss, dB (numpy).
    #[getter]
    fn tx_line_loss_db<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        self.channel(py, |s| s.breakdown.tx_line_loss_db)
    }

    /// Transmit antenna gain at the sample angle, dBi (numpy).
    #[getter]
    fn tx_gain_dbi<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        self.channel(py, |s| s.breakdown.tx_gain_dbi)
    }

    /// Effective isotropic radiated power, dBW (numpy).
    #[getter]
    fn eirp_dbw<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        self.channel(py, |s| s.breakdown.eirp_dbw)
    }

    /// Free-space path loss, dB (numpy).
    #[getter]
    fn fspl_db<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        self.channel(py, |s| s.breakdown.fspl_db)
    }

    /// Atmospheric loss, dB (exactly 0.0 under `free_space_only`)
    /// (numpy).
    #[getter]
    fn atmospheric_db<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        self.channel(py, |s| s.breakdown.atmospheric_db)
    }

    /// Polarization mismatch loss, dB (numpy).
    #[getter]
    fn polarization_db<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        self.channel(py, |s| s.breakdown.polarization_db)
    }

    /// Receive antenna gain at the sample angle, dBi (numpy).
    #[getter]
    fn rx_gain_dbi<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        self.channel(py, |s| s.breakdown.rx_gain_dbi)
    }

    /// Receive line loss, dB (numpy).
    #[getter]
    fn rx_line_loss_db<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        self.channel(py, |s| s.breakdown.rx_line_loss_db)
    }

    /// Receive figure of merit G/T, dB/K (numpy).
    #[getter]
    fn g_over_t_db_k<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        self.channel(py, |s| s.breakdown.g_over_t_db_k)
    }

    /// Carrier-to-noise-density ratio, dB-Hz (numpy).
    #[getter]
    fn cn0_dbhz<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        self.channel(py, |s| s.breakdown.cn0_dbhz)
    }

    /// Achieved Eb/N0, dB (numpy).
    #[getter]
    fn ebn0_db<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        self.channel(py, |s| s.breakdown.ebn0_db)
    }

    /// Required Eb/N0, dB (echoed input) (numpy).
    #[getter]
    fn required_ebn0_db<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        self.channel(py, |s| s.breakdown.required_ebn0_db)
    }

    /// `margin_db = achieved - required` (FROZEN sign) (numpy).
    #[getter]
    fn margin_db<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        self.channel(py, |s| s.breakdown.margin_db)
    }

    /// Whether each sample sits at or above the station's minimum
    /// elevation mask (numpy bool).
    #[getter]
    fn above_min_elevation<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<bool>> {
        bool_array(
            py,
            self.inner
                .samples
                .iter()
                .map(|s| s.above_min_elevation)
                .collect(),
        )
    }

    /// MODCOD table id selected at each sample (python list); `None`
    /// when the modem layer was absent.
    #[getter]
    fn selected_modcod(&self) -> Option<Vec<Option<String>>> {
        if !self.modem_present() {
            return None;
        }
        Some(
            self.inner
                .samples
                .iter()
                .map(|s| s.selected_modcod.map(str::to_string))
                .collect(),
        )
    }

    /// Achieved information rate `rate * (1 - FER)`, bit/s (numpy);
    /// `None` when the modem layer was absent.
    #[getter]
    fn achieved_info_rate_bps<'py>(&self, py: Python<'py>) -> Option<Bound<'py, PyArray1<f64>>> {
        if !self.modem_present() {
            return None;
        }
        Some(self.channel(py, |s| s.achieved_info_rate_bps.unwrap_or(f64::NAN)))
    }

    /// Number of evaluated samples.
    #[getter]
    fn sample_count(&self) -> usize {
        self.inner.len()
    }

    /// Number of samples at or above the station's elevation mask.
    #[getter]
    fn visible_sample_count(&self) -> usize {
        self.inner.visible_sample_count()
    }

    /// Number of samples where the link closes at the default threshold
    /// (`margin_db >= 0.0` AND at or above the elevation mask).
    #[getter]
    fn closed_sample_count(&self) -> usize {
        self.inner.closed_sample_count()
    }

    /// Minimum margin over the above-mask samples, dB; `None` when no
    /// sample rises above the elevation mask (delegates to the single
    /// core home `LinkBudgetSeries::margin_summary_db`).
    #[getter]
    fn min_margin_db(&self) -> Option<f64> {
        self.inner.margin_summary_db().map(|(lo, _)| lo)
    }

    /// Maximum margin over the above-mask samples, dB; `None` when no
    /// sample rises above the elevation mask (delegates to the single
    /// core home `LinkBudgetSeries::margin_summary_db`).
    #[getter]
    fn max_margin_db(&self) -> Option<f64> {
        self.inner.margin_summary_db().map(|(_, hi)| hi)
    }

    fn __repr__(&self) -> String {
        format!("CommsLinkBudgetResult(sample_count={})", self.inner.len())
    }
}

/// RF-feasible contact result for ONE ground terminal: Brent-refined
/// windows plus the per-sample series.
///
/// FROZEN conventions: `margin_db = achieved - required`; the access
/// switching function is `g = closure_threshold_db - margin_db` (g below
/// zero = access); Doppler `f_rx = f_tx * (1 - range_rate/c)`, positive
/// range rate = opening; times are absolute TDB `et` seconds past J2000.
/// The modem channels are `None` when the request carried no modem
/// block; the pointing channels (`off_boresight_rad`,
/// `pointing_loss_db`) are `None` when the request carried no attitude
/// block (ideal pointing).
#[pyclass(frozen, skip_from_py_object)]
#[derive(Debug, Clone)]
pub struct CommsContactsResult {
    pub(crate) station_id: String,
    pub(crate) inner: ContactResult,
}

impl CommsContactsResult {
    /// Wrap one terminal's core contact result.
    pub(crate) fn from_core(station_id: String, inner: ContactResult) -> Self {
        Self { station_id, inner }
    }

    /// Collect one per-sample channel into a numpy float64 array.
    fn channel<'py>(
        &self,
        py: Python<'py>,
        f: impl Fn(&native_core::comms::ContactSamplePoint) -> f64,
    ) -> Bound<'py, PyArray1<f64>> {
        f64_array(py, self.inner.series.iter().map(f).collect())
    }

    /// Whether the modem layer was present on this run.
    fn modem_present(&self) -> bool {
        self.inner
            .series
            .first()
            .is_some_and(|s| s.selected_modcod.is_some())
    }

    /// Whether the attitude (C9 pointing) block was present on this run.
    fn attitude_present(&self) -> bool {
        self.inner
            .series
            .first()
            .is_some_and(|s| s.off_boresight_rad.is_some())
    }
}

#[pymethods]
impl CommsContactsResult {
    /// Ground station id of the terminal this result belongs to.
    #[getter]
    fn station_id(&self) -> &str {
        &self.station_id
    }

    /// RF-feasible contact windows (list of the existing `AccessWindow`
    /// class; absolute TDB `et` seconds).
    #[getter]
    fn windows(&self) -> Vec<PyAccessWindow> {
        self.inner
            .windows
            .iter()
            .cloned()
            .map(PyAccessWindow::from_core)
            .collect()
    }

    /// Sample times, absolute TDB `et` seconds past J2000 (numpy).
    #[getter]
    fn times_et_s<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        self.channel(py, |s| s.t_et_s)
    }

    /// Azimuth from North toward East, rad, in `[0, 2*pi)` (numpy).
    #[getter]
    fn azimuth_rad<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        self.channel(py, |s| s.azimuth_rad)
    }

    /// Elevation above the station's local horizon, rad (numpy).
    #[getter]
    fn elevation_rad<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        self.channel(py, |s| s.elevation_rad)
    }

    /// Slant range, km (numpy).
    #[getter]
    fn range_km<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        self.channel(py, |s| s.range_km)
    }

    /// Range rate, km/s (FROZEN sign: positive = opening) (numpy).
    #[getter]
    fn range_rate_km_s<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        self.channel(py, |s| s.range_rate_km_s)
    }

    /// First-order Doppler shift `f_rx - f_tx`, Hz (FROZEN sign:
    /// `f_rx = f_tx * (1 - range_rate/c)`) (numpy).
    #[getter]
    fn doppler_hz<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        self.channel(py, |s| s.doppler_hz)
    }

    /// Doppler rate `d(f_rx - f_tx)/dt`, Hz/s (numpy).
    #[getter]
    fn doppler_rate_hz_s<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        self.channel(py, |s| s.doppler_rate_hz_s)
    }

    /// Link margin, dB (FROZEN sign: `margin_db = achieved - required`)
    /// (numpy).
    #[getter]
    fn margin_db<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        self.channel(py, |s| s.margin_db)
    }

    /// Atmospheric loss, dB (exactly 0.0 under `free_space_only`)
    /// (numpy).
    #[getter]
    fn atmospheric_db<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        self.channel(py, |s| s.atmospheric_db)
    }

    /// Whether each sample sits at or above the station's minimum
    /// elevation mask (numpy bool).
    #[getter]
    fn above_min_elevation<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<bool>> {
        bool_array(
            py,
            self.inner
                .series
                .iter()
                .map(|s| s.above_min_elevation)
                .collect(),
        )
    }

    /// MODCOD table id selected at each sample (python list); `None`
    /// when the modem layer was absent.
    #[getter]
    fn selected_modcod(&self) -> Option<Vec<Option<String>>> {
        if !self.modem_present() {
            return None;
        }
        Some(
            self.inner
                .series
                .iter()
                .map(|s| s.selected_modcod.map(str::to_string))
                .collect(),
        )
    }

    /// Achieved information rate `rate * (1 - FER)`, bit/s (numpy);
    /// `None` when the modem layer was absent.
    #[getter]
    fn achieved_info_rate_bps<'py>(&self, py: Python<'py>) -> Option<Bound<'py, PyArray1<f64>>> {
        if !self.modem_present() {
            return None;
        }
        Some(self.channel(py, |s| s.achieved_info_rate_bps.unwrap_or(f64::NAN)))
    }

    /// Spacecraft-antenna off-boresight angle, rad (numpy); `None` when
    /// the request carried no attitude block (ideal pointing).
    #[getter]
    fn off_boresight_rad<'py>(&self, py: Python<'py>) -> Option<Bound<'py, PyArray1<f64>>> {
        if !self.attitude_present() {
            return None;
        }
        Some(self.channel(py, |s| s.off_boresight_rad.unwrap_or(f64::NAN)))
    }

    /// Attitude-driven pointing loss, dB (numpy); `None` when the
    /// request carried no attitude block (ideal pointing).
    #[getter]
    fn pointing_loss_db<'py>(&self, py: Python<'py>) -> Option<Bound<'py, PyArray1<f64>>> {
        if !self.attitude_present() {
            return None;
        }
        Some(self.channel(py, |s| s.pointing_loss_db.unwrap_or(f64::NAN)))
    }

    fn __repr__(&self) -> String {
        format!(
            "CommsContactsResult('{}', windows={}, samples={})",
            self.station_id,
            self.inner.windows.len(),
            self.inner.series.len()
        )
    }
}

/// One scheduled contact row (wraps
/// `native_core::comms::ScheduledContact`; absolute TDB `et` seconds).
#[pyclass(frozen, skip_from_py_object)]
#[derive(Debug, Clone)]
pub struct ScheduledContact {
    pub(crate) inner: CoreScheduledContact,
}

impl ScheduledContact {
    /// Wrap the core row.
    pub(crate) fn from_core(inner: CoreScheduledContact) -> Self {
        Self { inner }
    }
}

#[pymethods]
impl ScheduledContact {
    /// Spacecraft id of the placed opportunity.
    #[getter]
    fn spacecraft_id(&self) -> &str {
        &self.inner.spacecraft_id
    }

    /// Ground station id of the placed opportunity.
    #[getter]
    fn station_id(&self) -> &str {
        &self.inner.station_id
    }

    /// Zero-based antenna index at the station (deterministic
    /// first-free assignment).
    #[getter]
    fn antenna_index(&self) -> usize {
        self.inner.antenna_index
    }

    /// Scheduled contact start, absolute `et` seconds (possibly
    /// trimmed).
    #[getter]
    fn start_et_s(&self) -> f64 {
        self.inner.start_et_s
    }

    /// Scheduled contact end, absolute `et` seconds (possibly trimmed).
    #[getter]
    fn end_et_s(&self) -> f64 {
        self.inner.end_et_s
    }

    /// Scheduled contact duration, seconds (`end_et_s - start_et_s`).
    #[getter]
    fn duration_s(&self) -> f64 {
        self.inner.end_et_s - self.inner.start_et_s
    }

    /// Antenna busy start, `start_et_s - setup_s`.
    #[getter]
    fn busy_start_et_s(&self) -> f64 {
        self.inner.busy_start_et_s
    }

    /// Antenna busy end, `end_et_s + teardown_s`.
    #[getter]
    fn busy_end_et_s(&self) -> f64 {
        self.inner.busy_end_et_s
    }

    /// Whether the contact was trimmed from its opportunity window.
    #[getter]
    fn trimmed(&self) -> bool {
        self.inner.trimmed
    }

    /// Scheduling priority of the placed opportunity.
    #[getter]
    fn priority(&self) -> f64 {
        self.inner.priority
    }

    /// Mean achievable information rate over the opportunity, bit/s.
    #[getter]
    fn mean_rate_bps(&self) -> f64 {
        self.inner.mean_rate_bps
    }

    /// Peak achievable information rate over the opportunity, bit/s.
    #[getter]
    fn peak_rate_bps(&self) -> f64 {
        self.inner.peak_rate_bps
    }

    /// Scheduled volume, bits (`mean_rate_bps * (end - start)`).
    #[getter]
    fn scheduled_volume_bits(&self) -> f64 {
        self.inner.scheduled_volume_bits
    }

    fn __repr__(&self) -> String {
        format!(
            "ScheduledContact('{}' at '{}', [{}, {}])",
            self.inner.spacecraft_id,
            self.inner.station_id,
            self.inner.start_et_s,
            self.inner.end_et_s
        )
    }
}

/// One rejected opportunity row with its rejection reason (wraps
/// `native_core::comms::RejectedOpportunity`; absolute TDB `et`
/// seconds).
#[pyclass(frozen, skip_from_py_object)]
#[derive(Debug, Clone)]
pub struct RejectedOpportunity {
    pub(crate) inner: CoreRejectedOpportunity,
}

impl RejectedOpportunity {
    /// Wrap the core row.
    pub(crate) fn from_core(inner: CoreRejectedOpportunity) -> Self {
        Self { inner }
    }
}

#[pymethods]
impl RejectedOpportunity {
    /// Spacecraft id of the rejected opportunity.
    #[getter]
    fn spacecraft_id(&self) -> &str {
        &self.inner.opportunity.spacecraft_id
    }

    /// Ground station id of the rejected opportunity.
    #[getter]
    fn station_id(&self) -> &str {
        &self.inner.opportunity.station_id
    }

    /// Opportunity window start, absolute `et` seconds.
    #[getter]
    fn start_et_s(&self) -> f64 {
        self.inner.opportunity.start_et_s
    }

    /// Opportunity window end, absolute `et` seconds.
    #[getter]
    fn end_et_s(&self) -> f64 {
        self.inner.opportunity.end_et_s
    }

    /// Opportunity window duration, seconds.
    #[getter]
    fn duration_s(&self) -> f64 {
        self.inner.opportunity.duration_s()
    }

    /// Scheduling priority of the rejected opportunity.
    #[getter]
    fn priority(&self) -> f64 {
        self.inner.opportunity.priority
    }

    /// Mean achievable information rate over the window, bit/s.
    #[getter]
    fn mean_rate_bps(&self) -> f64 {
        self.inner.opportunity.mean_rate_bps
    }

    /// Peak achievable information rate over the window, bit/s.
    #[getter]
    fn peak_rate_bps(&self) -> f64 {
        self.inner.opportunity.peak_rate_bps
    }

    /// Stable lowercase rejection reason: `"no_free_antenna"`,
    /// `"spacecraft_busy"`, or `"trim_below_floor"`.
    #[getter]
    fn reason(&self) -> &'static str {
        self.inner.reason.as_str()
    }

    fn __repr__(&self) -> String {
        format!(
            "RejectedOpportunity(reason='{}')",
            self.inner.reason.as_str()
        )
    }
}

/// Per-station utilization row (wraps
/// `native_core::comms::StationUtilization`).
#[pyclass(frozen, skip_from_py_object)]
#[derive(Debug, Clone)]
pub struct StationUtilization {
    pub(crate) inner: CoreStationUtilization,
}

impl StationUtilization {
    /// Wrap the core row.
    pub(crate) fn from_core(inner: CoreStationUtilization) -> Self {
        Self { inner }
    }
}

#[pymethods]
impl StationUtilization {
    /// Ground station id.
    #[getter]
    fn station_id(&self) -> &str {
        &self.inner.station_id
    }

    /// Number of contacts scheduled at this station.
    #[getter]
    fn scheduled_contacts(&self) -> usize {
        self.inner.scheduled_contacts
    }

    /// Total antenna-busy time (setup + contact + teardown), seconds.
    #[getter]
    fn busy_s(&self) -> f64 {
        self.inner.busy_s
    }

    /// Busy time as a fraction of the station's total antenna-time over
    /// the horizon.
    #[getter]
    fn utilization(&self) -> f64 {
        self.inner.utilization
    }

    fn __repr__(&self) -> String {
        format!(
            "StationUtilization('{}', utilization={})",
            self.inner.station_id, self.inner.utilization
        )
    }
}

/// Constellation schedule result (wraps `native_core::comms::Schedule`
/// plus `native_core::comms::ScheduleMetrics`; the greedy scheduler is
/// fully deterministic — bit-identical replay is a frozen invariant).
#[pyclass(frozen, skip_from_py_object)]
#[derive(Debug, Clone)]
pub struct CommsScheduleResult {
    pub(crate) schedule: Schedule,
    pub(crate) metrics: ScheduleMetrics,
}

impl CommsScheduleResult {
    /// Wrap the core schedule and its metrics.
    pub(crate) fn from_core(schedule: Schedule, metrics: ScheduleMetrics) -> Self {
        Self { schedule, metrics }
    }
}

#[pymethods]
impl CommsScheduleResult {
    /// Scheduled contacts, in schedule order.
    #[getter]
    fn scheduled(&self) -> Vec<ScheduledContact> {
        self.schedule
            .contacts
            .iter()
            .cloned()
            .map(ScheduledContact::from_core)
            .collect()
    }

    /// Rejected opportunities with reasons, in schedule order.
    #[getter]
    fn rejected(&self) -> Vec<RejectedOpportunity> {
        self.schedule
            .rejected
            .iter()
            .cloned()
            .map(RejectedOpportunity::from_core)
            .collect()
    }

    /// Per-station utilization rows (input station order).
    #[getter]
    fn utilization(&self) -> Vec<StationUtilization> {
        self.metrics
            .station_utilization
            .iter()
            .cloned()
            .map(StationUtilization::from_core)
            .collect()
    }

    /// Total number of opportunities considered
    /// (`scheduled + rejected`).
    #[getter]
    fn opportunity_count(&self) -> usize {
        self.schedule.contacts.len() + self.schedule.rejected.len()
    }

    /// Number of scheduled contacts.
    #[getter]
    fn scheduled_count(&self) -> usize {
        self.metrics.scheduled_count
    }

    /// Number of rejected opportunities.
    #[getter]
    fn rejected_count(&self) -> usize {
        self.metrics.rejected_count
    }

    /// `scheduled_count / (scheduled_count + rejected_count)`; exactly
    /// `0.0` when there were no opportunities at all (never NaN).
    #[getter]
    fn satisfied_fraction(&self) -> f64 {
        self.metrics.satisfied_fraction
    }

    /// Number of opportunities lost to contention.
    #[getter]
    fn conflict_count(&self) -> usize {
        self.metrics.conflict_count
    }

    fn __repr__(&self) -> String {
        format!(
            "CommsScheduleResult(scheduled={}, rejected={}, satisfied_fraction={})",
            self.schedule.contacts.len(),
            self.schedule.rejected.len(),
            self.metrics.satisfied_fraction
        )
    }
}

/// Data-flow simulation result (wraps
/// `native_core::comms::simulation::CommsSimulationResponse`).
///
/// FROZEN conventions: times are absolute TDB `et` seconds past J2000;
/// volumes bits, rates bit/s; `margin_db = achieved - required`; the
/// throughput convention integrates `rate * (1 - FER)` over scheduled
/// INTERSECT link-closed intervals with protocol overhead as a single
/// efficiency factor. The C7 power channels (`battery_wh`,
/// `solar_input_w`, `load_w`, `transmit_gated`) follow the core
/// empty-means-absent convention: `None` when the run carried no power
/// subsystem.
#[pyclass(frozen, skip_from_py_object)]
#[derive(Debug, Clone)]
pub struct CommsSimulationResult {
    pub(crate) inner: CommsSimulationResponse,
}

impl CommsSimulationResult {
    /// Wrap the core response.
    pub(crate) fn from_core(inner: CommsSimulationResponse) -> Self {
        Self { inner }
    }
}

#[pymethods]
impl CommsSimulationResult {
    /// Sample times, absolute TDB `et` seconds past J2000 (numpy).
    ///
    /// Named `times_et_s` like the sibling `CommsLinkBudgetResult` /
    /// `CommsContactsResult` time channels: the `_et_s` suffix marks an
    /// ABSOLUTE TDB epoch (a bare `_s` suffix means sim-relative seconds
    /// elsewhere on this surface, e.g. `DataGeneration.piecewise` steps).
    /// The core telemetry field keeps its internal `times_s` name.
    #[getter]
    fn times_et_s<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        f64_array(py, self.inner.telemetry.times_s.clone())
    }

    /// Recorder capacity, bits (scalar run-context field).
    #[getter]
    fn capacity_bits(&self) -> f64 {
        self.inner.telemetry.capacity_bits
    }

    /// Recorder fill at each sample, bits (numpy).
    #[getter]
    fn recorder_fill_bits<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        f64_array(py, self.inner.telemetry.recorder_fill_bits.clone())
    }

    /// Generation rate at each sample, bit/s (numpy).
    #[getter]
    fn generation_rate_bps<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        f64_array(py, self.inner.telemetry.generation_rate_bps.clone())
    }

    /// Downlink (drain) rate at each sample, bit/s (numpy).
    #[getter]
    fn downlink_rate_bps<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        f64_array(py, self.inner.telemetry.downlink_rate_bps.clone())
    }

    /// Link margin at each sample, dB (FROZEN sign:
    /// `margin_db = achieved - required`) (numpy).
    #[getter]
    fn margin_db<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        f64_array(py, self.inner.telemetry.margin_db.clone())
    }

    /// Drain-gate flag at each sample: window membership on the refined
    /// contact windows, composed with the C8 schedule gate when a
    /// schedule was present (numpy bool).
    #[getter]
    fn link_closed<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<bool>> {
        bool_array(py, self.inner.telemetry.link_closed.clone())
    }

    /// Running total of generated volume, bits (numpy).
    #[getter]
    fn cumulative_generated_bits<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        f64_array(py, self.inner.telemetry.cumulative_generated_bits.clone())
    }

    /// Running total of downlinked volume, bits (numpy).
    #[getter]
    fn cumulative_downlinked_bits<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        f64_array(py, self.inner.telemetry.cumulative_downlinked_bits.clone())
    }

    /// Running total of dropped (overflow) volume, bits (numpy).
    #[getter]
    fn cumulative_dropped_bits<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        f64_array(py, self.inner.telemetry.cumulative_dropped_bits.clone())
    }

    /// Battery energy at each sample, Wh (numpy); `None` when the run
    /// carried no power subsystem (empty-means-absent).
    #[getter]
    fn battery_wh<'py>(&self, py: Python<'py>) -> Option<Bound<'py, PyArray1<f64>>> {
        let channel = &self.inner.telemetry.battery_wh;
        if channel.is_empty() {
            return None;
        }
        Some(f64_array(py, channel.clone()))
    }

    /// Solar input at each sample, W (numpy); `None` when the run
    /// carried no power subsystem.
    #[getter]
    fn solar_input_w<'py>(&self, py: Python<'py>) -> Option<Bound<'py, PyArray1<f64>>> {
        let channel = &self.inner.telemetry.solar_input_w;
        if channel.is_empty() {
            return None;
        }
        Some(f64_array(py, channel.clone()))
    }

    /// Total electrical load at each sample, W (numpy); `None` when the
    /// run carried no power subsystem.
    #[getter]
    fn load_w<'py>(&self, py: Python<'py>) -> Option<Bound<'py, PyArray1<f64>>> {
        let channel = &self.inner.telemetry.load_w;
        if channel.is_empty() {
            return None;
        }
        Some(f64_array(py, channel.clone()))
    }

    /// Whether the transmit gate BLOCKED the drain at each sample
    /// (numpy bool); `None` when the run carried no power subsystem.
    #[getter]
    fn transmit_gated<'py>(&self, py: Python<'py>) -> Option<Bound<'py, PyArray1<bool>>> {
        let channel = &self.inner.telemetry.transmit_gated;
        if channel.is_empty() {
            return None;
        }
        Some(bool_array(py, channel.clone()))
    }

    /// Grid-quantized maximal runs of power-gated samples as
    /// `(start_et_s, end_et_s)` tuples (absolute TDB `et` seconds; empty
    /// when absent or no gating occurred).
    #[getter]
    fn transmit_gate_events(&self) -> Vec<(f64, f64)> {
        self.inner
            .telemetry
            .transmit_gate_events
            .iter()
            .map(|e| (e.start_et_s, e.end_et_s))
            .collect()
    }

    /// RF-feasible contact windows from the underlying search (list of
    /// the existing `AccessWindow` class; always the RAW windows, even
    /// when a schedule gate was present).
    #[getter]
    fn windows(&self) -> Vec<PyAccessWindow> {
        self.inner
            .windows
            .iter()
            .cloned()
            .map(PyAccessWindow::from_core)
            .collect()
    }

    /// Total generated volume, bits.
    #[getter]
    fn total_generated_bits(&self) -> f64 {
        self.inner.summary.total_generated_bits
    }

    /// Total downlinked volume, bits.
    #[getter]
    fn total_downlinked_bits(&self) -> f64 {
        self.inner.summary.total_downlinked_bits
    }

    /// Total dropped (overflow) volume, bits.
    #[getter]
    fn total_dropped_bits(&self) -> f64 {
        self.inner.summary.total_dropped_bits
    }

    /// Peak recorder fill, bits.
    #[getter]
    fn peak_fill_bits(&self) -> f64 {
        self.inner.summary.peak_fill_bits
    }

    /// Recorder fill at the final sample, bits.
    #[getter]
    fn final_fill_bits(&self) -> f64 {
        self.inner.summary.final_fill_bits
    }

    /// Number of RF-feasible contact windows in the run.
    #[getter]
    fn pass_count(&self) -> usize {
        self.inner.summary.pass_count
    }

    /// Number of samples in the marched series.
    #[getter]
    fn sample_count(&self) -> usize {
        self.inner.summary.sample_count
    }

    fn __repr__(&self) -> String {
        format!(
            "CommsSimulationResult(samples={}, passes={})",
            self.inner.summary.sample_count, self.inner.summary.pass_count
        )
    }
}

#[cfg(test)]
mod tests {
    use native_core::{
        analysis::comms::{CommsTelemetry, FlowDirection},
        comms::{
            GainPattern as CoreGainPattern,
            link::{LinkBudget, LinkBudgetSamplePoint, LinkBudgetSeries, LinkSample},
            simulation::{CommsSimulationResponse, CommsSimulationSummary},
        },
        mission::comms::{AntennaSpec, Polarization, ReceiverNoise, ReceiverSpec, TransmitterSpec},
    };
    use numpy::PyArrayMethods;
    use pyo3::prelude::*;

    use super::{CommsLinkBudgetResult, CommsSimulationResult};

    /// Assert two f64 slices are bitwise identical, element by element.
    fn assert_bits_eq(actual: &[f64], expected: &[f64], channel: &str) {
        assert_eq!(actual.len(), expected.len(), "{channel} length");
        for (i, (a, e)) in actual.iter().zip(expected.iter()).enumerate() {
            assert_eq!(
                a.to_bits(),
                e.to_bits(),
                "{channel}[{i}]: {a} != {e} bitwise"
            );
        }
    }

    /// Build a 3-sample synthetic series through the CORE public API:
    /// `LinkBudget::from_ends` evaluated over 3 hand samples.
    fn synthetic_series() -> LinkBudgetSeries {
        let tx_antenna = AntennaSpec::new(
            "hga",
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 1.0],
            [1.0, 0.0, 0.0],
            CoreGainPattern::Gaussian {
                peak_gain_dbi: 30.0,
                half_power_beamwidth_rad: 0.05,
            },
            Polarization::Rhcp,
        )
        .expect("tx antenna spec should validate");
        let rx_antenna = AntennaSpec::new(
            "dish",
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 1.0],
            [1.0, 0.0, 0.0],
            CoreGainPattern::Parabolic {
                diameter_m: 34.0,
                aperture_efficiency: 0.6,
            },
            Polarization::Rhcp,
        )
        .expect("rx antenna spec should validate");
        let transmitter = TransmitterSpec::new("tx-x", 8.4e9, 20.0, 1.0, "hga")
            .expect("transmitter spec should validate");
        let receiver = ReceiverSpec::new(
            "rx-x",
            "dish",
            ReceiverNoise::SystemNoiseTemperature { temp_k: 150.0 },
            0.5,
        )
        .expect("receiver spec should validate");
        let budget = LinkBudget::from_ends(
            &transmitter,
            &tx_antenna,
            &receiver,
            &rx_antenna,
            1.0e6,
            2.5,
        )
        .expect("link budget should build");

        // Three hand samples with distinct geometry per channel.
        let inputs = [
            (100.0, 0.1, 0.2, 900.0, -5.5, 0.3, 0.001, 0.002, false),
            (110.0, 0.4, 0.5, 1200.0, 0.25, 0.6, 0.003, 0.004, true),
            (120.0, 0.7, 0.8, 2000.0, 6.75, 0.9, 0.005, 0.006, true),
        ];
        let samples = inputs
            .iter()
            .map(|&(t, az, el, range_km, rr, atm, tx_off, rx_off, above)| {
                let link_sample = LinkSample {
                    range_km,
                    tx_off_boresight_rad: tx_off,
                    rx_off_boresight_rad: rx_off,
                    atmospheric_db: atm,
                };
                LinkBudgetSamplePoint {
                    t_et_s: t,
                    azimuth_rad: az,
                    elevation_rad: el,
                    range_km,
                    range_rate_km_s: rr,
                    doppler_hz: -rr * 1.0e3,
                    doppler_rate_hz_s: rr * 0.5,
                    selected_modcod: None,
                    achieved_info_rate_bps: None,
                    above_min_elevation: above,
                    breakdown: budget.evaluate(&link_sample),
                }
            })
            .collect();
        LinkBudgetSeries { samples }
    }

    /// MILESTONE KEY TEST (results round-trip): every
    /// `CommsLinkBudgetResult` channel equals the core source values
    /// bitwise (f64 `to_bits` equality).
    #[test]
    fn link_budget_result_round_trips_every_channel_bitwise() {
        let series = synthetic_series();
        let result = CommsLinkBudgetResult::from_core(series.clone());

        Python::initialize();
        Python::attach(|py| {
            let expect = |f: &dyn Fn(&LinkBudgetSamplePoint) -> f64| -> Vec<f64> {
                series.samples.iter().map(f).collect()
            };
            let check =
                |name: &str, expected: Vec<f64>, actual: Bound<'_, numpy::PyArray1<f64>>| {
                    let readonly = actual.readonly();
                    let slice = readonly.as_slice().expect("channel should be contiguous");
                    assert_bits_eq(slice, &expected, name);
                };
            check("times_et_s", expect(&|s| s.t_et_s), result.times_et_s(py));
            check(
                "azimuth_rad",
                expect(&|s| s.azimuth_rad),
                result.azimuth_rad(py),
            );
            check(
                "elevation_rad",
                expect(&|s| s.elevation_rad),
                result.elevation_rad(py),
            );
            check("range_km", expect(&|s| s.range_km), result.range_km(py));
            check(
                "range_rate_km_s",
                expect(&|s| s.range_rate_km_s),
                result.range_rate_km_s(py),
            );
            check(
                "doppler_hz",
                expect(&|s| s.doppler_hz),
                result.doppler_hz(py),
            );
            check(
                "doppler_rate_hz_s",
                expect(&|s| s.doppler_rate_hz_s),
                result.doppler_rate_hz_s(py),
            );
            check(
                "tx_power_dbw",
                expect(&|s| s.breakdown.tx_power_dbw),
                result.tx_power_dbw(py),
            );
            check(
                "tx_line_loss_db",
                expect(&|s| s.breakdown.tx_line_loss_db),
                result.tx_line_loss_db(py),
            );
            check(
                "tx_gain_dbi",
                expect(&|s| s.breakdown.tx_gain_dbi),
                result.tx_gain_dbi(py),
            );
            check(
                "eirp_dbw",
                expect(&|s| s.breakdown.eirp_dbw),
                result.eirp_dbw(py),
            );
            check(
                "fspl_db",
                expect(&|s| s.breakdown.fspl_db),
                result.fspl_db(py),
            );
            check(
                "atmospheric_db",
                expect(&|s| s.breakdown.atmospheric_db),
                result.atmospheric_db(py),
            );
            check(
                "polarization_db",
                expect(&|s| s.breakdown.polarization_db),
                result.polarization_db(py),
            );
            check(
                "rx_gain_dbi",
                expect(&|s| s.breakdown.rx_gain_dbi),
                result.rx_gain_dbi(py),
            );
            check(
                "rx_line_loss_db",
                expect(&|s| s.breakdown.rx_line_loss_db),
                result.rx_line_loss_db(py),
            );
            check(
                "g_over_t_db_k",
                expect(&|s| s.breakdown.g_over_t_db_k),
                result.g_over_t_db_k(py),
            );
            check(
                "cn0_dbhz",
                expect(&|s| s.breakdown.cn0_dbhz),
                result.cn0_dbhz(py),
            );
            check(
                "ebn0_db",
                expect(&|s| s.breakdown.ebn0_db),
                result.ebn0_db(py),
            );
            check(
                "required_ebn0_db",
                expect(&|s| s.breakdown.required_ebn0_db),
                result.required_ebn0_db(py),
            );
            check(
                "margin_db",
                expect(&|s| s.breakdown.margin_db),
                result.margin_db(py),
            );

            // Bool channel.
            let above = result.above_min_elevation(py);
            let above = above.readonly();
            assert_eq!(
                above.as_slice().expect("bool channel should be contiguous"),
                &[false, true, true]
            );

            // Modem absent: both modem channels are None.
            assert!(result.selected_modcod().is_none());
            assert!(result.achieved_info_rate_bps(py).is_none());

            // Counts.
            assert_eq!(result.sample_count(), 3);
            assert_eq!(result.visible_sample_count(), 2);

            // Margin summary over above-mask samples only (bitwise).
            let visible_margins: Vec<f64> = series
                .samples
                .iter()
                .filter(|s| s.above_min_elevation)
                .map(|s| s.breakdown.margin_db)
                .collect();
            let min = visible_margins
                .iter()
                .cloned()
                .fold(f64::INFINITY, f64::min);
            let max = visible_margins
                .iter()
                .cloned()
                .fold(f64::NEG_INFINITY, f64::max);
            assert_eq!(
                result
                    .min_margin_db()
                    .expect("visible samples exist")
                    .to_bits(),
                min.to_bits()
            );
            assert_eq!(
                result
                    .max_margin_db()
                    .expect("visible samples exist")
                    .to_bits(),
                max.to_bits()
            );
        });
    }

    /// Modem-present series: the modcod list mirrors the samples and the
    /// achieved-rate channel round-trips bitwise.
    #[test]
    fn link_budget_result_exports_modem_channels_when_present() {
        let mut series = synthetic_series();
        for (i, sample) in series.samples.iter_mut().enumerate() {
            sample.selected_modcod = Some("dvbs2-qpsk-1/2");
            sample.achieved_info_rate_bps = Some(1.0e6 + i as f64);
        }
        let result = CommsLinkBudgetResult::from_core(series.clone());

        Python::initialize();
        Python::attach(|py| {
            let modcods = result.selected_modcod().expect("modem present");
            assert_eq!(
                modcods,
                vec![
                    Some("dvbs2-qpsk-1/2".to_string()),
                    Some("dvbs2-qpsk-1/2".to_string()),
                    Some("dvbs2-qpsk-1/2".to_string()),
                ]
            );
            let rates = result.achieved_info_rate_bps(py).expect("modem present");
            let rates = rates.readonly();
            let expected: Vec<f64> = series
                .samples
                .iter()
                .map(|s| s.achieved_info_rate_bps.expect("set above"))
                .collect();
            assert_bits_eq(
                rates.as_slice().expect("contiguous"),
                &expected,
                "achieved_info_rate_bps",
            );
        });
    }

    /// A no-above-mask pass has a `None` margin summary (mirroring the
    /// transport `build_link_budget_output` null semantics).
    #[test]
    fn link_budget_result_margin_summary_none_when_never_visible() {
        let mut series = synthetic_series();
        for sample in &mut series.samples {
            sample.above_min_elevation = false;
        }
        let result = CommsLinkBudgetResult::from_core(series);
        assert!(result.min_margin_db().is_none());
        assert!(result.max_margin_db().is_none());
        assert_eq!(result.visible_sample_count(), 0);
    }

    /// Build a minimal valid `CommsSimulationResponse` with the C7 power
    /// group either absent (empty channels) or present.
    fn simulation_response(with_power: bool) -> CommsSimulationResponse {
        let n = 3;
        let telemetry = CommsTelemetry {
            times_s: vec![0.0, 10.0, 20.0],
            capacity_bits: 1.0e9,
            direction: FlowDirection::Downlink,
            recorder_fill_bits: vec![0.0, 1.0e6, 2.0e6],
            generation_rate_bps: vec![1.0e5; n],
            downlink_rate_bps: vec![0.0, 5.0e5, 5.0e5],
            margin_db: vec![-1.0, 2.0, 3.0],
            link_closed: vec![false, true, true],
            cumulative_generated_bits: vec![0.0, 1.0e6, 2.0e6],
            cumulative_downlinked_bits: vec![0.0, 0.0, 1.0e6],
            cumulative_dropped_bits: vec![0.0; n],
            battery_wh: if with_power {
                vec![100.0, 99.0, 98.0]
            } else {
                Vec::new()
            },
            solar_input_w: if with_power {
                vec![0.0, 50.0, 60.0]
            } else {
                Vec::new()
            },
            load_w: if with_power {
                vec![10.0, 30.0, 30.0]
            } else {
                Vec::new()
            },
            transmit_gated: if with_power {
                vec![false, false, true]
            } else {
                Vec::new()
            },
            transmit_gate_events: Vec::new(),
        };
        CommsSimulationResponse {
            telemetry,
            windows: Vec::new(),
            summary: CommsSimulationSummary {
                total_generated_bits: 2.0e6,
                total_downlinked_bits: 1.0e6,
                total_dropped_bits: 0.0,
                peak_fill_bits: 2.0e6,
                final_fill_bits: 2.0e6,
                pass_count: 1,
                sample_count: n,
            },
        }
    }

    /// MILESTONE KEY TEST (empty-means-absent): power channels EMPTY
    /// return `None`; present channels return numpy arrays.
    #[test]
    fn simulation_result_power_channels_none_when_absent() {
        Python::initialize();
        Python::attach(|py| {
            let absent = CommsSimulationResult::from_core(simulation_response(false));
            assert!(absent.battery_wh(py).is_none());
            assert!(absent.solar_input_w(py).is_none());
            assert!(absent.load_w(py).is_none());
            assert!(absent.transmit_gated(py).is_none());
            assert!(absent.transmit_gate_events().is_empty());

            let present = CommsSimulationResult::from_core(simulation_response(true));
            let battery = present.battery_wh(py).expect("power group present");
            let battery = battery.readonly();
            assert_bits_eq(
                battery.as_slice().expect("contiguous"),
                &[100.0, 99.0, 98.0],
                "battery_wh",
            );
            assert!(present.solar_input_w(py).is_some());
            assert!(present.load_w(py).is_some());
            let gated = present.transmit_gated(py).expect("power group present");
            let gated = gated.readonly();
            assert_eq!(gated.as_slice().expect("contiguous"), &[false, false, true]);

            // Required channels and summary scalars round-trip. FROZEN
            // python name: the absolute-TDB time channel is `times_et_s`
            // (matching the sibling result classes; the core telemetry
            // field keeps its internal `times_s` name).
            let times = present.times_et_s(py);
            let times = times.readonly();
            assert_bits_eq(
                times.as_slice().expect("contiguous"),
                &[0.0, 10.0, 20.0],
                "times_et_s",
            );
            assert_eq!(present.capacity_bits(), 1.0e9);
            assert_eq!(present.pass_count(), 1);
            assert_eq!(present.sample_count(), 3);
            assert_eq!(present.total_generated_bits(), 2.0e6);
            assert_eq!(present.total_downlinked_bits(), 1.0e6);
            assert_eq!(present.total_dropped_bits(), 0.0);
            assert_eq!(present.peak_fill_bits(), 2.0e6);
            assert_eq!(present.final_fill_bits(), 2.0e6);
        });
    }
}
