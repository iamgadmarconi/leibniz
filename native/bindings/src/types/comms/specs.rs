//! Comms argument DTOs (C10): spec classes wrapping the core
//! comms/mission types.
//!
//! Every class here is an argument DTO (`#[pyclass(from_py_object)]`)
//! with a `pub(crate)` field wrapping the corresponding `native_core`
//! type. Python names and constructor signatures are FROZEN; every
//! constructor delegates validation to the core validated constructor
//! (never duplicated here) and maps `LeibnizError` via `to_py_err`;
//! string enums parse lowercase with a `PyValueError` listing every
//! accepted value. Degrees at the python boundary, radians in core.

use std::sync::Arc;

use native_core::{
    analysis::adcs::{AttitudeSource, TelemetryAttitudeSource},
    comms::{
        CommsInputBudget, GainPattern as CoreGainPattern, GroundTerminalSpec, LinkDirection,
        MAX_GAIN_PATTERN_POINTS, MAX_RF_COMPONENTS_PER_KIND,
    },
    dynamics::trajectory::Trajectory as CoreTrajectory,
    environment::rf::{RainPolarization, RfPropagationConfig},
    mission::comms::{
        AntennaSpec, CommsSubsystem as CoreCommsSubsystem, Polarization, ReceiverNoise,
        ReceiverSpec, TransmitterSpec, TransponderSpec,
    },
};
use numpy::{PyReadonlyArray1, PyReadonlyArray2};
use pyo3::{exceptions::PyValueError, prelude::*};

use crate::{
    support::{deferred_sequence::DeferredSequence, py_errors::to_py_err},
    types::{analysis::coverage::GroundStation, dynamics::trajectory::Trajectory},
};

/// Extract an owned vector only after the caller has applied every relevant
/// core budget to the deferred Python sequence.
fn extract_deferred_items<'py, T>(items: Vec<Py<PyAny>>, py: Python<'py>) -> PyResult<Vec<T>>
where
    T: pyo3::conversion::FromPyObjectOwned<'py>,
{
    items
        .into_iter()
        .map(|item| item.bind(py).extract::<T>().map_err(Into::into))
        .collect()
}

/// Borrow antenna pyclasses to count nested interpolation knots without
/// cloning their retained core specs.
fn deferred_gain_point_counts(antennas: &[Py<PyAny>], py: Python<'_>) -> PyResult<Vec<usize>> {
    antennas
        .iter()
        .map(|item| {
            let antenna = item.bind(py).extract::<PyRef<'_, Antenna>>()?;
            Ok(antenna.spec.pattern().retained_point_count())
        })
        .collect()
}

#[derive(Debug)]
struct DeferredRfChain {
    antennas: Vec<Py<PyAny>>,
    transmitters: Vec<Py<PyAny>>,
    receivers: Vec<Py<PyAny>>,
    transponders: Vec<Py<PyAny>>,
}

/// Validate outer and nested RF-chain shapes before any pyclass is cloned.
fn preflight_deferred_rf_chain(
    antennas: &DeferredSequence,
    transmitters: &DeferredSequence,
    receivers: &DeferredSequence,
    transponders: &DeferredSequence,
    py: Python<'_>,
) -> PyResult<DeferredRfChain> {
    let counts = (
        antennas.len(py)?,
        transmitters.len(py)?,
        receivers.len(py)?,
        transponders.len(py)?,
    );
    let budget = CommsInputBudget;
    // First reject per-kind and aggregate component counts without touching
    // any child object. Only a count-valid antenna list is inspected next.
    budget
        .validate_rf_chain_shape(counts.0, counts.1, counts.2, counts.3, [])
        .map_err(to_py_err)?;
    let items = DeferredRfChain {
        antennas: antennas.collect_prefix(py, MAX_RF_COMPONENTS_PER_KIND + 1)?,
        transmitters: transmitters.collect_prefix(py, MAX_RF_COMPONENTS_PER_KIND + 1)?,
        receivers: receivers.collect_prefix(py, MAX_RF_COMPONENTS_PER_KIND + 1)?,
        transponders: transponders.collect_prefix(py, MAX_RF_COMPONENTS_PER_KIND + 1)?,
    };
    let actual_counts = (
        items.antennas.len(),
        items.transmitters.len(),
        items.receivers.len(),
        items.transponders.len(),
    );
    budget
        .validate_rf_chain_shape(
            actual_counts.0,
            actual_counts.1,
            actual_counts.2,
            actual_counts.3,
            [],
        )
        .map_err(to_py_err)?;
    let gain_point_counts = deferred_gain_point_counts(&items.antennas, py)?;
    budget
        .validate_rf_chain_shape(
            actual_counts.0,
            actual_counts.1,
            actual_counts.2,
            actual_counts.3,
            gain_point_counts,
        )
        .map_err(to_py_err)?;
    Ok(items)
}

/// Parse a python polarization string into the closed core enum.
fn parse_polarization(s: &str) -> PyResult<Polarization> {
    match s.to_ascii_lowercase().as_str() {
        "rhcp" => Ok(Polarization::Rhcp),
        "lhcp" => Ok(Polarization::Lhcp),
        "linear" => Ok(Polarization::Linear),
        other => Err(PyValueError::new_err(format!(
            "unknown polarization '{other}'; expected 'rhcp', 'lhcp', or 'linear'"
        ))),
    }
}

/// Parse a python link-direction string into the closed core enum
/// (FROZEN: uplink = ground to space, downlink = space to ground).
fn parse_direction(s: &str) -> PyResult<LinkDirection> {
    match s.to_ascii_lowercase().as_str() {
        "uplink" => Ok(LinkDirection::Uplink),
        "downlink" => Ok(LinkDirection::Downlink),
        other => Err(PyValueError::new_err(format!(
            "unknown link direction '{other}'; expected 'uplink' or 'downlink'"
        ))),
    }
}

/// Parse a python rain-polarization string into the closed core enum.
fn parse_rain_polarization(s: &str) -> PyResult<RainPolarization> {
    match s.to_ascii_lowercase().as_str() {
        "horizontal" => Ok(RainPolarization::Horizontal),
        "vertical" => Ok(RainPolarization::Vertical),
        "circular" => Ok(RainPolarization::Circular),
        other => Err(PyValueError::new_err(format!(
            "unknown rain_polarization '{other}'; expected 'horizontal', 'vertical', or \
             'circular'"
        ))),
    }
}

/// Antenna gain pattern (FROZEN contract: wraps the single-home core
/// `comms::GainPattern`; python constructors take DEGREES, core stores
/// radians).
#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct GainPattern {
    pub(crate) inner: CoreGainPattern,
}

impl GainPattern {
    /// Wrap a core pattern after delegating to its own validation
    /// (single validation source: never duplicated here).
    fn validated(inner: CoreGainPattern) -> PyResult<Self> {
        inner.validate().map_err(to_py_err)?;
        Ok(Self { inner })
    }

    fn tabulated_from_points(points: Vec<(f64, f64)>) -> PyResult<Self> {
        Self::validated(CoreGainPattern::Tabulated {
            points: points
                .into_iter()
                .map(|(off_boresight_deg, gain_dbi)| (off_boresight_deg.to_radians(), gain_dbi))
                .collect(),
        })
    }
}

#[pymethods]
impl GainPattern {
    /// Unit gain (0 dBi) in all directions.
    #[staticmethod]
    fn isotropic() -> PyResult<Self> {
        Self::validated(CoreGainPattern::Isotropic)
    }

    /// Gaussian main lobe: -3 dB at half the half-power beamwidth
    /// (degrees at the python boundary, radians in core).
    #[staticmethod]
    fn gaussian(peak_gain_dbi: f64, half_power_beamwidth_deg: f64) -> PyResult<Self> {
        Self::validated(CoreGainPattern::Gaussian {
            peak_gain_dbi,
            half_power_beamwidth_rad: half_power_beamwidth_deg.to_radians(),
        })
    }

    /// Parabolic reflector from diameter and aperture efficiency.
    #[staticmethod]
    fn parabolic(diameter_m: f64, aperture_efficiency: f64) -> PyResult<Self> {
        Self::validated(CoreGainPattern::Parabolic {
            diameter_m,
            aperture_efficiency,
        })
    }

    /// Tabulated `(off_boresight_deg, gain_dbi)` sample points (degrees
    /// at the python boundary; converted to radians for core, which
    /// requires the table to start at 0 deg, be strictly increasing, and
    /// cover to at least 180 deg).
    #[staticmethod]
    fn tabulated(py: Python<'_>, points: DeferredSequence) -> PyResult<Self> {
        CommsInputBudget
            .validate_gain_pattern_points(points.len(py)?)
            .map_err(to_py_err)?;
        let points = points.collect_prefix(py, MAX_GAIN_PATTERN_POINTS + 1)?;
        CommsInputBudget
            .validate_gain_pattern_points(points.len())
            .map_err(to_py_err)?;
        Self::tabulated_from_points(extract_deferred_items(points, py)?)
    }

    fn __repr__(&self) -> String {
        format!("GainPattern({:?})", self.inner)
    }
}

/// Body-mounted antenna (FROZEN antenna frame: `{position_b (m),
/// boresight_b, reference_b}` body-frame vectors, axes orthogonal unit
/// vectors; wraps `native_core::mission::comms::AntennaSpec`).
#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct Antenna {
    pub(crate) spec: AntennaSpec,
}

#[pymethods]
impl Antenna {
    #[new]
    #[pyo3(signature = (name, boresight_b, reference_b, pattern, polarization, position_b = [0.0, 0.0, 0.0]))]
    fn new(
        name: String,
        boresight_b: [f64; 3],
        reference_b: [f64; 3],
        pattern: GainPattern,
        polarization: &str,
        position_b: [f64; 3],
    ) -> PyResult<Self> {
        let polarization = parse_polarization(polarization)?;
        AntennaSpec::new(
            name,
            position_b,
            boresight_b,
            reference_b,
            pattern.inner,
            polarization,
        )
        .map(|spec| Self { spec })
        .map_err(to_py_err)
    }

    fn __repr__(&self) -> String {
        format!("Antenna('{}')", self.spec.name())
    }
}

/// RF transmitter chain feeding a named antenna (wraps
/// `native_core::mission::comms::TransmitterSpec`; frequency Hz, power W,
/// losses dB per the frozen unit discipline).
#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct Transmitter {
    pub(crate) spec: TransmitterSpec,
}

#[pymethods]
impl Transmitter {
    #[new]
    #[pyo3(signature = (name, frequency_hz, rf_power_w, antenna, line_loss_db = 0.0))]
    fn new(
        name: String,
        frequency_hz: f64,
        rf_power_w: f64,
        antenna: String,
        line_loss_db: f64,
    ) -> PyResult<Self> {
        TransmitterSpec::new(name, frequency_hz, rf_power_w, line_loss_db, antenna)
            .map(|spec| Self { spec })
            .map_err(to_py_err)
    }

    fn __repr__(&self) -> String {
        format!(
            "Transmitter('{}', {} Hz)",
            self.spec.name(),
            self.spec.frequency_hz()
        )
    }
}

/// RF receiver chain fed by a named antenna (wraps
/// `native_core::mission::comms::ReceiverSpec`; exactly one of the two
/// keyword-only noise figures must be given: system noise temperature K
/// or composite G/T dB/K).
#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct Receiver {
    pub(crate) spec: ReceiverSpec,
}

#[pymethods]
impl Receiver {
    #[new]
    #[pyo3(signature = (name, antenna, *, system_noise_temperature_k = None, g_over_t_db_k = None, line_loss_db = 0.0))]
    fn new(
        name: String,
        antenna: String,
        system_noise_temperature_k: Option<f64>,
        g_over_t_db_k: Option<f64>,
        line_loss_db: f64,
    ) -> PyResult<Self> {
        let noise = match (system_noise_temperature_k, g_over_t_db_k) {
            (Some(temp_k), None) => ReceiverNoise::SystemNoiseTemperature { temp_k },
            (None, Some(g_over_t_db_k)) => ReceiverNoise::GOverT { g_over_t_db_k },
            _ => {
                return Err(PyValueError::new_err(
                    "exactly one of 'system_noise_temperature_k' and 'g_over_t_db_k' must \
                     be provided",
                ));
            }
        };
        ReceiverSpec::new(name, antenna, noise, line_loss_db)
            .map(|spec| Self { spec })
            .map_err(to_py_err)
    }

    fn __repr__(&self) -> String {
        format!("Receiver('{}')", self.spec.name())
    }
}

/// Transparent (bent-pipe) transponder between two named antennas (wraps
/// `native_core::mission::comms::TransponderSpec`; the C5 relay model).
#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct Transponder {
    pub(crate) spec: TransponderSpec,
}

#[pymethods]
impl Transponder {
    #[new]
    #[pyo3(signature = (name, receive_antenna, transmit_antenna, translation_frequency_hz = 0.0, gain_db = 0.0))]
    fn new(
        name: String,
        receive_antenna: String,
        transmit_antenna: String,
        translation_frequency_hz: f64,
        gain_db: f64,
    ) -> PyResult<Self> {
        TransponderSpec::new(
            name,
            receive_antenna,
            transmit_antenna,
            translation_frequency_hz,
            gain_db,
        )
        .map(|spec| Self { spec })
        .map_err(to_py_err)
    }

    fn __repr__(&self) -> String {
        format!("Transponder('{}')", self.spec.name())
    }
}

/// Spacecraft RF chain (wraps
/// `native_core::mission::comms::CommsSubsystem`; name-unique elements
/// with antenna name cross-references, the single-home RF hardware spec).
#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct CommsSubsystem {
    pub(crate) spec: CoreCommsSubsystem,
}

#[pymethods]
impl CommsSubsystem {
    #[new]
    #[pyo3(signature = (antennas = DeferredSequence::default(), transmitters = DeferredSequence::default(), receivers = DeferredSequence::default(), transponders = DeferredSequence::default()))]
    fn new(
        py: Python<'_>,
        antennas: DeferredSequence,
        transmitters: DeferredSequence,
        receivers: DeferredSequence,
        transponders: DeferredSequence,
    ) -> PyResult<Self> {
        let items =
            preflight_deferred_rf_chain(&antennas, &transmitters, &receivers, &transponders, py)?;
        let antennas = extract_deferred_items::<Antenna>(items.antennas, py)?;
        let transmitters = extract_deferred_items::<Transmitter>(items.transmitters, py)?;
        let receivers = extract_deferred_items::<Receiver>(items.receivers, py)?;
        let transponders = extract_deferred_items::<Transponder>(items.transponders, py)?;
        CoreCommsSubsystem::new()
            .with_antennas(antennas.into_iter().map(|a| a.spec).collect())
            .and_then(|s| s.with_transmitters(transmitters.into_iter().map(|t| t.spec).collect()))
            .and_then(|s| s.with_receivers(receivers.into_iter().map(|r| r.spec).collect()))
            .and_then(|s| s.with_transponders(transponders.into_iter().map(|t| t.spec).collect()))
            .map(|spec| Self { spec })
            .map_err(to_py_err)
    }

    fn __repr__(&self) -> String {
        format!(
            "CommsSubsystem(antennas={}, transmitters={}, receivers={}, transponders={})",
            self.spec.antennas().len(),
            self.spec.transmitters().len(),
            self.spec.receivers().len(),
            self.spec.transponders().len()
        )
    }
}

/// Ground terminal: station geometry plus RF chain plus C8 scheduling
/// capacity (wraps `native_core::comms::GroundTerminalSpec`; the
/// `station` argument is the existing `GroundStation` class).
#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct GroundTerminal {
    pub(crate) spec: GroundTerminalSpec,
}

#[pymethods]
impl GroundTerminal {
    #[new]
    #[pyo3(signature = (station, antennas = DeferredSequence::default(), transmitters = DeferredSequence::default(), receivers = DeferredSequence::default(), antenna_count = 1, setup_s = 0.0, teardown_s = 0.0))]
    fn new(
        py: Python<'_>,
        station: GroundStation,
        antennas: DeferredSequence,
        transmitters: DeferredSequence,
        receivers: DeferredSequence,
        antenna_count: usize,
        setup_s: f64,
        teardown_s: f64,
    ) -> PyResult<Self> {
        let transponders = DeferredSequence::default();
        let items =
            preflight_deferred_rf_chain(&antennas, &transmitters, &receivers, &transponders, py)?;
        let antennas = extract_deferred_items::<Antenna>(items.antennas, py)?;
        let transmitters = extract_deferred_items::<Transmitter>(items.transmitters, py)?;
        let receivers = extract_deferred_items::<Receiver>(items.receivers, py)?;
        GroundTerminalSpec::new(station.spec)
            .with_antennas(antennas.into_iter().map(|a| a.spec).collect())
            .and_then(|t| t.with_transmitters(transmitters.into_iter().map(|t| t.spec).collect()))
            .and_then(|t| t.with_receivers(receivers.into_iter().map(|r| r.spec).collect()))
            .and_then(|t| t.with_antenna_count(antenna_count))
            .and_then(|t| t.with_setup_teardown_s(setup_s, teardown_s))
            .map(|spec| Self { spec })
            .map_err(to_py_err)
    }

    fn __repr__(&self) -> String {
        format!("GroundTerminal('{}')", self.spec.station().id())
    }
}

/// Link selection: direction, named transmit/receive elements, rate, and
/// requirement (FROZEN: unidirectional — duplex = two selections;
/// `margin_db = achieved - required`).
#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct LinkSelection {
    pub(crate) direction: LinkDirection,
    pub(crate) transmitter: String,
    pub(crate) receiver: String,
    pub(crate) bit_rate_bps: f64,
    pub(crate) required_ebn0_db: f64,
}

#[pymethods]
impl LinkSelection {
    #[new]
    #[pyo3(signature = (direction, transmitter, receiver, bit_rate_bps, required_ebn0_db))]
    fn new(
        direction: &str,
        transmitter: String,
        receiver: String,
        bit_rate_bps: f64,
        required_ebn0_db: f64,
    ) -> PyResult<Self> {
        Ok(Self {
            direction: parse_direction(direction)?,
            transmitter,
            receiver,
            bit_rate_bps,
            required_ebn0_db,
        })
    }

    fn __repr__(&self) -> String {
        format!(
            "LinkSelection('{}', tx='{}', rx='{}', bit_rate_bps={}, required_ebn0_db={})",
            self.direction.as_str(),
            self.transmitter,
            self.receiver,
            self.bit_rate_bps,
            self.required_ebn0_db
        )
    }
}

/// RF propagation model configuration (wraps
/// `native_core::environment::rf::RfPropagationConfig`; `free_space_only`
/// reproduces the free-space chain bit-identically).
#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct RfPropagation {
    pub(crate) inner: RfPropagationConfig,
}

#[pymethods]
impl RfPropagation {
    /// No atmosphere: attenuation exactly 0.0 dB for every input.
    #[staticmethod]
    fn free_space_only() -> Self {
        Self {
            inner: RfPropagationConfig::FreeSpaceOnly,
        }
    }

    /// Analytic gaseous (dry air plus water vapor) plus rain composition.
    /// Delegates numeric-window validation to the core
    /// `RfPropagationConfig::validate` (single validation source), so a
    /// bad field fails HERE at construction, not later inside
    /// `link_budget`/`contacts`/`simulate`.
    #[staticmethod]
    #[pyo3(signature = (water_vapor_density_g_m3 = 7.5, rain_rate_mm_h = 0.0, rain_exceedance_percent = 0.01, rain_height_km = 4.0, rain_polarization = "circular"))]
    fn itu_analytic(
        water_vapor_density_g_m3: f64,
        rain_rate_mm_h: f64,
        rain_exceedance_percent: f64,
        rain_height_km: f64,
        rain_polarization: &str,
    ) -> PyResult<Self> {
        let inner = RfPropagationConfig::ItuAnalytic {
            water_vapor_density_g_m3,
            rain_rate_mm_h,
            rain_exceedance_percent,
            rain_height_km,
            rain_polarization: parse_rain_polarization(rain_polarization)?,
        };
        inner.validate().map_err(to_py_err)?;
        Ok(Self { inner })
    }

    fn __repr__(&self) -> String {
        format!("RfPropagation({:?})", self.inner)
    }
}

/// Sampled attitude telemetry driving the C9 attitude-coupled pointing:
/// `times_s` (numpy 1-D float64, seconds relative to `epoch_et_s`) and
/// `q_bi` (numpy `(n, 4)` float64, FROZEN scalar-first Hamilton
/// `[qw, qx, qy, qz]` BODY-to-INERTIAL quaternions).
///
/// Holds the core `TelemetryAttitudeSource` built via `from_samples`:
/// structural validation (parallel non-empty channels, finite strictly
/// increasing times, finite unit quaternions) is delegated to core.
/// Times are TDB `et` seconds past J2000 once anchored at `epoch_et_s`.
#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct AttitudeTelemetry {
    pub(crate) source: Arc<TelemetryAttitudeSource>,
}

#[pymethods]
impl AttitudeTelemetry {
    #[new]
    #[pyo3(signature = (times_s, q_bi, epoch_et_s = 0.0))]
    fn new(
        times_s: PyReadonlyArray1<'_, f64>,
        q_bi: PyReadonlyArray2<'_, f64>,
        epoch_et_s: f64,
    ) -> PyResult<Self> {
        let quats = q_bi.as_array();
        if quats.ncols() != 4 {
            return Err(PyValueError::new_err(format!(
                "q_bi must have shape (n, 4), got (n, {})",
                quats.ncols()
            )));
        }
        TelemetryAttitudeSource::validate_sample_shape(times_s.as_array().len(), quats.nrows())
            .map_err(to_py_err)?;
        let times: Vec<f64> = times_s.as_array().to_vec();
        let q_bi: Vec<[f64; 4]> = quats
            .outer_iter()
            .map(|row| [row[0], row[1], row[2], row[3]])
            .collect();
        TelemetryAttitudeSource::from_samples(times, q_bi, epoch_et_s)
            .map(|source| Self {
                source: Arc::new(source),
            })
            .map_err(to_py_err)
    }

    fn __repr__(&self) -> String {
        let (start, end) = self.source.time_bounds();
        format!("AttitudeTelemetry(time_bounds_et_s=({start}, {end}))")
    }
}

/// One spacecraft entry of a constellation scheduling request: id,
/// propagated trajectory, RF chain, and scheduling priority (C8 greedy
/// priority order).
#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct ScheduleSpacecraft {
    pub(crate) id: String,
    pub(crate) trajectory: CoreTrajectory,
    pub(crate) comms: CoreCommsSubsystem,
    pub(crate) priority: f64,
}

#[pymethods]
impl ScheduleSpacecraft {
    #[new]
    #[pyo3(signature = (id, trajectory, comms, priority = 0.0))]
    fn new(id: String, trajectory: Trajectory, comms: CommsSubsystem, priority: f64) -> Self {
        Self {
            id,
            trajectory: trajectory.inner,
            comms: comms.spec,
            priority,
        }
    }

    fn __repr__(&self) -> String {
        format!(
            "ScheduleSpacecraft('{}', samples={}, antennas={}, priority={})",
            self.id,
            self.trajectory.times().len(),
            self.comms.antennas().len(),
            self.priority
        )
    }
}

#[cfg(test)]
mod tests {
    use native_core::comms::{
        MAX_GAIN_PATTERN_POINTS, MAX_RF_COMPONENTS_PER_KIND, MAX_RF_COMPONENTS_TOTAL,
    };
    use numpy::{PyArray1, PyArray2};
    use pyo3::prelude::*;

    use super::{
        Antenna, GainPattern, Receiver, RfPropagation, parse_direction, parse_polarization,
        parse_rain_polarization, preflight_deferred_rf_chain,
    };

    fn never_iterate_sequence(
        py: Python<'_>,
        count: usize,
    ) -> crate::support::deferred_sequence::DeferredSequence {
        py.eval(
            &std::ffi::CString::new(format!(
                "type('NeverIterate', (), {{'__len__': lambda self: {count}, \
                 '__iter__': lambda self: (_ for _ in ()).throw(AssertionError('iterated')), \
                 '__getitem__': lambda self, index: (_ for _ in ()).throw(AssertionError('iterated'))}})()"
            ))
            .expect("source must not contain nul"),
            None,
            None,
        )
        .expect("test sequence should build")
        .extract()
        .expect("sequence should defer extraction")
    }

    /// Render a `PyErr` message (requires an attached interpreter).
    fn err_message(py: Python<'_>, err: PyErr) -> String {
        err.value(py).to_string()
    }

    /// MILESTONE KEY TEST (gain-pattern lowering): the gaussian
    /// staticmethod lowers degrees to radians so that the core
    /// `gain_dbi` evaluated at half the HPBW (2.0 deg for a 4.0 deg
    /// beam) is exactly `peak - 3.0` dB (within 1e-12).
    #[test]
    fn gaussian_lowering_hits_minus_3db_at_half_hpbw() {
        let pattern = GainPattern::gaussian(20.0, 4.0).expect("gaussian pattern should validate");
        let gain = pattern
            .inner
            .gain_dbi(2.0_f64.to_radians(), 8.4e9)
            .expect("valid gain evaluation");
        assert!(
            (gain - 17.0).abs() <= 1e-12,
            "gain at half HPBW should be peak - 3.0 dB, got {gain}"
        );
    }

    /// Tabulated points lower degrees to radians point by point (within
    /// 1e-12 rad) and preserve the gains bit-exactly.
    #[test]
    fn tabulated_lowering_converts_degrees_to_radians() {
        let points_deg = [(0.0, 5.0), (90.0, 0.0), (180.0, -10.0)];
        let pattern = GainPattern::tabulated_from_points(points_deg.to_vec())
            .expect("tabulated pattern should validate");
        let native_core::comms::GainPattern::Tabulated { points } = &pattern.inner else {
            panic!("tabulated staticmethod should lower to the Tabulated variant");
        };
        assert_eq!(points.len(), points_deg.len());
        for ((angle_rad, gain), (angle_deg, gain_src)) in points.iter().zip(points_deg.iter()) {
            assert!(
                (angle_rad - angle_deg.to_radians()).abs() <= 1e-12,
                "angle {angle_deg} deg should lower to {} rad, got {angle_rad}",
                angle_deg.to_radians()
            );
            assert_eq!(gain.to_bits(), gain_src.to_bits(), "gain must be untouched");
        }
    }

    #[test]
    fn tabulated_gain_budget_preflights_before_iteration() {
        Python::initialize();
        Python::attach(|py| {
            let error =
                GainPattern::tabulated(py, never_iterate_sequence(py, MAX_GAIN_PATTERN_POINTS + 1))
                    .expect_err("limit + 1 must fail before extraction");
            assert!(error.to_string().contains("supported limit"));
            assert!(!error.to_string().contains("iterated"));

            let error =
                GainPattern::tabulated(py, never_iterate_sequence(py, MAX_GAIN_PATTERN_POINTS))
                    .expect_err("the exact limit should proceed to extraction");
            assert!(error.is_instance_of::<pyo3::exceptions::PyAssertionError>(py));
            assert!(error.to_string().contains("iterated"));
        });
    }

    #[test]
    fn rf_aggregate_budget_preflights_before_child_iteration() {
        Python::initialize();
        Python::attach(|py| {
            let over = (
                never_iterate_sequence(py, 65),
                never_iterate_sequence(py, 64),
                never_iterate_sequence(py, 64),
                never_iterate_sequence(py, 64),
            );
            let error = preflight_deferred_rf_chain(&over.0, &over.1, &over.2, &over.3, py)
                .expect_err("aggregate limit + 1 must fail before child iteration");
            assert!(error.to_string().contains("total component count"));
            assert!(!error.to_string().contains("iterated"));

            let exact_each = MAX_RF_COMPONENTS_TOTAL / 4;
            assert!(exact_each <= MAX_RF_COMPONENTS_PER_KIND);
            let exact = (
                never_iterate_sequence(py, exact_each),
                never_iterate_sequence(py, exact_each),
                never_iterate_sequence(py, exact_each),
                never_iterate_sequence(py, exact_each),
            );
            let error = preflight_deferred_rf_chain(&exact.0, &exact.1, &exact.2, &exact.3, py)
                .expect_err("the exact aggregate limit should proceed to child inspection");
            assert!(error.is_instance_of::<pyo3::exceptions::PyAssertionError>(py));
            assert!(error.to_string().contains("iterated"));
        });
    }

    /// MILESTONE KEY TEST (string-enum rejection): polarization,
    /// direction, and rain_polarization each reject an unknown string
    /// with a `PyValueError` message listing every accepted value.
    #[test]
    fn string_enums_reject_unknown_values_listing_alternatives() {
        Python::initialize();
        Python::attach(|py| {
            let err = parse_polarization("bogus").expect_err("unknown polarization must fail");
            assert!(err.is_instance_of::<pyo3::exceptions::PyValueError>(py));
            let msg = err_message(py, err);
            for accepted in ["rhcp", "lhcp", "linear"] {
                assert!(
                    msg.contains(accepted),
                    "message should list '{accepted}': {msg}"
                );
            }

            let err = parse_direction("sideways").expect_err("unknown direction must fail");
            assert!(err.is_instance_of::<pyo3::exceptions::PyValueError>(py));
            let msg = err_message(py, err);
            for accepted in ["uplink", "downlink"] {
                assert!(
                    msg.contains(accepted),
                    "message should list '{accepted}': {msg}"
                );
            }

            let err = parse_rain_polarization("diagonal")
                .expect_err("unknown rain polarization must fail");
            assert!(err.is_instance_of::<pyo3::exceptions::PyValueError>(py));
            let msg = err_message(py, err);
            for accepted in ["horizontal", "vertical", "circular"] {
                assert!(
                    msg.contains(accepted),
                    "message should list '{accepted}': {msg}"
                );
            }
        });
    }

    /// MILESTONE KEY TEST (noise exclusivity): `Receiver` requires
    /// EXACTLY one of the two noise keywords; zero or two raise a
    /// `PyValueError` naming the exclusivity rule.
    #[test]
    fn receiver_requires_exactly_one_noise_kwarg() {
        Python::initialize();
        Python::attach(|py| {
            let err = Receiver::new("rx".to_string(), "dish".to_string(), None, None, 0.0)
                .expect_err("zero noise kwargs must fail");
            assert!(err.is_instance_of::<pyo3::exceptions::PyValueError>(py));
            let msg = err_message(py, err);
            assert!(
                msg.contains("exactly one")
                    && msg.contains("system_noise_temperature_k")
                    && msg.contains("g_over_t_db_k"),
                "message should name the exclusivity rule: {msg}"
            );

            let err = Receiver::new(
                "rx".to_string(),
                "dish".to_string(),
                Some(150.0),
                Some(30.0),
                0.0,
            )
            .expect_err("two noise kwargs must fail");
            let msg = err_message(py, err);
            assert!(
                msg.contains("exactly one"),
                "message should name the exclusivity rule: {msg}"
            );

            // Exactly one is accepted (both ways).
            assert!(
                Receiver::new("rx".to_string(), "dish".to_string(), Some(150.0), None, 0.0).is_ok()
            );
            assert!(
                Receiver::new("rx".to_string(), "dish".to_string(), None, Some(30.0), 0.0).is_ok()
            );
        });
    }

    /// MILESTONE KEY TEST (constructor delegation): a non-unit
    /// `boresight_b` surfaces the CORE validation message (never a
    /// duplicated bindings-side check).
    #[test]
    fn antenna_surfaces_core_unit_vector_rejection() {
        Python::initialize();
        Python::attach(|py| {
            let pattern = GainPattern::isotropic().expect("isotropic pattern should validate");
            let err = Antenna::new(
                "hga".to_string(),
                [0.0, 0.0, 2.0],
                [1.0, 0.0, 0.0],
                pattern,
                "rhcp",
                [0.0, 0.0, 0.0],
            )
            .expect_err("non-unit boresight must fail");
            let msg = err_message(py, err);
            assert!(
                msg.contains("must be a unit vector"),
                "core unit-vector message expected, got: {msg}"
            );
        });
    }

    /// MILESTONE KEY TEST (constructor delegation): `RfPropagation`
    /// `itu_analytic` delegates to the core
    /// `RfPropagationConfig::validate` — an out-of-window field is
    /// rejected AT CONSTRUCTION with the core message (never deferred to
    /// `link_budget`/`contacts`/`simulate`), per the DTO-family
    /// contract in the module header.
    #[test]
    fn rf_propagation_itu_analytic_delegates_validation_to_core() {
        Python::initialize();
        Python::attach(|py| {
            // Negative rain rate: outside the core [0, 500] mm/h window.
            let err = RfPropagation::itu_analytic(7.5, -3.0, 0.01, 4.0, "circular")
                .expect_err("negative rain_rate_mm_h must fail at construction");
            let msg = err_message(py, err);
            assert!(
                msg.contains("rain_rate_mm_h"),
                "core window message expected, got: {msg}"
            );

            // NaN water vapor density is rejected too.
            let err = RfPropagation::itu_analytic(f64::NAN, 0.0, 0.01, 4.0, "circular")
                .expect_err("NaN water_vapor_density_g_m3 must fail at construction");
            let msg = err_message(py, err);
            assert!(
                msg.contains("water_vapor_density_g_m3"),
                "core window message expected, got: {msg}"
            );

            // The documented defaults construct cleanly.
            assert!(RfPropagation::itu_analytic(7.5, 0.0, 0.01, 4.0, "circular").is_ok());
        });
    }

    /// `AttitudeTelemetry` delegates structural validation to the core
    /// `TelemetryAttitudeSource::from_samples` (parallel-channel and
    /// unit-quaternion rejections carry the core wording).
    #[test]
    fn attitude_telemetry_delegates_validation_to_core() {
        Python::initialize();
        Python::attach(|py| {
            let cls = {
                let module = PyModule::new(py, "_test_comms_specs").expect("module should build");
                module
                    .add_class::<super::AttitudeTelemetry>()
                    .expect("class should register");
                module
                    .getattr("AttitudeTelemetry")
                    .expect("class should be exported")
            };

            // Mismatched channel lengths: the CORE parallel-channel
            // message surfaces through `to_py_err`.
            let times = PyArray1::from_vec(py, vec![0.0, 10.0, 20.0]);
            let quats =
                PyArray2::from_vec2(py, &[vec![1.0, 0.0, 0.0, 0.0], vec![1.0, 0.0, 0.0, 0.0]])
                    .expect("quat rows should allocate");
            let err = cls
                .call1((times, quats))
                .expect_err("mismatched channel lengths must fail");
            let msg = err_message(py, err);
            assert!(
                msg.contains("must be parallel"),
                "core parallel-channel message expected, got: {msg}"
            );

            // A non-unit quaternion: the CORE unit-quaternion message.
            let times = PyArray1::from_vec(py, vec![0.0, 10.0]);
            let quats =
                PyArray2::from_vec2(py, &[vec![1.0, 0.0, 0.0, 0.0], vec![2.0, 0.0, 0.0, 0.0]])
                    .expect("quat rows should allocate");
            let err = cls
                .call1((times, quats))
                .expect_err("non-unit quaternion must fail");
            let msg = err_message(py, err);
            assert!(
                msg.contains("unit quaternion"),
                "core unit-quaternion message expected, got: {msg}"
            );

            // A wrong-shape quaternion array is a bindings-boundary
            // rejection (the (n, 4) shape cannot be delegated).
            let times = PyArray1::from_vec(py, vec![0.0, 10.0]);
            let quats = PyArray2::from_vec2(py, &[vec![1.0, 0.0, 0.0], vec![1.0, 0.0, 0.0]])
                .expect("quat rows should allocate");
            let err = cls
                .call1((times, quats))
                .expect_err("wrong quaternion width must fail");
            let msg = err_message(py, err);
            assert!(
                msg.contains("shape (n, 4)"),
                "shape message expected, got: {msg}"
            );

            // A valid single-axis slew builds and anchors at epoch_et_s.
            let times = PyArray1::from_vec(py, vec![0.0, 10.0]);
            let quats =
                PyArray2::from_vec2(py, &[vec![1.0, 0.0, 0.0, 0.0], vec![0.0, 1.0, 0.0, 0.0]])
                    .expect("quat rows should allocate");
            let telemetry = cls
                .call1((times, quats, 100.0))
                .expect("valid telemetry should build");
            let repr: String = telemetry
                .repr()
                .expect("repr should render")
                .extract()
                .expect("repr should be a string");
            assert!(
                repr.contains("(100, 110)"),
                "repr should carry the absolute time bounds, got: {repr}"
            );
        });
    }
}
