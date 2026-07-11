//! Power result DTO (P8; owner: package `p8-bindings`): the frozen
//! (`#[pyclass(frozen)]`) result class wrapping the core power
//! telemetry, built via `pub(crate) from_core` and consumed by
//! `crate::modules::power::compute`.
//!
//! FROZEN conventions carried by every getter here:
//! - units: power W, battery energy Wh, voltage V, current A; time is
//!   absolute TDB `et` seconds past J2000; NO conversions on the
//!   result side — core units pass through unchanged;
//! - SoC in [0,1] over FULL capacity; battery current positive =
//!   CHARGING;
//! - per-sample channels export as numpy float64 1-D arrays (bool
//!   channels as numpy bool arrays), parallel to the time channel;
//! - the `EnergyBalance` tier carries `None` electrical channels
//!   (core empty-means-absent group -> `None`, never an empty array);
//! - load-channel names are the FROZEN P5 set (`base` / `modes` /
//!   `comms:x` / `payload:y`).

use native_core::analysis::power::{
    EclipseStats, EnergyShare, MinSoc, PowerTelemetry, battery_throughput_fec, dod_margin, min_soc,
    per_source_energy_shares, worst_eclipse,
};
use numpy::PyArray1;
use pyo3::{exceptions::PyValueError, prelude::*};

use crate::support::py_errors::to_py_err;

/// Collect one per-sample f64 channel into a numpy float64 array.
fn f64_array<'py>(py: Python<'py>, values: Vec<f64>) -> Bound<'py, PyArray1<f64>> {
    PyArray1::from_vec(py, values)
}

/// Collect one per-sample bool channel into a numpy bool array.
fn bool_array<'py>(py: Python<'py>, values: Vec<bool>) -> Bound<'py, PyArray1<bool>> {
    PyArray1::from_vec(py, values)
}

/// Power simulation result: the full telemetry channel set plus the P6
/// summary metrics, computed once at construction.
#[pyclass(frozen, skip_from_py_object)]
pub struct PowerSimulationResult {
    /// Full per-sample telemetry (core single home
    /// `analysis::power::PowerTelemetry`).
    pub(crate) telemetry: PowerTelemetry,
    /// Minimum state of charge over the march (SoC in [0,1] over FULL
    /// capacity).
    pub(crate) min_soc: MinSoc,
    /// Margin between the minimum SoC and the usable floor
    /// `soc_floor = 1 - depth_of_discharge_limit`.
    pub(crate) dod_margin: f64,
    /// Battery throughput in full equivalent cycles.
    pub(crate) battery_throughput_fec: f64,
    /// Worst-eclipse statistics, `None` when the span never enters
    /// shadow.
    pub(crate) worst_eclipse: Option<EclipseStats>,
    /// Per-source consumed-energy shares (FROZEN channel names `base` /
    /// `modes` / `comms:x` / `payload:y`).
    pub(crate) energy_shares: Vec<EnergyShare>,
}

impl PowerSimulationResult {
    /// Wrap the core telemetry and compute+cache the P6 metrics.
    ///
    /// `soc_floor` is the caller-derived usable floor (single home
    /// `BatterySpec::soc_floor` — never re-derived here); metric errors
    /// map via `to_py_err`.
    pub(crate) fn from_core(telemetry: PowerTelemetry, soc_floor: f64) -> PyResult<Self> {
        let min_soc = min_soc(&telemetry).map_err(to_py_err)?;
        let dod_margin = dod_margin(&telemetry, soc_floor).map_err(to_py_err)?;
        let battery_throughput_fec = battery_throughput_fec(&telemetry).map_err(to_py_err)?;
        let worst_eclipse = worst_eclipse(&telemetry).map_err(to_py_err)?;
        let energy_shares = per_source_energy_shares(&telemetry).map_err(to_py_err)?;
        Ok(Self {
            telemetry,
            min_soc,
            dod_margin,
            battery_throughput_fec,
            worst_eclipse,
            energy_shares,
        })
    }

    /// Export one OPTIONAL electrical channel (the core
    /// empty-Vec-means-absent convention, `PowerTelemetry` rule 3):
    /// `None` when absent, never an empty array.
    fn optional_channel<'py>(
        &self,
        py: Python<'py>,
        channel: &[f64],
    ) -> Option<Bound<'py, PyArray1<f64>>> {
        if channel.is_empty() {
            None
        } else {
            Some(f64_array(py, channel.to_vec()))
        }
    }
}

#[pymethods]
impl PowerSimulationResult {
    /// Sample epochs, absolute TDB `et` seconds past J2000 (numpy).
    #[getter]
    fn times_et_s<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        f64_array(py, self.telemetry.times_s.clone())
    }

    /// Delivered solar-array power, W (numpy).
    #[getter]
    fn array_p_w<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        f64_array(py, self.telemetry.array_p_w.clone())
    }

    /// Solar power incident on the array (pre-conversion), W (numpy).
    #[getter]
    fn solar_incident_w<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        f64_array(py, self.telemetry.solar_incident_w.clone())
    }

    /// Total SERVED load power, W (numpy).
    #[getter]
    fn load_p_w<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        f64_array(py, self.telemetry.load_p_w.clone())
    }

    /// Battery state of charge in [0,1] over FULL capacity (numpy).
    #[getter]
    fn soc<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        f64_array(py, self.telemetry.soc.clone())
    }

    /// Visible-sun fraction nu in [0,1] (1 fully lit, 0 umbra) (numpy).
    #[getter]
    fn shadow_fraction<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        f64_array(py, self.telemetry.shadow_fraction.clone())
    }

    /// Array incidence factor in [0,1] (numpy).
    #[getter]
    fn incidence<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        f64_array(py, self.telemetry.incidence.clone())
    }

    /// Per-sample load-shed flags (decision at step START, ZOH)
    /// (numpy bool).
    #[getter]
    fn shed<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<bool>> {
        bool_array(py, self.telemetry.shed.clone())
    }

    /// Battery terminal voltage, V (numpy), or `None` when the
    /// electrical group is absent (`EnergyBalance` tier).
    #[getter]
    fn battery_v<'py>(&self, py: Python<'py>) -> Option<Bound<'py, PyArray1<f64>>> {
        self.optional_channel(py, &self.telemetry.battery_v)
    }

    /// Battery current, A, positive = CHARGING (numpy), or `None` when
    /// the electrical group is absent (`EnergyBalance` tier).
    #[getter]
    fn battery_i_a<'py>(&self, py: Python<'py>) -> Option<Bound<'py, PyArray1<f64>>> {
        self.optional_channel(py, &self.telemetry.battery_i_a)
    }

    /// Bus voltage, V (numpy), or `None` when the electrical group is
    /// absent (`EnergyBalance` tier).
    #[getter]
    fn bus_v<'py>(&self, py: Python<'py>) -> Option<Bound<'py, PyArray1<f64>>> {
        self.optional_channel(py, &self.telemetry.bus_v)
    }

    /// Shunt-dissipated power, W (numpy), or `None` when the electrical
    /// group is absent (`EnergyBalance` tier).
    #[getter]
    fn shunt_p_w<'py>(&self, py: Python<'py>) -> Option<Bound<'py, PyArray1<f64>>> {
        self.optional_channel(py, &self.telemetry.shunt_p_w)
    }

    /// P9 array degradation factor (dimensionless multiplier in (0,1],
    /// evaluated at step START; numpy), or `None` when the run carried
    /// no degradation spec (the empty-Vec-means-absent P9 group).
    #[getter]
    fn array_degradation_factor<'py>(&self, py: Python<'py>) -> Option<Bound<'py, PyArray1<f64>>> {
        self.optional_channel(py, &self.telemetry.array_degradation_factor)
    }

    /// P9 combined battery capacity factor (dimensionless multiplier
    /// in (0,1], evaluated at step START; numpy), or `None` when the
    /// run carried no degradation spec.
    #[getter]
    fn battery_capacity_factor<'py>(&self, py: Python<'py>) -> Option<Bound<'py, PyArray1<f64>>> {
        self.optional_channel(py, &self.telemetry.battery_capacity_factor)
    }

    /// P9 accumulated full-equivalent-cycle count at step START
    /// (non-decreasing; `battery_fec[0]` is the configured
    /// `initial_fec`; numpy), or `None` when the run carried no
    /// degradation spec.
    #[getter]
    fn battery_fec<'py>(&self, py: Python<'py>) -> Option<Bound<'py, PyArray1<f64>>> {
        self.optional_channel(py, &self.telemetry.battery_fec)
    }

    /// Maximal contiguous shed intervals as `(start_et_s, end_et_s)`
    /// tuples (grid-quantized, absolute TDB `et` seconds).
    #[getter]
    fn shed_events(&self) -> Vec<(f64, f64)> {
        self.telemetry
            .shed_events
            .iter()
            .map(|event| (event.start_et_s, event.end_et_s))
            .collect()
    }

    /// Load-channel names in declaration order (FROZEN P5 names:
    /// `base` / `modes` / `comms:x` / `payload:y`).
    #[getter]
    fn load_channel_names(&self) -> Vec<String> {
        self.telemetry
            .load_channels
            .iter()
            .map(|channel| channel.name.clone())
            .collect()
    }

    /// Per-sample REQUESTED load of the named channel, W (numpy);
    /// an unknown name raises `ValueError` naming it.
    fn load_channel<'py>(
        &self,
        py: Python<'py>,
        name: &str,
    ) -> PyResult<Bound<'py, PyArray1<f64>>> {
        self.telemetry
            .load_channels
            .iter()
            .find(|channel| channel.name == name)
            .map(|channel| f64_array(py, channel.power_w.clone()))
            .ok_or_else(|| {
                PyValueError::new_err(format!(
                    "unknown load channel '{name}'; available channels: {:?}",
                    self.telemetry
                        .load_channels
                        .iter()
                        .map(|channel| channel.name.as_str())
                        .collect::<Vec<_>>()
                ))
            })
    }

    /// Minimum SoC over the march, in [0,1] over FULL capacity.
    #[getter]
    fn min_soc(&self) -> f64 {
        self.min_soc.soc
    }

    /// Epoch of the minimum SoC, absolute TDB `et` seconds past J2000.
    #[getter]
    fn min_soc_epoch_et_s(&self) -> f64 {
        self.min_soc.epoch_et_s
    }

    /// Sample index of the minimum SoC.
    #[getter]
    fn min_soc_sample_index(&self) -> usize {
        self.min_soc.sample_index
    }

    /// Margin between the minimum SoC and the usable floor
    /// `soc_floor = 1 - depth_of_discharge_limit`.
    #[getter]
    fn dod_margin(&self) -> f64 {
        self.dod_margin
    }

    /// Battery throughput in full equivalent cycles.
    #[getter]
    fn battery_throughput_fec(&self) -> f64 {
        self.battery_throughput_fec
    }

    /// Number of distinct eclipse intervals over the span (0 when the
    /// span never enters shadow).
    #[getter]
    fn eclipse_count(&self) -> usize {
        self.worst_eclipse.map_or(0, |stats| stats.count)
    }

    /// Worst-eclipse duration, s; `None` when the span has no eclipse.
    #[getter]
    fn worst_eclipse_duration_s(&self) -> Option<f64> {
        self.worst_eclipse.map(|stats| stats.worst_duration_s)
    }

    /// Worst-eclipse peak depth (`1 - shadow_fraction`) in [0,1];
    /// `None` when the span has no eclipse.
    #[getter]
    fn worst_eclipse_depth(&self) -> Option<f64> {
        self.worst_eclipse.map(|stats| stats.worst_depth)
    }

    /// Worst-eclipse start epoch, absolute TDB `et` seconds past J2000;
    /// `None` when the span has no eclipse.
    #[getter]
    fn worst_eclipse_start_et_s(&self) -> Option<f64> {
        self.worst_eclipse.map(|stats| stats.worst_start_et_s)
    }

    /// Worst-eclipse end epoch, absolute TDB `et` seconds past J2000;
    /// `None` when the span has no eclipse.
    #[getter]
    fn worst_eclipse_end_et_s(&self) -> Option<f64> {
        self.worst_eclipse.map(|stats| stats.worst_end_et_s)
    }

    /// Per-source consumed-energy shares as `(name, energy_wh,
    /// fraction)` tuples, in channel declaration order.
    #[getter]
    fn energy_shares(&self) -> Vec<(String, f64, f64)> {
        self.energy_shares
            .iter()
            .map(|share| (share.name.clone(), share.energy_wh, share.fraction))
            .collect()
    }

    /// Number of march samples.
    #[getter]
    fn sample_count(&self) -> usize {
        self.telemetry.times_s.len()
    }

    fn __repr__(&self) -> String {
        format!(
            "PowerSimulationResult(sample_count={}, min_soc={})",
            self.telemetry.times_s.len(),
            self.min_soc.soc
        )
    }
}

#[cfg(test)]
mod tests {
    use native_core::analysis::power::{
        PowerLoadChannel, PowerTelemetry, battery_throughput_fec, dod_margin, min_soc,
        per_source_energy_shares, worst_eclipse,
    };
    use numpy::PyArrayMethods;
    use pyo3::prelude::*;

    use super::PowerSimulationResult;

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

    /// Hand-built 3-sample EnergyBalance-tier telemetry: the electrical
    /// group ABSENT (all four channels empty), two load channels, one
    /// eclipsed sample.
    fn telemetry() -> PowerTelemetry {
        PowerTelemetry {
            times_s: vec![1000.0, 1010.0, 1020.0],
            soc: vec![1.0, 0.75, 0.5],
            battery_v: vec![],
            battery_i_a: vec![],
            bus_v: vec![],
            shunt_p_w: vec![],
            array_p_w: vec![120.0, 0.0, 60.0],
            solar_incident_w: vec![400.0, 0.0, 200.0],
            load_p_w: vec![30.0, 30.0, 30.0],
            load_channels: vec![
                PowerLoadChannel {
                    name: "base".to_string(),
                    power_w: vec![10.0, 10.0, 10.0],
                },
                PowerLoadChannel {
                    name: "comms:tx-x".to_string(),
                    power_w: vec![20.0, 20.0, 20.0],
                },
            ],
            shadow_fraction: vec![1.0, 0.0, 1.0],
            incidence: vec![1.0, 0.5, 1.0],
            shed: vec![false, true, false],
            shed_events: vec![],
            // OPTIONAL P9 degradation group absent
            // (empty-Vec-means-absent).
            array_degradation_factor: vec![],
            battery_capacity_factor: vec![],
            battery_fec: vec![],
        }
    }

    /// MILESTONE KEY TEST (P8 result mapping): the electrical-absent
    /// group maps to `None` getters, every channel round-trips bitwise,
    /// and the cached metric scalars equal direct metric calls exactly
    /// (`to_bits` 0).
    #[test]
    fn result_from_core_maps_channels_and_none_electrical_group() {
        let telemetry = telemetry();
        let soc_floor = 0.2;
        let result = PowerSimulationResult::from_core(telemetry.clone(), soc_floor)
            .expect("result should build");

        Python::initialize();
        Python::attach(|py| {
            // Electrical group absent -> None (never an empty array).
            assert!(result.battery_v(py).is_none(), "battery_v should be None");
            assert!(
                result.battery_i_a(py).is_none(),
                "battery_i_a should be None"
            );
            assert!(result.bus_v(py).is_none(), "bus_v should be None");
            assert!(result.shunt_p_w(py).is_none(), "shunt_p_w should be None");

            // P9 degradation group absent -> None (never an empty
            // array), mirroring the electrical group exactly.
            assert!(
                result.array_degradation_factor(py).is_none(),
                "array_degradation_factor should be None"
            );
            assert!(
                result.battery_capacity_factor(py).is_none(),
                "battery_capacity_factor should be None"
            );
            assert!(
                result.battery_fec(py).is_none(),
                "battery_fec should be None"
            );

            // Required channels round-trip EXACTLY.
            let check = |name: &str, expected: &[f64], actual: Bound<'_, numpy::PyArray1<f64>>| {
                let readonly = actual.readonly();
                let slice = readonly.as_slice().expect("channel should be contiguous");
                assert_bits_eq(slice, expected, name);
            };
            check("times_et_s", &telemetry.times_s, result.times_et_s(py));
            check("array_p_w", &telemetry.array_p_w, result.array_p_w(py));
            check(
                "solar_incident_w",
                &telemetry.solar_incident_w,
                result.solar_incident_w(py),
            );
            check("load_p_w", &telemetry.load_p_w, result.load_p_w(py));
            check("soc", &telemetry.soc, result.soc(py));
            check(
                "shadow_fraction",
                &telemetry.shadow_fraction,
                result.shadow_fraction(py),
            );
            check("incidence", &telemetry.incidence, result.incidence(py));
            {
                let shed = result.shed(py);
                let readonly = shed.readonly();
                let slice = readonly.as_slice().expect("shed should be contiguous");
                assert_eq!(slice, telemetry.shed.as_slice(), "shed flags");
            }

            // Load channels round-trip exactly, by name.
            assert_eq!(
                result.load_channel_names(),
                vec!["base".to_string(), "comms:tx-x".to_string()]
            );
            for channel in &telemetry.load_channels {
                let actual = result
                    .load_channel(py, &channel.name)
                    .expect("known channel should resolve");
                let readonly = actual.readonly();
                let slice = readonly.as_slice().expect("channel should be contiguous");
                assert_bits_eq(slice, &channel.power_w, &channel.name);
            }
            // Unknown channel names the offender.
            let err = result
                .load_channel(py, "payload:cam")
                .expect_err("unknown channel should reject");
            let message = err.value(py).to_string();
            assert!(
                message.contains("payload:cam"),
                "error '{message}' should name the unknown channel"
            );

            // Metric scalars equal DIRECT metric calls exactly.
            let direct_min = min_soc(&telemetry).expect("min_soc should compute");
            assert_eq!(result.min_soc().to_bits(), direct_min.soc.to_bits());
            assert_eq!(
                result.min_soc_epoch_et_s().to_bits(),
                direct_min.epoch_et_s.to_bits()
            );
            assert_eq!(result.min_soc_sample_index(), direct_min.sample_index);
            let direct_margin =
                dod_margin(&telemetry, soc_floor).expect("dod_margin should compute");
            assert_eq!(result.dod_margin().to_bits(), direct_margin.to_bits());
            let direct_fec = battery_throughput_fec(&telemetry).expect("fec should compute");
            assert_eq!(
                result.battery_throughput_fec().to_bits(),
                direct_fec.to_bits()
            );
            let direct_eclipse = worst_eclipse(&telemetry)
                .expect("worst_eclipse should compute")
                .expect("one sample is eclipsed");
            assert_eq!(result.eclipse_count(), direct_eclipse.count);
            assert_eq!(
                result
                    .worst_eclipse_duration_s()
                    .expect("worst eclipse present")
                    .to_bits(),
                direct_eclipse.worst_duration_s.to_bits()
            );
            assert_eq!(
                result
                    .worst_eclipse_depth()
                    .expect("worst eclipse present")
                    .to_bits(),
                direct_eclipse.worst_depth.to_bits()
            );
            assert_eq!(
                result
                    .worst_eclipse_start_et_s()
                    .expect("worst eclipse present")
                    .to_bits(),
                direct_eclipse.worst_start_et_s.to_bits()
            );
            assert_eq!(
                result
                    .worst_eclipse_end_et_s()
                    .expect("worst eclipse present")
                    .to_bits(),
                direct_eclipse.worst_end_et_s.to_bits()
            );
            let direct_shares =
                per_source_energy_shares(&telemetry).expect("shares should compute");
            let shares = result.energy_shares();
            assert_eq!(shares.len(), direct_shares.len());
            for ((name, energy_wh, fraction), direct) in shares.iter().zip(&direct_shares) {
                assert_eq!(name, &direct.name);
                assert_eq!(energy_wh.to_bits(), direct.energy_wh.to_bits());
                assert_eq!(fraction.to_bits(), direct.fraction.to_bits());
            }

            // sample_count and repr.
            assert_eq!(result.sample_count(), 3);
            let repr = result.__repr__();
            assert!(repr.contains("sample_count=3"), "repr '{repr}'");
            assert!(repr.contains("min_soc=0.5"), "repr '{repr}'");
        });
    }

    /// MILESTONE KEY TEST (P9 result mapping): a populated degradation
    /// group exposes all three getters as numpy arrays round-tripping
    /// bitwise (core units, no conversion).
    #[test]
    fn result_maps_present_degradation_group_bitwise() {
        let telemetry = PowerTelemetry {
            array_degradation_factor: vec![1.0, 0.98, 0.97],
            battery_capacity_factor: vec![1.0, 0.995, 0.99],
            battery_fec: vec![120.0, 120.25, 120.5],
            ..telemetry()
        };
        let result = PowerSimulationResult::from_core(telemetry.clone(), 0.2)
            .expect("result should build");

        Python::initialize();
        Python::attach(|py| {
            for (name, expected, actual) in [
                (
                    "array_degradation_factor",
                    &telemetry.array_degradation_factor,
                    result.array_degradation_factor(py),
                ),
                (
                    "battery_capacity_factor",
                    &telemetry.battery_capacity_factor,
                    result.battery_capacity_factor(py),
                ),
                ("battery_fec", &telemetry.battery_fec, result.battery_fec(py)),
            ] {
                let array = actual.unwrap_or_else(|| panic!("{name} should be present"));
                let readonly = array.readonly();
                let slice = readonly.as_slice().expect("channel should be contiguous");
                assert_bits_eq(slice, expected, name);
            }
        });
    }
}
