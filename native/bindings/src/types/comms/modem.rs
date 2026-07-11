//! Modem-layer argument DTOs (C10): MODCOD ladder, ACM policy, and
//! receiver tracking limits.
//!
//! FROZEN conventions: symbol rate Hz, rates bit/s; the MODCOD ladder is
//! most-robust first; ACM switches on the link margin with
//! `margin_db = achieved - required`; Doppler sign
//! `f_rx = f_tx * (1 - range_rate/c)`, positive range rate = opening.
//! Python names and constructor signatures are FROZEN; every constructor
//! delegates validation to the wrapped core config (never duplicated
//! here) and maps `LeibnizError` via `to_py_err`.

use native_core::comms::{
    AcmConfig, CommsInputBudget, MAX_MODEM_MODCODS, ModemConfig,
    TrackingLimits as CoreTrackingLimits,
};
use pyo3::prelude::*;

use crate::support::{deferred_sequence::DeferredSequence, py_errors::to_py_err};

/// Receiver tracking-loop limits (wraps
/// `native_core::comms::TrackingLimits`): absolute Doppler and
/// Doppler-rate bounds under the FROZEN Doppler sign convention
/// `f_rx = f_tx * (1 - range_rate/c)` (positive range rate = opening);
/// `None` disables that bound, and core validation requires at least one
/// bound to be present.
#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct TrackingLimits {
    pub(crate) inner: CoreTrackingLimits,
}

#[pymethods]
impl TrackingLimits {
    #[new]
    #[pyo3(signature = (max_abs_doppler_hz = None, max_abs_doppler_rate_hz_s = None))]
    fn new(
        max_abs_doppler_hz: Option<f64>,
        max_abs_doppler_rate_hz_s: Option<f64>,
    ) -> PyResult<Self> {
        let inner = CoreTrackingLimits {
            max_abs_doppler_hz,
            max_abs_doppler_rate_hz_s,
        };
        inner.validate().map_err(to_py_err)?;
        Ok(Self { inner })
    }

    fn __repr__(&self) -> String {
        format!("TrackingLimits({:?})", self.inner)
    }
}

/// ACM policy configuration (wraps `native_core::comms::AcmConfig`;
/// FROZEN margin sign: `margin_db = achieved - required`; threshold
/// switching uses strict inequalities — equality holds the rung).
#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct Acm {
    pub(crate) inner: AcmConfig,
}

#[pymethods]
impl Acm {
    /// Always transmit the named MODCOD (no switching); the id resolves
    /// against the ladder at `Modem` construction time.
    #[staticmethod]
    fn fixed(modcod: String) -> PyResult<Self> {
        let inner = AcmConfig::FixedModCod { modcod_id: modcod };
        inner.validate().map_err(to_py_err)?;
        Ok(Self { inner })
    }

    /// Threshold-with-hysteresis ladder switching on the link margin
    /// (FROZEN margin sign: `margin_db = achieved - required`).
    #[staticmethod]
    #[pyo3(signature = (up_threshold_db, down_threshold_db, initial_modcod = None))]
    fn threshold_hysteresis(
        up_threshold_db: f64,
        down_threshold_db: f64,
        initial_modcod: Option<String>,
    ) -> PyResult<Self> {
        let inner = AcmConfig::ThresholdHysteresis {
            up_threshold_db,
            down_threshold_db,
            initial_modcod_id: initial_modcod,
        };
        inner.validate().map_err(to_py_err)?;
        Ok(Self { inner })
    }

    fn __repr__(&self) -> String {
        format!("Acm({:?})", self.inner)
    }
}

/// Modem-layer configuration (wraps `native_core::comms::ModemConfig`):
/// symbol rate, MODCOD table ids (ladder order preserved, most robust
/// first), and the ACM policy.
#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct Modem {
    pub(crate) inner: ModemConfig,
}

impl Modem {
    fn validated(symbol_rate_hz: f64, modcods: Vec<String>, acm: Acm) -> PyResult<Self> {
        let inner = ModemConfig {
            symbol_rate_hz,
            modcod_ids: modcods,
            acm: acm.inner,
        };
        inner.validate().map_err(to_py_err)?;
        Ok(Self { inner })
    }
}

#[pymethods]
impl Modem {
    #[new]
    #[pyo3(signature = (symbol_rate_hz, modcods, acm))]
    fn new(
        py: Python<'_>,
        symbol_rate_hz: f64,
        modcods: DeferredSequence,
        acm: Acm,
    ) -> PyResult<Self> {
        CommsInputBudget
            .validate_modcod_count(modcods.len(py)?)
            .map_err(to_py_err)?;
        let modcods = modcods.collect_prefix(py, MAX_MODEM_MODCODS + 1)?;
        CommsInputBudget
            .validate_modcod_count(modcods.len())
            .map_err(to_py_err)?;
        let modcods = modcods
            .into_iter()
            .map(|modcod| modcod.bind(py).extract::<String>())
            .collect::<PyResult<Vec<_>>>()?;
        Self::validated(symbol_rate_hz, modcods, acm)
    }

    fn __repr__(&self) -> String {
        format!(
            "Modem(symbol_rate_hz={}, modcods={})",
            self.inner.symbol_rate_hz,
            self.inner.modcod_ids.len()
        )
    }
}

#[cfg(test)]
mod tests {
    use native_core::comms::MAX_MODEM_MODCODS;
    use pyo3::prelude::*;

    use super::{Acm, Modem, TrackingLimits};

    /// Render a `PyErr` message (requires an attached interpreter).
    fn err_message(py: Python<'_>, err: PyErr) -> String {
        err.value(py).to_string()
    }

    /// MILESTONE KEY TEST (constructor delegation): an out-of-order
    /// MODCOD ladder surfaces the CORE most-robust-first rejection.
    #[test]
    fn modem_surfaces_core_most_robust_first_rejection() {
        Python::initialize();
        Python::attach(|py| {
            let acm = Acm::fixed("dvbs2-qpsk-3/4".to_string()).expect("fixed ACM should validate");
            let err = Modem::validated(
                1.0e6,
                vec!["dvbs2-qpsk-3/4".to_string(), "dvbs2-qpsk-1/2".to_string()],
                acm,
            )
            .expect_err("an out-of-order ladder must fail");
            assert!(err.is_instance_of::<pyo3::exceptions::PyValueError>(py));
            let msg = err_message(py, err);
            assert!(
                msg.contains("most robust rung first"),
                "core most-robust-first message expected, got: {msg}"
            );
        });
    }

    /// A well-ordered ladder builds; the ladder order and symbol rate
    /// are preserved on the wrapped core config. (The 4 dB hold band
    /// clears the ~3.03 dB adjacent-rung margin delta of this ladder —
    /// the core no-chatter guarantee.)
    #[test]
    fn modem_accepts_most_robust_first_ladder() {
        let acm = Acm::threshold_hysteresis(5.0, 1.0, None).expect("hysteresis should validate");
        let modem = Modem::validated(
            2.0e6,
            vec!["dvbs2-qpsk-1/2".to_string(), "dvbs2-qpsk-3/4".to_string()],
            acm,
        )
        .expect("a most-robust-first ladder should build");
        assert_eq!(modem.inner.symbol_rate_hz, 2.0e6);
        assert_eq!(
            modem.inner.modcod_ids,
            vec!["dvbs2-qpsk-1/2".to_string(), "dvbs2-qpsk-3/4".to_string()]
        );
    }

    #[test]
    fn modem_budget_preflights_limit_plus_one_before_iteration() {
        Python::initialize();
        Python::attach(|py| {
            let make_sequence = |count: usize| {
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
                .extract::<crate::support::deferred_sequence::DeferredSequence>()
                .expect("sequence should defer extraction")
            };
            let acm = Acm::fixed("dvbs2-qpsk-1/2".to_string()).expect("ACM should validate");

            let error = Modem::new(py, 1.0e6, make_sequence(MAX_MODEM_MODCODS + 1), acm.clone())
                .expect_err("limit + 1 must fail before iteration");
            assert!(error.to_string().contains("supported limit"));
            assert!(!error.to_string().contains("iterated"));

            let error = Modem::new(py, 1.0e6, make_sequence(MAX_MODEM_MODCODS), acm)
                .expect_err("the exact limit should proceed to extraction");
            assert!(error.is_instance_of::<pyo3::exceptions::PyAssertionError>(py));
            assert!(error.to_string().contains("iterated"));
        });
    }

    /// `TrackingLimits` delegates to the core rule that at least one
    /// bound must be present, and rejects non-positive bounds.
    #[test]
    fn tracking_limits_delegate_core_validation() {
        Python::initialize();
        Python::attach(|py| {
            let err = TrackingLimits::new(None, None)
                .expect_err("all-unbounded tracking limits must fail");
            let msg = err_message(py, err);
            assert!(
                msg.contains("at least one"),
                "core at-least-one-bound message expected, got: {msg}"
            );
            assert!(TrackingLimits::new(Some(1.0e5), None).is_ok());
            assert!(TrackingLimits::new(None, Some(500.0)).is_ok());
        });
    }

    /// The ACM hysteresis thresholds delegate to core: the hold band
    /// must be open (`up` strictly above `down`).
    #[test]
    fn acm_hysteresis_delegates_core_threshold_ordering() {
        Python::initialize();
        Python::attach(|py| {
            let err = Acm::threshold_hysteresis(1.0, 3.0, None)
                .expect_err("an inverted hold band must fail");
            let msg = err_message(py, err);
            assert!(
                msg.contains("strictly greater"),
                "core threshold-ordering message expected, got: {msg}"
            );
        });
    }
}
