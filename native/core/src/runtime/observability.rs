use std::{
    collections::HashMap,
    sync::{
        Arc, Mutex, OnceLock, RwLock,
        atomic::{AtomicU64, Ordering},
    },
    time::Instant,
};

use metrics::{
    Counter, CounterFn, Gauge, GaugeFn, Histogram, HistogramFn, Key, KeyName, Metadata, Recorder,
    SharedString, Unit, counter, describe_counter, describe_gauge, describe_histogram, gauge,
    histogram,
};
const SERVICE_CALLS_TOTAL: &str = "native.service.calls_total";
const SERVICE_DURATION_MS: &str = "native.service.duration_ms";
const CACHE_HITS_TOTAL: &str = "native.cache.hits_total";
const CACHE_MISSES_TOTAL: &str = "native.cache.misses_total";
const CACHE_EVICTIONS_TOTAL: &str = "native.cache.evictions_total";
const CACHE_ENTRIES: &str = "native.cache.entries";

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum InitOutcome {
    Installed,
    AlreadyInstalled,
    Skipped,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ObservabilityInitState {
    pub metrics: InitOutcome,
}

#[derive(Debug, Clone)]
pub struct ObservabilityRuntimeOptions {
    pub install_metrics_recorder: bool,
}

impl Default for ObservabilityRuntimeOptions {
    fn default() -> Self {
        Self {
            install_metrics_recorder: true,
        }
    }
}

pub fn init_runtime(options: ObservabilityRuntimeOptions) -> ObservabilityInitState {
    describe_runtime_metrics();
    ObservabilityInitState {
        metrics: if options.install_metrics_recorder {
            init_default_metrics_recorder()
        } else {
            InitOutcome::Skipped
        },
    }
}

pub fn install_metrics_recorder<R>(recorder: R) -> InitOutcome
where
    R: Recorder + Sync + 'static,
{
    match metrics::set_global_recorder(recorder) {
        Ok(()) => InitOutcome::Installed,
        Err(_) => InitOutcome::AlreadyInstalled,
    }
}

pub fn run_observed<T, E>(
    service: &'static str,
    run: impl FnOnce() -> Result<T, E>,
) -> Result<T, E> {
    let started = Instant::now();
    let result = run();
    let elapsed_ms = started.elapsed().as_millis() as u64;

    histogram!(SERVICE_DURATION_MS, "service" => service).record(elapsed_ms as f64);

    match &result {
        Ok(_) => {
            counter!(SERVICE_CALLS_TOTAL, "service" => service, "outcome" => "ok").increment(1);
        }
        Err(_) => {
            counter!(SERVICE_CALLS_TOTAL, "service" => service, "outcome" => "error").increment(1);
        }
    }

    result
}

pub fn record_cache_hit(cache_id: &'static str, scope: &'static str) {
    counter!(
        CACHE_HITS_TOTAL,
        "cache" => SharedString::const_str(cache_id),
        "scope" => SharedString::const_str(scope)
    )
    .increment(1);
}

pub fn record_cache_miss(cache_id: &'static str, scope: &'static str) {
    counter!(
        CACHE_MISSES_TOTAL,
        "cache" => SharedString::const_str(cache_id),
        "scope" => SharedString::const_str(scope)
    )
    .increment(1);
}

pub fn record_cache_eviction(cache_id: &'static str, scope: &'static str) {
    counter!(
        CACHE_EVICTIONS_TOTAL,
        "cache" => SharedString::const_str(cache_id),
        "scope" => SharedString::const_str(scope)
    )
    .increment(1);
}

pub fn record_cache_entries(cache_id: &'static str, scope: &'static str, entries: usize) {
    gauge!(
        CACHE_ENTRIES,
        "cache" => SharedString::const_str(cache_id),
        "scope" => SharedString::const_str(scope)
    )
    .set(entries as f64);
}

fn init_default_metrics_recorder() -> InitOutcome {
    let recorder = default_metrics_recorder().clone();
    install_metrics_recorder(recorder)
}

fn default_metrics_recorder() -> &'static InMemoryMetricsRecorder {
    static RECORDER: OnceLock<InMemoryMetricsRecorder> = OnceLock::new();
    RECORDER.get_or_init(InMemoryMetricsRecorder::default)
}

fn describe_runtime_metrics() {
    describe_counter!(
        SERVICE_CALLS_TOTAL,
        "Total observed service invocations partitioned by service and outcome."
    );
    describe_histogram!(
        SERVICE_DURATION_MS,
        Unit::Milliseconds,
        "Wall-clock service duration in milliseconds."
    );
    describe_counter!(CACHE_HITS_TOTAL, "Observed cache hits.");
    describe_counter!(CACHE_MISSES_TOTAL, "Observed cache misses.");
    describe_counter!(CACHE_EVICTIONS_TOTAL, "Observed cache evictions.");
    describe_gauge!(CACHE_ENTRIES, "Current cache entry count.");
}

#[derive(Clone, Default)]
struct InMemoryMetricsRecorder {
    inner: Arc<InMemoryMetricsRecorderInner>,
}

#[derive(Default)]
struct InMemoryMetricsRecorderInner {
    counters: RwLock<HashMap<MetricKey, Arc<InMemoryCounter>>>,
    gauges: RwLock<HashMap<MetricKey, Arc<InMemoryGauge>>>,
    histograms: RwLock<HashMap<MetricKey, Arc<InMemoryHistogram>>>,
}

#[derive(Debug, Clone, PartialEq, Eq, Hash)]
struct MetricKey {
    name: String,
    labels: Vec<(String, String)>,
}

impl MetricKey {
    fn from_key(key: &Key) -> Self {
        Self {
            name: key.name().to_string(),
            labels: key
                .labels()
                .map(|label| (label.key().to_string(), label.value().to_string()))
                .collect(),
        }
    }
}

#[derive(Default)]
struct InMemoryCounter {
    value: AtomicU64,
}

impl CounterFn for InMemoryCounter {
    fn increment(&self, value: u64) {
        self.value.fetch_add(value, Ordering::Relaxed);
    }

    fn absolute(&self, value: u64) {
        let mut current = self.value.load(Ordering::Relaxed);
        while value > current {
            match self
                .value
                .compare_exchange(current, value, Ordering::Relaxed, Ordering::Relaxed)
            {
                Ok(_) => break,
                Err(next) => current = next,
            }
        }
    }
}

#[derive(Default)]
struct InMemoryGauge {
    value: Mutex<f64>,
}

impl GaugeFn for InMemoryGauge {
    fn increment(&self, value: f64) {
        if let Ok(mut current) = self.value.lock() {
            *current += value;
        }
    }

    fn decrement(&self, value: f64) {
        if let Ok(mut current) = self.value.lock() {
            *current -= value;
        }
    }

    fn set(&self, value: f64) {
        if let Ok(mut current) = self.value.lock() {
            *current = value;
        }
    }
}

#[derive(Default)]
struct InMemoryHistogram {
    values: Mutex<Vec<f64>>,
}

impl HistogramFn for InMemoryHistogram {
    fn record(&self, value: f64) {
        if let Ok(mut values) = self.values.lock() {
            values.push(value);
        }
    }
}

impl Recorder for InMemoryMetricsRecorder {
    fn describe_counter(&self, _key: KeyName, _unit: Option<Unit>, _description: SharedString) {}

    fn describe_gauge(&self, _key: KeyName, _unit: Option<Unit>, _description: SharedString) {}

    fn describe_histogram(&self, _key: KeyName, _unit: Option<Unit>, _description: SharedString) {}

    fn register_counter(&self, key: &Key, _metadata: &Metadata<'_>) -> Counter {
        let metric_key = MetricKey::from_key(key);
        if let Ok(counters) = self.inner.counters.read()
            && let Some(counter) = counters.get(&metric_key)
        {
            return Counter::from_arc(counter.clone());
        }

        let counter = Arc::new(InMemoryCounter::default());
        if let Ok(mut counters) = self.inner.counters.write() {
            let entry = counters
                .entry(metric_key)
                .or_insert_with(|| Arc::clone(&counter));
            return Counter::from_arc(entry.clone());
        }
        Counter::from_arc(counter)
    }

    fn register_gauge(&self, key: &Key, _metadata: &Metadata<'_>) -> Gauge {
        let metric_key = MetricKey::from_key(key);
        if let Ok(gauges) = self.inner.gauges.read()
            && let Some(gauge) = gauges.get(&metric_key)
        {
            return Gauge::from_arc(gauge.clone());
        }

        let gauge = Arc::new(InMemoryGauge::default());
        if let Ok(mut gauges) = self.inner.gauges.write() {
            let entry = gauges
                .entry(metric_key)
                .or_insert_with(|| Arc::clone(&gauge));
            return Gauge::from_arc(entry.clone());
        }
        Gauge::from_arc(gauge)
    }

    fn register_histogram(&self, key: &Key, _metadata: &Metadata<'_>) -> Histogram {
        let metric_key = MetricKey::from_key(key);
        if let Ok(histograms) = self.inner.histograms.read()
            && let Some(histogram) = histograms.get(&metric_key)
        {
            return Histogram::from_arc(histogram.clone());
        }

        let histogram = Arc::new(InMemoryHistogram::default());
        if let Ok(mut histograms) = self.inner.histograms.write() {
            let entry = histograms
                .entry(metric_key)
                .or_insert_with(|| Arc::clone(&histogram));
            return Histogram::from_arc(entry.clone());
        }
        Histogram::from_arc(histogram)
    }
}

#[cfg(test)]
mod tests {
    use metrics::with_local_recorder;

    use super::{
        CACHE_ENTRIES, CACHE_HITS_TOTAL, InMemoryMetricsRecorder, InitOutcome,
        ObservabilityRuntimeOptions, init_runtime, record_cache_entries, record_cache_hit,
    };

    fn metric_labels(pairs: &[(&str, &str)]) -> Vec<(String, String)> {
        pairs
            .iter()
            .map(|(key, value)| (key.to_string(), value.to_string()))
            .collect()
    }

    impl InMemoryMetricsRecorder {
        fn counter_value(&self, name: &str, labels: &[(&str, &str)]) -> u64 {
            let key = super::MetricKey {
                name: name.to_string(),
                labels: metric_labels(labels),
            };
            self.inner
                .counters
                .read()
                .ok()
                .and_then(|counters| counters.get(&key).cloned())
                .map(|counter| counter.value.load(std::sync::atomic::Ordering::Relaxed))
                .unwrap_or(0)
        }

        fn gauge_value(&self, name: &str, labels: &[(&str, &str)]) -> f64 {
            let key = super::MetricKey {
                name: name.to_string(),
                labels: metric_labels(labels),
            };
            self.inner
                .gauges
                .read()
                .ok()
                .and_then(|gauges| gauges.get(&key).cloned())
                .and_then(|gauge| gauge.value.lock().ok().map(|value| *value))
                .unwrap_or(0.0)
        }
    }

    #[test]
    fn runtime_init_is_idempotent() {
        let first = init_runtime(ObservabilityRuntimeOptions::default());
        let second = init_runtime(ObservabilityRuntimeOptions::default());

        assert_ne!(first.metrics, InitOutcome::Skipped);
        assert_eq!(second.metrics, InitOutcome::AlreadyInstalled);
    }

    #[test]
    fn cache_metrics_are_recorded() {
        let recorder = InMemoryMetricsRecorder::default();
        with_local_recorder(&recorder, || {
            record_cache_hit("cache.providers.sun", "propagation");
            record_cache_entries("cache.providers.sun", "propagation", 1);
        });

        assert_eq!(
            recorder.counter_value(
                CACHE_HITS_TOTAL,
                &[("cache", "cache.providers.sun"), ("scope", "propagation")]
            ),
            1
        );
        assert_eq!(
            recorder.gauge_value(
                CACHE_ENTRIES,
                &[("cache", "cache.providers.sun"), ("scope", "propagation")]
            ),
            1.0
        );
    }
}
