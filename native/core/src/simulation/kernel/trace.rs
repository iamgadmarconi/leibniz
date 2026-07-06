//! Visualization trace substrate for simulation runs.

/// Object-scoped trace sample emitted by the kernel.
#[derive(Debug, Clone)]
pub struct TraceSample {
    /// Simulation time in seconds.
    pub t_s: f64,
    /// Object id this sample belongs to.
    pub object_id: String,
    /// Component or channel that emitted the sample.
    pub channel: String,
}

/// Sink for trace samples.
pub trait TraceSink: Send {
    /// Record one trace sample.
    fn record(&mut self, sample: TraceSample);
}

/// Trace sink that intentionally discards samples.
#[derive(Debug, Default)]
pub struct NullTraceSink;

impl TraceSink for NullTraceSink {
    fn record(&mut self, _sample: TraceSample) {}
}
