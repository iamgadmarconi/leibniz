use std::time::Instant;

use tracing::{Span, span::EnteredSpan};

pub struct TimedSpan {
    started: Instant,
    _entered: EnteredSpan,
}

impl TimedSpan {
    pub fn enter(span: Span) -> Self {
        Self {
            started: Instant::now(),
            _entered: span.entered(),
        }
    }

    pub fn elapsed_ms(&self) -> u64 {
        self.started.elapsed().as_millis() as u64
    }

    pub fn finish(self, log: impl FnOnce(u64)) {
        log(self.elapsed_ms());
    }
}

pub fn run_timed<T>(span: Span, run: impl FnOnce() -> T, finish: impl FnOnce(u64, &T)) -> T {
    let scope = TimedSpan::enter(span);
    let result = run();
    finish(scope.elapsed_ms(), &result);
    result
}
