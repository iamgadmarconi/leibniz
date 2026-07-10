//! Shared validation and work-aware capping for caller-selected parallelism.

use std::num::NonZeroUsize;

use super::errors::{LeibnizError, LeibnizResult};

/// Hard ceiling for a caller-created Rayon pool.
///
/// `None` continues to select the process-global pool. Explicit values are
/// bounded so malformed input cannot request an arbitrarily large pool.
pub const MAX_PARALLELISM: usize = 256;

/// A validated optional parallelism request.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ParallelismLimit(Option<NonZeroUsize>);

impl ParallelismLimit {
    /// Validate an optional explicit thread count.
    pub fn new(requested: Option<usize>) -> LeibnizResult<Self> {
        match requested {
            None => Ok(Self(None)),
            Some(0) => Err(LeibnizError::validation(
                "max_threads must be at least 1 (use None for the global pool)",
            )),
            Some(value) if value > MAX_PARALLELISM => Err(LeibnizError::validation(format!(
                "max_threads {value} exceeds the supported limit of {MAX_PARALLELISM}"
            ))),
            Some(value) => Ok(Self(NonZeroUsize::new(value))),
        }
    }

    /// Return the pool size needed for a known number of independent items.
    ///
    /// The global-pool selection (`None`) remains global. An explicit request
    /// is capped to the useful work count, avoiding idle oversized pools.
    pub fn effective_for_work_items(self, work_items: usize) -> Option<usize> {
        if work_items == 0 {
            return None;
        }
        self.0.map(|requested| requested.get().min(work_items))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn accepts_global_and_bounded_explicit_parallelism() {
        assert_eq!(
            ParallelismLimit::new(None)
                .unwrap()
                .effective_for_work_items(3),
            None
        );
        assert_eq!(
            ParallelismLimit::new(Some(MAX_PARALLELISM))
                .unwrap()
                .effective_for_work_items(3),
            Some(3)
        );
        assert_eq!(
            ParallelismLimit::new(Some(MAX_PARALLELISM))
                .unwrap()
                .effective_for_work_items(0),
            None
        );
    }

    #[test]
    fn rejects_zero_and_values_above_the_explicit_ceiling() {
        assert!(ParallelismLimit::new(Some(0)).is_err());
        assert!(ParallelismLimit::new(Some(MAX_PARALLELISM + 1)).is_err());
    }
}
