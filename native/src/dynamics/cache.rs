use std::sync::RwLock;
use std::sync::atomic::{AtomicUsize, Ordering};

#[derive(Clone, Copy)]
struct CachedTimeValue<T: Copy> {
    t: f64,
    value: T,
}

pub struct TimeSampleCache<T: Copy> {
    state: RwLock<Option<CachedTimeValue<T>>>,
    hits: AtomicUsize,
    misses: AtomicUsize,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CacheStats {
    pub hits: usize,
    pub misses: usize,
    pub evictions: usize,
    pub entries: usize,
}

impl<T: Copy> TimeSampleCache<T> {
    pub fn new() -> Self {
        Self {
            state: RwLock::new(None),
            hits: AtomicUsize::new(0),
            misses: AtomicUsize::new(0),
        }
    }

    pub fn get_or_update(&self, t: f64, compute: impl FnOnce() -> T) -> T {
        if let Ok(state) = self.state.read() {
            if let Some(cached) = *state {
                if cached.t == t {
                    self.hits.fetch_add(1, Ordering::Relaxed);
                    return cached.value;
                }
            }
        }

        self.misses.fetch_add(1, Ordering::Relaxed);
        let value = compute();
        if let Ok(mut state) = self.state.write() {
            *state = Some(CachedTimeValue { t, value });
        }
        value
    }

    pub fn stats(&self) -> CacheStats {
        let entries = self
            .state
            .read()
            .ok()
            .map(|state| usize::from(state.is_some()))
            .unwrap_or(0);
        CacheStats {
            hits: self.hits.load(Ordering::Relaxed),
            misses: self.misses.load(Ordering::Relaxed),
            evictions: 0,
            entries,
        }
    }
}

impl<T: Copy> Default for TimeSampleCache<T> {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use std::sync::atomic::{AtomicUsize, Ordering};

    use super::TimeSampleCache;

    #[test]
    fn reuses_cached_value_for_same_timestamp() {
        let cache = TimeSampleCache::<usize>::new();
        let calls = AtomicUsize::new(0);

        let first = cache.get_or_update(1.5, || {
            calls.fetch_add(1, Ordering::SeqCst);
            42
        });
        let second = cache.get_or_update(1.5, || {
            calls.fetch_add(1, Ordering::SeqCst);
            99
        });

        assert_eq!(first, 42);
        assert_eq!(second, 42);
        assert_eq!(calls.load(Ordering::SeqCst), 1);
    }
}
