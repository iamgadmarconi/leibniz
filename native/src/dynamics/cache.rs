use std::sync::Mutex;

#[derive(Clone, Copy)]
struct CachedTimeValue<T: Copy> {
    t: f64,
    value: T,
}

pub struct TimeSampleCache<T: Copy> {
    state: Mutex<Option<CachedTimeValue<T>>>,
}

impl<T: Copy> TimeSampleCache<T> {
    pub fn new() -> Self {
        Self {
            state: Mutex::new(None),
        }
    }

    pub fn get_or_update(&self, t: f64, compute: impl FnOnce() -> T) -> T {
        if let Ok(state) = self.state.lock() {
            if let Some(cached) = *state {
                if cached.t == t {
                    return cached.value;
                }
            }
        }

        let value = compute();
        if let Ok(mut state) = self.state.lock() {
            *state = Some(CachedTimeValue { t, value });
        }
        value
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
