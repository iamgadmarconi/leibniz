use std::sync::{
    Arc, RwLock,
    atomic::{AtomicUsize, Ordering},
};

use crate::runtime::observability::{
    record_cache_entries, record_cache_eviction, record_cache_hit, record_cache_miss,
};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CacheScope {
    Propagation,
    Process,
    Model,
}

impl CacheScope {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Propagation => "propagation",
            Self::Process => "process",
            Self::Model => "model",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CacheEviction {
    ReplaceExisting,
    Fifo,
    ModelDriven,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CachePolicy {
    pub id: &'static str,
    pub scope: CacheScope,
    pub eviction: CacheEviction,
    pub max_entries: Option<usize>,
}

impl CachePolicy {
    pub const fn exact_time(id: &'static str, scope: CacheScope) -> Self {
        Self {
            id,
            scope,
            eviction: CacheEviction::ReplaceExisting,
            max_entries: Some(1),
        }
    }

    pub const fn fifo(id: &'static str, scope: CacheScope, max_entries: usize) -> Self {
        Self {
            id,
            scope,
            eviction: CacheEviction::Fifo,
            max_entries: Some(max_entries),
        }
    }

    pub const fn model_state(id: &'static str) -> Self {
        Self {
            id,
            scope: CacheScope::Model,
            eviction: CacheEviction::ModelDriven,
            max_entries: None,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct CacheStats {
    pub hits: usize,
    pub misses: usize,
    pub evictions: usize,
    pub entries: usize,
}

impl CacheStats {
    /// Total number of lookup operations (hits + misses).
    pub fn total_lookups(&self) -> usize {
        self.hits + self.misses
    }

    /// Hit rate as a fraction in `[0.0, 1.0]`.
    /// Returns `0.0` when no lookups have occurred.
    pub fn hit_rate(&self) -> f64 {
        let total = self.total_lookups();
        if total == 0 {
            0.0
        } else {
            self.hits as f64 / total as f64
        }
    }

    /// Miss rate as a fraction in `[0.0, 1.0]`.
    /// Returns `0.0` when no lookups have occurred.
    pub fn miss_rate(&self) -> f64 {
        let total = self.total_lookups();
        if total == 0 {
            0.0
        } else {
            self.misses as f64 / total as f64
        }
    }

    /// Whether any lookups have occurred.
    pub fn is_empty(&self) -> bool {
        self.hits == 0 && self.misses == 0
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CacheSnapshot {
    pub policy: CachePolicy,
    pub stats: CacheStats,
}

#[derive(Debug, Clone, Default)]
pub struct CacheRegistry {
    snapshots: Vec<CacheSnapshot>,
}

impl CacheRegistry {
    pub fn push(&mut self, snapshot: CacheSnapshot) {
        self.snapshots.push(snapshot);
    }

    pub fn extend(&mut self, snapshots: impl IntoIterator<Item = CacheSnapshot>) {
        self.snapshots.extend(snapshots);
    }

    pub fn snapshots(&self) -> &[CacheSnapshot] {
        &self.snapshots
    }

    pub fn snapshot(&self, id: &str) -> Option<CacheSnapshot> {
        self.snapshots
            .iter()
            .copied()
            .find(|snapshot| snapshot.policy.id == id)
    }

    pub fn aggregate(&self) -> CacheStats {
        self.snapshots
            .iter()
            .fold(CacheStats::default(), |mut total, snapshot| {
                total.hits += snapshot.stats.hits;
                total.misses += snapshot.stats.misses;
                total.evictions += snapshot.stats.evictions;
                total.entries += snapshot.stats.entries;
                total
            })
    }
}

#[derive(Clone, Copy)]
struct CachedTimeValue<T: Copy> {
    t: f64,
    value: T,
}

#[derive(Clone)]
pub struct CacheHandle {
    inner: Arc<CacheHandleInner>,
}

struct CacheHandleInner {
    policy: CachePolicy,
    hits: AtomicUsize,
    misses: AtomicUsize,
    evictions: AtomicUsize,
    entries: AtomicUsize,
}

impl CacheHandle {
    pub fn new(policy: CachePolicy) -> Self {
        Self {
            inner: Arc::new(CacheHandleInner {
                policy,
                hits: AtomicUsize::new(0),
                misses: AtomicUsize::new(0),
                evictions: AtomicUsize::new(0),
                entries: AtomicUsize::new(0),
            }),
        }
    }

    pub fn policy(&self) -> CachePolicy {
        self.inner.policy
    }

    pub fn record_hit(&self) {
        self.inner.hits.fetch_add(1, Ordering::Relaxed);
        record_cache_hit(self.inner.policy.id, self.inner.policy.scope.as_str());
    }

    pub fn record_miss(&self) {
        self.inner.misses.fetch_add(1, Ordering::Relaxed);
        record_cache_miss(self.inner.policy.id, self.inner.policy.scope.as_str());
    }

    pub fn record_eviction(&self) {
        self.inner.evictions.fetch_add(1, Ordering::Relaxed);
        record_cache_eviction(self.inner.policy.id, self.inner.policy.scope.as_str());
    }

    pub fn set_entries(&self, entries: usize) {
        self.inner.entries.store(entries, Ordering::Relaxed);
        record_cache_entries(
            self.inner.policy.id,
            self.inner.policy.scope.as_str(),
            entries,
        );
    }

    pub fn stats(&self) -> CacheStats {
        CacheStats {
            hits: self.inner.hits.load(Ordering::Relaxed),
            misses: self.inner.misses.load(Ordering::Relaxed),
            evictions: self.inner.evictions.load(Ordering::Relaxed),
            entries: self.inner.entries.load(Ordering::Relaxed),
        }
    }

    pub fn snapshot(&self) -> CacheSnapshot {
        CacheSnapshot {
            policy: self.policy(),
            stats: self.stats(),
        }
    }
}

pub struct TimeSampleCache<T: Copy> {
    state: RwLock<Option<CachedTimeValue<T>>>,
    telemetry: CacheHandle,
}

impl<T: Copy> TimeSampleCache<T> {
    pub fn new(policy: CachePolicy) -> Self {
        Self {
            state: RwLock::new(None),
            telemetry: CacheHandle::new(policy),
        }
    }

    pub fn get_or_update(&self, t: f64, compute: impl FnOnce() -> T) -> T {
        if let Ok(state) = self.state.read()
            && let Some(cached) = *state
            && cached.t == t
        {
            self.telemetry.record_hit();
            return cached.value;
        }

        self.telemetry.record_miss();
        let value = compute();
        if let Ok(mut state) = self.state.write() {
            let replaced = state.replace(CachedTimeValue { t, value }).is_some();
            if replaced {
                self.telemetry.record_eviction();
            }
            self.telemetry.set_entries(1);
        }
        value
    }

    /// Return the exact-time cached value or compute one fallibly.
    ///
    /// Failed computations are never cached: callers may retry after an
    /// external condition changes, and cache telemetry cannot make a failed
    /// physical sample look successful.
    pub fn get_or_try_update<E>(
        &self,
        t: f64,
        compute: impl FnOnce() -> Result<T, E>,
    ) -> Result<T, E> {
        if let Ok(state) = self.state.read()
            && let Some(cached) = *state
            && cached.t == t
        {
            self.telemetry.record_hit();
            return Ok(cached.value);
        }

        self.telemetry.record_miss();
        let value = compute()?;
        if let Ok(mut state) = self.state.write() {
            let replaced = state.replace(CachedTimeValue { t, value }).is_some();
            if replaced {
                self.telemetry.record_eviction();
            }
            self.telemetry.set_entries(1);
        }
        Ok(value)
    }

    pub fn policy(&self) -> CachePolicy {
        self.telemetry.policy()
    }

    pub fn stats(&self) -> CacheStats {
        self.telemetry.stats()
    }

    pub fn snapshot(&self) -> CacheSnapshot {
        self.telemetry.snapshot()
    }
}

#[cfg(test)]
mod tests {
    use std::sync::atomic::{AtomicUsize, Ordering};

    use super::{CachePolicy, CacheRegistry, CacheScope, CacheStats, TimeSampleCache};

    #[test]
    fn reuses_cached_value_for_same_timestamp() {
        let cache = TimeSampleCache::<usize>::new(CachePolicy::exact_time(
            "cache.test.exact_time",
            CacheScope::Propagation,
        ));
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
        assert_eq!(cache.stats().hits, 1);
        assert_eq!(cache.stats().misses, 1);
    }

    #[test]
    fn fallible_cache_does_not_store_failed_samples() {
        let cache = TimeSampleCache::<usize>::new(CachePolicy::exact_time(
            "cache.test.fallible",
            CacheScope::Propagation,
        ));
        let calls = AtomicUsize::new(0);

        let failed = cache.get_or_try_update(1.5, || {
            calls.fetch_add(1, Ordering::SeqCst);
            Err::<usize, _>("sample unavailable")
        });
        assert_eq!(failed, Err("sample unavailable"));
        assert_eq!(cache.stats().entries, 0);

        let recovered = cache
            .get_or_try_update(1.5, || {
                calls.fetch_add(1, Ordering::SeqCst);
                Ok::<usize, &str>(42)
            })
            .expect("failed sample must remain retryable");
        let cached = cache
            .get_or_try_update(1.5, || {
                calls.fetch_add(1, Ordering::SeqCst);
                Ok::<usize, &str>(99)
            })
            .expect("successful retry should be cached");

        assert_eq!(recovered, 42);
        assert_eq!(cached, 42);
        assert_eq!(calls.load(Ordering::SeqCst), 2);
        assert_eq!(cache.stats().hits, 1);
        assert_eq!(cache.stats().misses, 2);
        assert_eq!(cache.stats().entries, 1);
    }

    #[test]
    fn replacement_policy_counts_evictions() {
        let cache = TimeSampleCache::<usize>::new(CachePolicy::exact_time(
            "cache.test.replace",
            CacheScope::Propagation,
        ));

        let _ = cache.get_or_update(0.0, || 1);
        let _ = cache.get_or_update(1.0, || 2);

        let stats = cache.stats();
        assert_eq!(stats.misses, 2);
        assert_eq!(stats.evictions, 1);
        assert_eq!(stats.entries, 1);
    }

    #[test]
    fn cache_registry_aggregates_snapshots() {
        let mut registry = CacheRegistry::default();
        let cache_a = TimeSampleCache::<usize>::new(CachePolicy::exact_time(
            "cache.test.a",
            CacheScope::Propagation,
        ));
        let cache_b = TimeSampleCache::<usize>::new(CachePolicy::fifo(
            "cache.test.b",
            CacheScope::Process,
            4,
        ));

        let _ = cache_a.get_or_update(0.0, || 1);
        let _ = cache_b.get_or_update(0.0, || 1);
        let _ = cache_b.get_or_update(0.0, || 1);

        registry.push(cache_a.snapshot());
        registry.push(cache_b.snapshot());

        let total = registry.aggregate();
        assert_eq!(total.hits, 1);
        assert_eq!(total.misses, 2);
        assert_eq!(registry.snapshot("cache.test.b").unwrap().stats.entries, 1);
    }

    #[test]
    fn cache_stats_hit_rate_with_no_lookups() {
        let stats = CacheStats::default();
        assert_eq!(stats.hit_rate(), 0.0);
        assert_eq!(stats.miss_rate(), 0.0);
        assert_eq!(stats.total_lookups(), 0);
        assert!(stats.is_empty());
    }

    #[test]
    fn cache_stats_hit_rate_with_lookups() {
        let stats = CacheStats {
            hits: 3,
            misses: 1,
            evictions: 0,
            entries: 1,
        };
        assert_eq!(stats.total_lookups(), 4);
        assert!((stats.hit_rate() - 0.75).abs() < f64::EPSILON);
        assert!((stats.miss_rate() - 0.25).abs() < f64::EPSILON);
        assert!(!stats.is_empty());
    }
}
