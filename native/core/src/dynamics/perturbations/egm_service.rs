use std::collections::{HashMap, VecDeque};
use std::fs::File;
use std::io::{BufRead, BufReader};
use std::path::Path;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Mutex, OnceLock};

use crate::dynamics::cache::CacheStats;
use tracing::debug;

use super::egm_coefficients::EgmCoefficients;

const MAX_EGM_CACHE_ENTRIES: usize = 8;

#[derive(Default)]
struct EgmCacheState {
    entries: HashMap<String, Arc<EgmCoefficients>>,
    insertion_order: VecDeque<String>,
}

static EGM_CACHE: OnceLock<Mutex<EgmCacheState>> = OnceLock::new();
static EGM_CACHE_HITS: AtomicUsize = AtomicUsize::new(0);
static EGM_CACHE_MISSES: AtomicUsize = AtomicUsize::new(0);
static EGM_CACHE_EVICTIONS: AtomicUsize = AtomicUsize::new(0);

pub(crate) struct EgmCoefficientService;

impl EgmCoefficientService {
    pub fn cache_stats() -> CacheStats {
        let entries = EGM_CACHE
            .get()
            .and_then(|cache| cache.lock().ok().map(|guard| guard.entries.len()))
            .unwrap_or(0);
        CacheStats {
            hits: EGM_CACHE_HITS.load(Ordering::Relaxed),
            misses: EGM_CACHE_MISSES.load(Ordering::Relaxed),
            evictions: EGM_CACHE_EVICTIONS.load(Ordering::Relaxed),
            entries,
        }
    }

    pub fn load(path: &str, n_max: usize, m_max: usize) -> Result<Arc<EgmCoefficients>, String> {
        let key = cache_key(path, n_max, m_max);
        let cache = EGM_CACHE.get_or_init(|| Mutex::new(EgmCacheState::default()));
        {
            let guard = cache
                .lock()
                .map_err(|_| "EGM cache mutex is poisoned".to_string())?;
            if let Some(v) = guard.entries.get(&key) {
                EGM_CACHE_HITS.fetch_add(1, Ordering::Relaxed);
                debug!(cache_key = %key, entries = guard.entries.len(), "EGM cache hit");
                return Ok(Arc::clone(v));
            }
        }

        EGM_CACHE_MISSES.fetch_add(1, Ordering::Relaxed);
        let coeffs = Arc::new(load_coefficients(path, n_max, m_max)?);
        let mut guard = cache
            .lock()
            .map_err(|_| "EGM cache mutex is poisoned".to_string())?;
        if let Some(existing) = guard.entries.get(&key) {
            EGM_CACHE_HITS.fetch_add(1, Ordering::Relaxed);
            return Ok(Arc::clone(existing));
        }
        while guard.entries.len() >= MAX_EGM_CACHE_ENTRIES {
            if let Some(oldest_key) = guard.insertion_order.pop_front() {
                if guard.entries.remove(&oldest_key).is_some() {
                    EGM_CACHE_EVICTIONS.fetch_add(1, Ordering::Relaxed);
                    debug!(
                        evicted_key = %oldest_key,
                        remaining_entries = guard.entries.len(),
                        "EGM cache evicted oldest entry"
                    );
                }
            } else {
                break;
            }
        }
        guard.insertion_order.push_back(key.clone());
        guard.entries.insert(key.clone(), Arc::clone(&coeffs));
        debug!(cache_key = %key, entries = guard.entries.len(), "EGM cache miss inserted coefficients");
        Ok(coeffs)
    }
}

pub(crate) fn egm_cache_stats() -> CacheStats {
    EgmCoefficientService::cache_stats()
}

fn parse_fortran_float(token: &str) -> Result<f64, String> {
    token
        .replace('D', "E")
        .replace('d', "e")
        .parse::<f64>()
        .map_err(|e| format!("failed to parse float '{token}': {e}"))
}

fn load_coefficients(path: &str, n_max: usize, m_max: usize) -> Result<EgmCoefficients, String> {
    let p = Path::new(path);
    if !p.exists() {
        return Err(format!("EGM coefficient file not found: {path}"));
    }
    let file = File::open(p).map_err(|e| format!("failed to open EGM file '{path}': {e}"))?;
    let reader = BufReader::new(file);

    let mut c = vec![0.0; (n_max + 1) * (m_max + 1)];
    let mut s = vec![0.0; (n_max + 1) * (m_max + 1)];
    let mut saw_data = false;

    for line_res in reader.lines() {
        let line = line_res.map_err(|e| format!("error reading EGM file '{path}': {e}"))?;
        let l = line.trim();
        if l.is_empty() {
            continue;
        }
        let mut parts = l.split_whitespace();
        let n_tok = match parts.next() {
            Some(v) => v,
            None => continue,
        };
        let m_tok = match parts.next() {
            Some(v) => v,
            None => continue,
        };
        let c_tok = match parts.next() {
            Some(v) => v,
            None => continue,
        };
        let s_tok = match parts.next() {
            Some(v) => v,
            None => continue,
        };

        let n = match n_tok.parse::<usize>() {
            Ok(v) => v,
            Err(_) => continue,
        };
        let m = match m_tok.parse::<usize>() {
            Ok(v) => v,
            Err(_) => continue,
        };
        saw_data = true;

        if n > n_max {
            break;
        }
        if m > m_max || m > n {
            continue;
        }

        let c_nm = parse_fortran_float(c_tok)?;
        let s_nm = parse_fortran_float(s_tok)?;
        let idx = n * (m_max + 1) + m;
        c[idx] = c_nm;
        s[idx] = s_nm;
    }

    if !saw_data {
        return Err(format!(
            "no spherical harmonic data lines found in '{path}'"
        ));
    }

    Ok(EgmCoefficients { n_max, m_max, c, s })
}

fn cache_key(path: &str, n_max: usize, m_max: usize) -> String {
    let canonical = std::fs::canonicalize(path)
        .ok()
        .map(|p| p.to_string_lossy().to_string())
        .unwrap_or_else(|| path.to_string());
    format!("{canonical}|{n_max}|{m_max}")
}
