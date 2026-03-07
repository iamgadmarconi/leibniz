use std::collections::{HashMap, VecDeque};
use std::fs::File;
use std::io::{BufRead, BufReader};
use std::path::Path;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Mutex, OnceLock};
use tracing::debug;

use super::gravity::GravityFieldModel;

#[derive(Debug)]
struct EgmCoefficients {
    n_max: usize,
    m_max: usize,
    c: Vec<f64>,
    s: Vec<f64>,
}

impl EgmCoefficients {
    fn idx(&self, n: usize, m: usize) -> usize {
        n * (self.m_max + 1) + m
    }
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
            // Coefficients are degree-sorted in this product.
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

const MAX_EGM_CACHE_ENTRIES: usize = 8;

#[derive(Default)]
struct EgmCacheState {
    entries: HashMap<String, Arc<EgmCoefficients>>,
    insertion_order: VecDeque<String>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct EgmCacheStats {
    pub hits: usize,
    pub misses: usize,
    pub evictions: usize,
    pub entries: usize,
}

static EGM_CACHE: OnceLock<Mutex<EgmCacheState>> = OnceLock::new();
static EGM_CACHE_HITS: AtomicUsize = AtomicUsize::new(0);
static EGM_CACHE_MISSES: AtomicUsize = AtomicUsize::new(0);
static EGM_CACHE_EVICTIONS: AtomicUsize = AtomicUsize::new(0);

pub fn egm_cache_stats() -> EgmCacheStats {
    let entries = EGM_CACHE
        .get()
        .and_then(|cache| cache.lock().ok().map(|guard| guard.entries.len()))
        .unwrap_or(0);
    EgmCacheStats {
        hits: EGM_CACHE_HITS.load(Ordering::Relaxed),
        misses: EGM_CACHE_MISSES.load(Ordering::Relaxed),
        evictions: EGM_CACHE_EVICTIONS.load(Ordering::Relaxed),
        entries,
    }
}

fn get_cached_coefficients(
    path: &str,
    n_max: usize,
    m_max: usize,
) -> Result<Arc<EgmCoefficients>, String> {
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
                debug!(evicted_key = %oldest_key, remaining_entries = guard.entries.len(), "EGM cache evicted oldest entry");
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

pub struct Egm2008FieldModel {
    mu: f64,
    body_radius_km: f64,
    coeffs: Arc<EgmCoefficients>,
}

impl Egm2008FieldModel {
    pub fn from_file(
        mu: f64,
        body_radius_km: f64,
        coeff_path: &str,
        degree: usize,
        order: usize,
    ) -> Result<Self, String> {
        if !mu.is_finite() || mu <= 0.0 {
            return Err("EGM model requires finite positive body_mu".into());
        }
        if !body_radius_km.is_finite() || body_radius_km <= 0.0 {
            return Err("EGM model requires finite positive body_radius".into());
        }
        if degree < 2 {
            return Err("EGM degree must be >= 2".into());
        }
        let m_max = order.min(degree);
        let coeffs = get_cached_coefficients(coeff_path, degree, m_max)?;
        Ok(Self {
            mu,
            body_radius_km,
            coeffs,
        })
    }
}

impl GravityFieldModel for Egm2008FieldModel {
    fn acceleration_correction_fixed(&self, r_fixed: &[f64; 3], a_fixed_out: &mut [f64; 3]) {
        let rx = r_fixed[0];
        let ry = r_fixed[1];
        let rz = r_fixed[2];
        let r2 = rx * rx + ry * ry + rz * rz;
        let r = r2.sqrt();
        if r <= 0.0 || !r.is_finite() {
            return;
        }

        let xy = (rx * rx + ry * ry).sqrt();
        let sin_phi = rz / r;
        let cos_phi = (xy / r).max(1.0e-14);
        let lon = ry.atan2(rx);
        let cos_lon = lon.cos();
        let sin_lon = lon.sin();

        let n_max = self.coeffs.n_max;
        let m_max = self.coeffs.m_max;
        let stride = m_max + 1;

        let mut p = vec![0.0_f64; (n_max + 1) * stride];
        let mut dpdx = vec![0.0_f64; (n_max + 1) * stride];
        p[0] = 1.0;
        dpdx[0] = 0.0;
        if n_max >= 1 {
            let idx10 = stride;
            p[idx10] = 3.0_f64.sqrt() * sin_phi;
            dpdx[idx10] = 3.0_f64.sqrt();
        }

        for n in 1..=n_max {
            let diag_idx = n * stride + n.min(m_max);
            if n <= m_max {
                let k = (((2 * n + 1) as f64) / (2 * n) as f64).sqrt();
                let prev_idx = (n - 1) * stride + (n - 1);
                p[diag_idx] = k * cos_phi * p[prev_idx];
                let dcos_dsin = -sin_phi / cos_phi;
                dpdx[diag_idx] = k * (dcos_dsin * p[prev_idx] + cos_phi * dpdx[prev_idx]);
            }

            if n == 1 {
                continue;
            }
            let m_lim = n.saturating_sub(1).min(m_max);
            for m in 0..=m_lim {
                let idx_nm = n * stride + m;
                if n == 1 && m == 0 {
                    continue;
                }
                let a = (((2 * n + 1) * (2 * n - 1)) as f64 / ((n - m) * (n + m)) as f64).sqrt();
                let idx_n1m = (n - 1) * stride + m;
                let mut val = a * sin_phi * p[idx_n1m];
                let mut dval = a * (p[idx_n1m] + sin_phi * dpdx[idx_n1m]);

                if n >= 2 && m <= n - 2 {
                    let b_num = ((2 * n + 1) * (n + m - 1) * (n - m - 1)) as f64;
                    let b_den = ((2 * n - 3) * (n - m) * (n + m)) as f64;
                    let b = (b_num / b_den).sqrt();
                    let idx_n2m = (n - 2) * stride + m;
                    val -= b * p[idx_n2m];
                    dval -= b * dpdx[idx_n2m];
                }
                p[idx_nm] = val;
                dpdx[idx_nm] = dval;
            }
        }

        let mut cos_m = vec![0.0_f64; m_max + 1];
        let mut sin_m = vec![0.0_f64; m_max + 1];
        cos_m[0] = 1.0;
        sin_m[0] = 0.0;
        for m in 1..=m_max {
            cos_m[m] = cos_m[m - 1] * cos_lon - sin_m[m - 1] * sin_lon;
            sin_m[m] = sin_m[m - 1] * cos_lon + cos_m[m - 1] * sin_lon;
        }

        let mut sum_r = 0.0_f64;
        let mut sum_phi = 0.0_f64;
        let mut sum_lambda = 0.0_f64;
        let mut ar_pow_n = (self.body_radius_km / r) * (self.body_radius_km / r);

        for n in 2..=n_max {
            let m_lim = n.min(m_max);
            for m in 0..=m_lim {
                let idx = self.coeffs.idx(n, m);
                let p_nm = p[idx];
                let d_p_dphi = dpdx[idx] * cos_phi;
                let c_nm = self.coeffs.c[idx];
                let s_nm = self.coeffs.s[idx];
                let t_nm = c_nm * cos_m[m] + s_nm * sin_m[m];
                sum_r += (n as f64 + 1.0) * ar_pow_n * p_nm * t_nm;
                sum_phi += ar_pow_n * d_p_dphi * t_nm;
                if m > 0 {
                    let d_t_dlambda = (m as f64) * (-c_nm * sin_m[m] + s_nm * cos_m[m]);
                    sum_lambda += ar_pow_n * p_nm * d_t_dlambda;
                }
            }
            ar_pow_n *= self.body_radius_km / r;
        }

        let mu_r2 = self.mu / r2;
        let a_r = -mu_r2 * sum_r;
        let a_phi = -mu_r2 * sum_phi;
        let a_lambda = if cos_phi > 1.0e-12 {
            -mu_r2 * sum_lambda / cos_phi
        } else {
            0.0
        };

        let cos_lambda = if xy > 0.0 { rx / xy } else { 1.0 };
        let sin_lambda = if xy > 0.0 { ry / xy } else { 0.0 };
        let e_r = [cos_phi * cos_lambda, cos_phi * sin_lambda, sin_phi];
        let e_phi = [-sin_phi * cos_lambda, -sin_phi * sin_lambda, cos_phi];
        let e_lambda = [-sin_lambda, cos_lambda, 0.0];

        a_fixed_out[0] += a_r * e_r[0] + a_phi * e_phi[0] + a_lambda * e_lambda[0];
        a_fixed_out[1] += a_r * e_r[1] + a_phi * e_phi[1] + a_lambda * e_lambda[1];
        a_fixed_out[2] += a_r * e_r[2] + a_phi * e_phi[2] + a_lambda * e_lambda[2];
    }
}
