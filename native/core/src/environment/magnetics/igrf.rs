//! IGRF-14 full Schmidt semi-normalized spherical-harmonic field (M12).
//!
//! Units: tesla. `b_field_ecef_t` evaluates on Earth-fixed (ECEF) axes;
//! `b_field_i_t` (trait) evaluates on J2000 inertial axes with `t_s` seconds
//! since the model epoch. Positions are km. Coefficients are nT internally
//! with the single named conversion point [`NT_TO_TESLA`].
//!
//! # Frame note — GMST-only Earth rotation
//!
//! The inertial evaluation rotates J2000 into ECEF with a plain z-axis
//! rotation `R3(theta)`, `theta = gmst0_rad + OMEGA_EARTH_RAD_S * t_s`. This
//! deliberately ignores precession, nutation and polar motion; it is a
//! permanent documented approximation shared with the dipole model, adequate
//! because the fixture validation is frame-free in ECEF. `t_s` is propagation
//! time in seconds and `gmst0_rad` anchors the Earth orientation at `t = 0`.
//!
//! # Epoch note — coefficients frozen at construction
//!
//! `new()`/`from_file()` interpolate the 26 main-field knot epochs
//! (1900.0, 1905.0, ..., 2025.0) linearly — exact at the knots — or, for
//! epochs in (2025.0, 2030.0], extrapolate the 2025 column with the linear
//! secular-variation rates. The resulting Gauss coefficients are frozen for
//! the lifetime of the model; they do NOT evolve with `t_s` during a run
//! (secular variation over a propagation span of days is negligible).
//!
//! # Pole note
//!
//! `Bphi` carries a `1/sin(theta)` factor that is clamped at `1e-12`;
//! evaluation at the exact geographic pole degrades gracefully (the
//! azimuthal component tends to zero instead of its analytic limit) and
//! always stays finite.

use std::{
    collections::{HashMap, VecDeque},
    sync::{Arc, Mutex, OnceLock},
};

use super::{MagneticFieldConfig, MagneticFieldModel};
use crate::{
    math::numerics::math::{is_finite_vec3, norm3, scale3},
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// IGRF reference (magnetic) Earth radius, km.
const A_KM: f64 = 6371.2;
/// Earth rotation rate, rad/s (GMST rate).
const OMEGA_EARTH_RAD_S: f64 = 7.2921150e-5;
/// UNITS NOTE — named unit-conversion point: coefficients are nT, fields are
/// returned in tesla.
const NT_TO_TESLA: f64 = 1.0e-9;
/// Fail-soft radius floor (km): positions closer to the geocenter than this
/// return a zero field instead of blowing up the 1/r^(n+2) kernel.
const MIN_RADIUS_KM: f64 = 1.0;
/// Maximum spherical-harmonic degree carried by the IGRF-14 table.
const N_MAX_TABLE: usize = 13;
/// Flat (n, m) stride: index = n * COEFF_STRIDE + m.
const COEFF_STRIDE: usize = N_MAX_TABLE + 1;
/// Flat coefficient-table length.
const COEFF_LEN: usize = COEFF_STRIDE * COEFF_STRIDE;
/// Number of definitive main-field knot epochs (1900.0, 1905.0, ..., 2025.0).
const N_EPOCHS: usize = 26;
/// First main-field knot epoch (decimal year).
const EPOCH_FIRST_YEAR: f64 = 1900.0;
/// Knot spacing (years).
const EPOCH_STEP_YR: f64 = 5.0;
/// Last main-field knot epoch; secular variation extrapolates beyond it.
const LAST_KNOT_YEAR: f64 = 2025.0;
/// Pole clamp for the 1/sin(theta) factor in Bphi (see module docs).
const SIN_THETA_MIN: f64 = 1.0e-12;
/// Expected float count per data row: 26 main-field epochs + 1 SV value.
const FLOATS_PER_ROW: usize = N_EPOCHS + 1;
/// Max entries in the process-global from_file coefficient cache.
const MAX_FILE_CACHE_ENTRIES: usize = 4;

/// Error raised while loading/parsing an IGRF coefficient file.
///
/// Mirrors the `CoefficientLoadError` pattern of
/// `environment/gravity/coefficient_service.rs` (thiserror, converted into
/// [`LeibnizError::External`]).
#[derive(Debug, thiserror::Error)]
enum IgrfCoefficientLoadError {
    #[error("IGRF coefficient file not found: {0}")]
    NotFound(String),
    #[error("failed to read IGRF coefficient file '{path}'")]
    Read {
        path: String,
        #[source]
        source: std::io::Error,
    },
    #[error("malformed IGRF coefficient data in '{source_label}' line {line_no}: {reason}")]
    Malformed {
        source_label: String,
        line_no: usize,
        reason: String,
    },
    #[error("incomplete IGRF coefficient table in '{source_label}': {reason}")]
    Incomplete {
        source_label: String,
        reason: String,
    },
}

impl From<IgrfCoefficientLoadError> for LeibnizError {
    fn from(err: IgrfCoefficientLoadError) -> Self {
        LeibnizError::External(Box::new(err))
    }
}

/// Support Fortran `D`/`d` exponents by rewriting them to `E`/`e` before
/// parsing (same precedent as gravity's `parse_fortran_float`).
fn parse_fortran_float(token: &str) -> Option<f64> {
    token.replace('D', "E").replace('d', "e").parse::<f64>().ok()
}

/// Parsed IGRF-14 coefficient table: per (n, m) with flat index
/// `n * COEFF_STRIDE + m`, the 26-epoch main-field arrays (nT) and the
/// secular-variation values (nT/year, valid 2025-2030) for g and h.
struct IgrfCoefficientTable {
    g_main: Vec<[f64; N_EPOCHS]>,
    h_main: Vec<[f64; N_EPOCHS]>,
    g_sv: Vec<f64>,
    h_sv: Vec<f64>,
}

impl IgrfCoefficientTable {
    /// Gauss coefficient (nT) at decimal-year epoch `e` (validated to lie in
    /// [1900.0, 2030.0]): linear interpolation between knots (exact at the
    /// knots), linear secular-variation extrapolation in (2025.0, 2030.0].
    fn coeff_at_epoch(main: &[f64; N_EPOCHS], sv: f64, e: f64) -> f64 {
        if e <= LAST_KNOT_YEAR {
            let i = (((e - EPOCH_FIRST_YEAR) / EPOCH_STEP_YR).floor() as usize)
                .min(N_EPOCHS - 2);
            let t = (e - (EPOCH_FIRST_YEAR + EPOCH_STEP_YR * i as f64)) / EPOCH_STEP_YR;
            main[i] * (1.0 - t) + main[i + 1] * t
        } else {
            main[N_EPOCHS - 1] + (e - LAST_KNOT_YEAR) * sv
        }
    }
}

/// Parse the IGRF-14 coefficient text format (see NOAA/IAGA
/// `igrf14coeffs.txt`): `#`-prefixed comments, header lines whose 2nd/3rd
/// whitespace tokens do not parse as usize, then data rows
/// `g|h n m <26 main-field values> <1 SV value>`.
fn parse_igrf_text(
    text: &str,
    source_label: &str,
) -> Result<IgrfCoefficientTable, IgrfCoefficientLoadError> {
    let malformed = |line_no: usize, reason: String| IgrfCoefficientLoadError::Malformed {
        source_label: source_label.to_string(),
        line_no,
        reason,
    };

    let mut g_main = vec![[0.0; N_EPOCHS]; COEFF_LEN];
    let mut h_main = vec![[0.0; N_EPOCHS]; COEFF_LEN];
    let mut g_sv = vec![0.0; COEFF_LEN];
    let mut h_sv = vec![0.0; COEFF_LEN];
    let mut g_seen = vec![false; COEFF_LEN];
    let mut h_seen = vec![false; COEFF_LEN];

    for (line_idx, raw_line) in text.lines().enumerate() {
        let line_no = line_idx + 1;
        let line = raw_line.trim();
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        let tokens: Vec<&str> = line.split_whitespace().collect();
        // Header lines: 2nd or 3rd token does not parse as usize.
        let (Some(n), Some(m)) = (
            tokens.get(1).and_then(|t| t.parse::<usize>().ok()),
            tokens.get(2).and_then(|t| t.parse::<usize>().ok()),
        ) else {
            continue;
        };

        // Data line: validate strictly from here on.
        let kind = tokens[0];
        if kind != "g" && kind != "h" {
            return Err(malformed(
                line_no,
                format!("first token must be 'g' or 'h' (got '{kind}')"),
            ));
        }
        if n == 0 || n > N_MAX_TABLE {
            return Err(malformed(
                line_no,
                format!("degree n must be within 1..=13 (got {n})"),
            ));
        }
        if m > n {
            return Err(malformed(
                line_no,
                format!("order m must satisfy m <= n (got n={n}, m={m})"),
            ));
        }
        let float_tokens = &tokens[3..];
        if float_tokens.len() != FLOATS_PER_ROW {
            return Err(malformed(
                line_no,
                format!(
                    "expected exactly {FLOATS_PER_ROW} values (26 main-field \
                     epochs + 1 SV) but found {}",
                    float_tokens.len(),
                ),
            ));
        }
        let mut values = [0.0; FLOATS_PER_ROW];
        for (i, token) in float_tokens.iter().enumerate() {
            values[i] = parse_fortran_float(token)
                .ok_or_else(|| malformed(line_no, format!("unparsable float '{token}'")))?;
        }

        let idx = n * COEFF_STRIDE + m;
        let (seen, main, sv) = if kind == "g" {
            (&mut g_seen, &mut g_main, &mut g_sv)
        } else {
            (&mut h_seen, &mut h_main, &mut h_sv)
        };
        if seen[idx] {
            return Err(malformed(
                line_no,
                format!("duplicate {kind}({n},{m}) coefficient row"),
            ));
        }
        seen[idx] = true;
        main[idx][..N_EPOCHS].copy_from_slice(&values[..N_EPOCHS]);
        sv[idx] = values[N_EPOCHS];
    }

    // Completeness: every g(n, m) row for n 1..=13, m 0..=n must be present;
    // h rows are required for m 1..=n (h(n, 0) is absent by convention).
    for n in 1..=N_MAX_TABLE {
        for m in 0..=n {
            let idx = n * COEFF_STRIDE + m;
            if !g_seen[idx] {
                return Err(IgrfCoefficientLoadError::Incomplete {
                    source_label: source_label.to_string(),
                    reason: format!("missing g({n},{m}) coefficient row"),
                });
            }
            if m > 0 && !h_seen[idx] {
                return Err(IgrfCoefficientLoadError::Incomplete {
                    source_label: source_label.to_string(),
                    reason: format!("missing h({n},{m}) coefficient row"),
                });
            }
        }
    }

    Ok(IgrfCoefficientTable {
        g_main,
        h_main,
        g_sv,
        h_sv,
    })
}

/// Parsed embedded coefficient table, memoized process-wide.
fn embedded_table() -> LeibnizResult<&'static IgrfCoefficientTable> {
    static TABLE: OnceLock<Result<IgrfCoefficientTable, String>> = OnceLock::new();
    TABLE
        .get_or_init(|| {
            parse_igrf_text(
                include_str!("data/igrf14coeffs.txt"),
                "embedded igrf14coeffs.txt",
            )
            .map_err(|e| e.to_string())
        })
        .as_ref()
        .map_err(|msg| LeibnizError::validation(msg.clone()))
}

#[derive(Default)]
struct FileCacheState {
    entries: HashMap<String, Arc<IgrfCoefficientTable>>,
    insertion_order: VecDeque<String>,
}

static FILE_CACHE: OnceLock<Mutex<FileCacheState>> = OnceLock::new();

/// Load and parse an on-disk IGRF coefficient file through a small
/// process-global FIFO cache (max [`MAX_FILE_CACHE_ENTRIES`] entries, keyed by
/// canonicalized path) so repeated loads are cheap — mirroring the gravity
/// coefficient-service loading pattern.
fn load_table_cached(path: &str) -> LeibnizResult<Arc<IgrfCoefficientTable>> {
    let key = std::fs::canonicalize(path)
        .ok()
        .map(|p| p.to_string_lossy().to_string())
        .unwrap_or_else(|| path.to_string());
    let cache = FILE_CACHE.get_or_init(|| Mutex::new(FileCacheState::default()));
    {
        let guard = cache
            .lock()
            .map_err(|_| LeibnizError::runtime("IGRF coefficient cache mutex is poisoned"))?;
        if let Some(v) = guard.entries.get(&key) {
            return Ok(Arc::clone(v));
        }
    }

    let p = std::path::Path::new(path);
    if !p.exists() {
        return Err(IgrfCoefficientLoadError::NotFound(path.to_string()).into());
    }
    let text = std::fs::read_to_string(p).map_err(|source| IgrfCoefficientLoadError::Read {
        path: path.to_string(),
        source,
    })?;
    let table = Arc::new(parse_igrf_text(&text, path)?);

    let mut guard = cache
        .lock()
        .map_err(|_| LeibnizError::runtime("IGRF coefficient cache mutex is poisoned"))?;
    if let Some(existing) = guard.entries.get(&key) {
        return Ok(Arc::clone(existing));
    }
    while guard.entries.len() >= MAX_FILE_CACHE_ENTRIES {
        if let Some(oldest_key) = guard.insertion_order.pop_front() {
            guard.entries.remove(&oldest_key);
        } else {
            break;
        }
    }
    guard.insertion_order.push_back(key.clone());
    guard.entries.insert(key, Arc::clone(&table));
    Ok(table)
}

/// Full IGRF-14 spherical-harmonic geomagnetic field model.
///
/// Coefficients are Schmidt semi-normalized Gauss coefficients (nT)
/// interpolated/extrapolated to the construction epoch and frozen (see module
/// docs). `n_max` is the truncation degree (1..=13).
pub struct IgrfFieldModel {
    gmst0_rad: f64,
    n_max: u8,
    /// Gauss g coefficients (nT) at the construction epoch, flat index
    /// `n * COEFF_STRIDE + m`.
    g_nt: Vec<f64>,
    /// Gauss h coefficients (nT) at the construction epoch, same indexing
    /// (h(n, 0) entries are zero by convention).
    h_nt: Vec<f64>,
}

impl IgrfFieldModel {
    /// Build the model from the embedded official IGRF-14 coefficients at the
    /// given decimal-year epoch.
    pub fn new(epoch_decimal_year: f64, gmst0_rad: f64, n_max: u8) -> LeibnizResult<Self> {
        MagneticFieldConfig::Igrf {
            epoch_decimal_year,
            gmst0_rad,
            n_max,
        }
        .validate()?;
        let table = embedded_table()?;
        Ok(Self::from_table(table, epoch_decimal_year, gmst0_rad, n_max))
    }

    /// Build the model from an on-disk IGRF coefficient file at `path`.
    pub fn from_file(
        path: &str,
        epoch_decimal_year: f64,
        gmst0_rad: f64,
        n_max: u8,
    ) -> LeibnizResult<Self> {
        MagneticFieldConfig::Igrf {
            epoch_decimal_year,
            gmst0_rad,
            n_max,
        }
        .validate()?;
        let table = load_table_cached(path)?;
        Ok(Self::from_table(&table, epoch_decimal_year, gmst0_rad, n_max))
    }

    /// Freeze the Gauss coefficients at `epoch_decimal_year` (see module docs:
    /// they do NOT evolve with `t_s`).
    fn from_table(
        table: &IgrfCoefficientTable,
        epoch_decimal_year: f64,
        gmst0_rad: f64,
        n_max: u8,
    ) -> Self {
        let mut g_nt = vec![0.0; COEFF_LEN];
        let mut h_nt = vec![0.0; COEFF_LEN];
        for n in 1..=(n_max as usize).min(N_MAX_TABLE) {
            for m in 0..=n {
                let idx = n * COEFF_STRIDE + m;
                g_nt[idx] = IgrfCoefficientTable::coeff_at_epoch(
                    &table.g_main[idx],
                    table.g_sv[idx],
                    epoch_decimal_year,
                );
                h_nt[idx] = IgrfCoefficientTable::coeff_at_epoch(
                    &table.h_main[idx],
                    table.h_sv[idx],
                    epoch_decimal_year,
                );
            }
        }
        Self {
            gmst0_rad,
            n_max,
            g_nt,
            h_nt,
        }
    }

    /// Field vector in tesla on Earth-fixed (ECEF) axes at ECEF position
    /// `r_ecef_km` (km); `_t_s` is seconds since the model epoch (unused: the
    /// coefficients are frozen at the construction epoch).
    ///
    /// Fail-soft: non-finite positions, positions whose squared norm
    /// overflows f64 (component magnitudes above ~1.3e154 km), or
    /// `|r| < 1 km` return `[0.0; 3]`. At the exact geographic pole the
    /// azimuthal component degrades gracefully (clamped `1/sin(theta)`)
    /// and stays finite.
    pub fn b_field_ecef_t(&self, _t_s: f64, r_ecef_km: [f64; 3]) -> [f64; 3] {
        if !is_finite_vec3(r_ecef_km) {
            return [0.0; 3];
        }
        let [x, y, z] = r_ecef_km;
        let r = norm3(r_ecef_km);
        // Fail-soft: components above ~1.3e154 km overflow the squared norm
        // to infinity, which would turn `st = sqrt(x^2 + y^2) / r` into
        // inf/inf = NaN and poison the whole Legendre recursion. Guard the
        // overflowed radius here and return exact zeros, matching
        // `DipoleFieldModel` on the same degenerate inputs.
        if !r.is_finite() || r < MIN_RADIUS_KM {
            return [0.0; 3];
        }
        let n_max = self.n_max as usize;
        let ct = z / r;
        let st = (x * x + y * y).sqrt() / r;
        let phi = y.atan2(x);

        // Schmidt semi-normalized associated Legendre values S(n, m) and
        // theta-derivatives dS(n, m), built by the standard diagonal +
        // three-term recursion.
        let mut s = [[0.0_f64; COEFF_STRIDE]; COEFF_STRIDE];
        let mut ds = [[0.0_f64; COEFF_STRIDE]; COEFF_STRIDE];
        s[0][0] = 1.0;
        ds[0][0] = 0.0;
        for n in 1..=n_max {
            // Diagonal term.
            let f = if n == 1 {
                1.0
            } else {
                ((2 * n - 1) as f64 / (2 * n) as f64).sqrt()
            };
            s[n][n] = f * st * s[n - 1][n - 1];
            ds[n][n] = f * (st * ds[n - 1][n - 1] + ct * s[n - 1][n - 1]);
            // Off-diagonal terms.
            for m in 0..n {
                let nn = (n * n) as f64;
                let mm = (m * m) as f64;
                let c1 = (2 * n - 1) as f64 / (nn - mm).sqrt();
                let c2 = ((((n - 1) * (n - 1)) as f64 - mm) / (nn - mm)).sqrt();
                // S(n-2, m) and dS(n-2, m) are 0 when n-2 < m.
                let (s2, ds2) = if n >= 2 && n - 2 >= m {
                    (s[n - 2][m], ds[n - 2][m])
                } else {
                    (0.0, 0.0)
                };
                s[n][m] = c1 * ct * s[n - 1][m] - c2 * s2;
                ds[n][m] = c1 * (ct * ds[n - 1][m] - st * s[n - 1][m]) - c2 * ds2;
            }
        }

        // Field sums (B = -grad V) in local spherical components (nT).
        let a_over_r = A_KM / r;
        // (a/r)^(n+2), iteratively updated; starts at n = 1.
        let mut ar = a_over_r * a_over_r * a_over_r;
        // Pole clamp for the 1/sin(theta) factor (see module docs).
        let st_safe = st.max(SIN_THETA_MIN);
        let mut b_r = 0.0;
        let mut b_theta = 0.0;
        let mut b_phi = 0.0;
        for n in 1..=n_max {
            for m in 0..=n {
                let idx = n * COEFF_STRIDE + m;
                let g = self.g_nt[idx];
                let h = self.h_nt[idx];
                let (sm, cm) = (m as f64 * phi).sin_cos();
                let gh = g * cm + h * sm;
                b_r += ar * (n as f64 + 1.0) * gh * s[n][m];
                b_theta -= ar * gh * ds[n][m];
                b_phi -= ar * (m as f64) * (h * cm - g * sm) * s[n][m] / st_safe;
            }
            ar *= a_over_r;
        }

        // Spherical to cartesian ECEF: r_hat, theta_hat, phi_hat basis.
        let (sp, cp) = phi.sin_cos();
        let r_hat = [st * cp, st * sp, ct];
        let theta_hat = [ct * cp, ct * sp, -st];
        let phi_hat = [-sp, cp, 0.0];
        let b_nt = [
            b_r * r_hat[0] + b_theta * theta_hat[0] + b_phi * phi_hat[0],
            b_r * r_hat[1] + b_theta * theta_hat[1] + b_phi * phi_hat[1],
            b_r * r_hat[2] + b_theta * theta_hat[2] + b_phi * phi_hat[2],
        ];
        scale3(b_nt, NT_TO_TESLA)
    }
}

impl MagneticFieldModel for IgrfFieldModel {
    fn model_id(&self) -> &'static str {
        "igrf14"
    }

    fn b_field_i_t(&self, t_s: f64, r_i_km: [f64; 3]) -> [f64; 3] {
        // Fail-soft: a non-finite time makes theta (and hence the sin/cos
        // back-rotation below) NaN even though the ECEF kernel fail-softs to
        // a zero field, so guard it here and return exact zeros.
        if !t_s.is_finite() {
            return [0.0; 3];
        }
        // GMST-only J2000 -> ECEF frame rotation R3(theta); see module docs.
        let theta = self.gmst0_rad + OMEGA_EARTH_RAD_S * t_s;
        let (sin_t, cos_t) = theta.sin_cos();
        let [x_i, y_i, z_i] = r_i_km;
        let r_ecef_km = [x_i * cos_t + y_i * sin_t, -x_i * sin_t + y_i * cos_t, z_i];
        let [bx_e, by_e, bz_e] = self.b_field_ecef_t(t_s, r_ecef_km);
        // Rotate the field back with R3(theta)^T (ECEF -> J2000).
        [
            bx_e * cos_t - by_e * sin_t,
            bx_e * sin_t + by_e * cos_t,
            bz_e,
        ]
    }
}
