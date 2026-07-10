//! IGRF-14 full Schmidt semi-normalized spherical-harmonic field (M12).
//!
//! Units: tesla. `b_field_ecef_t` evaluates on Earth-fixed (ECEF) axes;
//! `b_field_i_t` (trait) evaluates on J2000 inertial axes with `t_s` seconds
//! since the model epoch. Positions are km. Coefficients are nT internally
//! with the single named conversion point [`super::NT_TO_TESLA`].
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

use std::sync::{Arc, OnceLock};

use super::{A_KM, GmstFrame, MIN_RADIUS_KM, MagneticFieldConfig, MagneticFieldModel, NT_TO_TESLA};
use crate::{
    environment::source_snapshot::{SourceFileCache, ValidatedSource},
    math::numerics::math::{is_finite_vec3, norm3, scale3},
    runtime::errors::{LeibnizError, LeibnizResult},
};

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
/// IGRF-14 text is about 42 KiB; one MiB leaves format headroom while bounding I/O.
const MAX_IGRF_SOURCE_BYTES: u64 = 1024 * 1024;

/// Error raised while loading/parsing an IGRF coefficient file.
///
/// Mirrors the `CoefficientLoadError` pattern of
/// `environment/gravity/coefficient_service.rs` (thiserror, converted into
/// [`LeibnizError::External`]).
#[derive(Debug, thiserror::Error)]
enum IgrfCoefficientLoadError {
    #[error("IGRF coefficient source '{source_label}' is not valid UTF-8")]
    Encoding {
        source_label: String,
        #[source]
        source: std::str::Utf8Error,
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
    token
        .replace('D', "E")
        .replace('d', "e")
        .parse::<f64>()
        .ok()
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
            let i = (((e - EPOCH_FIRST_YEAR) / EPOCH_STEP_YR).floor() as usize).min(N_EPOCHS - 2);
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
            let value = parse_fortran_float(token)
                .ok_or_else(|| malformed(line_no, format!("unparsable float '{token}'")))?;
            if !value.is_finite() {
                return Err(malformed(
                    line_no,
                    format!("coefficient value must be finite (got '{token}')"),
                ));
            }
            values[i] = value;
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

fn file_cache() -> &'static SourceFileCache<IgrfCoefficientTable> {
    static CACHE: OnceLock<SourceFileCache<IgrfCoefficientTable>> = OnceLock::new();
    CACHE.get_or_init(|| {
        SourceFileCache::new(
            "IGRF coefficient",
            MAX_FILE_CACHE_ENTRIES,
            MAX_IGRF_SOURCE_BYTES,
        )
    })
}

/// Load and parse an on-disk IGRF coefficient file through a small
/// process-global successful-only FIFO cache (max
/// [`MAX_FILE_CACHE_ENTRIES`] entries) keyed by immutable canonical-path plus
/// SHA-256 content identity. Concurrent callers share one parsed snapshot.
fn load_table_cached(path: &str) -> LeibnizResult<Arc<ValidatedSource<IgrfCoefficientTable>>> {
    file_cache().load(path, |bytes, source_label| {
        let text = std::str::from_utf8(bytes).map_err(|source| {
            LeibnizError::from(IgrfCoefficientLoadError::Encoding {
                source_label: source_label.to_string(),
                source,
            })
        })?;
        parse_igrf_text(text, source_label).map_err(LeibnizError::from)
    })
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
        Ok(Self::from_table(
            table,
            epoch_decimal_year,
            gmst0_rad,
            n_max,
        ))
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
        Ok(Self::from_table(
            table.value(),
            epoch_decimal_year,
            gmst0_rad,
            n_max,
        ))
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
    /// `r_ecef_km` (km); `t_s` is seconds since the model epoch (unused: the
    /// coefficients are frozen at the construction epoch).
    ///
    /// Non-finite time/position, an overflowed norm, or `|r| < 1 km` is an
    /// explicit error. At the exact geographic pole the azimuthal component
    /// remains finite through the documented `1/sin(theta)` clamp.
    pub fn b_field_ecef_t(&self, t_s: f64, r_ecef_km: [f64; 3]) -> LeibnizResult<[f64; 3]> {
        if !t_s.is_finite() {
            return Err(LeibnizError::validation(format!(
                "IGRF magnetic-field evaluation time must be finite, got {t_s}",
            )));
        }
        if !is_finite_vec3(r_ecef_km) {
            return Err(LeibnizError::validation(format!(
                "IGRF magnetic-field ECEF position must be finite, got {r_ecef_km:?}",
            )));
        }
        let [x, y, z] = r_ecef_km;
        let r = norm3(r_ecef_km);
        if !r.is_finite() {
            return Err(LeibnizError::validation(format!(
                "IGRF magnetic-field ECEF radius overflowed, got {r}",
            )));
        }
        if r < MIN_RADIUS_KM {
            return Err(LeibnizError::validation(format!(
                "IGRF magnetic-field ECEF radius must be at least {MIN_RADIUS_KM} km, got {r}",
            )));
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
        let field = scale3(b_nt, NT_TO_TESLA);
        if !is_finite_vec3(field) {
            return Err(LeibnizError::runtime(
                "IGRF magnetic-field evaluation produced a non-finite field",
            ));
        }
        Ok(field)
    }
}

impl MagneticFieldModel for IgrfFieldModel {
    fn model_id(&self) -> &'static str {
        "igrf14"
    }

    fn b_field_i_t(&self, t_s: f64, r_i_km: [f64; 3]) -> LeibnizResult<[f64; 3]> {
        if !t_s.is_finite() {
            return Err(LeibnizError::validation(format!(
                "IGRF magnetic-field evaluation time must be finite, got {t_s}",
            )));
        }
        if !is_finite_vec3(r_i_km) {
            return Err(LeibnizError::validation(format!(
                "IGRF magnetic-field inertial position must be finite, got {r_i_km:?}",
            )));
        }
        // GMST-only J2000 -> ECEF frame rotation R3(theta); see module docs.
        // The transform is shared with every field strategy; this model
        // contributes only its ECEF spherical-harmonic kernel.
        let frame = GmstFrame::at(self.gmst0_rad, t_s);
        let r_ecef_km = frame.j2000_to_ecef_pos(r_i_km);
        let b_ecef = self.b_field_ecef_t(t_s, r_ecef_km)?;
        let field = frame.ecef_field_to_j2000(b_ecef);
        if !is_finite_vec3(field) {
            return Err(LeibnizError::runtime(
                "IGRF magnetic-field inertial rotation produced a non-finite field",
            ));
        }
        Ok(field)
    }
}

#[cfg(test)]
mod tests {
    use std::{
        fs,
        path::PathBuf,
        sync::{
            Arc, Barrier,
            atomic::{AtomicU64, Ordering},
        },
        thread,
        time::{SystemTime, UNIX_EPOCH},
    };

    use super::{
        IgrfFieldModel, MAX_IGRF_SOURCE_BYTES, MagneticFieldModel, file_cache, load_table_cached,
    };

    static NEXT_TEMP_PATH_ID: AtomicU64 = AtomicU64::new(0);

    fn unique_temp_path() -> PathBuf {
        let nonce = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .expect("system clock should follow the Unix epoch")
            .as_nanos();
        let sequence = NEXT_TEMP_PATH_ID.fetch_add(1, Ordering::Relaxed);
        std::env::temp_dir().join(format!(
            "leibniz-igrf-coefficients-{}-{nonce}-{sequence}.txt",
            std::process::id(),
        ))
    }

    fn official_text() -> &'static str {
        include_str!("data/igrf14coeffs.txt")
    }

    fn modified_g10_2025_text() -> String {
        let output = official_text().replacen("-29350.0", "-29250.0", 1);
        assert_ne!(output, official_text());
        assert_eq!(output.len(), official_text().len());
        output
    }

    fn replace_file(path: &PathBuf, contents: &str) {
        let replacement = path.with_extension("replacement.txt");
        fs::write(&replacement, contents).expect("replacement fixture should be written");
        if fs::rename(&replacement, path).is_err() {
            fs::remove_file(path).expect("existing fixture should be removable");
            fs::rename(replacement, path).expect("replacement fixture should be installed");
        }
    }

    #[test]
    fn igrf_cache_reloads_when_coefficient_source_at_same_path_changes() {
        let path = unique_temp_path();
        let path_text = path.to_string_lossy().into_owned();
        fs::write(&path, official_text()).expect("initial IGRF fixture should be written");
        let first_source = load_table_cached(&path_text).expect("initial source should load");
        let first_model = IgrfFieldModel::from_table(first_source.value(), 2025.0, 0.0, 13);

        // Same-length in-place rewrite: freshness cannot rely on path or size.
        fs::write(&path, modified_g10_2025_text())
            .expect("replacement IGRF fixture should be written in place");
        let second_source = load_table_cached(&path_text).expect("replacement source should load");
        let second_model = IgrfFieldModel::from_table(second_source.value(), 2025.0, 0.0, 13);
        let sample = [7000.0, 0.0, 0.0];

        assert!(!Arc::ptr_eq(&first_source, &second_source));
        assert_ne!(first_source.identity(), second_source.identity());
        assert_ne!(
            first_model
                .b_field_i_t(0.0, sample)
                .expect("first field evaluates"),
            second_model
                .b_field_i_t(0.0, sample)
                .expect("second field evaluates"),
        );
        assert_eq!(file_cache().read_count(&path_text), 2);
        fs::remove_file(path).expect("temporary IGRF fixture should be removed");
    }

    #[test]
    fn igrf_rejects_nonfinite_time_position_and_invalid_radius() {
        let model = IgrfFieldModel::new(2025.0, 0.0, 13).expect("IGRF model builds");

        assert!(model.b_field_i_t(f64::NAN, [7000.0, 0.0, 0.0]).is_err());
        assert!(model.b_field_ecef_t(0.0, [f64::NAN, 0.0, 0.0]).is_err());
        assert!(model.b_field_ecef_t(0.0, [0.5, 0.0, 0.0]).is_err());
        assert!(
            model
                .b_field_ecef_t(0.0, [f64::MAX, f64::MAX, f64::MAX])
                .is_err()
        );
    }

    #[test]
    fn igrf_failed_parse_is_never_cached() {
        let path = unique_temp_path();
        let path_text = path.to_string_lossy().into_owned();
        fs::write(&path, "not an IGRF table\n").expect("invalid fixture should be written");
        assert!(
            load_table_cached(&path_text).is_err(),
            "invalid source must fail",
        );

        replace_file(&path, official_text());
        load_table_cached(&path_text).expect("valid replacement must remain loadable");

        assert_eq!(file_cache().read_count(&path_text), 2);
        fs::remove_file(path).expect("temporary IGRF fixture should be removed");
    }

    #[test]
    fn concurrent_igrf_loads_publish_one_source_snapshot() {
        const THREADS: usize = 8;

        let path = unique_temp_path();
        let path_text = path.to_string_lossy().into_owned();
        fs::write(&path, official_text()).expect("IGRF fixture should be written");
        let barrier = Arc::new(Barrier::new(THREADS));
        let handles = (0..THREADS)
            .map(|_| {
                let path_text = path_text.clone();
                let barrier = Arc::clone(&barrier);
                thread::spawn(move || {
                    barrier.wait();
                    load_table_cached(&path_text).expect("concurrent IGRF load should succeed")
                })
            })
            .collect::<Vec<_>>();
        let sources = handles
            .into_iter()
            .map(|handle| handle.join().expect("IGRF loader thread should not panic"))
            .collect::<Vec<_>>();

        assert!(
            sources[1..]
                .iter()
                .all(|candidate| Arc::ptr_eq(&sources[0], candidate))
        );
        assert_eq!(file_cache().read_count(&path_text), THREADS);
        fs::remove_file(path).expect("temporary IGRF fixture should be removed");
    }

    #[test]
    fn igrf_source_rejects_oversized_file_before_read_or_cache_admission() {
        let path = unique_temp_path();
        let path_text = path.to_string_lossy().into_owned();
        let file = fs::File::create(&path).expect("oversized fixture should be created");
        file.set_len(MAX_IGRF_SOURCE_BYTES + 1)
            .expect("sparse oversized fixture should be sized");

        let error = load_table_cached(&path_text)
            .err()
            .expect("oversized source must fail before allocation or parsing");
        assert!(
            error
                .to_string()
                .contains("exceeds the explicit byte limit")
        );
        assert_eq!(file_cache().read_count(&path_text), 0);

        replace_file(&path, official_text());
        load_table_cached(&path_text).expect("valid replacement must remain loadable");
        assert_eq!(file_cache().read_count(&path_text), 1);
        fs::remove_file(path).expect("temporary IGRF fixture should be removed");
    }
}
