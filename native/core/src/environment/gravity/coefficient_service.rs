use std::{
    collections::{HashMap, VecDeque},
    io::{BufRead, BufReader},
    sync::{Arc, Mutex, OnceLock},
};

use super::coefficients::{
    EGM2008_SOURCE_MAX_DEGREE, EGM2008_SOURCE_MAX_ORDER, SPHERICAL_HARMONIC_EXECUTION_MAX_DEGREE,
    SphericalHarmonicCoefficients, SphericalHarmonicTruncation,
};
use crate::{
    dynamics::dynamics::cache::{CacheHandle, CachePolicy, CacheScope, CacheSnapshot},
    environment::source_snapshot::{ContentSourceIdentity, SourceFileCache, ValidatedSource},
    runtime::errors::{LeibnizError, LeibnizResult},
};

const MAX_CACHE_ENTRIES: usize = 8;
const MAX_SOURCE_CACHE_ENTRIES: usize = 4;
const MAX_GRAVITY_SOURCE_BYTES: u64 = 512 * 1024 * 1024;

#[derive(Clone, PartialEq, Eq, Hash)]
struct GravityProjectionKey {
    source_identity: ContentSourceIdentity,
    truncation: SphericalHarmonicTruncation,
}

#[derive(Default)]
struct CacheState {
    entries: HashMap<GravityProjectionKey, Arc<SphericalHarmonicCoefficients>>,
    insertion_order: VecDeque<GravityProjectionKey>,
}

static COEFF_CACHE: OnceLock<Mutex<CacheState>> = OnceLock::new();

fn source_cache() -> &'static SourceFileCache<GravitySourceTable> {
    static CACHE: OnceLock<SourceFileCache<GravitySourceTable>> = OnceLock::new();
    CACHE.get_or_init(|| {
        SourceFileCache::new(
            "gravity coefficient",
            MAX_SOURCE_CACHE_ENTRIES,
            MAX_GRAVITY_SOURCE_BYTES,
        )
    })
}

fn cache_handle() -> &'static CacheHandle {
    static HANDLE: OnceLock<CacheHandle> = OnceLock::new();
    HANDLE.get_or_init(|| {
        let handle = CacheHandle::new(CachePolicy::fifo(
            "cache.gravity.coefficients",
            CacheScope::Process,
            MAX_CACHE_ENTRIES,
        ));
        handle.set_entries(0);
        handle
    })
}

pub(crate) struct SphericalHarmonicCoefficientService;

#[derive(Clone)]
pub(crate) struct SphericalHarmonicSourceSnapshot {
    source: Arc<ValidatedSource<GravitySourceTable>>,
}

impl SphericalHarmonicCoefficientService {
    pub(crate) fn source_snapshot(
        path: &str,
        required_truncation: SphericalHarmonicTruncation,
    ) -> LeibnizResult<SphericalHarmonicSourceSnapshot> {
        let source = source_cache().load(path, |bytes, source_label| {
            let table = parse_source_table(BufReader::new(bytes), source_label)
                .map_err(LeibnizError::from)?;
            // A structurally valid source is admitted only if it can satisfy
            // the load that discovered it. Later truncations are projected
            // independently from the same immutable table.
            table
                .project(required_truncation, source_label)
                .map_err(LeibnizError::from)?;
            Ok(table)
        })?;
        project_source(&source, required_truncation)?;
        Ok(SphericalHarmonicSourceSnapshot { source })
    }

    pub(crate) fn load_from_snapshot(
        snapshot: &SphericalHarmonicSourceSnapshot,
        truncation: SphericalHarmonicTruncation,
    ) -> LeibnizResult<Arc<SphericalHarmonicCoefficients>> {
        let key = GravityProjectionKey {
            source_identity: snapshot.source.identity().clone(),
            truncation,
        };
        let cache = COEFF_CACHE.get_or_init(|| Mutex::new(CacheState::default()));
        {
            let guard = cache.lock().map_err(|_| {
                LeibnizError::runtime("gravity coefficient cache mutex is poisoned")
            })?;
            if let Some(value) = guard.entries.get(&key) {
                cache_handle().record_hit();
                return Ok(Arc::clone(value));
            }
        }

        cache_handle().record_miss();
        let coefficients = Arc::new(project_source(&snapshot.source, truncation)?);
        let mut guard = cache
            .lock()
            .map_err(|_| LeibnizError::runtime("gravity coefficient cache mutex is poisoned"))?;
        if let Some(existing) = guard.entries.get(&key) {
            cache_handle().record_hit();
            return Ok(Arc::clone(existing));
        }
        while guard.entries.len() >= MAX_CACHE_ENTRIES {
            if let Some(oldest_key) = guard.insertion_order.pop_front() {
                if guard.entries.remove(&oldest_key).is_some() {
                    cache_handle().record_eviction();
                }
            } else {
                break;
            }
        }
        guard.insertion_order.push_back(key.clone());
        guard.entries.insert(key, Arc::clone(&coefficients));
        cache_handle().set_entries(guard.entries.len());
        Ok(coefficients)
    }

    pub(crate) fn load(
        path: &str,
        truncation: SphericalHarmonicTruncation,
    ) -> LeibnizResult<Arc<SphericalHarmonicCoefficients>> {
        let snapshot = Self::source_snapshot(path, truncation)?;
        Self::load_from_snapshot(&snapshot, truncation)
    }
}

pub fn gravity_coeff_cache_snapshot() -> CacheSnapshot {
    cache_handle().snapshot()
}

#[derive(Debug, thiserror::Error)]
enum CoefficientLoadError {
    #[error("error reading gravity coefficient file '{path}' at line {line_no}")]
    Read {
        path: String,
        line_no: usize,
        #[source]
        source: std::io::Error,
    },
    #[error("malformed gravity coefficient data in '{path}' at line {line_no}: {reason}")]
    Malformed {
        path: String,
        line_no: usize,
        reason: String,
    },
    #[error("incomplete gravity coefficient data in '{path}': missing C/S pair for n={n}, m={m}")]
    Missing { path: String, n: usize, m: usize },
    #[error("invalid gravity coefficient table in '{path}': {reason}")]
    InvalidTable { path: String, reason: String },
}

impl From<CoefficientLoadError> for LeibnizError {
    fn from(error: CoefficientLoadError) -> Self {
        LeibnizError::External(Box::new(error))
    }
}

fn malformed(path: &str, line_no: usize, reason: impl Into<String>) -> CoefficientLoadError {
    CoefficientLoadError::Malformed {
        path: path.to_string(),
        line_no,
        reason: reason.into(),
    }
}

fn parse_fortran_float(
    token: &str,
    path: &str,
    line_no: usize,
    component: &str,
) -> Result<f64, CoefficientLoadError> {
    let value = token
        .replace('D', "E")
        .replace('d', "e")
        .parse::<f64>()
        .map_err(|error| {
            malformed(
                path,
                line_no,
                format!("failed to parse {component} coefficient '{token}': {error}"),
            )
        })?;
    if !value.is_finite() {
        return Err(malformed(
            path,
            line_no,
            format!("{component} coefficient must be finite, got '{token}'"),
        ));
    }
    Ok(value)
}

#[derive(Debug, Clone, Copy)]
struct GravitySourceRow {
    n: u16,
    m: u16,
    values: [f64; 2],
}

#[derive(Debug)]
struct GravitySourceTable {
    executable_rows: Box<[GravitySourceRow]>,
}

impl GravitySourceTable {
    fn project(
        &self,
        truncation: SphericalHarmonicTruncation,
        path: &str,
    ) -> Result<SphericalHarmonicCoefficients, CoefficientLoadError> {
        let mut required = vec![None; truncation.coefficient_count()];
        for row in &self.executable_rows {
            if let Some(index) = truncation.coefficient_index(row.n as usize, row.m as usize) {
                required[index] = Some(row.values);
            }
        }

        for n in 2..=truncation.degree() {
            for m in 0..=n.min(truncation.order()) {
                let index = truncation.coefficient_index(n, m).ok_or_else(|| {
                    CoefficientLoadError::InvalidTable {
                        path: path.to_string(),
                        reason: format!("validated truncation has no index for n={n}, m={m}"),
                    }
                })?;
                if required[index].is_none() {
                    return Err(CoefficientLoadError::Missing {
                        path: path.to_string(),
                        n,
                        m,
                    });
                }
            }
        }

        let values = required.into_iter().flatten().collect();
        SphericalHarmonicCoefficients::from_complete_values(truncation, values).map_err(|reason| {
            CoefficientLoadError::InvalidTable {
                path: path.to_string(),
                reason,
            }
        })
    }
}

fn parse_source_table<R: BufRead>(
    reader: R,
    path: &str,
) -> Result<GravitySourceTable, CoefficientLoadError> {
    let mut executable_rows = Vec::new();
    let mut previous: Option<(usize, usize)> = None;

    for (line_index, line_result) in reader.lines().enumerate() {
        let line_no = line_index + 1;
        let line = line_result.map_err(|source| CoefficientLoadError::Read {
            path: path.to_string(),
            line_no,
            source,
        })?;
        let line = line.trim();
        if line.is_empty() || line.starts_with('#') || line.starts_with('%') {
            continue;
        }

        let mut tokens = line.split_whitespace();
        let n_token = tokens
            .next()
            .ok_or_else(|| malformed(path, line_no, "missing degree n"))?;
        let m_token = tokens
            .next()
            .ok_or_else(|| malformed(path, line_no, "missing order m"))?;
        let c_token = tokens
            .next()
            .ok_or_else(|| malformed(path, line_no, "missing C coefficient"))?;
        let s_token = tokens
            .next()
            .ok_or_else(|| malformed(path, line_no, "missing S coefficient"))?;

        let n = n_token.parse::<usize>().map_err(|error| {
            malformed(
                path,
                line_no,
                format!("failed to parse degree n '{n_token}': {error}"),
            )
        })?;
        let m = m_token.parse::<usize>().map_err(|error| {
            malformed(
                path,
                line_no,
                format!("failed to parse order m '{m_token}': {error}"),
            )
        })?;
        if n > EGM2008_SOURCE_MAX_DEGREE {
            return Err(malformed(
                path,
                line_no,
                format!(
                    "degree n must not exceed EGM2008 source degree \
                     {EGM2008_SOURCE_MAX_DEGREE}, got {n}",
                ),
            ));
        }
        if m > n {
            return Err(malformed(
                path,
                line_no,
                format!("order m must satisfy m <= n, got n={n}, m={m}"),
            ));
        }
        let c = parse_fortran_float(c_token, path, line_no, "C")?;
        let s = parse_fortran_float(s_token, path, line_no, "S")?;
        if m > EGM2008_SOURCE_MAX_ORDER && (c != 0.0 || s != 0.0) {
            return Err(malformed(
                path,
                line_no,
                format!(
                    "order m must not exceed EGM2008 source order \
                     {EGM2008_SOURCE_MAX_ORDER} unless the row is zero padding, got {m}",
                ),
            ));
        }
        if let Some(previous) = previous {
            if (n, m) == previous {
                return Err(malformed(
                    path,
                    line_no,
                    format!("duplicate coefficient row for n={n}, m={m}"),
                ));
            }
            if (n, m) < previous {
                return Err(malformed(
                    path,
                    line_no,
                    format!(
                        "coefficient rows must be ordered by (n, m); ({n}, {m}) follows \
                         ({}, {})",
                        previous.0, previous.1,
                    ),
                ));
            }
        }
        previous = Some((n, m));

        if n <= SPHERICAL_HARMONIC_EXECUTION_MAX_DEGREE {
            executable_rows.push(GravitySourceRow {
                n: n as u16,
                m: m as u16,
                values: [c, s],
            });
        }
    }

    Ok(GravitySourceTable {
        executable_rows: executable_rows.into_boxed_slice(),
    })
}

#[cfg(test)]
fn parse_coefficients<R: BufRead>(
    reader: R,
    path: &str,
    truncation: SphericalHarmonicTruncation,
) -> Result<SphericalHarmonicCoefficients, CoefficientLoadError> {
    parse_source_table(reader, path)?.project(truncation, path)
}

fn project_source(
    source: &ValidatedSource<GravitySourceTable>,
    truncation: SphericalHarmonicTruncation,
) -> LeibnizResult<SphericalHarmonicCoefficients> {
    let source_label = source.identity().canonical_path().to_string_lossy();
    source
        .value()
        .project(truncation, source_label.as_ref())
        .map_err(LeibnizError::from)
}

#[cfg(test)]
mod tests {
    use std::{
        fs,
        io::Cursor,
        path::PathBuf,
        sync::{
            Arc, Barrier,
            atomic::{AtomicU64, Ordering},
        },
        thread,
        time::{SystemTime, UNIX_EPOCH},
    };

    use super::{
        MAX_GRAVITY_SOURCE_BYTES, SphericalHarmonicCoefficientService, parse_coefficients,
        source_cache,
    };
    use crate::environment::gravity::SphericalHarmonicTruncation;

    static NEXT_TEMP_PATH_ID: AtomicU64 = AtomicU64::new(0);

    fn truncation() -> SphericalHarmonicTruncation {
        SphericalHarmonicTruncation::new(2, 2).expect("test truncation should validate")
    }

    fn parse(text: &str) -> Result<(), String> {
        parse_coefficients(Cursor::new(text), "fixture.gfc", truncation())
            .map(|_| ())
            .map_err(|error| error.to_string())
    }

    fn unique_temp_path() -> PathBuf {
        let nonce = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .expect("system clock should follow the Unix epoch")
            .as_nanos();
        let sequence = NEXT_TEMP_PATH_ID.fetch_add(1, Ordering::Relaxed);
        std::env::temp_dir().join(format!(
            "leibniz-gravity-coefficients-{}-{nonce}-{sequence}.gfc",
            std::process::id(),
        ))
    }

    fn degree_two_fixture(c_21: &str) -> String {
        format!("2 0 -4.84e-4 0.0\n2 1 {c_21} 2.0e-9\n2 2 3.0e-6 -2.0e-6\n")
    }

    fn degree_three_fixture() -> String {
        format!(
            "{}3 0 4.0e-9 0.0\n3 1 5.0e-9 6.0e-9\n3 2 7.0e-9 8.0e-9\n3 3 9.0e-9 1.0e-8\n",
            degree_two_fixture("1.0e-9"),
        )
    }

    fn replace_file(path: &PathBuf, contents: &str) {
        let replacement = path.with_extension("replacement.gfc");
        fs::write(&replacement, contents).expect("replacement fixture should be written");
        if fs::rename(&replacement, path).is_err() {
            fs::remove_file(path).expect("existing fixture should be removable");
            fs::rename(replacement, path).expect("replacement fixture should be installed");
        }
    }

    #[test]
    fn coefficient_loader_accepts_complete_finite_fortran_exponent_data() {
        parse(
            "# normalized coefficients\n2 0 -4.84D-4 0.0\n2 1 1.0e-9 2.0e-9\n2 2 3.0e-6 -2.0e-6\n",
        )
        .expect("complete coefficient data should parse");
    }

    #[test]
    fn coefficient_loader_accepts_standard_egm2008_zero_padded_tail() {
        parse(
            "2 0 -4.84e-4 0.0\n2 1 1.0e-9 2.0e-9\n2 2 3.0e-6 -2.0e-6\n2160 2160 0.0 0.0\n2190 2190 -0.0 0.0\n",
        )
        .expect("zero rows beyond the nominal source order are standard EGM2008 padding");
    }

    #[test]
    fn coefficient_loader_rejects_malformed_data_row_instead_of_skipping_it() {
        let error = parse("2 0 -4.84e-4\n").expect_err("truncated row must fail");
        assert!(error.contains("line 1") && error.contains("missing S coefficient"));
    }

    #[test]
    fn coefficient_loader_rejects_missing_required_coefficient_instead_of_zero_filling() {
        let error =
            parse("2 0 -4.84e-4 0.0\n2 2 3.0e-6 -2.0e-6\n").expect_err("missing (2,1) must fail");
        assert!(error.contains("missing C/S pair for n=2, m=1"));
    }

    #[test]
    fn coefficient_loader_rejects_duplicate_rows() {
        let error =
            parse("2 0 -4.84e-4 0.0\n2 0 -4.84e-4 0.0\n2 1 1.0e-9 2.0e-9\n2 2 3.0e-6 -2.0e-6\n")
                .expect_err("duplicate rows must fail");
        assert!(error.contains("line 2") && error.contains("duplicate"));
    }

    #[test]
    fn coefficient_loader_rejects_out_of_order_rows_without_early_truncation() {
        let error =
            parse("2 0 -4.84e-4 0.0\n3 0 1.0e-9 0.0\n2 1 1.0e-9 2.0e-9\n2 2 3.0e-6 -2.0e-6\n")
                .expect_err("out-of-order rows must fail");
        assert!(error.contains("line 3") && error.contains("must be ordered"));
    }

    #[test]
    fn coefficient_loader_rejects_nonfinite_coefficients() {
        let error = parse("2 0 NaN 0.0\n2 1 1.0e-9 2.0e-9\n2 2 3.0e-6 -2.0e-6\n")
            .expect_err("non-finite coefficients must fail");
        assert!(error.contains("line 1") && error.contains("must be finite"));
    }

    #[test]
    fn coefficient_loader_rejects_rows_beyond_source_degree_or_order() {
        let degree_error =
            parse("2191 0 1.0e-9 0.0\n").expect_err("degree beyond the EGM2008 source must fail");
        assert!(degree_error.contains("line 1") && degree_error.contains("source degree 2190"));

        let order_error =
            parse("2160 2160 1.0e-9 0.0\n").expect_err("order beyond the EGM2008 source must fail");
        assert!(order_error.contains("line 1") && order_error.contains("source order 2159"));
    }

    #[test]
    fn coefficient_loader_never_caches_an_invalid_table() {
        let path = unique_temp_path();
        let path_text = path.to_string_lossy().into_owned();
        fs::write(&path, "2 0 -4.84e-4\n").expect("invalid fixture should be written");

        SphericalHarmonicCoefficientService::load(&path_text, truncation())
            .expect_err("invalid coefficient data must fail without cache admission");

        fs::write(
            &path,
            "2 0 -4.84e-4 0.0\n2 1 1.0e-9 2.0e-9\n2 2 3.0e-6 -2.0e-6\n",
        )
        .expect("valid replacement fixture should be written");
        let coefficients = SphericalHarmonicCoefficientService::load(&path_text, truncation())
            .expect("valid replacement must load after an invalid attempt");

        assert_eq!(coefficients.coefficient(2, 1), [1.0e-9, 2.0e-9]);
        fs::remove_file(path).expect("temporary coefficient fixture should be removed");
    }

    #[test]
    fn gravity_cache_reloads_when_coefficient_source_at_same_path_changes() {
        let path = unique_temp_path();
        let path_text = path.to_string_lossy().into_owned();
        fs::write(&path, degree_two_fixture("1.0e-9")).expect("initial fixture should be written");
        let first = SphericalHarmonicCoefficientService::load(&path_text, truncation())
            .expect("initial source should load");

        // Same-length in-place rewrite: freshness cannot rely on path or size.
        fs::write(&path, degree_two_fixture("9.0e-9"))
            .expect("replacement fixture should be written in place");
        let second = SphericalHarmonicCoefficientService::load(&path_text, truncation())
            .expect("replacement source should load");

        assert!(!Arc::ptr_eq(&first, &second));
        assert_eq!(first.coefficient(2, 1), [1.0e-9, 2.0e-9]);
        assert_eq!(second.coefficient(2, 1), [9.0e-9, 2.0e-9]);
        assert_eq!(source_cache().read_count(&path_text), 2);
        fs::remove_file(path).expect("temporary coefficient fixture should be removed");
    }

    #[test]
    fn gravity_truncation_projections_share_one_validated_source_snapshot_without_reopening() {
        let path = unique_temp_path();
        let path_text = path.to_string_lossy().into_owned();
        fs::write(&path, degree_three_fixture()).expect("source fixture should be written");

        let snapshot =
            SphericalHarmonicCoefficientService::source_snapshot(&path_text, truncation())
                .expect("source snapshot should load");
        let reads_after_first = source_cache().read_count(&path_text);
        let degree_two =
            SphericalHarmonicCoefficientService::load_from_snapshot(&snapshot, truncation())
                .expect("degree-two projection should load");
        let degree_three = SphericalHarmonicCoefficientService::load_from_snapshot(
            &snapshot,
            SphericalHarmonicTruncation::new(3, 3)
                .expect("degree-three truncation should validate"),
        )
        .expect("degree-three projection should load from the same source snapshot");

        assert_eq!(reads_after_first, 1);
        assert_eq!(source_cache().read_count(&path_text), reads_after_first);
        assert_eq!(degree_two.coefficient(2, 2), [3.0e-6, -2.0e-6]);
        assert_eq!(degree_three.coefficient(3, 3), [9.0e-9, 1.0e-8]);
        fs::remove_file(path).expect("temporary coefficient fixture should be removed");
    }

    #[test]
    fn concurrent_gravity_loads_publish_one_coefficient_snapshot() {
        const THREADS: usize = 8;

        let path = unique_temp_path();
        let path_text = path.to_string_lossy().into_owned();
        fs::write(&path, degree_two_fixture("1.0e-9")).expect("source fixture should be written");
        let snapshot =
            SphericalHarmonicCoefficientService::source_snapshot(&path_text, truncation())
                .expect("source snapshot should load");
        let barrier = Arc::new(Barrier::new(THREADS));
        let handles = (0..THREADS)
            .map(|_| {
                let snapshot = snapshot.clone();
                let barrier = Arc::clone(&barrier);
                thread::spawn(move || {
                    barrier.wait();
                    SphericalHarmonicCoefficientService::load_from_snapshot(&snapshot, truncation())
                        .expect("concurrent source projection should succeed")
                })
            })
            .collect::<Vec<_>>();
        let coefficients = handles
            .into_iter()
            .map(|handle| {
                handle
                    .join()
                    .expect("source loader thread should not panic")
            })
            .collect::<Vec<_>>();

        assert!(
            coefficients[1..]
                .iter()
                .all(|candidate| Arc::ptr_eq(&coefficients[0], candidate))
        );
        assert_eq!(source_cache().read_count(&path_text), 1);
        fs::remove_file(path).expect("temporary coefficient fixture should be removed");
    }

    #[test]
    fn gravity_source_rejects_oversized_file_before_read_or_cache_admission() {
        let path = unique_temp_path();
        let path_text = path.to_string_lossy().into_owned();
        let file = fs::File::create(&path).expect("oversized fixture should be created");
        file.set_len(MAX_GRAVITY_SOURCE_BYTES + 1)
            .expect("sparse oversized fixture should be sized");

        let error = SphericalHarmonicCoefficientService::load(&path_text, truncation())
            .expect_err("oversized source must fail before allocation or parsing");
        assert!(
            error
                .to_string()
                .contains("exceeds the explicit byte limit")
        );
        assert_eq!(source_cache().read_count(&path_text), 0);

        replace_file(&path, &degree_two_fixture("1.0e-9"));
        SphericalHarmonicCoefficientService::load(&path_text, truncation())
            .expect("valid replacement must remain loadable");
        assert_eq!(source_cache().read_count(&path_text), 1);
        fs::remove_file(path).expect("temporary coefficient fixture should be removed");
    }

    #[test]
    fn coefficient_loader_does_not_treat_only_out_of_range_rows_as_complete_data() {
        let error = parse("3 0 1.0e-9 0.0\n")
            .expect_err("rows beyond the requested truncation cannot satisfy completeness");
        assert!(error.contains("missing C/S pair for n=2, m=0"));
    }

    #[test]
    fn coefficient_loader_rejects_malformed_missing_duplicate_out_of_order_or_nonfinite_data() {
        let cases = [
            "2 0 -4.84e-4\n",
            "2 0 -4.84e-4 0.0\n2 2 3.0e-6 -2.0e-6\n",
            "2 0 -4.84e-4 0.0\n2 0 -4.84e-4 0.0\n",
            "3 0 1.0e-9 0.0\n2 0 -4.84e-4 0.0\n",
            "2 0 NaN 0.0\n",
        ];

        for text in cases {
            assert!(
                parse(text).is_err(),
                "invalid coefficient fixture was accepted: {text}"
            );
        }
    }
}
