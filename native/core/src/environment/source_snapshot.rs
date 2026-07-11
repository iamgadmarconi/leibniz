use std::{
    collections::{HashMap, VecDeque},
    fs::{self, File, Metadata},
    io::Read,
    path::{Path, PathBuf},
    sync::{Arc, Mutex},
    time::SystemTime,
};

use sha2::{Digest, Sha256};

use crate::runtime::errors::{LeibnizError, LeibnizResult};

const MAX_STABLE_READ_ATTEMPTS: usize = 3;

/// Immutable identity of one external coefficient source.
///
/// Canonical path identifies the configured source while the SHA-256 digest
/// and byte length identify the exact content observed by a loader.
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
pub(crate) struct ContentSourceIdentity(Arc<ContentSourceIdentityInner>);

#[derive(Debug, PartialEq, Eq, Hash)]
struct ContentSourceIdentityInner {
    canonical_path: PathBuf,
    byte_len: u64,
    sha256: [u8; 32],
}

impl ContentSourceIdentity {
    fn from_bytes(canonical_path: PathBuf, bytes: &[u8]) -> LeibnizResult<Self> {
        let byte_len = u64::try_from(bytes.len()).map_err(|_| {
            LeibnizError::validation(format!(
                "external coefficient source '{}' is too large to identify",
                canonical_path.display(),
            ))
        })?;
        let sha256 = Sha256::digest(bytes).into();
        Ok(Self(Arc::new(ContentSourceIdentityInner {
            canonical_path,
            byte_len,
            sha256,
        })))
    }

    pub(crate) fn canonical_path(&self) -> &Path {
        &self.0.canonical_path
    }
}

/// One successfully parsed value bound to the exact coefficient bytes that
/// produced it.
pub(crate) struct ValidatedSource<T> {
    identity: ContentSourceIdentity,
    value: T,
}

impl<T> ValidatedSource<T> {
    pub(crate) fn identity(&self) -> &ContentSourceIdentity {
        &self.identity
    }

    pub(crate) fn value(&self) -> &T {
        &self.value
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct FileStamp {
    len: u64,
    modified: SystemTime,
    #[cfg(unix)]
    device: u64,
    #[cfg(unix)]
    inode: u64,
    #[cfg(unix)]
    modified_seconds: i64,
    #[cfg(unix)]
    modified_nanoseconds: i64,
    #[cfg(unix)]
    changed_seconds: i64,
    #[cfg(unix)]
    changed_nanoseconds: i64,
}

impl FileStamp {
    fn from_metadata(metadata: &Metadata) -> std::io::Result<Self> {
        #[cfg(unix)]
        use std::os::unix::fs::MetadataExt;

        Ok(Self {
            len: metadata.len(),
            modified: metadata.modified()?,
            #[cfg(unix)]
            device: metadata.dev(),
            #[cfg(unix)]
            inode: metadata.ino(),
            #[cfg(unix)]
            modified_seconds: metadata.mtime(),
            #[cfg(unix)]
            modified_nanoseconds: metadata.mtime_nsec(),
            #[cfg(unix)]
            changed_seconds: metadata.ctime(),
            #[cfg(unix)]
            changed_nanoseconds: metadata.ctime_nsec(),
        })
    }
}

struct SourceCacheState<T> {
    entries: HashMap<ContentSourceIdentity, Arc<ValidatedSource<T>>>,
    insertion_order: VecDeque<ContentSourceIdentity>,
    #[cfg(test)]
    reads_by_path: HashMap<PathBuf, usize>,
}

impl<T> Default for SourceCacheState<T> {
    fn default() -> Self {
        Self {
            entries: HashMap::new(),
            insertion_order: VecDeque::new(),
            #[cfg(test)]
            reads_by_path: HashMap::new(),
        }
    }
}

/// Bounded, process-local cache for parsed external coefficient sources.
///
/// The cache serializes stable reads, content hashing, and parsing. Concurrent
/// callers therefore converge on one parsed identity for equal bytes. Only a
/// successful parser result is admitted, and entries use FIFO eviction.
pub(crate) struct SourceFileCache<T> {
    label: &'static str,
    max_entries: usize,
    max_source_bytes: u64,
    state: Mutex<SourceCacheState<T>>,
}

impl<T> SourceFileCache<T> {
    pub(crate) fn new(label: &'static str, max_entries: usize, max_source_bytes: u64) -> Self {
        Self {
            label,
            max_entries,
            max_source_bytes,
            state: Mutex::new(SourceCacheState::default()),
        }
    }

    pub(crate) fn load(
        &self,
        path: &str,
        parse: impl FnOnce(&[u8], &str) -> LeibnizResult<T>,
    ) -> LeibnizResult<Arc<ValidatedSource<T>>> {
        if self.max_entries == 0 {
            return Err(LeibnizError::validation(format!(
                "{} source cache capacity must be greater than zero",
                self.label,
            )));
        }
        if self.max_source_bytes == 0 {
            return Err(LeibnizError::validation(format!(
                "{} source byte limit must be greater than zero",
                self.label,
            )));
        }

        let canonical_path = canonicalize_source(path)?;
        let mut state = self.state.lock().map_err(|_| {
            LeibnizError::runtime(format!("{} source cache mutex is poisoned", self.label))
        })?;
        // Every independent path load reads and hashes content. Reuse without
        // I/O is available only to callers retaining the returned immutable
        // `ValidatedSource`; metadata alone never identifies physics.
        let bytes = read_stable_source(&canonical_path, self.max_source_bytes)?;
        #[cfg(test)]
        {
            *state
                .reads_by_path
                .entry(canonical_path.clone())
                .or_default() += 1;
        }

        let identity = ContentSourceIdentity::from_bytes(canonical_path.clone(), &bytes)?;
        if let Some(source) = state.entries.get(&identity).cloned() {
            return Ok(source);
        }

        let source_label = canonical_path.to_string_lossy().into_owned();
        let value = parse(&bytes, &source_label)?;
        let source = Arc::new(ValidatedSource {
            identity: identity.clone(),
            value,
        });

        while state.entries.len() >= self.max_entries {
            let Some(oldest) = state.insertion_order.pop_front() else {
                break;
            };
            state.entries.remove(&oldest);
        }
        state.insertion_order.push_back(identity.clone());
        state.entries.insert(identity.clone(), Arc::clone(&source));
        Ok(source)
    }

    #[cfg(test)]
    pub(crate) fn read_count(&self, path: &str) -> usize {
        let canonical_path = fs::canonicalize(path).unwrap_or_else(|_| PathBuf::from(path));
        self.state
            .lock()
            .ok()
            .and_then(|state| state.reads_by_path.get(&canonical_path).copied())
            .unwrap_or(0)
    }
}

#[derive(Debug, thiserror::Error)]
enum SourceSnapshotError {
    #[error("external coefficient source not found: {0}")]
    NotFound(String),
    #[error("failed to canonicalize external coefficient source '{path}'")]
    Canonicalize {
        path: String,
        #[source]
        source: std::io::Error,
    },
    #[error("failed to inspect external coefficient source '{path}'")]
    Metadata {
        path: String,
        #[source]
        source: std::io::Error,
    },
    #[error("failed to open external coefficient source '{path}'")]
    Open {
        path: String,
        #[source]
        source: std::io::Error,
    },
    #[error("failed to read external coefficient source '{path}'")]
    Read {
        path: String,
        #[source]
        source: std::io::Error,
    },
    #[error("external coefficient source '{path}' is too large to load: {reason}")]
    Allocation { path: String, reason: String },
    #[error(
        "external coefficient source '{path}' size {observed_bytes} bytes exceeds the explicit byte limit of {max_bytes}"
    )]
    Oversized {
        path: String,
        observed_bytes: u64,
        max_bytes: u64,
    },
    #[error(
        "external coefficient source '{path}' changed during all {attempts} stable-read attempts"
    )]
    Unstable { path: String, attempts: usize },
}

impl From<SourceSnapshotError> for LeibnizError {
    fn from(error: SourceSnapshotError) -> Self {
        LeibnizError::External(Box::new(error))
    }
}

fn canonicalize_source(path: &str) -> LeibnizResult<PathBuf> {
    fs::canonicalize(path).map_err(|source| {
        if source.kind() == std::io::ErrorKind::NotFound {
            SourceSnapshotError::NotFound(path.to_string()).into()
        } else {
            SourceSnapshotError::Canonicalize {
                path: path.to_string(),
                source,
            }
            .into()
        }
    })
}

fn read_stable_source(path: &Path, max_source_bytes: u64) -> LeibnizResult<Vec<u8>> {
    for _ in 0..MAX_STABLE_READ_ATTEMPTS {
        let mut file = File::open(path).map_err(|source| {
            if source.kind() == std::io::ErrorKind::NotFound {
                SourceSnapshotError::NotFound(path.display().to_string())
            } else {
                SourceSnapshotError::Open {
                    path: path.display().to_string(),
                    source,
                }
            }
        })?;
        let before = file
            .metadata()
            .and_then(|metadata| FileStamp::from_metadata(&metadata))
            .map_err(|source| SourceSnapshotError::Metadata {
                path: path.display().to_string(),
                source,
            })?;
        if before.len > max_source_bytes {
            return Err(SourceSnapshotError::Oversized {
                path: path.display().to_string(),
                observed_bytes: before.len,
                max_bytes: max_source_bytes,
            }
            .into());
        }
        let initial_capacity =
            usize::try_from(before.len).map_err(|_| SourceSnapshotError::Allocation {
                path: path.display().to_string(),
                reason: format!("declared byte length {} exceeds usize", before.len),
            })?;
        let mut bytes = Vec::new();
        bytes.try_reserve_exact(initial_capacity).map_err(|error| {
            SourceSnapshotError::Allocation {
                path: path.display().to_string(),
                reason: error.to_string(),
            }
        })?;
        let read_limit = max_source_bytes.checked_add(1).unwrap_or(u64::MAX);
        (&mut file)
            .take(read_limit)
            .read_to_end(&mut bytes)
            .map_err(|source| SourceSnapshotError::Read {
                path: path.display().to_string(),
                source,
            })?;
        let observed_bytes =
            u64::try_from(bytes.len()).map_err(|_| SourceSnapshotError::Allocation {
                path: path.display().to_string(),
                reason: format!("observed byte length {} exceeds u64", bytes.len()),
            })?;
        if observed_bytes > max_source_bytes {
            return Err(SourceSnapshotError::Oversized {
                path: path.display().to_string(),
                observed_bytes,
                max_bytes: max_source_bytes,
            }
            .into());
        }
        let after = file
            .metadata()
            .and_then(|metadata| FileStamp::from_metadata(&metadata))
            .map_err(|source| SourceSnapshotError::Metadata {
                path: path.display().to_string(),
                source,
            })?;
        if after.len > max_source_bytes {
            return Err(SourceSnapshotError::Oversized {
                path: path.display().to_string(),
                observed_bytes: after.len,
                max_bytes: max_source_bytes,
            }
            .into());
        }
        if before == after && observed_bytes == after.len {
            return Ok(bytes);
        }
    }

    Err(SourceSnapshotError::Unstable {
        path: path.display().to_string(),
        attempts: MAX_STABLE_READ_ATTEMPTS,
    }
    .into())
}
