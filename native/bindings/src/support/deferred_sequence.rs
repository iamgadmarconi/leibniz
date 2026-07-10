//! Deferred Python-sequence extraction for allocation-safe adapters.
//!
//! PyO3's ordinary `Vec<T>` argument conversion eagerly allocates and clones
//! every element before a `#[pyfunction]` or `#[pymethod]` body can apply the
//! canonical core work budget. `DeferredSequence` instead retains one Python
//! reference. Callers inspect its allocation-free length (and, when needed,
//! borrow nested pyclasses) before explicitly extracting an owned `Vec<T>`.

use pyo3::{Borrowed, prelude::*, types::PyAnyMethods};

/// A Python sequence whose owned element extraction is deliberately deferred.
///
/// `Default` represents an omitted, empty sequence so constructors can retain
/// their existing optional-list call behavior without allocating a Python
/// container just to express the default.
#[derive(Default)]
pub(crate) struct DeferredSequence(Option<Py<PyAny>>);

impl DeferredSequence {
    /// Sequence length without extracting or cloning any element.
    pub(crate) fn len(&self, py: Python<'_>) -> PyResult<usize> {
        self.as_bound(py).map_or(Ok(0), PyAnyMethods::len)
    }

    /// Borrow the original Python sequence, or `None` for the omitted default.
    pub(crate) fn as_bound<'py>(&self, py: Python<'py>) -> Option<&Bound<'py, PyAny>> {
        self.0.as_ref().map(|value| value.bind(py))
    }

    /// Retain at most `limit` Python object references from the sequence.
    ///
    /// Callers pass `canonical_max + 1`, then apply the canonical core
    /// validator to the returned count. This guards against custom Python
    /// sequences whose `__len__` under-reports their iterator while keeping
    /// both allocation and iteration bounded.
    pub(crate) fn collect_prefix(&self, py: Python<'_>, limit: usize) -> PyResult<Vec<Py<PyAny>>> {
        let Some(value) = self.as_bound(py) else {
            return Ok(Vec::new());
        };
        let mut retained = Vec::with_capacity(value.len()?.min(limit));
        for item in value.try_iter()?.take(limit) {
            retained.push(item?.unbind());
        }
        Ok(retained)
    }
}

impl<'a, 'py> FromPyObject<'a, 'py> for DeferredSequence {
    type Error = PyErr;

    fn extract(value: Borrowed<'a, 'py, PyAny>) -> PyResult<Self> {
        // Fail with Python's normal "has no len" error at argument extraction,
        // but do not iterate or allocate an owned element collection here.
        value.len()?;
        Ok(Self(Some(value.to_owned().unbind())))
    }
}

#[cfg(test)]
mod tests {
    use pyo3::{Python, ffi::c_str, types::PyAnyMethods};

    use super::DeferredSequence;

    #[test]
    fn extraction_reads_len_without_iterating() {
        Python::initialize();
        Python::attach(|py| {
            let value = py
                .eval(
                    c_str!(
                        "type('NeverIterate', (), {'__len__': lambda self: 7, '__iter__': lambda self: (_ for _ in ()).throw(AssertionError('iterated'))})()"
                    ),
                    None,
                    None,
                )
                .expect("test sequence should build");
            let deferred = value
                .extract::<DeferredSequence>()
                .expect("length-only extraction should succeed");
            assert_eq!(deferred.len(py).expect("length should remain readable"), 7);
        });
    }

    #[test]
    fn prefix_collection_is_bounded_when_len_under_reports() {
        Python::initialize();
        Python::attach(|py| {
            let value = py
                .eval(
                    c_str!(
                        "type('UnderReports', (), {'__len__': lambda self: 0, '__iter__': lambda self: iter(range(1000))})()"
                    ),
                    None,
                    None,
                )
                .expect("test sequence should build");
            let deferred = value
                .extract::<DeferredSequence>()
                .expect("length-only extraction should succeed");
            let retained = deferred
                .collect_prefix(py, 5)
                .expect("bounded prefix should collect");
            assert_eq!(retained.len(), 5);
            assert_eq!(
                retained[4]
                    .bind(py)
                    .extract::<usize>()
                    .expect("item should remain extractable"),
                4
            );
        });
    }
}
