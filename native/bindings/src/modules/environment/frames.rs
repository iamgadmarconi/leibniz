use pyo3::{prelude::*, types::PyModule};

pub(crate) fn register(_m: &Bound<'_, PyModule>) -> PyResult<()> {
    Ok(())
}

#[cfg(test)]
mod tests {
    use pyo3::{
        Python,
        types::{PyAnyMethods, PyModule},
    };

    use super::register;

    #[test]
    fn register_does_not_export_legacy_frame_bundle_functions() {
        Python::initialize();
        Python::attach(|py| {
            let m = PyModule::new(py, "_test_frames_exports").unwrap();
            register(&m.as_borrowed()).unwrap();

            for removed_name in [
                "transform_frame_bundle",
                "batch_transform_frame_bundle",
                "transform_frame_positions_flat",
            ] {
                assert!(
                    m.getattr(removed_name).is_err(),
                    "legacy frame export '{removed_name}' should not be available"
                );
            }
        });
    }
}
