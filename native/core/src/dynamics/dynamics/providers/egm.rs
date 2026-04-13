use std::path::PathBuf;

use crate::runtime::errors::{LeibnizError, LeibnizResult};

const EGM_COEFF_FILES: &[(&str, &str)] = &[(
    "earth",
    "EGM2008_Spherical_Harmonics/EGM2008_to2190_TideFree",
)];

/// Trait for resolving EGM coefficient file paths.
pub(crate) trait EgmPathResolver: Send + Sync {
    fn resolve(&self, body_name: &str) -> LeibnizResult<String>;
}

/// Default implementation that reads the LEIBNIZ_DATA environment variable.
pub(crate) struct EnvVarEgmPathResolver;

impl EgmPathResolver for EnvVarEgmPathResolver {
    fn resolve(&self, body_name: &str) -> LeibnizResult<String> {
        let key = body_name.to_ascii_lowercase();
        let rel = EGM_COEFF_FILES
            .iter()
            .find(|(candidate, _)| *candidate == key)
            .map(|(_, value)| *value)
            .ok_or_else(|| {
                LeibnizError::validation(format!(
                    "no default EGM coefficient file for body '{body_name}'"
                ))
            })?;
        let data_dir = std::env::var("LEIBNIZ_DATA").map_err(|_| {
            LeibnizError::validation(
                "LEIBNIZ_DATA environment variable not set. Set it to resolve the default EGM coefficients.",
            )
        })?;
        let path = PathBuf::from(data_dir).join("gravity").join(rel);
        if !path.exists() {
            return Err(LeibnizError::validation(format!(
                "EGM coefficient file not found: {}",
                path.display()
            )));
        }
        Ok(path.to_string_lossy().into_owned())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct MockEgmResolver {
        path: String,
    }

    impl EgmPathResolver for MockEgmResolver {
        fn resolve(&self, _body_name: &str) -> LeibnizResult<String> {
            Ok(self.path.clone())
        }
    }

    #[test]
    fn mock_resolver_returns_configured_path() {
        let resolver = MockEgmResolver {
            path: "/mock/path/to/egm.dat".into(),
        };
        let result = resolver.resolve("earth").expect("mock should resolve");
        assert_eq!(result, "/mock/path/to/egm.dat");
    }

    #[test]
    fn env_var_resolver_rejects_unknown_body() {
        let resolver = EnvVarEgmPathResolver;
        let err = resolver.resolve("mars").unwrap_err();
        assert!(err.to_string().contains("no default EGM coefficient file"));
    }
}
