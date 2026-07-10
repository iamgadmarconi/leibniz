use std::path::PathBuf;

use crate::{
    environment::bodies::BodyRegistryKey,
    runtime::errors::{LeibnizError, LeibnizResult},
};

const GRAVITY_COEFF_FILES: &[(&str, &str)] = &[(
    "earth",
    "EGM2008_Spherical_Harmonics/EGM2008_to2190_TideFree",
)];

/// Trait for resolving gravity coefficient file paths.
pub trait GravityCoeffPathResolver: Send + Sync {
    fn resolve(&self, body_name: &str) -> LeibnizResult<String>;
}

/// Default implementation that reads the LEIBNIZ_DATA environment variable.
pub struct EnvVarGravityCoeffPathResolver;

impl GravityCoeffPathResolver for EnvVarGravityCoeffPathResolver {
    fn resolve(&self, body_name: &str) -> LeibnizResult<String> {
        let key = BodyRegistryKey::new(body_name)?;
        let rel = GRAVITY_COEFF_FILES
            .iter()
            .find(|(candidate, _)| *candidate == key.as_str())
            .map(|(_, value)| *value)
            .ok_or_else(|| {
                LeibnizError::validation(format!(
                    "no default gravity coefficient file for body '{body_name}'"
                ))
            })?;
        let data_dir = std::env::var("LEIBNIZ_DATA").map_err(|_| {
            LeibnizError::validation(
                "LEIBNIZ_DATA environment variable not set. Set it to resolve the default gravity coefficients.",
            )
        })?;
        let path = PathBuf::from(data_dir).join("gravity").join(rel);
        if !path.exists() {
            return Err(LeibnizError::validation(format!(
                "gravity coefficient file not found: {}",
                path.display()
            )));
        }
        Ok(path.to_string_lossy().into_owned())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct MockGravityCoeffResolver {
        path: String,
    }

    impl GravityCoeffPathResolver for MockGravityCoeffResolver {
        fn resolve(&self, _body_name: &str) -> LeibnizResult<String> {
            Ok(self.path.clone())
        }
    }

    #[test]
    fn mock_resolver_returns_configured_path() {
        let resolver = MockGravityCoeffResolver {
            path: "/mock/path/to/coefficients.dat".into(),
        };
        let result = resolver.resolve("earth").expect("mock should resolve");
        assert_eq!(result, "/mock/path/to/coefficients.dat");
    }

    #[test]
    fn env_var_resolver_rejects_unknown_body() {
        let resolver = EnvVarGravityCoeffPathResolver;
        let err = resolver.resolve("mars").unwrap_err();
        assert!(
            err.to_string()
                .contains("no default gravity coefficient file")
        );
    }
}
