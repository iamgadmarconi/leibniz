mod coefficient_service;
mod coefficients;
pub mod path_resolver;

pub(crate) use coefficient_service::SphericalHarmonicCoefficientService;
pub use coefficient_service::gravity_coeff_cache_snapshot;
pub(crate) use coefficients::SphericalHarmonicCoefficients;
pub use coefficients::{
    EGM2008_SOURCE_MAX_DEGREE, EGM2008_SOURCE_MAX_ORDER, SPHERICAL_HARMONIC_EXECUTION_MAX_DEGREE,
    SphericalHarmonicTruncation,
};
pub use path_resolver::{EnvVarGravityCoeffPathResolver, GravityCoeffPathResolver};
