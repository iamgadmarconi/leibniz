use native_core::environment::atmosphere::{
    AtmosphereError, AtmosphereFallbackPolicy, AtmosphereModel, DensityProvenance, DensitySample,
    DensitySource, ExponentialAtmosphereConfig, FallbackAtmosphere,
};

struct FailingAtmosphere;

impl AtmosphereModel for FailingAtmosphere {
    fn source(&self) -> DensitySource {
        DensitySource::Other("failing-primary")
    }

    fn density_sample(
        &self,
        _t: f64,
        _altitude_km: f64,
        _lat_rad: f64,
        _lon_rad: f64,
    ) -> Result<DensitySample, AtmosphereError> {
        Err(AtmosphereError::model_failure(
            self.source(),
            "deterministic provider failure",
        ))
    }
}

struct NearVacuumAtmosphere(f64);

impl AtmosphereModel for NearVacuumAtmosphere {
    fn source(&self) -> DensitySource {
        DensitySource::Other("near-vacuum-primary")
    }

    fn density_sample(
        &self,
        _t: f64,
        _altitude_km: f64,
        _lat_rad: f64,
        _lon_rad: f64,
    ) -> Result<DensitySample, AtmosphereError> {
        DensitySample::primary(self.0, self.source())
    }
}

fn exponential_fallback() -> AtmosphereFallbackPolicy {
    AtmosphereFallbackPolicy::UseExponential(ExponentialAtmosphereConfig {
        rho0: 1.225,
        h0: 0.0,
        scale_height: 8.5,
    })
}

#[test]
fn atmosphere_failure_is_error_when_fallback_is_forbidden() {
    let atmosphere = FallbackAtmosphere::new(
        DensitySource::Other("failing-primary"),
        Ok(Box::new(FailingAtmosphere)),
        AtmosphereFallbackPolicy::Forbidden,
    )
    .expect("a runtime-capable primary can be constructed");

    let error = atmosphere
        .density_sample(0.0, 400.0, 0.1, -0.2)
        .expect_err("forbidden fallback must surface primary failure");
    assert!(matches!(
        error,
        AtmosphereError::FallbackForbidden {
            requested: DensitySource::Other("failing-primary"),
            ..
        }
    ));
}

#[test]
fn allowed_atmosphere_fallback_reports_density_source_provenance() {
    let atmosphere = FallbackAtmosphere::new(
        DensitySource::Other("failing-primary"),
        Ok(Box::new(FailingAtmosphere)),
        exponential_fallback(),
    )
    .expect("allowed fallback should build");

    let sample = atmosphere
        .density_sample(0.0, 50.0, 0.1, -0.2)
        .expect("allowed fallback should return a sample");
    assert!(sample.density_kg_m3() > 0.0);
    assert!(matches!(
        sample.provenance(),
        DensityProvenance::Fallback {
            requested: DensitySource::Other("failing-primary"),
            source: DensitySource::Exponential,
            reason,
        } if reason.contains("deterministic provider failure")
    ));
}

#[test]
fn legitimate_near_vacuum_sample_is_distinct_from_failure() {
    for density in [0.0, 1.0e-300] {
        let atmosphere = FallbackAtmosphere::new(
            DensitySource::Other("near-vacuum-primary"),
            Ok(Box::new(NearVacuumAtmosphere(density))),
            exponential_fallback(),
        )
        .expect("near-vacuum primary should build");

        let sample = atmosphere
            .density_sample(0.0, 2_000.0, 0.0, 0.0)
            .expect("zero and near-zero are successful density samples");
        assert_eq!(sample.density_kg_m3(), density);
        assert_eq!(
            sample.provenance(),
            &DensityProvenance::Primary {
                source: DensitySource::Other("near-vacuum-primary"),
            }
        );
    }
}
