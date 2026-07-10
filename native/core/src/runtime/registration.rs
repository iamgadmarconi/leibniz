//! Capability-gated preparation of SPICE-backed body registration.
//!
//! Transport adapters parse their own input spelling, then hand the same
//! request to this module. The resulting type-state prevents registry mutation
//! until capability checks, optional kernel loading, and coverage validation
//! have all succeeded.

use std::sync::Arc;

use crate::{
    environment::{
        bodies::{BodyRegistry, BodyRegistryKey, CustomBody, EphemerisSource, RegistrationPolicy},
        spice::SpiceCapability,
    },
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
    },
};

/// Transport-neutral request to register one SPICE-backed body.
pub struct SpiceBodyRegistrationRequest<'a> {
    /// Display name and source of the canonical registry key.
    pub name: &'a str,
    /// NAIF identity queried from SPICE kernels.
    pub naif_id: i32,
    /// Gravitational parameter in km^3/s^2.
    pub mu_km3_s2: f64,
    /// Mean body radius in kilometers.
    pub radius_km: f64,
    /// Explicit collision behavior for the registry mutation.
    pub registration_policy: RegistrationPolicy,
    /// Kernel paths whose SPK coverage must include `naif_id`.
    ///
    /// An empty slice means the context's already-loaded kernel set is the
    /// caller's authority and no per-file coverage assertion is requested.
    pub kernel_paths: &'a [String],
}

/// A structurally valid request whose required runtime capabilities exist.
///
/// This state cannot mutate a registry. It must first validate any supplied
/// kernel coverage and become [`ValidatedSpiceBodyRegistration`].
#[must_use]
pub struct PreparedSpiceBodyRegistration {
    body: CustomBody,
    naif_id: i32,
    registration_policy: RegistrationPolicy,
    kernel_paths: Vec<String>,
}

/// Opaque proof that one exact explicit kernel-path set loaded successfully.
#[must_use]
pub struct LoadedKernelPaths {
    kernel_paths: Vec<String>,
    context_identity: Arc<()>,
}

/// A SPICE-backed body registration that is safe to apply to a registry.
#[must_use]
pub struct ValidatedSpiceBodyRegistration {
    body: CustomBody,
    registration_policy: RegistrationPolicy,
}

impl Context<'_> {
    /// Validate a SPICE-backed registration and its complete capability needs.
    ///
    /// No backend operation or registry mutation occurs here. When kernel
    /// paths are supplied, kernel loading and coverage-query capabilities are
    /// both required up front so an unsupported context fails before loading
    /// any file.
    pub fn prepare_spice_body_registration(
        &self,
        request: SpiceBodyRegistrationRequest<'_>,
    ) -> LeibnizResult<PreparedSpiceBodyRegistration> {
        self.require_capability(SpiceCapability::EphemerisStates)?;
        if !request.kernel_paths.is_empty() {
            self.require_capability(SpiceCapability::KernelLoading)?;
            self.require_capability(SpiceCapability::CoverageQueries)?;
        }
        let body = CustomBody::new(
            request.name,
            Some(request.naif_id),
            request.mu_km3_s2,
            request.radius_km,
            EphemerisSource::Spice,
        )?;
        Ok(PreparedSpiceBodyRegistration {
            body,
            naif_id: request.naif_id,
            registration_policy: request.registration_policy,
            kernel_paths: request.kernel_paths.to_vec(),
        })
    }

    /// Load explicit kernel paths through this context's gated SPICE handle.
    ///
    /// Capability validation happens before the first backend call.
    pub fn load_kernel_paths(&self, kernel_paths: &[String]) -> LeibnizResult<LoadedKernelPaths> {
        if !kernel_paths.is_empty() {
            self.require_capability(SpiceCapability::KernelLoading)?;
            for path in kernel_paths {
                self.spice().furnsh(path).map_err(|error| {
                    LeibnizError::runtime(format!("failed to load kernel '{path}': {error}"))
                })?;
            }
        }
        Ok(LoadedKernelPaths {
            kernel_paths: kernel_paths.to_vec(),
            context_identity: self.identity_token(),
        })
    }
}

impl PreparedSpiceBodyRegistration {
    /// Load the request's kernels, then validate coverage.
    pub fn load_and_validate(
        self,
        context: &Context<'_>,
    ) -> LeibnizResult<ValidatedSpiceBodyRegistration> {
        let loaded = context.load_kernel_paths(&self.kernel_paths)?;
        self.validate_loaded_kernel_coverage(context, &loaded)
    }

    /// Validate coverage after the request's kernels were loaded externally.
    ///
    /// This supports environment adapters that load one shared kernel set once
    /// and then validate several body registrations against it.
    pub fn validate_loaded_kernel_coverage(
        self,
        context: &Context<'_>,
        loaded: &LoadedKernelPaths,
    ) -> LeibnizResult<ValidatedSpiceBodyRegistration> {
        if !context.matches_identity_token(&loaded.context_identity) {
            return Err(LeibnizError::validation(
                "loaded kernel paths belong to a different runtime context",
            ));
        }
        if self.kernel_paths != loaded.kernel_paths {
            return Err(LeibnizError::validation(
                "loaded kernel paths do not match the prepared SPICE-body registration",
            ));
        }
        if !self.kernel_paths.is_empty() {
            let coverage = context
                .spice()
                .spk_coverage(&self.kernel_paths, self.naif_id)?;
            if coverage.is_empty() {
                return Err(LeibnizError::validation(format!(
                    "SPICE-backed body '{}': no SPK coverage for NAIF ID {} in the supplied kernels",
                    self.body.key(),
                    self.naif_id
                )));
            }
        }
        Ok(ValidatedSpiceBodyRegistration {
            body: self.body,
            registration_policy: self.registration_policy,
        })
    }
}

impl ValidatedSpiceBodyRegistration {
    /// Apply the validated registration to an adapter-owned registry snapshot.
    pub fn register(self, registry: &mut BodyRegistry) -> LeibnizResult<BodyRegistryKey> {
        registry.register_custom_body(self.body, self.registration_policy)
    }
}

#[cfg(test)]
mod tests {
    use std::sync::{
        Arc,
        atomic::{AtomicUsize, Ordering},
    };

    use super::*;
    use crate::environment::spice::{SpiceBackend, SpiceCapabilities};

    #[derive(Clone, Copy)]
    enum CoverageResult {
        Present,
        Empty,
        Error,
    }

    struct RegistrationSpice {
        capabilities: SpiceCapabilities,
        coverage: CoverageResult,
        operation_calls: Arc<AtomicUsize>,
    }

    impl RegistrationSpice {
        fn called(&self) {
            self.operation_calls.fetch_add(1, Ordering::SeqCst);
        }
    }

    impl SpiceBackend for RegistrationSpice {
        fn capabilities(&self) -> SpiceCapabilities {
            self.capabilities
        }

        fn load_kernels(&self) -> LeibnizResult<()> {
            self.called();
            Ok(())
        }

        fn validate_body_fixed_frame(&self, _body_name: &str) -> LeibnizResult<String> {
            self.called();
            Ok("IAU_TEST".to_string())
        }

        fn pxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> LeibnizResult<[[f64; 3]; 3]> {
            self.called();
            Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
        }

        fn sxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> LeibnizResult<[[f64; 6]; 6]> {
            self.called();
            let mut identity = [[0.0; 6]; 6];
            for (index, row) in identity.iter_mut().enumerate() {
                row[index] = 1.0;
            }
            Ok(identity)
        }

        fn spkezr(
            &self,
            _target: &str,
            _et: f64,
            _frame: &str,
            _abcorr: &str,
            _observer: &str,
        ) -> LeibnizResult<[f64; 6]> {
            self.called();
            Ok([0.0; 6])
        }

        fn furnsh(&self, _path: &str) -> LeibnizResult<()> {
            self.called();
            Ok(())
        }

        fn spk_coverage(
            &self,
            _kernel_paths: &[String],
            _spice_id: i32,
        ) -> LeibnizResult<Vec<(f64, f64)>> {
            self.called();
            match self.coverage {
                CoverageResult::Present => Ok(vec![(0.0, 1.0)]),
                CoverageResult::Empty => Ok(Vec::new()),
                CoverageResult::Error => Err(LeibnizError::runtime("coverage query failed")),
            }
        }
    }

    fn context(
        capabilities: SpiceCapabilities,
        coverage: CoverageResult,
    ) -> (Context<'static>, Arc<AtomicUsize>) {
        let operation_calls = Arc::new(AtomicUsize::new(0));
        let spice: Arc<dyn SpiceBackend> = Arc::new(RegistrationSpice {
            capabilities,
            coverage,
            operation_calls: Arc::clone(&operation_calls),
        });
        (
            Context::from_owned(spice, Arc::new(BodyRegistry::default_solar_system())),
            operation_calls,
        )
    }

    fn request<'a>(kernel_paths: &'a [String]) -> SpiceBodyRegistrationRequest<'a> {
        SpiceBodyRegistrationRequest {
            name: "Registration Probe",
            naif_id: 9_123_456,
            mu_km3_s2: 0.0,
            radius_km: 1.0,
            registration_policy: RegistrationPolicy::RejectExisting,
            kernel_paths,
        }
    }

    #[test]
    fn registration_preparation_rejects_missing_ephemeris_before_backend_call() {
        let (context, calls) = context(SpiceCapabilities::NONE, CoverageResult::Present);

        let error = context
            .prepare_spice_body_registration(request(&[]))
            .err()
            .expect("NONE-capability context must reject registration");

        assert!(error.to_string().contains("ephemeris states"));
        assert_eq!(calls.load(Ordering::SeqCst), 0);
    }

    #[test]
    fn registration_preparation_requires_all_kernel_capabilities_before_backend_call() {
        let capabilities = SpiceCapabilities::only(SpiceCapability::EphemerisStates)
            .with(SpiceCapability::KernelLoading);
        let (context, calls) = context(capabilities, CoverageResult::Present);
        let kernels = vec!["probe.bsp".to_string()];

        let error = context
            .prepare_spice_body_registration(request(&kernels))
            .err()
            .expect("missing coverage capability must reject registration");

        assert!(error.to_string().contains("coverage queries"));
        assert_eq!(calls.load(Ordering::SeqCst), 0);
    }

    #[test]
    fn registration_coverage_failure_propagates_before_registry_mutation() {
        let (context, calls) = context(SpiceCapabilities::ALL, CoverageResult::Error);
        let kernels = vec!["probe.bsp".to_string()];
        let registry = context.bodies().clone();

        let prepared = context
            .prepare_spice_body_registration(request(&kernels))
            .expect("capability preflight must pass");
        let error = prepared
            .load_and_validate(&context)
            .err()
            .expect("coverage failure must propagate");

        assert!(error.to_string().contains("coverage query failed"));
        assert!(registry.get("registration_probe").is_none());
        assert_eq!(calls.load(Ordering::SeqCst), 2);
        assert_eq!(registry.len(), context.bodies().len());
    }

    #[test]
    fn registration_empty_coverage_is_rejected_before_registry_mutation() {
        let (context, calls) = context(SpiceCapabilities::ALL, CoverageResult::Empty);
        let kernels = vec!["probe.bsp".to_string()];
        let registry = context.bodies().clone();

        let prepared = context
            .prepare_spice_body_registration(request(&kernels))
            .expect("capability preflight must pass");
        let error = prepared
            .load_and_validate(&context)
            .err()
            .expect("empty coverage must reject registration");

        assert!(error.to_string().contains("no SPK coverage"));
        assert!(registry.get("registration_probe").is_none());
        assert_eq!(calls.load(Ordering::SeqCst), 2);
        assert_eq!(registry.len(), context.bodies().len());
    }

    #[test]
    fn registration_rejects_mismatched_loaded_kernel_proof_before_coverage_query() {
        let (context, calls) = context(SpiceCapabilities::ALL, CoverageResult::Present);
        let prepared_kernels = vec!["probe.bsp".to_string()];
        let loaded_kernels = vec!["different.bsp".to_string()];
        let prepared = context
            .prepare_spice_body_registration(request(&prepared_kernels))
            .expect("capability preflight must pass");
        let loaded = context
            .load_kernel_paths(&loaded_kernels)
            .expect("different kernel set loads successfully");

        let error = prepared
            .validate_loaded_kernel_coverage(&context, &loaded)
            .err()
            .expect("a different load proof must not validate the registration");

        assert!(error.to_string().contains("do not match"));
        assert_eq!(calls.load(Ordering::SeqCst), 1);
    }

    #[test]
    fn registration_rejects_loaded_kernel_proof_from_another_context() {
        let (loading_context, loading_calls) =
            context(SpiceCapabilities::ALL, CoverageResult::Present);
        let (registration_context, registration_calls) =
            context(SpiceCapabilities::ALL, CoverageResult::Present);
        let kernels = vec!["probe.bsp".to_string()];
        let loaded = loading_context
            .load_kernel_paths(&kernels)
            .expect("kernel set should load on its originating context");
        let prepared = registration_context
            .prepare_spice_body_registration(request(&kernels))
            .expect("equivalent registration should prepare on the second context");

        let error = prepared
            .validate_loaded_kernel_coverage(&registration_context, &loaded)
            .err()
            .expect("a load proof must not cross runtime-context boundaries");

        assert!(error.to_string().contains("different runtime context"));
        assert_eq!(loading_calls.load(Ordering::SeqCst), 1);
        assert_eq!(registration_calls.load(Ordering::SeqCst), 0);
    }

    #[test]
    fn registration_with_explicit_capabilities_loads_validates_and_mutates_once() {
        let (context, calls) = context(SpiceCapabilities::ALL, CoverageResult::Present);
        let kernels = vec!["probe.bsp".to_string()];
        let mut registry = context.bodies().clone();

        let validated = context
            .prepare_spice_body_registration(request(&kernels))
            .expect("capability preflight must pass")
            .load_and_validate(&context)
            .expect("kernel coverage must validate");
        let key = validated
            .register(&mut registry)
            .expect("validated registration must succeed");

        assert_eq!(key.as_str(), "registration_probe");
        assert!(registry.get("registration_probe").is_some());
        assert_eq!(calls.load(Ordering::SeqCst), 2);
    }
}
