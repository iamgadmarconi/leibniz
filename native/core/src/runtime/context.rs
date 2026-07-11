//! Explicit dependency context for domain operations.
//!
//! [`Context`] bundles the two cross-cutting resources — SPICE ephemeris and
//! the body registry — that most domain computations need.  Passing it as a
//! `&Context` parameter (ANISE pattern) makes the dependency explicit at every
//! call site, avoids hidden global state, and keeps providers lightweight
//! without forcing every local Rust caller to allocate. Contexts that cross an
//! FFI or detached-task boundary can instead own `Arc` handles to the same resources.

use std::sync::Arc;

use crate::{
    dynamics::dynamics::providers::{
        EnvironmentResolutionRequirements, ResolvedEnvironment, resolve_environment,
        resolve_environment_with_requirements,
    },
    environment::{
        bodies::BodyRegistry,
        spice::{SpiceBackend, SpiceCapabilities, SpiceCapability},
    },
    mission::scenario::ScenarioSpec,
    runtime::errors::LeibnizResult,
};

/// Shared, immutable context for domain computations.
///
/// Carries borrowed or `Arc`-owned handles to SPICE ephemeris and the body
/// registry. Local Rust callers normally use [`Context::new`]; FFI and
/// detached-task callers use the owned constructors.
///
/// # Thread safety
///
/// `Context` is `Send + Sync` when its resources are `Send + Sync`. Cloning a
/// context clones only its handles and preserves the exact registry snapshot.
#[derive(Clone)]
pub struct Context<'a> {
    spice: SpiceHandle<'a>,
    bodies: ResourceHandle<'a, BodyRegistry>,
    identity: Arc<()>,
}

enum SpiceHandle<'a> {
    Borrowed(&'a dyn SpiceBackend),
    Owned(Arc<dyn SpiceBackend>),
}

impl Clone for SpiceHandle<'_> {
    fn clone(&self) -> Self {
        match self {
            Self::Borrowed(value) => Self::Borrowed(*value),
            Self::Owned(value) => Self::Owned(Arc::clone(value)),
        }
    }
}

impl SpiceHandle<'_> {
    fn get(&self) -> &dyn SpiceBackend {
        match self {
            Self::Borrowed(value) => *value,
            Self::Owned(value) => value.as_ref(),
        }
    }

    fn require(&self, capability: SpiceCapability) -> LeibnizResult<()> {
        self.get().capabilities().require(capability)
    }
}

/// Capability-enforcing adapter around the backend owned by a [`Context`].
///
/// Production code never receives the raw backend through [`Context::spice`].
/// Every backend-dependent operation is rejected from the declared capability
/// set before the backend method is invoked. Exact same-frame transforms are
/// analytic identities and therefore bypass both the capability requirement
/// and the backend. This keeps capabilities authoritative even when an
/// accidentally permissive backend implementation would otherwise return a
/// plausible value for an operation it did not advertise.
impl SpiceBackend for SpiceHandle<'_> {
    fn capabilities(&self) -> SpiceCapabilities {
        self.get().capabilities()
    }

    fn load_kernels(&self) -> LeibnizResult<()> {
        self.require(SpiceCapability::KernelLoading)?;
        self.get().load_kernels()
    }

    fn validate_body_fixed_frame(&self, body_name: &str) -> LeibnizResult<String> {
        self.require(SpiceCapability::FrameTransforms)?;
        self.get().validate_body_fixed_frame(body_name)
    }

    fn pxform(&self, from_frame: &str, to_frame: &str, et: f64) -> LeibnizResult<[[f64; 3]; 3]> {
        if from_frame.eq_ignore_ascii_case(to_frame) {
            return Ok(identity3());
        }
        self.require(SpiceCapability::FrameTransforms)?;
        self.get().pxform(from_frame, to_frame, et)
    }

    fn sxform(&self, from_frame: &str, to_frame: &str, et: f64) -> LeibnizResult<[[f64; 6]; 6]> {
        if from_frame.eq_ignore_ascii_case(to_frame) {
            return Ok(identity6());
        }
        self.require(SpiceCapability::FrameTransforms)?;
        self.get().sxform(from_frame, to_frame, et)
    }

    fn spkezr(
        &self,
        target: &str,
        et: f64,
        frame: &str,
        abcorr: &str,
        observer: &str,
    ) -> LeibnizResult<[f64; 6]> {
        self.require(SpiceCapability::EphemerisStates)?;
        self.get().spkezr(target, et, frame, abcorr, observer)
    }

    fn spkezr_batch(
        &self,
        target: &str,
        ets: &[f64],
        frame: &str,
        abcorr: &str,
        observer: &str,
    ) -> LeibnizResult<Vec<[f64; 6]>> {
        self.require(SpiceCapability::EphemerisStates)?;
        self.get()
            .spkezr_batch(target, ets, frame, abcorr, observer)
    }

    fn pxform_batch(
        &self,
        from_frame: &str,
        to_frame: &str,
        ets: &[f64],
    ) -> LeibnizResult<Vec<[[f64; 3]; 3]>> {
        if from_frame.eq_ignore_ascii_case(to_frame) {
            return Ok(vec![identity3(); ets.len()]);
        }
        self.require(SpiceCapability::FrameTransforms)?;
        self.get().pxform_batch(from_frame, to_frame, ets)
    }

    fn sxform_batch(
        &self,
        from_frame: &str,
        to_frame: &str,
        ets: &[f64],
    ) -> LeibnizResult<Vec<[[f64; 6]; 6]>> {
        if from_frame.eq_ignore_ascii_case(to_frame) {
            return Ok(vec![identity6(); ets.len()]);
        }
        self.require(SpiceCapability::FrameTransforms)?;
        self.get().sxform_batch(from_frame, to_frame, ets)
    }

    fn furnsh(&self, path: &str) -> LeibnizResult<()> {
        self.require(SpiceCapability::KernelLoading)?;
        self.get().furnsh(path)
    }

    fn utc2et(&self, utcstr: &str) -> LeibnizResult<f64> {
        self.require(SpiceCapability::TimeConversion)?;
        self.get().utc2et(utcstr)
    }

    fn et2utc(&self, et: f64, format: &str, prec: i32) -> LeibnizResult<String> {
        self.require(SpiceCapability::TimeConversion)?;
        self.get().et2utc(et, format, prec)
    }

    fn spk_coverage(
        &self,
        kernel_paths: &[String],
        spice_id: i32,
    ) -> LeibnizResult<Vec<(f64, f64)>> {
        self.require(SpiceCapability::CoverageQueries)?;
        self.get().spk_coverage(kernel_paths, spice_id)
    }
}

const fn identity3() -> [[f64; 3]; 3] {
    [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
}

const fn identity6() -> [[f64; 6]; 6] {
    [
        [1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
        [0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
    ]
}

enum ResourceHandle<'a, T: ?Sized> {
    Borrowed(&'a T),
    Owned(Arc<T>),
}

impl<'a, T: ?Sized> Clone for ResourceHandle<'a, T> {
    fn clone(&self) -> Self {
        match self {
            Self::Borrowed(value) => Self::Borrowed(*value),
            Self::Owned(value) => Self::Owned(Arc::clone(value)),
        }
    }
}

impl<T: ?Sized> ResourceHandle<'_, T> {
    fn get(&self) -> &T {
        match self {
            Self::Borrowed(value) => value,
            Self::Owned(value) => value.as_ref(),
        }
    }
}

impl<'a> Context<'a> {
    /// Create a new context from a SPICE backend and body registry.
    pub fn new(spice: &'a dyn SpiceBackend, bodies: &'a BodyRegistry) -> Self {
        Self {
            spice: SpiceHandle::Borrowed(spice),
            bodies: ResourceHandle::Borrowed(bodies),
            identity: Arc::new(()),
        }
    }

    /// Create a context with a borrowed backend and an owned registry snapshot.
    pub fn with_owned_bodies(spice: &'a dyn SpiceBackend, bodies: Arc<BodyRegistry>) -> Self {
        Self {
            spice: SpiceHandle::Borrowed(spice),
            bodies: ResourceHandle::Owned(bodies),
            identity: Arc::new(()),
        }
    }

    /// Create a context with an owned backend and a borrowed body registry.
    pub fn with_owned_spice(spice: Arc<dyn SpiceBackend>, bodies: &'a BodyRegistry) -> Self {
        Self {
            spice: SpiceHandle::Owned(spice),
            bodies: ResourceHandle::Borrowed(bodies),
            identity: Arc::new(()),
        }
    }

    /// Return the same backend handle with a replacement owned registry.
    ///
    /// This is the snapshot operation used by mutable language bindings: an
    /// already-running clone keeps its old `Arc`, while future clones see the
    /// replacement.
    pub fn replacing_bodies(&self, bodies: Arc<BodyRegistry>) -> Self {
        Self {
            spice: self.spice.clone(),
            bodies: ResourceHandle::Owned(bodies),
            identity: Arc::clone(&self.identity),
        }
    }

    /// The SPICE ephemeris backend.
    ///
    /// The returned adapter enforces the backend's declared capabilities
    /// before delegating any operation. The raw backend is intentionally not
    /// exposed by `Context`.
    pub fn spice(&self) -> &dyn SpiceBackend {
        &self.spice
    }

    /// The celestial body registry.
    pub fn bodies(&self) -> &BodyRegistry {
        self.bodies.get()
    }

    /// Clone an owned handle to this exact body-registry snapshot.
    ///
    /// Borrowed contexts materialize an owned snapshot; owned contexts only
    /// increment the existing `Arc` count.
    pub fn bodies_arc(&self) -> Arc<BodyRegistry> {
        match &self.bodies {
            ResourceHandle::Borrowed(value) => Arc::new((*value).clone()),
            ResourceHandle::Owned(value) => Arc::clone(value),
        }
    }

    pub(crate) fn identity_token(&self) -> Arc<()> {
        Arc::clone(&self.identity)
    }

    pub(crate) fn matches_identity_token(&self, identity: &Arc<()>) -> bool {
        Arc::ptr_eq(&self.identity, identity)
    }

    /// Runtime operations genuinely supported by this context's backend.
    pub fn capabilities(&self) -> SpiceCapabilities {
        self.spice.get().capabilities()
    }

    /// Reject an operation before execution when its runtime capability is absent.
    pub fn require_capability(&self, capability: SpiceCapability) -> LeibnizResult<()> {
        self.capabilities().require(capability)
    }

    /// Resolve runtime environment state for a symbolic scenario over the request span.
    pub(crate) fn resolve_environment(
        &self,
        scenario: &ScenarioSpec,
        t_eval: &[f64],
    ) -> LeibnizResult<ResolvedEnvironment> {
        resolve_environment(scenario, t_eval, self)
    }

    pub(crate) fn resolve_environment_with_requirements(
        &self,
        scenario: &ScenarioSpec,
        t_eval: &[f64],
        requirements: &EnvironmentResolutionRequirements,
    ) -> LeibnizResult<ResolvedEnvironment> {
        resolve_environment_with_requirements(scenario, t_eval, self, requirements)
    }
}

impl Context<'static> {
    /// Create a fully owned context suitable for FFI and detached tasks.
    pub fn from_owned(spice: Arc<dyn SpiceBackend>, bodies: Arc<BodyRegistry>) -> Self {
        Self {
            spice: SpiceHandle::Owned(spice),
            bodies: ResourceHandle::Owned(bodies),
            identity: Arc::new(()),
        }
    }
}

#[cfg(test)]
mod tests {
    use std::sync::atomic::{AtomicUsize, Ordering};

    use super::*;
    use crate::{
        environment::{
            bodies::{CustomBody, EphemerisSource, RegistrationPolicy},
            spice::SpiceBackend,
        },
        runtime::errors::{LeibnizError, LeibnizResult},
    };

    struct TestSpice;

    impl SpiceBackend for TestSpice {
        fn load_kernels(&self) -> LeibnizResult<()> {
            Ok(())
        }

        fn validate_body_fixed_frame(&self, body_name: &str) -> LeibnizResult<String> {
            Ok(format!("IAU_{}", body_name.to_ascii_uppercase()))
        }

        fn pxform(&self, from: &str, to: &str, _et: f64) -> LeibnizResult<[[f64; 3]; 3]> {
            if from.eq_ignore_ascii_case(to) {
                Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
            } else {
                Err(LeibnizError::runtime(
                    "test backend only supports identity transforms",
                ))
            }
        }

        fn sxform(&self, from: &str, to: &str, _et: f64) -> LeibnizResult<[[f64; 6]; 6]> {
            if !from.eq_ignore_ascii_case(to) {
                return Err(LeibnizError::runtime(
                    "test backend only supports identity transforms",
                ));
            }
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
            Err(LeibnizError::runtime(
                "test backend does not provide ephemeris states",
            ))
        }
    }

    struct CountingSpice {
        capabilities: SpiceCapabilities,
        calls: Arc<AtomicUsize>,
    }

    impl CountingSpice {
        fn called(&self) {
            self.calls.fetch_add(1, Ordering::SeqCst);
        }
    }

    impl SpiceBackend for CountingSpice {
        fn capabilities(&self) -> SpiceCapabilities {
            self.capabilities
        }

        fn load_kernels(&self) -> LeibnizResult<()> {
            self.called();
            Ok(())
        }

        fn validate_body_fixed_frame(&self, body_name: &str) -> LeibnizResult<String> {
            self.called();
            Ok(format!("IAU_{}", body_name.to_ascii_uppercase()))
        }

        fn pxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 3]; 3]> {
            self.called();
            Ok(identity3())
        }

        fn sxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 6]; 6]> {
            self.called();
            Ok(identity6())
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
            Ok([1.0; 6])
        }

        fn spkezr_batch(
            &self,
            _target: &str,
            ets: &[f64],
            _frame: &str,
            _abcorr: &str,
            _observer: &str,
        ) -> LeibnizResult<Vec<[f64; 6]>> {
            self.called();
            Ok(vec![[1.0; 6]; ets.len()])
        }

        fn pxform_batch(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            ets: &[f64],
        ) -> LeibnizResult<Vec<[[f64; 3]; 3]>> {
            self.called();
            Ok(vec![identity3(); ets.len()])
        }

        fn sxform_batch(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            ets: &[f64],
        ) -> LeibnizResult<Vec<[[f64; 6]; 6]>> {
            self.called();
            Ok(vec![identity6(); ets.len()])
        }

        fn furnsh(&self, _path: &str) -> LeibnizResult<()> {
            self.called();
            Ok(())
        }

        fn utc2et(&self, _utcstr: &str) -> LeibnizResult<f64> {
            self.called();
            Ok(0.0)
        }

        fn et2utc(&self, _et: f64, _format: &str, _prec: i32) -> LeibnizResult<String> {
            self.called();
            Ok("2000-01-01T12:00:00".to_string())
        }

        fn spk_coverage(
            &self,
            _kernel_paths: &[String],
            _spice_id: i32,
        ) -> LeibnizResult<Vec<(f64, f64)>> {
            self.called();
            Ok(vec![(0.0, 1.0)])
        }
    }

    fn counting_context(capabilities: SpiceCapabilities) -> (Context<'static>, Arc<AtomicUsize>) {
        let calls = Arc::new(AtomicUsize::new(0));
        let spice: Arc<dyn SpiceBackend> = Arc::new(CountingSpice {
            capabilities,
            calls: Arc::clone(&calls),
        });
        let context = Context::from_owned(spice, Arc::new(BodyRegistry::default_solar_system()));
        (context, calls)
    }

    #[test]
    fn borrowed_context_reports_the_backend_capability_set() {
        let spice = TestSpice;
        let bodies = BodyRegistry::new();
        let ctx = Context::new(&spice, &bodies);

        assert_eq!(ctx.capabilities(), SpiceCapabilities::NONE);
        assert!(std::ptr::eq(ctx.bodies(), &bodies));
    }

    #[test]
    fn none_but_callable_backend_is_never_invoked() {
        let (ctx, calls) = counting_context(SpiceCapabilities::NONE);
        let spice = ctx.spice();

        assert!(spice.load_kernels().is_err());
        assert!(spice.validate_body_fixed_frame("earth").is_err());
        assert!(spice.pxform("J2000", "IAU_EARTH", 0.0).is_err());
        assert!(spice.sxform("J2000", "IAU_EARTH", 0.0).is_err());
        assert!(spice.spkezr("MOON", 0.0, "J2000", "NONE", "EARTH").is_err());
        assert!(
            spice
                .spkezr_batch("MOON", &[0.0], "J2000", "NONE", "EARTH")
                .is_err()
        );
        assert!(spice.pxform_batch("J2000", "IAU_EARTH", &[0.0]).is_err());
        assert!(spice.sxform_batch("J2000", "IAU_EARTH", &[0.0]).is_err());
        assert!(spice.furnsh("callable.bsp").is_err());
        assert!(spice.utc2et("2000-01-01T12:00:00").is_err());
        assert!(spice.et2utc(0.0, "ISOC", 3).is_err());
        assert!(
            spice
                .spk_coverage(&["callable.bsp".to_string()], 399)
                .is_err()
        );

        assert_eq!(calls.load(Ordering::SeqCst), 0);
    }

    #[test]
    fn same_frame_identity_is_analytic_and_does_not_invoke_backend() {
        let (ctx, calls) = counting_context(SpiceCapabilities::NONE);
        let spice = ctx.spice();

        assert_eq!(spice.pxform("j2000", "J2000", 10.0).unwrap(), identity3());
        assert_eq!(spice.sxform("J2000", "j2000", 10.0).unwrap(), identity6());
        assert_eq!(
            spice.pxform_batch("J2000", "j2000", &[0.0, 1.0]).unwrap(),
            vec![identity3(); 2]
        );
        assert_eq!(
            spice.sxform_batch("j2000", "J2000", &[0.0, 1.0]).unwrap(),
            vec![identity6(); 2]
        );
        assert_eq!(calls.load(Ordering::SeqCst), 0);
    }

    #[test]
    fn narrow_capability_allows_only_its_declared_backend_calls() {
        let (ctx, calls) =
            counting_context(SpiceCapabilities::only(SpiceCapability::FrameTransforms));
        let spice = ctx.spice();

        assert_eq!(
            spice.pxform("J2000", "IAU_EARTH", 0.0).unwrap(),
            identity3()
        );
        assert_eq!(calls.load(Ordering::SeqCst), 1);

        assert!(spice.spkezr("MOON", 0.0, "J2000", "NONE", "EARTH").is_err());
        assert!(spice.utc2et("2000-01-01T12:00:00").is_err());
        assert!(spice.load_kernels().is_err());
        assert_eq!(calls.load(Ordering::SeqCst), 1);

        let (ctx, calls) =
            counting_context(SpiceCapabilities::only(SpiceCapability::EphemerisStates));
        let spice = ctx.spice();
        assert_eq!(
            spice.spkezr("MOON", 0.0, "J2000", "NONE", "EARTH").unwrap(),
            [1.0; 6]
        );
        assert_eq!(calls.load(Ordering::SeqCst), 1);
        assert!(spice.pxform("J2000", "IAU_EARTH", 0.0).is_err());
        assert!(spice.validate_body_fixed_frame("earth").is_err());
        assert_eq!(calls.load(Ordering::SeqCst), 1);
    }

    #[test]
    fn body_ephemeris_route_denies_none_backend_before_invocation() {
        let (ctx, calls) = counting_context(SpiceCapabilities::NONE);
        let moon = ctx.bodies().get("moon").expect("built-in moon must exist");
        let earth = ctx
            .bodies()
            .get("earth")
            .expect("built-in earth must exist");

        let error = moon
            .state_at(0.0, earth, "J2000", &ctx)
            .expect_err("SPICE-backed body state must require ephemeris capability");

        assert!(error.to_string().contains("ephemeris states"));
        assert_eq!(calls.load(Ordering::SeqCst), 0);
    }

    #[test]
    fn fully_owned_context_keeps_resources_alive_and_clones_handles() {
        let spice: Arc<dyn SpiceBackend> = Arc::new(TestSpice);
        let bodies = Arc::new(BodyRegistry::default_solar_system());
        let weak_bodies = Arc::downgrade(&bodies);
        let ctx = Context::from_owned(Arc::clone(&spice), Arc::clone(&bodies));
        drop(spice);
        drop(bodies);

        let cloned = ctx.clone();
        assert!(weak_bodies.upgrade().is_some());
        assert!(Arc::ptr_eq(&ctx.bodies_arc(), &cloned.bodies_arc()));
        assert!(ctx.bodies().get("earth").is_some());
    }

    #[test]
    fn replacing_registry_preserves_existing_snapshot() {
        let spice: Arc<dyn SpiceBackend> = Arc::new(TestSpice);
        let original = Context::from_owned(spice, Arc::new(BodyRegistry::new()));
        let before = original.clone();
        let mut replacement = original.bodies().clone();
        replacement
            .register_custom_body(
                CustomBody::new(
                    "Snapshot Probe",
                    Some(9_123_456),
                    0.0,
                    1.0,
                    EphemerisSource::Spice,
                )
                .expect("custom body should be valid"),
                RegistrationPolicy::RejectExisting,
            )
            .expect("registration should succeed");

        let after = original.replacing_bodies(Arc::new(replacement));
        assert!(before.bodies().get("snapshot_probe").is_none());
        assert!(after.bodies().get("snapshot_probe").is_some());
    }
}
