use crate::runtime::errors::{LeibnizError, LeibnizResult};

/// A runtime operation that may or may not be provided by a SPICE backend.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum SpiceCapability {
    KernelLoading,
    EphemerisStates,
    FrameTransforms,
    TimeConversion,
    CoverageQueries,
}

impl SpiceCapability {
    const fn bit(self) -> u8 {
        match self {
            Self::KernelLoading => 1 << 0,
            Self::EphemerisStates => 1 << 1,
            Self::FrameTransforms => 1 << 2,
            Self::TimeConversion => 1 << 3,
            Self::CoverageQueries => 1 << 4,
        }
    }

    pub const fn as_str(self) -> &'static str {
        match self {
            Self::KernelLoading => "kernel loading",
            Self::EphemerisStates => "ephemeris states",
            Self::FrameTransforms => "frame transforms",
            Self::TimeConversion => "time conversion",
            Self::CoverageQueries => "coverage queries",
        }
    }
}

/// Explicit capability set advertised by a runtime SPICE backend.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct SpiceCapabilities(u8);

impl SpiceCapabilities {
    pub const NONE: Self = Self(0);
    pub const ALL: Self = Self(
        SpiceCapability::KernelLoading.bit()
            | SpiceCapability::EphemerisStates.bit()
            | SpiceCapability::FrameTransforms.bit()
            | SpiceCapability::TimeConversion.bit()
            | SpiceCapability::CoverageQueries.bit(),
    );

    /// Build the smallest capability set containing one operation.
    pub const fn only(capability: SpiceCapability) -> Self {
        Self(capability.bit())
    }

    /// Return this set with one additional supported operation.
    pub const fn with(self, capability: SpiceCapability) -> Self {
        Self(self.0 | capability.bit())
    }

    /// Return the union of two independently declared capability sets.
    pub const fn union(self, other: Self) -> Self {
        Self(self.0 | other.0)
    }

    pub const fn contains(self, capability: SpiceCapability) -> bool {
        self.0 & capability.bit() != 0
    }

    pub fn require(self, capability: SpiceCapability) -> LeibnizResult<()> {
        if self.contains(capability) {
            return Ok(());
        }
        Err(LeibnizError::runtime(format!(
            "runtime context does not provide {}",
            capability.as_str()
        )))
    }
}

/// Low-level adapter implemented by concrete SPICE providers.
///
/// Domain and application code must reach a backend through
/// [`crate::runtime::context::Context::spice`], whose adapter enforces this
/// trait's declared capabilities before invoking any backend-dependent
/// operation. Passing a raw backend around production services would bypass
/// that runtime contract.
pub trait SpiceBackend: Send + Sync {
    /// Capabilities genuinely implemented by this backend.
    ///
    /// Capability claims are fail-closed: backends advertise nothing unless
    /// they explicitly override this method. This is intentionally stricter
    /// than inferring support from required trait methods because optional
    /// operations such as kernel loading, time conversion, and coverage have
    /// default implementations that return errors.
    fn capabilities(&self) -> SpiceCapabilities {
        SpiceCapabilities::NONE
    }

    fn load_kernels(&self) -> LeibnizResult<()>;
    fn validate_body_fixed_frame(&self, body_name: &str) -> LeibnizResult<String>;
    fn pxform(&self, from_frame: &str, to_frame: &str, et: f64) -> LeibnizResult<[[f64; 3]; 3]>;
    fn sxform(&self, from_frame: &str, to_frame: &str, et: f64) -> LeibnizResult<[[f64; 6]; 6]>;

    /// Get body state `[x, y, z, vx, vy, vz]` (km, km/s) relative to an observer.
    fn spkezr(
        &self,
        target: &str,
        et: f64,
        frame: &str,
        abcorr: &str,
        observer: &str,
    ) -> LeibnizResult<[f64; 6]>;

    /// Batch spkezr: compute states for one target at many ETs.
    /// Default implementation calls spkezr in a loop; concrete backends
    /// can override with single-lock optimized versions.
    fn spkezr_batch(
        &self,
        target: &str,
        ets: &[f64],
        frame: &str,
        abcorr: &str,
        observer: &str,
    ) -> LeibnizResult<Vec<[f64; 6]>> {
        ets.iter()
            .map(|&et| self.spkezr(target, et, frame, abcorr, observer))
            .collect()
    }

    /// Batch pxform: compute rotation matrices for multiple ETs under one lock.
    /// Default implementation calls pxform in a loop.
    fn pxform_batch(
        &self,
        from_frame: &str,
        to_frame: &str,
        ets: &[f64],
    ) -> LeibnizResult<Vec<[[f64; 3]; 3]>> {
        ets.iter()
            .map(|&et| self.pxform(from_frame, to_frame, et))
            .collect()
    }

    /// Batch sxform: compute 6x6 state transforms for multiple ETs.
    /// Default implementation calls `sxform` once per epoch; concrete
    /// backends can override it to amortize lock and string-conversion costs.
    fn sxform_batch(
        &self,
        from_frame: &str,
        to_frame: &str,
        ets: &[f64],
    ) -> LeibnizResult<Vec<[[f64; 6]; 6]>> {
        ets.iter()
            .map(|&et| self.sxform(from_frame, to_frame, et))
            .collect()
    }

    /// Load a single kernel file by path.
    fn furnsh(&self, _path: &str) -> LeibnizResult<()> {
        Err(LeibnizError::runtime(
            "furnsh not supported by this backend",
        ))
    }

    /// Convert UTC time string to ephemeris time (ET seconds past J2000).
    fn utc2et(&self, _utcstr: &str) -> LeibnizResult<f64> {
        Err(LeibnizError::runtime(
            "utc2et not supported by this backend",
        ))
    }

    /// Convert ephemeris time to UTC string.
    fn et2utc(&self, _et: f64, _format: &str, _prec: i32) -> LeibnizResult<String> {
        Err(LeibnizError::runtime(
            "et2utc not supported by this backend",
        ))
    }

    /// Query SPK coverage intervals for a body across kernel files.
    fn spk_coverage(
        &self,
        _kernel_paths: &[String],
        _spice_id: i32,
    ) -> LeibnizResult<Vec<(f64, f64)>> {
        Err(LeibnizError::runtime(
            "spk_coverage not supported by this backend",
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::{SpiceBackend, SpiceCapabilities, SpiceCapability};

    struct UnspecifiedBackend;

    impl SpiceBackend for UnspecifiedBackend {
        fn load_kernels(&self) -> crate::runtime::errors::LeibnizResult<()> {
            Ok(())
        }

        fn validate_body_fixed_frame(
            &self,
            body_name: &str,
        ) -> crate::runtime::errors::LeibnizResult<String> {
            Ok(format!("IAU_{}", body_name.to_ascii_uppercase()))
        }

        fn pxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> crate::runtime::errors::LeibnizResult<[[f64; 3]; 3]> {
            Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
        }

        fn sxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> crate::runtime::errors::LeibnizResult<[[f64; 6]; 6]> {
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
        ) -> crate::runtime::errors::LeibnizResult<[f64; 6]> {
            Ok([0.0; 6])
        }
    }

    #[test]
    fn explicit_capability_sets_do_not_infer_unsupported_operations() {
        for capability in [
            SpiceCapability::KernelLoading,
            SpiceCapability::EphemerisStates,
            SpiceCapability::FrameTransforms,
            SpiceCapability::TimeConversion,
            SpiceCapability::CoverageQueries,
        ] {
            assert!(SpiceCapabilities::ALL.contains(capability));
            assert!(!SpiceCapabilities::NONE.contains(capability));
            assert!(SpiceCapabilities::NONE.require(capability).is_err());
        }
    }

    #[test]
    fn unspecified_backend_capabilities_fail_closed() {
        assert_eq!(UnspecifiedBackend.capabilities(), SpiceCapabilities::NONE);
    }

    #[test]
    fn partial_capability_sets_compose_without_claiming_unlisted_operations() {
        let ephemeris_and_frames = SpiceCapabilities::only(SpiceCapability::EphemerisStates)
            .with(SpiceCapability::FrameTransforms);
        let kernel_loading = SpiceCapabilities::only(SpiceCapability::KernelLoading);
        let combined = ephemeris_and_frames.union(kernel_loading);

        assert!(combined.contains(SpiceCapability::EphemerisStates));
        assert!(combined.contains(SpiceCapability::FrameTransforms));
        assert!(combined.contains(SpiceCapability::KernelLoading));
        assert!(!combined.contains(SpiceCapability::TimeConversion));
        assert!(!combined.contains(SpiceCapability::CoverageQueries));
    }
}
