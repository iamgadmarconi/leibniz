use crate::runtime::errors::{LeibnizError, LeibnizResult};

pub trait SpiceBackend: Send + Sync {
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
