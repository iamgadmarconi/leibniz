use crate::errors::LeibnizResult;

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
}
