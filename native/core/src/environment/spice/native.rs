use std::{
    collections::HashSet,
    ffi::CString,
    path::{Path, PathBuf},
    sync::{Mutex, OnceLock},
};

use super::ffi::CSpiceLibrary;
use crate::{
    environment::spice::SpiceBackend,
    runtime::errors::{LeibnizError, LeibnizResult},
};

const CORE_KERNEL_FILES: &[&str] = &[
    "naif0012.tls",
    "pck00011.tpc",
    "gm_de440.tpc",
    "de440.bsp",
    "mar099.bsp",
    "jup365.bsp",
    "jup347.bsp",
    "sat441.bsp",
    "ura182.bsp",
    "nep095.bsp",
    "nep097.bsp",
    "plu060.bsp",
];

const ASTEROID_KERNEL_FILES: &[&str] = &["codes_300ast_20100725.tf", "codes_300ast_20100725.bsp"];

const COMET_KERNEL_FILES: &[&str] = &[
    "halley_1p.bsp",
    "encke_2p.bsp",
    "c-g_67p.bsp",
    "tempel1_9p.bsp",
    "wild2_81p.bsp",
    "borrelly_19p.bsp",
];

const STATION_KERNEL_FILES: &[&str] = &[
    "earth_latest_high_prec.bpc",
    "earth_2025_250826_2125_predict.bpc",
    "earthstns_itrf93_201023.bsp",
];

struct NativeSpiceInner {
    lib: CSpiceLibrary,
    loaded_kernels: HashSet<String>,
}

pub struct NativeSpiceBackend {
    inner: Mutex<NativeSpiceInner>,
}

impl NativeSpiceBackend {
    pub fn new(dll_path: &Path) -> LeibnizResult<Self> {
        let lib = CSpiceLibrary::load(dll_path)?;
        Ok(Self {
            inner: Mutex::new(NativeSpiceInner {
                lib,
                loaded_kernels: HashSet::new(),
            }),
        })
    }

    /// Acquire the SPICE mutex, recovering from poison if a prior thread panicked.
    fn lock_inner(&self) -> LeibnizResult<std::sync::MutexGuard<'_, NativeSpiceInner>> {
        self.inner.lock().map_err(|_| {
            LeibnizError::runtime("SPICE backend mutex poisoned by a prior thread panic")
        })
    }

    fn resolve_kernel_dir() -> LeibnizResult<PathBuf> {
        if let Ok(dir) = std::env::var("LEIBNIZ_KERNELS") {
            let p = PathBuf::from(&dir);
            if p.is_dir() {
                return Ok(p);
            }
        }
        if let Ok(dir) = std::env::var("LEIBNIZ_DATA") {
            let p = PathBuf::from(&dir).join("kernels");
            if p.is_dir() {
                return Ok(p);
            }
        }
        Err(LeibnizError::Runtime(
            "Cannot find SPICE kernels directory. Set LEIBNIZ_KERNELS or LEIBNIZ_DATA env var."
                .into(),
        ))
    }

    /// Load a single kernel file by absolute path.
    pub fn furnsh(&self, path: &str) -> LeibnizResult<()> {
        let mut inner = self.lock_inner()?;
        if inner.loaded_kernels.contains(path) {
            return Ok(());
        }
        inner.lib.furnsh(path)?;
        inner.loaded_kernels.insert(path.to_string());
        Ok(())
    }

    /// Convert UTC time string to ephemeris time (ET / TDB seconds past J2000).
    pub fn utc2et(&self, utcstr: &str) -> LeibnizResult<f64> {
        let inner = self.lock_inner()?;
        inner.lib.utc2et(utcstr)
    }

    /// Convert ephemeris time to UTC string.
    pub fn et2utc(&self, et: f64, format: &str, prec: i32) -> LeibnizResult<String> {
        let inner = self.lock_inner()?;
        inner.lib.et2utc(et, format, prec)
    }

    /// Get body state [x, y, z, vx, vy, vz] (km, km/s).
    pub fn spkezr(
        &self,
        target: &str,
        et: f64,
        frame: &str,
        abcorr: &str,
        observer: &str,
    ) -> LeibnizResult<([f64; 6], f64)> {
        let inner = self.lock_inner()?;
        inner.lib.spkezr(target, et, frame, abcorr, observer)
    }

    /// Get body position [x, y, z] (km).
    pub fn spkpos(
        &self,
        target: &str,
        et: f64,
        frame: &str,
        abcorr: &str,
        observer: &str,
    ) -> LeibnizResult<([f64; 3], f64)> {
        let inner = self.lock_inner()?;
        inner.lib.spkpos(target, et, frame, abcorr, observer)
    }

    /// Get frame code for a frame name. Returns 0 if not found.
    pub fn namfrm_code(&self, name: &str) -> LeibnizResult<i32> {
        let inner = self.lock_inner()?;
        inner.lib.namfrm(name)
    }

    /// Query SPK coverage intervals for a body across kernel files.
    pub fn spk_coverage(
        &self,
        kernel_paths: &[String],
        spice_id: i32,
    ) -> LeibnizResult<Vec<(f64, f64)>> {
        let inner = self.lock_inner()?;
        inner.lib.spk_coverage(kernel_paths, spice_id)
    }

    /// Rotate body-centered states to `output_frame`, then offset to
    /// heliocentric by adding the central body's SPICE state.
    ///
    /// `states` are `[x,y,z,vx,vy,vz]` relative to `central_body` in
    /// `input_frame`.  If `input_frame != output_frame`, states are rotated
    /// via `sxform` before the translational offset.  The SPICE position
    /// lookup uses `output_frame`.
    pub fn offset_to_heliocentric(
        &self,
        states: &[[f64; 6]],
        times: &[f64],
        central_body: &str,
        input_frame: &str,
        output_frame: &str,
    ) -> LeibnizResult<Vec<[f64; 6]>> {
        if states.len() != times.len() {
            return Err(LeibnizError::validation(format!(
                "offset_to_heliocentric: states.len() ({}) != times.len() ({})",
                states.len(),
                times.len()
            )));
        }
        // Rotation matrix (identity when frames match)
        let needs_rotation = input_frame != output_frame;
        let rot = if needs_rotation && !times.is_empty() {
            Some(self.sxform(input_frame, output_frame, times[0])?)
        } else {
            None
        };

        let cb_states = self.spkezr_batch(central_body, times, output_frame, "NONE", "10")?;
        let mut out = Vec::with_capacity(states.len());
        for (st, cb) in states.iter().zip(cb_states.iter()) {
            let s = if let Some(ref m) = rot {
                let mut r = [0.0f64; 6];
                for i in 0..6 {
                    for j in 0..6 {
                        r[i] += m[i][j] * st[j];
                    }
                }
                r
            } else {
                *st
            };
            out.push([
                s[0] + cb[0],
                s[1] + cb[1],
                s[2] + cb[2],
                s[3] + cb[3],
                s[4] + cb[4],
                s[5] + cb[5],
            ]);
        }
        Ok(out)
    }

    /// Rotate state vectors from one SPICE frame to another.
    ///
    /// Uses `sxform` to get the 6×6 state transformation matrix at `et`,
    /// then applies it to each `[x,y,z,vx,vy,vz]` state.  For inertial
    /// frames the matrix is constant, so a single `et` suffices.
    pub fn rotate_states(
        &self,
        states: &[[f64; 6]],
        from_frame: &str,
        to_frame: &str,
        et: f64,
    ) -> LeibnizResult<Vec<[f64; 6]>> {
        let m = self.sxform(from_frame, to_frame, et)?;
        let mut out = Vec::with_capacity(states.len());
        for s in states {
            let mut r = [0.0f64; 6];
            for i in 0..6 {
                for j in 0..6 {
                    r[i] += m[i][j] * s[j];
                }
            }
            out.push(r);
        }
        Ok(out)
    }

    /// Rotate a single state vector from one SPICE frame to another.
    pub fn rotate_state(
        &self,
        state: &[f64; 6],
        from_frame: &str,
        to_frame: &str,
        et: f64,
    ) -> LeibnizResult<[f64; 6]> {
        let m = self.sxform(from_frame, to_frame, et)?;
        let mut r = [0.0f64; 6];
        for i in 0..6 {
            for j in 0..6 {
                r[i] += m[i][j] * state[j];
            }
        }
        Ok(r)
    }

    /// Offset CR3BP barycentric-inertial trajectory to heliocentric.
    ///
    /// The system barycenter is at `(1-mu)*primary + mu*secondary`.
    /// Computes both bodies' SPICE states, derives the barycenter, and
    /// adds it to each trajectory state.
    pub fn offset_cr3bp_to_heliocentric(
        &self,
        states: &[[f64; 6]],
        times: &[f64],
        primary: &str,
        secondary: &str,
        mu: f64,
        frame: &str,
    ) -> LeibnizResult<Vec<[f64; 6]>> {
        let mu1 = 1.0 - mu;
        let p_states = self.spkezr_batch(primary, times, frame, "NONE", "10")?;
        let s_states = self.spkezr_batch(secondary, times, frame, "NONE", "10")?;
        let mut out = Vec::with_capacity(states.len());
        for i in 0..states.len() {
            let bary = [
                mu1 * p_states[i][0] + mu * s_states[i][0],
                mu1 * p_states[i][1] + mu * s_states[i][1],
                mu1 * p_states[i][2] + mu * s_states[i][2],
                mu1 * p_states[i][3] + mu * s_states[i][3],
                mu1 * p_states[i][4] + mu * s_states[i][4],
                mu1 * p_states[i][5] + mu * s_states[i][5],
            ];
            out.push([
                states[i][0] + bary[0],
                states[i][1] + bary[1],
                states[i][2] + bary[2],
                states[i][3] + bary[3],
                states[i][4] + bary[4],
                states[i][5] + bary[5],
            ]);
        }
        Ok(out)
    }

    /// Batch spkezr: compute [x,y,z,vx,vy,vz] for one target at many ETs
    /// under a single lock acquisition.  CStrings are allocated once.
    pub fn spkezr_batch(
        &self,
        target: &str,
        ets: &[f64],
        frame: &str,
        abcorr: &str,
        observer: &str,
    ) -> LeibnizResult<Vec<[f64; 6]>> {
        let c_targ = CString::new(target)
            .map_err(|_| LeibnizError::Runtime("Target name contains null byte".into()))?;
        let c_ref = CString::new(frame)
            .map_err(|_| LeibnizError::Runtime("Frame name contains null byte".into()))?;
        let c_abcorr = CString::new(abcorr)
            .map_err(|_| LeibnizError::Runtime("Abcorr string contains null byte".into()))?;
        let c_obs = CString::new(observer)
            .map_err(|_| LeibnizError::Runtime("Observer name contains null byte".into()))?;
        let inner = self.lock_inner()?;
        let mut results = Vec::with_capacity(ets.len());
        for &et in ets {
            results.push(unsafe {
                inner.lib.spkezr_raw(
                    c_targ.as_ptr(),
                    et,
                    c_ref.as_ptr(),
                    c_abcorr.as_ptr(),
                    c_obs.as_ptr(),
                )?
            });
        }
        Ok(results)
    }
}

impl SpiceBackend for NativeSpiceBackend {
    fn load_kernels(&self) -> LeibnizResult<()> {
        let kernel_dir = Self::resolve_kernel_dir()?;
        let mut inner = self.lock_inner()?;
        let all_kernels = CORE_KERNEL_FILES
            .iter()
            .chain(ASTEROID_KERNEL_FILES.iter())
            .chain(COMET_KERNEL_FILES.iter())
            .chain(STATION_KERNEL_FILES.iter());
        for &filename in all_kernels {
            if inner.loaded_kernels.contains(filename) {
                continue;
            }
            let path = kernel_dir.join(filename);
            let path_str = path.to_string_lossy().to_string();
            inner.lib.furnsh(&path_str)?;
            inner.loaded_kernels.insert(filename.to_string());
        }
        Ok(())
    }

    fn validate_body_fixed_frame(&self, body_name: &str) -> LeibnizResult<String> {
        let frame_name = format!("IAU_{}", body_name.to_uppercase());
        let inner = self.lock_inner()?;
        let code = inner.lib.namfrm(&frame_name)?;
        if code > 0 {
            Ok(frame_name)
        } else {
            Err(LeibnizError::Runtime(format!(
                "No SPICE frame found for body '{body_name}' (tried '{frame_name}')"
            )))
        }
    }

    fn pxform(&self, from_frame: &str, to_frame: &str, et: f64) -> LeibnizResult<[[f64; 3]; 3]> {
        let inner = self.lock_inner()?;
        inner.lib.pxform(from_frame, to_frame, et)
    }

    fn sxform(&self, from_frame: &str, to_frame: &str, et: f64) -> LeibnizResult<[[f64; 6]; 6]> {
        let inner = self.lock_inner()?;
        inner.lib.sxform(from_frame, to_frame, et)
    }

    fn spkezr(
        &self,
        target: &str,
        et: f64,
        frame: &str,
        abcorr: &str,
        observer: &str,
    ) -> LeibnizResult<[f64; 6]> {
        let inner = self.lock_inner()?;
        let (state, _lt) = inner.lib.spkezr(target, et, frame, abcorr, observer)?;
        Ok(state)
    }

    fn spkezr_batch(
        &self,
        target: &str,
        ets: &[f64],
        frame: &str,
        abcorr: &str,
        observer: &str,
    ) -> LeibnizResult<Vec<[f64; 6]>> {
        // Delegate to the optimized inherent method that allocates CStrings once.
        NativeSpiceBackend::spkezr_batch(self, target, ets, frame, abcorr, observer)
    }

    fn pxform_batch(
        &self,
        from_frame: &str,
        to_frame: &str,
        ets: &[f64],
    ) -> LeibnizResult<Vec<[[f64; 3]; 3]>> {
        let c_from = CString::new(from_frame)
            .map_err(|_| LeibnizError::Runtime("Frame name contains null byte".into()))?;
        let c_to = CString::new(to_frame)
            .map_err(|_| LeibnizError::Runtime("Frame name contains null byte".into()))?;
        let inner = self.lock_inner()?;
        let mut results = Vec::with_capacity(ets.len());
        for &et in ets {
            results.push(unsafe { inner.lib.pxform_raw(c_from.as_ptr(), c_to.as_ptr(), et)? });
        }
        Ok(results)
    }

    fn furnsh(&self, path: &str) -> LeibnizResult<()> {
        NativeSpiceBackend::furnsh(self, path)
    }

    fn utc2et(&self, utcstr: &str) -> LeibnizResult<f64> {
        NativeSpiceBackend::utc2et(self, utcstr)
    }

    fn et2utc(&self, et: f64, format: &str, prec: i32) -> LeibnizResult<String> {
        NativeSpiceBackend::et2utc(self, et, format, prec)
    }

    fn spk_coverage(
        &self,
        kernel_paths: &[String],
        spice_id: i32,
    ) -> LeibnizResult<Vec<(f64, f64)>> {
        NativeSpiceBackend::spk_coverage(self, kernel_paths, spice_id)
    }
}

static GLOBAL_NATIVE_SPICE: OnceLock<NativeSpiceBackend> = OnceLock::new();

pub fn init_native_spice(dll_path: &Path) -> LeibnizResult<()> {
    let backend = NativeSpiceBackend::new(dll_path)?;
    GLOBAL_NATIVE_SPICE
        .set(backend)
        .map_err(|_| LeibnizError::Runtime("Native SPICE backend already initialized".into()))
}

pub fn global_native_spice() -> LeibnizResult<&'static NativeSpiceBackend> {
    GLOBAL_NATIVE_SPICE.get().ok_or_else(|| {
        LeibnizError::Runtime(
            "Native SPICE backend not initialized. Call init_spice_backend() first.".into(),
        )
    })
}
