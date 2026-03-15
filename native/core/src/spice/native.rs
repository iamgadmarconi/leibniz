use std::collections::HashSet;
use std::ffi::CString;
use std::path::{Path, PathBuf};
use std::sync::{Mutex, OnceLock};

use crate::errors::{LeibnizError, LeibnizResult};
use crate::spice::SpiceBackend;

use super::ffi::CSpiceLibrary;

const CORE_KERNEL_FILES: &[&str] = &[
    "naif0012.tls",
    "pck00011.tpc",
    "gm_de440.tpc",
    "de440s.bsp",
    "mar099.bsp",
    "jup365.bsp",
    "jup347.bsp",
    "sat441.bsp",
    "ura182.bsp",
    "nep095.bsp",
    "plu060.bsp",
];

const ASTEROID_KERNEL_FILES: &[&str] = &[
    "codes_300ast_20100725.tf",
    "codes_300ast_20100725.bsp",
];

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
        let mut inner = self.inner.lock().unwrap();
        if inner.loaded_kernels.contains(path) {
            return Ok(());
        }
        inner.lib.furnsh(path)?;
        inner.loaded_kernels.insert(path.to_string());
        Ok(())
    }

    /// Convert UTC time string to ephemeris time (ET / TDB seconds past J2000).
    pub fn utc2et(&self, utcstr: &str) -> LeibnizResult<f64> {
        let inner = self.inner.lock().unwrap();
        inner.lib.utc2et(utcstr)
    }

    /// Convert ephemeris time to UTC string.
    pub fn et2utc(&self, et: f64, format: &str, prec: i32) -> LeibnizResult<String> {
        let inner = self.inner.lock().unwrap();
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
        let inner = self.inner.lock().unwrap();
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
        let inner = self.inner.lock().unwrap();
        inner.lib.spkpos(target, et, frame, abcorr, observer)
    }

    /// Get frame code for a frame name. Returns 0 if not found.
    pub fn namfrm_code(&self, name: &str) -> LeibnizResult<i32> {
        let inner = self.inner.lock().unwrap();
        inner.lib.namfrm(name)
    }

    /// Query SPK coverage intervals for a body across kernel files.
    pub fn spk_coverage(
        &self,
        kernel_paths: &[String],
        spice_id: i32,
    ) -> LeibnizResult<Vec<(f64, f64)>> {
        let inner = self.inner.lock().unwrap();
        inner.lib.spk_coverage(kernel_paths, spice_id)
    }
}

impl SpiceBackend for NativeSpiceBackend {
    fn load_kernels(&self) -> LeibnizResult<()> {
        let kernel_dir = Self::resolve_kernel_dir()?;
        let mut inner = self.inner.lock().unwrap();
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
        let inner = self.inner.lock().unwrap();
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
        let inner = self.inner.lock().unwrap();
        inner.lib.pxform(from_frame, to_frame, et)
    }

    fn sxform(&self, from_frame: &str, to_frame: &str, et: f64) -> LeibnizResult<[[f64; 6]; 6]> {
        let inner = self.inner.lock().unwrap();
        inner.lib.sxform(from_frame, to_frame, et)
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
        let inner = self.inner.lock().unwrap();
        let mut results = Vec::with_capacity(ets.len());
        for &et in ets {
            results.push(unsafe {
                inner.lib.pxform_raw(c_from.as_ptr(), c_to.as_ptr(), et)?
            });
        }
        Ok(results)
    }
}

static GLOBAL_NATIVE_SPICE: OnceLock<NativeSpiceBackend> = OnceLock::new();

pub fn init_native_spice(dll_path: &Path) -> LeibnizResult<()> {
    let backend = NativeSpiceBackend::new(dll_path)?;
    GLOBAL_NATIVE_SPICE.set(backend).map_err(|_| {
        LeibnizError::Runtime("Native SPICE backend already initialized".into())
    })
}

pub fn global_native_spice() -> LeibnizResult<&'static NativeSpiceBackend> {
    GLOBAL_NATIVE_SPICE.get().ok_or_else(|| {
        LeibnizError::Runtime(
            "Native SPICE backend not initialized. Call init_spice_backend() first.".into(),
        )
    })
}
