use std::{
    ffi::{CStr, CString, c_char, c_int, c_void},
    path::Path,
};

use libloading::Library;

use crate::runtime::errors::{LeibnizError, LeibnizResult};

// --- Function pointer types for CSPICE entry points ---

type FurnshFn = unsafe extern "C" fn(*const c_char);
type PxformFn = unsafe extern "C" fn(*const c_char, *const c_char, f64, *mut [[f64; 3]; 3]);
type SxformFn = unsafe extern "C" fn(*const c_char, *const c_char, f64, *mut [[f64; 6]; 6]);
type FailedFn = unsafe extern "C" fn() -> c_int;
type GetmsgFn = unsafe extern "C" fn(*const c_char, c_int, *mut c_char);
type ResetFn = unsafe extern "C" fn();
type NamfrmFn = unsafe extern "C" fn(*const c_char, *mut c_int);
type Utc2etFn = unsafe extern "C" fn(*const c_char, *mut f64);
type Et2utcFn = unsafe extern "C" fn(f64, *const c_char, c_int, c_int, *mut c_char);
type SpkezrFn = unsafe extern "C" fn(
    *const c_char,
    f64,
    *const c_char,
    *const c_char,
    *const c_char,
    *mut [f64; 6],
    *mut f64,
);
type SpkposFn = unsafe extern "C" fn(
    *const c_char,
    f64,
    *const c_char,
    *const c_char,
    *const c_char,
    *mut [f64; 3],
    *mut f64,
);
type SpkcovFn = unsafe extern "C" fn(*const c_char, c_int, *mut SpiceCell);
type WncardFn = unsafe extern "C" fn(*const SpiceCell) -> c_int;
type WnfetdFn = unsafe extern "C" fn(*const SpiceCell, c_int, *mut f64, *mut f64);
// --- CSPICE SpiceCell structure ---

const SPICE_CELL_CTRLSZ: usize = 6;
const SPICE_DP: c_int = 1;

#[repr(C)]
pub struct SpiceCell {
    dtype: c_int,
    length: c_int,
    size: c_int,
    card: c_int,
    is_set: c_int,
    adjust: c_int,
    init: c_int,
    base: *mut c_void,
    data: *mut c_void,
}

struct SpiceDoubleCell {
    _buf: Vec<f64>,
    cell: SpiceCell,
}

impl SpiceDoubleCell {
    fn new(maxcard: usize) -> Self {
        let mut buf = vec![0.0f64; SPICE_CELL_CTRLSZ + maxcard];
        let base = buf.as_mut_ptr() as *mut c_void;
        // SAFETY: `buf` was allocated with `SPICE_CELL_CTRLSZ + maxcard`
        // elements, so offsetting by `SPICE_CELL_CTRLSZ` yields a pointer that
        // is in-bounds (it points at the first of the `maxcard` data slots).
        // The `data` pointer stays valid as long as `_buf` is not reallocated,
        // which it never is once stored in the returned struct.
        let data = unsafe { buf.as_mut_ptr().add(SPICE_CELL_CTRLSZ) as *mut c_void };
        Self {
            _buf: buf,
            cell: SpiceCell {
                dtype: SPICE_DP,
                length: 0,
                size: maxcard as c_int,
                card: 0,
                is_set: 1,
                adjust: 0,
                init: 0,
                base,
                data,
            },
        }
    }
}

// --- CSpiceLibrary ---

pub struct CSpiceLibrary {
    _lib: Library,
    furnsh_c: FurnshFn,
    pxform_c: PxformFn,
    sxform_c: SxformFn,
    failed_c: FailedFn,
    getmsg_c: GetmsgFn,
    reset_c: ResetFn,
    namfrm_c: NamfrmFn,
    utc2et_c: Utc2etFn,
    et2utc_c: Et2utcFn,
    spkezr_c: SpkezrFn,
    spkpos_c: SpkposFn,
    spkcov_c: SpkcovFn,
    wncard_c: WncardFn,
    wnfetd_c: WnfetdFn,
}

// SAFETY: CSPICE is not thread-safe, but we protect all access behind a Mutex
// in NativeSpiceBackend. The Library handle itself is safe to send between threads.
unsafe impl Send for CSpiceLibrary {}

impl CSpiceLibrary {
    pub fn load(dll_path: &Path) -> LeibnizResult<Self> {
        // SAFETY: `Library::new` loads the shared object at `dll_path`, and each
        // `resolve!` invocation looks up a C symbol and transmutes it to the
        // matching function-pointer type. This is sound provided the loaded
        // library actually exports these CSPICE symbols with the declared C ABI
        // signatures; a mismatch or missing symbol surfaces as a resolve error
        // rather than UB. The resolved pointers are stored alongside the owning
        // `Library` (`_lib`), so they remain valid for the lifetime of `Self`.
        unsafe {
            let lib = Library::new(dll_path).map_err(|e| {
                LeibnizError::Runtime(format!(
                    "Failed to load CSPICE library at {}: {e}",
                    dll_path.display()
                ))
            })?;

            macro_rules! resolve {
                ($name:ident, $ty:ty) => {{
                    let sym = lib
                        .get::<$ty>(concat!(stringify!($name), "\0").as_bytes())
                        .map_err(|e| {
                            LeibnizError::Runtime(format!(
                                "Failed to resolve {}: {e}",
                                stringify!($name)
                            ))
                        })?;
                    *sym
                }};
            }

            Ok(Self {
                furnsh_c: resolve!(furnsh_c, FurnshFn),
                pxform_c: resolve!(pxform_c, PxformFn),
                sxform_c: resolve!(sxform_c, SxformFn),
                failed_c: resolve!(failed_c, FailedFn),
                getmsg_c: resolve!(getmsg_c, GetmsgFn),
                reset_c: resolve!(reset_c, ResetFn),
                namfrm_c: resolve!(namfrm_c, NamfrmFn),
                utc2et_c: resolve!(utc2et_c, Utc2etFn),
                et2utc_c: resolve!(et2utc_c, Et2utcFn),
                spkezr_c: resolve!(spkezr_c, SpkezrFn),
                spkpos_c: resolve!(spkpos_c, SpkposFn),
                spkcov_c: resolve!(spkcov_c, SpkcovFn),
                wncard_c: resolve!(wncard_c, WncardFn),
                wnfetd_c: resolve!(wnfetd_c, WnfetdFn),
                _lib: lib,
            })
        }
    }

    fn check_error(&self) -> LeibnizResult<()> {
        // SAFETY: `failed_c`/`getmsg_c`/`reset_c` are valid CSPICE entry points
        // resolved in `load`. `getmsg_c` writes at most `buf.len()` bytes into
        // `buf` (we pass its length as the buffer size per the CSPICE contract),
        // and `option` is a valid null-terminated C string. CSPICE is not
        // thread-safe, but all access is serialized by the outer Mutex in
        // NativeSpiceBackend. `CStr::from_ptr` reads the NUL-terminated message
        // CSPICE wrote into `buf`.
        unsafe {
            if (self.failed_c)() != 0 {
                let option = CString::new("LONG").unwrap();
                let mut buf = [0u8; 1024];
                (self.getmsg_c)(
                    option.as_ptr(),
                    buf.len() as c_int,
                    buf.as_mut_ptr() as *mut c_char,
                );
                (self.reset_c)();
                let msg = CStr::from_ptr(buf.as_ptr() as *const c_char)
                    .to_string_lossy()
                    .trim()
                    .to_string();
                return Err(LeibnizError::Runtime(format!("CSPICE error: {msg}")));
            }
        }
        Ok(())
    }

    pub fn furnsh(&self, path: &str) -> LeibnizResult<()> {
        let c_path = CString::new(path)
            .map_err(|_| LeibnizError::Runtime("Kernel path contains null byte".into()))?;
        // SAFETY: `c_path` is a valid, non-null, null-terminated C string that
        // outlives this call, and `furnsh_c` is a valid CSPICE entry point
        // resolved in `load`. Access is serialized by the outer Mutex.
        unsafe { (self.furnsh_c)(c_path.as_ptr()) };
        self.check_error()
    }

    pub fn pxform(&self, from: &str, to: &str, et: f64) -> LeibnizResult<[[f64; 3]; 3]> {
        let c_from = CString::new(from)
            .map_err(|_| LeibnizError::Runtime("Frame name contains null byte".into()))?;
        let c_to = CString::new(to)
            .map_err(|_| LeibnizError::Runtime("Frame name contains null byte".into()))?;
        // SAFETY: `c_from`/`c_to` are valid, non-null, null-terminated C strings
        // that outlive the call, satisfying `pxform_raw`'s safety contract.
        unsafe { self.pxform_raw(c_from.as_ptr(), c_to.as_ptr(), et) }
    }

    pub fn sxform(&self, from: &str, to: &str, et: f64) -> LeibnizResult<[[f64; 6]; 6]> {
        let c_from = CString::new(from)
            .map_err(|_| LeibnizError::Runtime("Frame name contains null byte".into()))?;
        let c_to = CString::new(to)
            .map_err(|_| LeibnizError::Runtime("Frame name contains null byte".into()))?;
        // SAFETY: `c_from`/`c_to` are valid, non-null, null-terminated C strings
        // that outlive the call, satisfying `sxform_raw`'s safety contract.
        unsafe { self.sxform_raw(c_from.as_ptr(), c_to.as_ptr(), et) }
    }

    /// # Safety
    /// `from_ptr` and `to_ptr` must be valid pointers to null-terminated C strings.
    pub unsafe fn pxform_raw(
        &self,
        from_ptr: *const c_char,
        to_ptr: *const c_char,
        et: f64,
    ) -> LeibnizResult<[[f64; 3]; 3]> {
        let mut rotate = [[0.0f64; 3]; 3];
        // SAFETY: the caller guarantees `from_ptr`/`to_ptr` are valid
        // null-terminated C strings that outlive the call. `pxform_c` writes a
        // 3x3 matrix into `rotate`, which is a live, correctly-sized stack
        // buffer. Access is serialized by the outer Mutex.
        unsafe { (self.pxform_c)(from_ptr, to_ptr, et, &mut rotate) };
        self.check_error()?;
        Ok(rotate)
    }

    /// # Safety
    /// `from_ptr` and `to_ptr` must be valid pointers to null-terminated C strings.
    pub unsafe fn sxform_raw(
        &self,
        from_ptr: *const c_char,
        to_ptr: *const c_char,
        et: f64,
    ) -> LeibnizResult<[[f64; 6]; 6]> {
        let mut xform = [[0.0f64; 6]; 6];
        // SAFETY: the caller guarantees `from_ptr`/`to_ptr` are valid
        // null-terminated C strings that outlive the call. `sxform_c` writes a
        // 6x6 matrix into `xform`, which is a live, correctly-sized stack
        // buffer. Access is serialized by the outer Mutex.
        unsafe { (self.sxform_c)(from_ptr, to_ptr, et, &mut xform) };
        self.check_error()?;
        Ok(xform)
    }

    pub fn namfrm(&self, name: &str) -> LeibnizResult<i32> {
        let c_name = CString::new(name)
            .map_err(|_| LeibnizError::Runtime("Frame name contains null byte".into()))?;
        let mut code: c_int = 0;
        // SAFETY: `c_name` is a valid, non-null, null-terminated C string that
        // outlives the call; `namfrm_c` writes the resolved frame code into the
        // live `code` slot. Access is serialized by the outer Mutex.
        unsafe { (self.namfrm_c)(c_name.as_ptr(), &mut code) };
        self.check_error()?;
        Ok(code)
    }

    pub fn utc2et(&self, utcstr: &str) -> LeibnizResult<f64> {
        let c_utc = CString::new(utcstr)
            .map_err(|_| LeibnizError::Runtime("UTC string contains null byte".into()))?;
        let mut et: f64 = 0.0;
        // SAFETY: `c_utc` is a valid, non-null, null-terminated C string that
        // outlives the call; `utc2et_c` writes the ephemeris time into the live
        // `et` slot. Access is serialized by the outer Mutex.
        unsafe { (self.utc2et_c)(c_utc.as_ptr(), &mut et) };
        self.check_error()?;
        Ok(et)
    }

    pub fn et2utc(&self, et: f64, format: &str, prec: i32) -> LeibnizResult<String> {
        let c_fmt = CString::new(format)
            .map_err(|_| LeibnizError::Runtime("Format string contains null byte".into()))?;
        let mut buf = [0u8; 256];
        // SAFETY: `c_fmt` is a valid, non-null, null-terminated C string that
        // outlives the call. `et2utc_c` writes at most `buf.len()` bytes into
        // `buf` (we pass its length as the output-buffer size per the CSPICE
        // contract). Access is serialized by the outer Mutex.
        unsafe {
            (self.et2utc_c)(
                et,
                c_fmt.as_ptr(),
                prec as c_int,
                buf.len() as c_int,
                buf.as_mut_ptr() as *mut c_char,
            )
        };
        self.check_error()?;
        // SAFETY: on success CSPICE wrote a NUL-terminated string into `buf`,
        // which remains a live, initialized buffer here.
        let s = unsafe { CStr::from_ptr(buf.as_ptr() as *const c_char) }
            .to_string_lossy()
            .to_string();
        Ok(s)
    }

    pub fn spkezr(
        &self,
        target: &str,
        et: f64,
        frame: &str,
        abcorr: &str,
        observer: &str,
    ) -> LeibnizResult<([f64; 6], f64)> {
        let c_targ = CString::new(target)
            .map_err(|_| LeibnizError::Runtime("Target name contains null byte".into()))?;
        let c_ref = CString::new(frame)
            .map_err(|_| LeibnizError::Runtime("Frame name contains null byte".into()))?;
        let c_abcorr = CString::new(abcorr)
            .map_err(|_| LeibnizError::Runtime("Abcorr string contains null byte".into()))?;
        let c_obs = CString::new(observer)
            .map_err(|_| LeibnizError::Runtime("Observer name contains null byte".into()))?;
        let mut state = [0.0f64; 6];
        let mut lt: f64 = 0.0;
        // SAFETY: `c_targ`/`c_ref`/`c_abcorr`/`c_obs` are valid, non-null,
        // null-terminated C strings that outlive the call. `spkezr_c` writes the
        // 6-element state and light-time into the live `state`/`lt` slots.
        // Access is serialized by the outer Mutex.
        unsafe {
            (self.spkezr_c)(
                c_targ.as_ptr(),
                et,
                c_ref.as_ptr(),
                c_abcorr.as_ptr(),
                c_obs.as_ptr(),
                &mut state,
                &mut lt,
            )
        };
        self.check_error()?;
        Ok((state, lt))
    }

    /// # Safety
    /// `targ_ptr`, `ref_ptr`, `abcorr_ptr`, and `obs_ptr` must be valid,
    /// non-null pointers to null-terminated C strings that outlive the call.
    pub unsafe fn spkezr_raw(
        &self,
        targ_ptr: *const c_char,
        et: f64,
        ref_ptr: *const c_char,
        abcorr_ptr: *const c_char,
        obs_ptr: *const c_char,
    ) -> LeibnizResult<[f64; 6]> {
        let mut state = [0.0f64; 6];
        let mut lt: f64 = 0.0;
        // SAFETY: the caller guarantees `targ_ptr`/`ref_ptr`/`abcorr_ptr`/
        // `obs_ptr` are valid null-terminated C strings that outlive the call.
        // `spkezr_c` writes the 6-element state and light-time into the live
        // `state`/`lt` slots. Access is serialized by the outer Mutex.
        unsafe {
            (self.spkezr_c)(
                targ_ptr, et, ref_ptr, abcorr_ptr, obs_ptr, &mut state, &mut lt,
            )
        };
        self.check_error()?;
        Ok(state)
    }

    pub fn spkpos(
        &self,
        target: &str,
        et: f64,
        frame: &str,
        abcorr: &str,
        observer: &str,
    ) -> LeibnizResult<([f64; 3], f64)> {
        let c_targ = CString::new(target)
            .map_err(|_| LeibnizError::Runtime("Target name contains null byte".into()))?;
        let c_ref = CString::new(frame)
            .map_err(|_| LeibnizError::Runtime("Frame name contains null byte".into()))?;
        let c_abcorr = CString::new(abcorr)
            .map_err(|_| LeibnizError::Runtime("Abcorr string contains null byte".into()))?;
        let c_obs = CString::new(observer)
            .map_err(|_| LeibnizError::Runtime("Observer name contains null byte".into()))?;
        let mut pos = [0.0f64; 3];
        let mut lt: f64 = 0.0;
        // SAFETY: `c_targ`/`c_ref`/`c_abcorr`/`c_obs` are valid, non-null,
        // null-terminated C strings that outlive the call. `spkpos_c` writes the
        // 3-element position and light-time into the live `pos`/`lt` slots.
        // Access is serialized by the outer Mutex.
        unsafe {
            (self.spkpos_c)(
                c_targ.as_ptr(),
                et,
                c_ref.as_ptr(),
                c_abcorr.as_ptr(),
                c_obs.as_ptr(),
                &mut pos,
                &mut lt,
            )
        };
        self.check_error()?;
        Ok((pos, lt))
    }

    /// Query SPK coverage for a body across multiple kernel files.
    /// Returns a list of (start, end) intervals.
    pub fn spk_coverage(
        &self,
        kernel_paths: &[String],
        spice_id: i32,
    ) -> LeibnizResult<Vec<(f64, f64)>> {
        let mut cell = SpiceDoubleCell::new(200_000);

        for path in kernel_paths {
            let c_path = CString::new(path.as_str())
                .map_err(|_| LeibnizError::Runtime("Kernel path contains null byte".into()))?;
            // SAFETY: `c_path` is a valid null-terminated C string that outlives
            // the call, and `cell.cell` is a properly-initialized SpiceCell whose
            // backing buffer is sized `CTRLSZ + maxcard` (see SpiceDoubleCell).
            // `spkcov_c` may append intervals into that buffer. Access is
            // serialized by the outer Mutex.
            unsafe {
                (self.spkcov_c)(c_path.as_ptr(), spice_id as c_int, &mut cell.cell);
            }
            // If spkcov fails for a kernel (e.g. no data for this ID), reset and continue
            // SAFETY: `failed_c`/`reset_c` are valid CSPICE entry points taking
            // no arguments; access is serialized by the outer Mutex.
            if unsafe { (self.failed_c)() } != 0 {
                unsafe { (self.reset_c)() };
                continue;
            }
        }

        // SAFETY: `cell.cell` is a valid, live SpiceCell; `wncard_c` only reads
        // its cardinality. Access is serialized by the outer Mutex.
        let n = unsafe { (self.wncard_c)(&cell.cell) };
        self.check_error()?;

        let mut intervals = Vec::with_capacity(n as usize);
        for i in 0..n {
            let mut left: f64 = 0.0;
            let mut right: f64 = 0.0;
            // SAFETY: `cell.cell` is a valid, live SpiceCell and `i` is in
            // `0..n` where `n` is its cardinality, so the interval exists.
            // `wnfetd_c` writes the endpoints into the live `left`/`right`
            // slots. Access is serialized by the outer Mutex.
            unsafe { (self.wnfetd_c)(&cell.cell, i, &mut left, &mut right) };
            self.check_error()?;
            intervals.push((left, right));
        }

        Ok(intervals)
    }
}
