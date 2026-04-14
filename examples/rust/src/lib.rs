//! Shared utilities for leibniz Rust examples.
//!
//! Provides a [`NullSpice`] backend so that examples can construct a
//! [`Context`](native_core::runtime::context::Context) without loading real
//! SPICE kernels.  This is sufficient for analytical dynamics (two-body, CR3BP)
//! and any computation that does not query planetary ephemerides.

use native_core::{
    environment::spice::SpiceBackend,
    runtime::errors::LeibnizResult,
};

/// A SPICE backend that returns identity transforms and zero-state vectors.
///
/// Use this when your example only needs the body registry for physical
/// constants (mu, radius, J2, …) and does not require real ephemeris data.
///
/// For examples that need planetary positions (n-body, interplanetary
/// transfers with real epochs), load real SPICE kernels via
/// [`NativeSpiceBackend`](native_core::environment::spice::NativeSpiceBackend)
/// instead.
pub struct NullSpice;

impl SpiceBackend for NullSpice {
    fn load_kernels(&self) -> LeibnizResult<()> {
        Ok(())
    }

    fn validate_body_fixed_frame(&self, body_name: &str) -> LeibnizResult<String> {
        Ok(format!("IAU_{}", body_name.to_ascii_uppercase()))
    }

    fn pxform(
        &self,
        _from_frame: &str,
        _to_frame: &str,
        _et: f64,
    ) -> LeibnizResult<[[f64; 3]; 3]> {
        Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
    }

    fn sxform(
        &self,
        _from_frame: &str,
        _to_frame: &str,
        _et: f64,
    ) -> LeibnizResult<[[f64; 6]; 6]> {
        let mut m = [[0.0f64; 6]; 6];
        for i in 0..6 {
            m[i][i] = 1.0;
        }
        Ok(m)
    }

    fn spkezr(
        &self,
        _target: &str,
        _et: f64,
        _frame: &str,
        _abcorr: &str,
        _observer: &str,
    ) -> LeibnizResult<[f64; 6]> {
        Ok([0.0; 6])
    }
}

/// Build a [`Context`](native_core::runtime::context::Context) backed by
/// [`NullSpice`] and the default solar-system body registry.
///
/// Returns `(spice, bodies)` so the caller can borrow both when constructing
/// the context (avoids lifetime issues with temporaries).
pub fn default_bodies() -> native_core::environment::bodies::BodyRegistry {
    native_core::environment::bodies::BodyRegistry::default_solar_system()
}
