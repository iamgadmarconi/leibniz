//! Shared interpolation helpers for frame engines.
//!
//! Re-exports bracket precomputation and linear interpolation utilities from
//! `math::numerics::interpolation` for convenient use by the engine modules.

#[allow(unused_imports)]
pub(super) use crate::math::numerics::interpolation::{
    lerp_mat3, lerp_vec3, precompute_brackets,
};
