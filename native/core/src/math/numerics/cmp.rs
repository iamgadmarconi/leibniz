use std::collections::HashMap;

/// Bitwise equality for `f64` values.
///
/// Uses `to_bits()` so that distinct NaN representations compare unequal and
/// +0.0 / -0.0 are distinguished, matching the semantics needed for
/// structural `PartialEq` on types with floating-point fields.
#[inline]
pub fn eq_f64(lhs: f64, rhs: f64) -> bool {
    lhs.to_bits() == rhs.to_bits()
}

#[inline]
pub fn eq_option_f64(lhs: Option<f64>, rhs: Option<f64>) -> bool {
    match (lhs, rhs) {
        (Some(lhs), Some(rhs)) => eq_f64(lhs, rhs),
        (None, None) => true,
        _ => false,
    }
}

#[inline]
pub fn eq_f64_slice(lhs: &[f64], rhs: &[f64]) -> bool {
    lhs.len() == rhs.len()
        && lhs
            .iter()
            .zip(rhs.iter())
            .all(|(lhs, rhs)| eq_f64(*lhs, *rhs))
}

#[inline]
pub fn eq_f64_array(lhs: &[f64], rhs: &[f64]) -> bool {
    eq_f64_slice(lhs, rhs)
}

#[inline]
pub fn eq_f64_array7(lhs: &[f64; 7], rhs: &[f64; 7]) -> bool {
    eq_f64_slice(lhs, rhs)
}

#[inline]
pub fn eq_optional_arc_slice(lhs: Option<&[f64]>, rhs: Option<&[f64]>) -> bool {
    match (lhs, rhs) {
        (Some(lhs), Some(rhs)) => eq_f64_slice(lhs, rhs),
        (None, None) => true,
        _ => false,
    }
}

#[inline]
pub fn eq_hashmap_f64(lhs: &HashMap<String, f64>, rhs: &HashMap<String, f64>) -> bool {
    lhs.len() == rhs.len()
        && lhs.iter().all(|(key, lhs_value)| {
            rhs.get(key)
                .is_some_and(|rhs_value| eq_f64(*lhs_value, *rhs_value))
        })
}
