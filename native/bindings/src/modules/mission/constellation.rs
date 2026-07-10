use native_core::mission::constellation::{cgt, secular, walker};
use pyo3::{prelude::*, types::PyModule};

use crate::{
    support::py_errors::to_py_err,
    types::mission::constellation_result::{
        CgtSizingResult, J2SecularRates, RgtSmaResult, SubcycleEntry, WalkerSizingResult,
    },
};

// ── Walker / SOC sizing ──────────────────────────────────────────────

#[pyfunction]
#[pyo3(signature = (altitude_km, elevation_deg, inclination_deg, body_radius_km))]
fn size_walker_constellation(
    altitude_km: f64,
    elevation_deg: f64,
    inclination_deg: f64,
    body_radius_km: f64,
) -> PyResult<WalkerSizingResult> {
    let result = walker::size_walker(altitude_km, elevation_deg, inclination_deg, body_radius_km)
        .map_err(to_py_err)?;
    Ok(WalkerSizingResult::from_core(&result))
}

// ── J2 secular rates ─────────────────────────────────────────────────

#[pyfunction]
#[pyo3(signature = (a, e, inclination_deg, mu, j2, r_eq))]
fn j2_secular_rates(
    a: f64,
    e: f64,
    inclination_deg: f64,
    mu: f64,
    j2: f64,
    r_eq: f64,
) -> PyResult<J2SecularRates> {
    let i = inclination_deg.to_radians();
    let (d_omega, d_aop, d_m0) = secular::j2_secular_rates(a, e, i, mu, j2, r_eq);
    Ok(J2SecularRates::from_rates(d_omega, d_aop, d_m0))
}

// ── Bezout subcycles ─────────────────────────────────────────────────

#[pyfunction]
#[pyo3(signature = (revolutions, days))]
fn bezout_subcycles(revolutions: u32, days: u32) -> PyResult<Vec<SubcycleEntry>> {
    let table = cgt::bezout_subcycles(revolutions, days).map_err(to_py_err)?;
    Ok(table.iter().map(SubcycleEntry::from_core).collect())
}

// ── RGT SMA (J2-corrected) ──────────────────────────────────────────

#[pyfunction]
#[pyo3(signature = (revolutions, days, inclination_deg, mu, j2, r_eq, omega_body, ecc = 0.0))]
#[expect(
    clippy::too_many_arguments,
    reason = "The Python-visible signature is a stable transport contract and keeps each validated field explicit."
)]
fn rgt_sma_j2(
    revolutions: u32,
    days: u32,
    inclination_deg: f64,
    mu: f64,
    j2: f64,
    r_eq: f64,
    omega_body: f64,
    ecc: f64,
) -> PyResult<RgtSmaResult> {
    let result = cgt::rgt_sma_j2(
        revolutions,
        days,
        inclination_deg,
        mu,
        j2,
        r_eq,
        omega_body,
        ecc,
    )
    .map_err(to_py_err)?;
    Ok(RgtSmaResult::from_core(&result))
}

// ── CGT sizing ───────────────────────────────────────────────────────

#[pyfunction]
#[pyo3(signature = (
    revolutions, days, inclination_deg, swath_width_deg,
    mu, j2, r_eq, omega_body, ecc = 0.0, target_mrt_days = None
))]
#[expect(
    clippy::too_many_arguments,
    reason = "The Python-visible signature is a stable transport contract and keeps each validated field explicit."
)]
fn size_cgt_constellation(
    revolutions: u32,
    days: u32,
    inclination_deg: f64,
    swath_width_deg: f64,
    mu: f64,
    j2: f64,
    r_eq: f64,
    omega_body: f64,
    ecc: f64,
    target_mrt_days: Option<f64>,
) -> PyResult<CgtSizingResult> {
    let result = cgt::size_cgt(
        revolutions,
        days,
        inclination_deg,
        swath_width_deg,
        target_mrt_days,
        mu,
        j2,
        r_eq,
        omega_body,
        ecc,
    )
    .map_err(to_py_err)?;
    Ok(CgtSizingResult::from_core(&result))
}

// ── Registration ─────────────────────────────────────────────────────

pub(crate) fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_function(wrap_pyfunction!(size_walker_constellation, m)?)?;
    m.add_function(wrap_pyfunction!(j2_secular_rates, m)?)?;
    m.add_function(wrap_pyfunction!(bezout_subcycles, m)?)?;
    m.add_function(wrap_pyfunction!(rgt_sma_j2, m)?)?;
    m.add_function(wrap_pyfunction!(size_cgt_constellation, m)?)?;
    Ok(())
}
