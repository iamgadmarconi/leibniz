use native_core::constellation::{cgt, secular, walker};
use pyo3::{
    prelude::*,
    types::{PyDict, PyList, PyModule},
};

// ── Walker / SOC sizing ──────────────────────────────────────────────

#[pyfunction]
#[pyo3(signature = (altitude_km, elevation_deg, inclination_deg, body_radius_km))]
fn size_walker_constellation<'py>(
    py: Python<'py>,
    altitude_km: f64,
    elevation_deg: f64,
    inclination_deg: f64,
    body_radius_km: f64,
) -> PyResult<Bound<'py, PyDict>> {
    let result = walker::size_walker(altitude_km, elevation_deg, inclination_deg, body_radius_km);

    let candidates = PyList::empty(py);
    for c in &result.candidates {
        let d = PyDict::new(py);
        d.set_item("t", c.t)?;
        d.set_item("p", c.p)?;
        d.set_item("f", c.f)?;
        d.set_item("s", c.s)?;
        candidates.append(d)?;
    }

    let out = PyDict::new(py);
    out.set_item("theta_deg", result.theta_deg)?;
    out.set_item("theta_street_deg", result.theta_street_deg)?;
    out.set_item("min_s", result.min_s)?;
    out.set_item("min_p", result.min_p)?;
    out.set_item("min_t", result.min_t)?;
    out.set_item("candidates", candidates)?;
    Ok(out)
}

// ── J2 secular rates ─────────────────────────────────────────────────

#[pyfunction]
#[pyo3(signature = (a, e, inclination_deg, mu, j2, r_eq))]
fn j2_secular_rates<'py>(
    py: Python<'py>,
    a: f64,
    e: f64,
    inclination_deg: f64,
    mu: f64,
    j2: f64,
    r_eq: f64,
) -> PyResult<Bound<'py, PyDict>> {
    let i = inclination_deg.to_radians();
    let (d_omega, d_aop, d_m0) = secular::j2_secular_rates(a, e, i, mu, j2, r_eq);

    let out = PyDict::new(py);
    out.set_item("d_raan_rad_s", d_omega)?;
    out.set_item("d_aop_rad_s", d_aop)?;
    out.set_item("d_m0_rad_s", d_m0)?;
    // Also provide deg/day for convenience
    let rad_s_to_deg_day = 86400.0 * 180.0 / std::f64::consts::PI;
    out.set_item("d_raan_deg_day", d_omega * rad_s_to_deg_day)?;
    out.set_item("d_aop_deg_day", d_aop * rad_s_to_deg_day)?;
    out.set_item("d_m0_deg_day", d_m0 * rad_s_to_deg_day)?;
    Ok(out)
}

// ── Bezout subcycles ─────────────────────────────────────────────────

#[pyfunction]
#[pyo3(signature = (revolutions, days))]
fn bezout_subcycles<'py>(
    py: Python<'py>,
    revolutions: u32,
    days: u32,
) -> PyResult<Bound<'py, PyList>> {
    let table = cgt::bezout_subcycles(revolutions, days);

    let out = PyList::empty(py);
    for entry in &table {
        let d = PyDict::new(py);
        d.set_item("k", entry.k)?;
        d.set_item("days", entry.days)?;
        d.set_item("spacing_deg", entry.spacing_deg)?;
        out.append(d)?;
    }
    Ok(out)
}

// ── RGT SMA (J2-corrected) ──────────────────────────────────────────

#[pyfunction]
#[pyo3(signature = (revolutions, days, inclination_deg, mu, j2, r_eq, omega_body, ecc = 0.0))]
fn rgt_sma_j2<'py>(
    py: Python<'py>,
    revolutions: u32,
    days: u32,
    inclination_deg: f64,
    mu: f64,
    j2: f64,
    r_eq: f64,
    omega_body: f64,
    ecc: f64,
) -> PyResult<Bound<'py, PyDict>> {
    let result = cgt::rgt_sma_j2(
        revolutions,
        days,
        inclination_deg,
        mu,
        j2,
        r_eq,
        omega_body,
        ecc,
    );

    let out = PyDict::new(py);
    out.set_item("sma_km", result.sma_km)?;
    out.set_item("altitude_km", result.altitude_km)?;
    out.set_item("nodal_period_s", result.nodal_period_s)?;
    out.set_item("nodal_day_s", result.nodal_day_s)?;
    out.set_item("converged", result.converged)?;
    out.set_item("keplerian_sma_km", result.keplerian_sma_km)?;
    out.set_item("j2_correction_km", result.j2_correction_km)?;
    Ok(out)
}

// ── CGT sizing ───────────────────────────────────────────────────────

#[pyfunction]
#[pyo3(signature = (
    revolutions, days, inclination_deg, swath_width_deg,
    mu, j2, r_eq, omega_body, ecc = 0.0, target_mrt_days = None
))]
fn size_cgt_constellation<'py>(
    py: Python<'py>,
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
) -> PyResult<Bound<'py, PyDict>> {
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
    );

    let out = PyDict::new(py);

    // RGT parameters
    let rgt = PyDict::new(py);
    rgt.set_item("r", result.rgt.r)?;
    rgt.set_item("d", result.rgt.d)?;
    rgt.set_item("q", result.rgt.q)?;
    rgt.set_item("k", result.rgt.k)?;
    rgt.set_item("k_prime", result.rgt.k_prime)?;
    out.set_item("rgt_parameters", rgt)?;

    // SMA result
    let sma = PyDict::new(py);
    sma.set_item("sma_km", result.sma.sma_km)?;
    sma.set_item("altitude_km", result.sma.altitude_km)?;
    sma.set_item("nodal_period_s", result.sma.nodal_period_s)?;
    sma.set_item("nodal_day_s", result.sma.nodal_day_s)?;
    sma.set_item("converged", result.sma.converged)?;
    sma.set_item("keplerian_sma_km", result.sma.keplerian_sma_km)?;
    sma.set_item("j2_correction_km", result.sma.j2_correction_km)?;
    out.set_item("sma", sma)?;

    out.set_item("ground_track_spacing_deg", result.ground_track_spacing_deg)?;

    // Subcycle table
    let subcycles = PyList::empty(py);
    for entry in &result.subcycle_table {
        let d = PyDict::new(py);
        d.set_item("k", entry.k)?;
        d.set_item("days", entry.days)?;
        d.set_item("spacing_deg", entry.spacing_deg)?;
        subcycles.append(d)?;
    }
    out.set_item("subcycle_table", subcycles)?;

    out.set_item("n_tracks_covered", result.n_tracks_covered)?;
    out.set_item("single_sat_revisit_days", result.single_sat_revisit_days)?;

    // Constellation scaling (optional)
    if let Some(scaling) = &result.constellation_scaling {
        let sc = PyDict::new(py);
        sc.set_item("n_sat", scaling.n_sat)?;
        sc.set_item("effective_spacing_deg", scaling.effective_spacing_deg)?;
        sc.set_item("achieved_revisit_days", scaling.achieved_revisit_days)?;
        out.set_item("constellation_scaling", sc)?;
    } else {
        out.set_item("constellation_scaling", py.None())?;
    }

    Ok(out)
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
