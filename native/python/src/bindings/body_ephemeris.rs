use native_core::transfers::mga::BodyEphemerisTable;
use pyo3::{
    exceptions::PyValueError,
    prelude::*,
    types::{PyDict, PyDictMethods},
};

pub(crate) fn py_dict_to_body_ephemeris_table(
    dict: &Bound<'_, PyDict>,
) -> PyResult<BodyEphemerisTable> {
    let body_id: String = dict
        .get_item("body_id")?
        .ok_or_else(|| PyValueError::new_err("ephemeris entry missing 'body_id'"))?
        .extract()?;
    let mu: f64 = dict
        .get_item("mu")?
        .ok_or_else(|| PyValueError::new_err("ephemeris entry missing 'mu'"))?
        .extract()?;
    let radius_km: f64 = dict
        .get_item("radius_km")?
        .ok_or_else(|| PyValueError::new_err("ephemeris entry missing 'radius_km'"))?
        .extract()?;
    let soi_radius_km: f64 = dict
        .get_item("soi_radius_km")?
        .ok_or_else(|| PyValueError::new_err("ephemeris entry missing 'soi_radius_km'"))?
        .extract()?;
    let min_flyby_altitude_km: f64 = dict
        .get_item("min_flyby_altitude_km")?
        .ok_or_else(|| PyValueError::new_err("ephemeris entry missing 'min_flyby_altitude_km'"))?
        .extract()?;
    let times: Vec<f64> = dict
        .get_item("times")?
        .map(|value| value.extract())
        .transpose()?
        .unwrap_or_default();
    let positions: Vec<f64> = dict
        .get_item("positions")?
        .map(|value| value.extract())
        .transpose()?
        .unwrap_or_default();
    let velocities: Vec<f64> = dict
        .get_item("velocities")?
        .map(|value| value.extract())
        .transpose()?
        .unwrap_or_default();

    Ok(BodyEphemerisTable {
        body_id,
        mu,
        radius_km,
        soi_radius_km,
        min_flyby_altitude_km,
        times,
        positions,
        velocities,
    })
}

#[cfg(test)]
pub(crate) fn body_ephemeris_table_to_py_dict<'py>(
    py: Python<'py>,
    table: &BodyEphemerisTable,
) -> PyResult<Bound<'py, PyDict>> {
    let dict = PyDict::new(py);
    dict.set_item("body_id", &table.body_id)?;
    dict.set_item("mu", table.mu)?;
    dict.set_item("radius_km", table.radius_km)?;
    dict.set_item("soi_radius_km", table.soi_radius_km)?;
    dict.set_item("min_flyby_altitude_km", table.min_flyby_altitude_km)?;
    dict.set_item("times", &table.times)?;
    dict.set_item("positions", &table.positions)?;
    dict.set_item("velocities", &table.velocities)?;
    Ok(dict)
}

#[cfg(test)]
mod tests {
    use pyo3::Python;

    use super::BodyEphemerisTable;

    #[test]
    fn body_ephemeris_roundtrip_preserves_required_soi_radius_km() {
        Python::initialize();
        Python::attach(|py| {
            let table = BodyEphemerisTable {
                body_id: "earth".into(),
                mu: 398_600.4418,
                radius_km: 6_378.1366,
                soi_radius_km: 924_000.0,
                min_flyby_altitude_km: 300.0,
                times: vec![0.0, 10.0],
                positions: vec![1.0, 2.0, 3.0, 4.0, 5.0, 6.0],
                velocities: vec![0.1, 0.2, 0.3, 0.4, 0.5, 0.6],
            };

            let exported = super::body_ephemeris_table_to_py_dict(py, &table)
                .expect("export should build a Python dict");
            let reparsed = super::py_dict_to_body_ephemeris_table(&exported)
                .expect("real-body roundtrip should parse");

            assert_eq!(reparsed.body_id, table.body_id);
            assert_eq!(reparsed.mu, table.mu);
            assert_eq!(reparsed.radius_km, table.radius_km);
            assert_eq!(reparsed.soi_radius_km, table.soi_radius_km);
            assert_eq!(reparsed.min_flyby_altitude_km, table.min_flyby_altitude_km);
            assert_eq!(reparsed.times, table.times);
            assert_eq!(reparsed.positions, table.positions);
            assert_eq!(reparsed.velocities, table.velocities);
        });
    }
}
