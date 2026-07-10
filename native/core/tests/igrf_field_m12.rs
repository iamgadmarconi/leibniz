//! IGRF-14 field-model validation tests (M12, package m12-igrf-core).
//!
//! Conventions: positions km; magnetic field tesla (nT is a documented
//! internal unit only); errors via LeibnizError. The reference fixture table
//! was generated 2026-07-03 with ppigrf 2.1.0 (IAGA V-MOD Python
//! implementation, bundled IGRF14.shc), cross-checked against the BGS IGRF-14
//! web service and against an independent Schmidt-recursion evaluation of the
//! vendored NOAA coefficient file. The two SV-extrapolation-branch rows at
//! non-knot epochs (2027.5 and 2026.0) were regenerated 2026-07-03 from an
//! independent 60-digit mpmath Schmidt-recursion evaluation of the vendored
//! coefficient file at the EXACT decimal-year epochs (ppigrf round-trips the
//! decimal year through a calendar datetime, shifting the effective epoch by
//! about 1e-3 yr against SV rates of order 20 nT/yr — a 0.065 nT bias that
//! consumed 65 percent of the 0.1 nT gate); all pure-knot and midpoint rows
//! agree between ppigrf and the exact evaluation to the fixture's printed
//! precision (about 5e-7 nT).

use native_core::{
    environment::magnetics::{
        DipoleFieldModel, IgrfFieldModel, MagneticFieldConfig, MagneticFieldModel,
        build_magnetic_field,
    },
    runtime::errors::LeibnizError,
};

const NT_TO_TESLA: f64 = 1.0e-9;
const A_KM: f64 = 6371.2;

fn norm3(v: [f64; 3]) -> f64 {
    (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt()
}

/// ECEF cartesian position (km) from geocentric spherical inputs.
fn r_ecef_from_spherical(r_km: f64, colat_deg: f64, east_lon_deg: f64) -> [f64; 3] {
    let theta = colat_deg.to_radians();
    let phi = east_lon_deg.to_radians();
    let (st, ct) = theta.sin_cos();
    let (sp, cp) = phi.sin_cos();
    [r_km * st * cp, r_km * st * sp, r_km * ct]
}

/// Spherical field components (Br, Btheta, Bphi) to cartesian ECEF using the
/// spec basis: r_hat = (st cp, st sp, ct), theta_hat = (ct cp, ct sp, -st),
/// phi_hat = (-sp, cp, 0).
fn spherical_b_to_cartesian(
    b_r: f64,
    b_theta: f64,
    b_phi: f64,
    colat_deg: f64,
    east_lon_deg: f64,
) -> [f64; 3] {
    let theta = colat_deg.to_radians();
    let phi = east_lon_deg.to_radians();
    let (st, ct) = theta.sin_cos();
    let (sp, cp) = phi.sin_cos();
    [
        b_r * st * cp + b_theta * ct * cp - b_phi * sp,
        b_r * st * sp + b_theta * ct * sp + b_phi * cp,
        b_r * ct - b_theta * st,
    ]
}

/// Recover (g10, g11, h11) in nT from an n_max = 1 model via the equator
/// closed form at ECEF [r, 0, 0]: g11 = Bx/(2C), h11 = -By/C, g10 = -Bz/C,
/// C = (a/r)^3.
fn recover_degree1_coeffs(model: &IgrfFieldModel, r_km: f64) -> (f64, f64, f64) {
    let b = model
        .b_field_ecef_t(0.0, [r_km, 0.0, 0.0])
        .expect("valid ECEF field");
    let c = (A_KM / r_km).powi(3);
    let g11_nt = b[0] / (2.0 * c) / NT_TO_TESLA;
    let h11_nt = -b[1] / c / NT_TO_TESLA;
    let g10_nt = -b[2] / c / NT_TO_TESLA;
    (g10_nt, g11_nt, h11_nt)
}

fn assert_rel_close(actual: f64, expected: f64, rel_tol: f64, label: &str) {
    let err = (actual - expected).abs();
    assert!(
        err <= rel_tol * expected.abs(),
        "{label}: actual {actual:e}, expected {expected:e}, |err| = {err:e} \
         > rel {rel_tol:e}",
    );
}

/// Path of the vendored coefficient file relative to the crate manifest.
fn vendored_coeff_path() -> std::path::PathBuf {
    std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("src/environment/magnetics/data/igrf14coeffs.txt")
}

fn vendored_coeff_text() -> String {
    std::fs::read_to_string(vendored_coeff_path()).expect("vendored igrf14coeffs.txt readable")
}

/// Write `content` to a unique temp file and return its path.
fn write_temp_file(tag: &str, content: &str) -> std::path::PathBuf {
    let nanos = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .expect("clock after unix epoch")
        .as_nanos();
    let path = std::env::temp_dir().join(format!(
        "leibniz_igrf_m12_{tag}_{}_{nanos}.txt",
        std::process::id(),
    ));
    std::fs::write(&path, content).expect("temp file writable");
    path
}

/// MILESTONE KEY TEST: full-field agreement with the IAGA reference
/// implementation (ppigrf 2.1.0), 0.1 nT gate on every cartesian component.
#[test]
fn igrf_matches_iaga_reference_values_within_0p1_nt() {
    // (r_km, colatitude_deg, east_longitude_deg, epoch_decimal_year,
    //  Br_nt, Btheta_nt, Bphi_nt)
    let rows: [(f64, f64, f64, f64, f64, f64, f64); 8] = [
        (
            6371.2,
            90.0,
            0.0,
            2025.0,
            16088.072426,
            -27554.316274,
            -1930.238378,
        ),
        (
            6371.2,
            10.0,
            30.0,
            2025.0,
            -55317.545753,
            -5526.139664,
            2436.653216,
        ),
        (
            6371.2,
            170.0,
            300.0,
            2025.0,
            43798.428591,
            -17476.595350,
            7243.563956,
        ),
        (
            6871.2,
            55.0,
            100.0,
            2025.0,
            -33629.711465,
            -24309.082862,
            -764.573718,
        ),
        (
            6871.2,
            125.0,
            250.0,
            2027.5,
            19361.711915,
            -18295.195302,
            6009.481280,
        ),
        (
            7371.2,
            35.0,
            190.0,
            2022.5,
            -30985.136381,
            -12346.091664,
            1560.698164,
        ),
        (
            42164.0,
            80.0,
            130.0,
            2026.0,
            -5.326458,
            -106.796793,
            4.925971,
        ),
        (
            6771.2,
            63.4,
            291.7,
            2030.0,
            -26637.093879,
            -20872.697499,
            -4589.067539,
        ),
    ];

    // Primary milestone gate: 0.1 nT in tesla.
    let tol_t = 1.0e-10;
    // Secondary margin gate: with the fixture regenerated at EXACT
    // decimal-year epochs (see the module docs), every row must agree within
    // 0.001 nT — the fixture rounding is ~5e-7 nT and the implementation's
    // double-precision recursion error is orders of magnitude below this, so
    // any epoch-conversion bias creeping back into the fixture (or an epoch
    // handling regression in the SV branch) trips this long before the
    // milestone gate erodes.
    let margin_tol_t = 1.0e-12;
    for (row_i, (r_km, colat_deg, lon_deg, epoch, br_nt, bt_nt, bp_nt)) in
        rows.into_iter().enumerate()
    {
        let model = IgrfFieldModel::new(epoch, 0.0, 13).unwrap();
        let r_ecef_km = r_ecef_from_spherical(r_km, colat_deg, lon_deg);
        let expected_t = spherical_b_to_cartesian(
            br_nt * NT_TO_TESLA,
            bt_nt * NT_TO_TESLA,
            bp_nt * NT_TO_TESLA,
            colat_deg,
            lon_deg,
        );
        let actual_t = model
            .b_field_ecef_t(0.0, r_ecef_km)
            .expect("valid ECEF field");
        for i in 0..3 {
            let err = (actual_t[i] - expected_t[i]).abs();
            assert!(
                err <= tol_t,
                "row {row_i} component {i}: actual {:.6} nT, expected {:.6} nT, \
                 |err| = {:.6} nT > 0.1 nT",
                actual_t[i] / NT_TO_TESLA,
                expected_t[i] / NT_TO_TESLA,
                err / NT_TO_TESLA,
            );
            assert!(
                err <= margin_tol_t,
                "row {row_i} component {i}: actual {:.6} nT, expected {:.6} nT, \
                 |err| = {:.6} nT > the 0.001 nT margin gate (exact-epoch fixture)",
                actual_t[i] / NT_TO_TESLA,
                expected_t[i] / NT_TO_TESLA,
                err / NT_TO_TESLA,
            );
        }
    }
}

/// MILESTONE KEY TEST: degree-1 truncation of IGRF-14 agrees with the
/// hardcoded dipole model bit-for-bit at the coefficient level (rel 1e-12 at
/// the field level) on both the ECEF and inertial paths.
#[test]
fn igrf_degree1_matches_dipole_model() {
    let positions_km: [[f64; 3]; 5] = [
        [7000.0, 0.0, 0.0],
        [4000.0, 3000.0, 5000.0],
        [-5000.0, 6000.0, -3000.0],
        [42164.0, 0.0, 0.0],
        [12000.0, -34000.0, 20000.0],
    ];
    let sample_times_s = [0.0, 3600.0, -7200.0, 86400.0];

    for (epoch, gmst0) in [(2025.0, 0.0), (2027.5, 0.3)] {
        let igrf = IgrfFieldModel::new(epoch, gmst0, 1).unwrap();
        let dipole = DipoleFieldModel::new(epoch, gmst0).unwrap();
        for r_km in positions_km {
            let b_igrf = igrf
                .b_field_ecef_t(0.0, r_km)
                .expect("valid IGRF ECEF field");
            let b_dip = dipole
                .b_field_ecef_t(0.0, r_km)
                .expect("valid dipole ECEF field");
            let scale = norm3(b_igrf).max(norm3(b_dip));
            for i in 0..3 {
                let err = (b_igrf[i] - b_dip[i]).abs();
                assert!(
                    err <= 1.0e-12 * scale,
                    "epoch {epoch}, ECEF pos {r_km:?}, component {i}: \
                     igrf {:e}, dipole {:e}, |err| = {err:e}",
                    b_igrf[i],
                    b_dip[i],
                );
            }
            for t_s in sample_times_s {
                let b_igrf_i = igrf
                    .b_field_i_t(t_s, r_km)
                    .expect("valid IGRF inertial field");
                let b_dip_i = dipole
                    .b_field_i_t(t_s, r_km)
                    .expect("valid dipole inertial field");
                let scale_i = norm3(b_igrf_i).max(norm3(b_dip_i));
                for i in 0..3 {
                    let err = (b_igrf_i[i] - b_dip_i[i]).abs();
                    assert!(
                        err <= 1.0e-12 * scale_i,
                        "epoch {epoch}, t_s {t_s}, inertial pos {r_km:?}, \
                         component {i}: igrf {:e}, dipole {:e}, |err| = {err:e}",
                        b_igrf_i[i],
                        b_dip_i[i],
                    );
                }
            }
        }
    }
}

/// Knot epochs are recovered exactly; the midpoint between two knots is the
/// arithmetic mean of the two columns.
#[test]
fn igrf_knot_interpolation_is_exact() {
    let r_km = 7000.0;

    // At the 2020.0 knot the degree-1 coefficients equal the 2020 column.
    let model_2020 = IgrfFieldModel::new(2020.0, 0.0, 1).unwrap();
    let (g10, g11, h11) = recover_degree1_coeffs(&model_2020, r_km);
    assert_rel_close(g10, -29403.41, 1.0e-12, "g10(2020)");
    assert_rel_close(g11, -1451.37, 1.0e-12, "g11(2020)");
    assert_rel_close(h11, 4653.35, 1.0e-12, "h11(2020)");

    // At 2022.5 they equal the arithmetic mean of the 2020 and 2025 columns.
    let model_2022_5 = IgrfFieldModel::new(2022.5, 0.0, 1).unwrap();
    let (g10, g11, h11) = recover_degree1_coeffs(&model_2022_5, r_km);
    assert_rel_close(g10, (-29403.41 + -29350.0) / 2.0, 1.0e-12, "g10(2022.5)");
    assert_rel_close(g11, (-1451.37 + -1410.3) / 2.0, 1.0e-12, "g11(2022.5)");
    assert_rel_close(h11, (4653.35 + 4545.5) / 2.0, 1.0e-12, "h11(2022.5)");
}

/// Secular-variation extrapolation is linear: the 2030.0 coefficients equal
/// the 2025 column plus 5 years of SV.
#[test]
fn igrf_sv_extrapolation_is_linear() {
    let model = IgrfFieldModel::new(2030.0, 0.0, 1).unwrap();
    let (g10, g11, h11) = recover_degree1_coeffs(&model, 7000.0);
    assert_rel_close(g10, -29350.0 + 5.0 * 12.6, 1.0e-12, "g10(2030)");
    assert_rel_close(g11, -1410.3 + 5.0 * 10.0, 1.0e-12, "g11(2030)");
    assert_rel_close(h11, 4545.5 + 5.0 * (-21.5), 1.0e-12, "h11(2030)");
}

/// Fallible evaluation and construction validation.
#[test]
fn igrf_invalid_evaluation_and_validation() {
    let model = IgrfFieldModel::new(2025.0, 0.3, 13).unwrap();

    // Non-finite positions are errors on both evaluation paths.
    for bad in [
        [f64::NAN, 0.0, 7000.0],
        [f64::INFINITY, 0.0, 0.0],
        [0.0, f64::NEG_INFINITY, 0.0],
    ] {
        assert!(model.b_field_ecef_t(0.0, bad).is_err());
        assert!(model.b_field_i_t(0.0, bad).is_err());
    }

    // Non-finite times are errors.
    for bad_t in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert!(model.b_field_i_t(bad_t, [7000.0, 0.0, 0.0]).is_err());
        assert!(model.b_field_ecef_t(bad_t, [7000.0, 0.0, 0.0]).is_err());
    }

    // Radii below 1 km are errors.
    assert!(model.b_field_ecef_t(0.0, [0.0; 3]).is_err());
    assert!(model.b_field_ecef_t(0.0, [0.5, 0.0, 0.0]).is_err());
    assert!(model.b_field_i_t(0.0, [0.0, 0.3, 0.4]).is_err());

    // Finite but astronomically large positions (component magnitudes above
    // ~1.3e154 km overflow the squared norm to infinity) are errors.
    let dipole = DipoleFieldModel::new(2025.0, 0.3).unwrap();
    for huge in [
        [1.0e300, 0.0, 0.0],
        [0.0, -1.0e300, 0.0],
        [f64::MAX, f64::MAX, f64::MAX],
        [2.0e154, 3.0e154, -1.0e154],
    ] {
        assert!(model.b_field_ecef_t(0.0, huge).is_err());
        assert!(model.b_field_i_t(0.0, huge).is_err());
        assert!(dipole.b_field_ecef_t(0.0, huge).is_err());
    }

    // Construction rejects out-of-window epochs, non-finite inputs and
    // out-of-range truncation degrees.
    for (epoch, gmst0, n_max) in [
        (1899.9, 0.0, 13),
        (2030.1, 0.0, 13),
        (f64::NAN, 0.0, 13),
        (2025.0, f64::NAN, 13),
        (2025.0, f64::INFINITY, 13),
        (2025.0, 0.0, 0),
        (2025.0, 0.0, 14),
    ] {
        assert!(
            matches!(
                IgrfFieldModel::new(epoch, gmst0, n_max),
                Err(LeibnizError::Validation(_)),
            ),
            "epoch {epoch}, gmst0 {gmst0}, n_max {n_max} must be rejected",
        );
    }

    // Evaluation at the exact geographic pole stays finite (Bphi is clamped
    // and degrades gracefully; see the module docs).
    let b_pole = model
        .b_field_ecef_t(0.0, [0.0, 0.0, 7000.0])
        .expect("valid pole field");
    assert!(
        b_pole.iter().all(|c| c.is_finite()),
        "exact-pole field must be finite (got {b_pole:?})",
    );
    assert!(norm3(b_pole) > 0.0, "exact-pole field must be nonzero");
}

/// from_file on the vendored coefficient text bit-equals the embedded path.
#[test]
fn igrf_from_file_matches_embedded() {
    let path = write_temp_file("copy", &vendored_coeff_text());
    let path_str = path.to_str().expect("temp path is UTF-8");

    let from_embedded = IgrfFieldModel::new(2027.5, 0.4, 13).unwrap();
    let from_file = IgrfFieldModel::from_file(path_str, 2027.5, 0.4, 13).unwrap();

    let samples: [(f64, [f64; 3]); 4] = [
        (0.0, [7000.0, 0.0, 0.0]),
        (3600.0, [4000.0, 3000.0, 5000.0]),
        (-1800.0, [-5000.0, 6000.0, -3000.0]),
        (86400.0, [42164.0, 0.0, 0.0]),
    ];
    for (t_s, r_km) in samples {
        let a_e = from_embedded
            .b_field_ecef_t(t_s, r_km)
            .expect("valid embedded ECEF field");
        let b_e = from_file
            .b_field_ecef_t(t_s, r_km)
            .expect("valid file ECEF field");
        let a_i = from_embedded
            .b_field_i_t(t_s, r_km)
            .expect("valid embedded inertial field");
        let b_i = from_file
            .b_field_i_t(t_s, r_km)
            .expect("valid file inertial field");
        for i in 0..3 {
            assert_eq!(
                a_e[i].to_bits(),
                b_e[i].to_bits(),
                "ECEF sample (t {t_s}, r {r_km:?}) component {i} not bit-equal",
            );
            assert_eq!(
                a_i[i].to_bits(),
                b_i[i].to_bits(),
                "inertial sample (t {t_s}, r {r_km:?}) component {i} not bit-equal",
            );
        }
    }

    let _ = std::fs::remove_file(&path);
}

/// The loader rejects malformed coefficient files.
#[test]
fn igrf_loader_rejects_malformed_files() {
    let text = vendored_coeff_text();
    // Locate the first data line (g 1 0 ...).
    let data_line = text
        .lines()
        .find(|l| {
            let toks: Vec<&str> = l.split_whitespace().collect();
            toks.len() > 3
                && toks[0] == "g"
                && toks[1].parse::<usize>().is_ok()
                && toks[2].parse::<usize>().is_ok()
        })
        .expect("vendored file has a data line")
        .to_string();

    // Truncated float count: drop the last value of the first data row.
    let toks: Vec<&str> = data_line.split_whitespace().collect();
    let truncated_line = toks[..toks.len() - 1].join(" ");
    let truncated = text.replacen(&data_line, &truncated_line, 1);

    // Unparsable float: replace the last value of the first data row.
    let mut bad_toks = toks.clone();
    let last = bad_toks.len() - 1;
    bad_toks[last] = "not_a_float";
    let unparsable = text.replacen(&data_line, &bad_toks.join(" "), 1);

    // Duplicate row: append a copy of the first data row.
    let duplicate = format!("{text}\n{data_line}\n");

    // Missing degree row: delete the first data row entirely.
    let missing: String = text
        .lines()
        .filter(|l| *l != data_line)
        .collect::<Vec<_>>()
        .join("\n");

    let cases = [
        ("truncated", truncated),
        ("unparsable", unparsable),
        ("duplicate", duplicate),
        ("missing_row", missing),
        ("empty", String::new()),
    ];
    for (tag, content) in cases {
        let path = write_temp_file(tag, &content);
        let path_str = path.to_str().expect("temp path is UTF-8");
        let result = IgrfFieldModel::from_file(path_str, 2025.0, 0.0, 13);
        assert!(
            result.is_err(),
            "malformed file case '{tag}' must be rejected",
        );
        let _ = std::fs::remove_file(&path);
    }
}

/// build_magnetic_field constructs the IGRF model from the pure-data config.
#[test]
fn igrf_build_magnetic_field_constructs_igrf() {
    let model = build_magnetic_field(&MagneticFieldConfig::Igrf {
        epoch_decimal_year: 2025.0,
        gmst0_rad: 0.0,
        n_max: 13,
    })
    .unwrap();
    assert_eq!(model.model_id(), "igrf14");
    let b = model
        .b_field_i_t(0.0, [7000.0, 0.0, 0.0])
        .expect("valid IGRF field");
    assert!(
        norm3(b) > 0.0,
        "IGRF field at a LEO point must be nonzero (got {b:?})",
    );
}

/// Determinism: two independent constructions are bit-identical.
#[test]
fn igrf_is_bit_identical_across_rebuilds() {
    let a = IgrfFieldModel::new(2026.25, 0.7, 13).unwrap();
    let b = IgrfFieldModel::new(2026.25, 0.7, 13).unwrap();
    let samples: [(f64, [f64; 3]); 5] = [
        (0.0, [7000.0, 0.0, 0.0]),
        (1234.5, [4000.0, 3000.0, 5000.0]),
        (-987.0, [-5000.0, 6000.0, -3000.0]),
        (86400.0, [42164.0, 0.0, 0.0]),
        (3.75, [12000.0, -34000.0, 20000.0]),
    ];
    for (t_s, r_km) in samples {
        let ba_e = a.b_field_ecef_t(t_s, r_km).expect("valid first ECEF field");
        let bb_e = b
            .b_field_ecef_t(t_s, r_km)
            .expect("valid second ECEF field");
        let ba_i = a
            .b_field_i_t(t_s, r_km)
            .expect("valid first inertial field");
        let bb_i = b
            .b_field_i_t(t_s, r_km)
            .expect("valid second inertial field");
        for i in 0..3 {
            assert_eq!(
                ba_e[i].to_bits(),
                bb_e[i].to_bits(),
                "ECEF sample (t {t_s}, r {r_km:?}) component {i} not bit-equal",
            );
            assert_eq!(
                ba_i[i].to_bits(),
                bb_i[i].to_bits(),
                "inertial sample (t {t_s}, r {r_km:?}) component {i} not bit-equal",
            );
        }
    }
}
