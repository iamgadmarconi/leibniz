//! End-to-end validation of custom-body ephemeris sources against a real
//! SPICE kernel.
//!
//! Registers asteroid 2024 YF4 twice — once SPICE-backed from
//! `2024_yf4.bsp`, once from its JPL SBDB osculating elements — and checks
//! that the element-propagated states track the integrated kernel states.
//!
//! Gated: requires CSPICE and the kernel set. Skips (passes trivially) when
//! `LEIBNIZ_CSPICE` is unset. Run locally with e.g.:
//!
//! ```sh
//! LEIBNIZ_CSPICE=.venv/lib/python3.14/site-packages/spiceypy/utils/libcspice.dylib \
//! LEIBNIZ_KERNELS=data/kernels \
//! cargo test -p native-core --test custom_body_spice_e2e
//! ```

use std::path::{Path, PathBuf};

use native_core::{
    dynamics::transfers::kepler::MeanOrbitalElements,
    environment::{
        bodies::{BodyPhysicalData, BodyRegistry, BodyRegistryKey, CelestialBody, EphemerisSource},
        spice::{SpiceBackend, global_native_spice, init_native_spice},
    },
    runtime::context::Context,
};

/// NAIF SPKID of (2024 YF4) in `data/kernels/2024_yf4.bsp`.
const YF4_SPKID: i32 = 54_509_165;

/// JPL SBDB osculating elements for (2024 YF4), heliocentric ecliptic J2000,
/// epoch JD 2461200.5 TDB (full-precision query, solution as of 2026-07).
const YF4_SMA_AU: f64 = 1.959723268806623;
const YF4_ECC: f64 = 0.5098226156658554;
const YF4_INC_DEG: f64 = 8.323169040479739;
const YF4_RAAN_DEG: f64 = 94.26549898240489;
const YF4_AOP_DEG: f64 = 335.8141943299402;
const YF4_MA_DEG: f64 = 197.2330589459834;
const YF4_EPOCH_ET_S: f64 = (2461200.5 - 2451545.0) * 86400.0;

const AU_KM: f64 = 149_597_870.7;

fn kernel_path(name: &str) -> PathBuf {
    let dir = std::env::var("LEIBNIZ_KERNELS")
        .or_else(|_| std::env::var("LEIBNIZ_DATA").map(|d| format!("{d}/kernels")))
        .unwrap_or_else(|_| "data/kernels".to_string());
    Path::new(&dir).join(name)
}

fn spice_backend() -> Option<&'static dyn SpiceBackend> {
    let dll = std::env::var("LEIBNIZ_CSPICE").ok()?;
    // May already be initialized by another test in the process; probe after.
    let _ = init_native_spice(Path::new(&dll));
    let backend = global_native_spice().ok()?;
    backend.load_kernels().ok()?;
    backend
        .furnsh(kernel_path("2024_yf4.bsp").to_str().unwrap())
        .ok()?;
    Some(backend)
}

#[test]
fn keplerian_elements_track_yf4_kernel_states() {
    let Some(spice) = spice_backend() else {
        eprintln!("skipping: LEIBNIZ_CSPICE not set or kernels unavailable");
        return;
    };

    let mut registry = BodyRegistry::default_solar_system();
    registry
        .register(
            CelestialBody {
                key: BodyRegistryKey::from_static("yf4_kernel"),
                name: "2024 YF4 (kernel)".to_string(),
                naif_id: YF4_SPKID,
                mu_km3_s2: 0.0,
                radius_km: 0.05,
                physical: BodyPhysicalData::default(),
                ephemeris: EphemerisSource::Spice,
            },
            native_core::environment::bodies::RegistrationPolicy::RejectExisting,
        )
        .expect("kernel-backed YF4 body should register");
    registry
        .register_keplerian(
            "yf4_kep",
            None,
            0.0,
            0.05,
            MeanOrbitalElements::new(
                YF4_SMA_AU * AU_KM,
                YF4_ECC,
                YF4_INC_DEG.to_radians(),
                YF4_RAAN_DEG.to_radians(),
                YF4_AOP_DEG.to_radians(),
                YF4_MA_DEG.to_radians(),
            )
            .expect("YF4 mean elements should be valid"),
            YF4_EPOCH_ET_S,
            "sun",
            native_core::environment::bodies::RegistrationPolicy::RejectExisting,
        )
        .expect("registration should succeed");

    let ctx = Context::new(spice, &registry);
    let kernel_body = registry.get("yf4_kernel").unwrap();
    let kep_body = registry.get("yf4_kep").unwrap();
    let sun = registry.get("sun").unwrap();
    let earth = registry.get("earth").unwrap();

    // (offset from element epoch, position tolerance km). At epoch the
    // osculating elements and the integrated SPK describe the same state, so
    // agreement is limited only by element precision and our conversion.
    // Away from epoch, two-body propagation drifts from the full dynamics.
    // Measured 2026-07: 0.005 km / 394 km / 10_127 km.
    let cases = [
        (0.0, 1.0),
        (30.0 * 86_400.0, 5.0e3),
        (180.0 * 86_400.0, 1.0e5),
    ];

    for (dt, tol_km) in cases {
        let et = YF4_EPOCH_ET_S + dt;
        let want = kernel_body
            .state_at(et, sun, "ECLIPJ2000", &ctx)
            .expect("kernel state");
        let got = kep_body
            .state_at(et, sun, "ECLIPJ2000", &ctx)
            .expect("element state");
        let dr =
            ((got[0] - want[0]).powi(2) + (got[1] - want[1]).powi(2) + (got[2] - want[2]).powi(2))
                .sqrt();
        let r = (want[0] * want[0] + want[1] * want[1] + want[2] * want[2]).sqrt();
        eprintln!(
            "dt={:>5} days: |Δr| = {dr:.3} km (|r| = {r:.3e} km, tol {tol_km} km)",
            dt / 86_400.0
        );
        assert!(
            dr < tol_km,
            "at dt={} days: |Δr| = {dr:.1} km exceeds {tol_km} km (|r| = {r:.3e} km)",
            dt / 86_400.0
        );
    }

    // Composition through a SPICE observer must agree with querying the
    // kernel body from that observer directly.
    let et = YF4_EPOCH_ET_S;
    let want = kernel_body
        .state_at(et, earth, "ECLIPJ2000", &ctx)
        .expect("kernel state rel earth");
    let got = kep_body
        .state_at(et, earth, "ECLIPJ2000", &ctx)
        .expect("element state rel earth");
    let dr = ((got[0] - want[0]).powi(2) + (got[1] - want[1]).powi(2) + (got[2] - want[2]).powi(2))
        .sqrt();
    assert!(dr < 100.0, "earth-relative composition |Δr| = {dr:.1} km");

    // Frame handling: request J2000 instead of the native ECLIPJ2000 and
    // check the state magnitude is preserved under the rotation.
    let ecl = kep_body.state_at(et, sun, "ECLIPJ2000", &ctx).unwrap();
    let eq = kep_body.state_at(et, sun, "J2000", &ctx).unwrap();
    let norm = |s: &[f64; 6]| (s[0] * s[0] + s[1] * s[1] + s[2] * s[2]).sqrt();
    assert!(
        (norm(&ecl) - norm(&eq)).abs() < 1.0,
        "frame rotation must preserve |r|: {} vs {}",
        norm(&ecl),
        norm(&eq)
    );
    assert!(
        (ecl[2] - eq[2]).abs() > 1.0e5,
        "ECLIPJ2000 and J2000 z-components should differ materially"
    );
}
