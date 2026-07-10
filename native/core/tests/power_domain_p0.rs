//! P0 milestone guards — domain extraction of the C7 EnergyBalance math
//! into `power/energy.rs` with the legacy `comms/simulation/power.rs`
//! shim, per the power master plan.
//!
//! Five frozen guards (names are documented in VALIDATION_MATRIX.md —
//! do not rename):
//! 1. `p0_power_reexports_identity` — old and new public paths name the
//!    SAME items (type identity via fn-pointer coercion, behavioral
//!    identity bit-exact).
//! 2. `p0_power_constants_bit_frozen` — `SOLAR_CONSTANT_W_M2` and
//!    `SECONDS_PER_HOUR` bit-frozen across all four public paths.
//! 3. `p0_energy_math_reachable_at_new_home` — the frozen C7 semantics
//!    exercised ONLY through `native_core::power` paths.
//! 4. `p0_power_layering_source_audit` — on comment- AND
//!    string-stripped `power/` source: never the tokens comms, serde,
//!    or pyo3 in code, and every `crate::` path root on the frozen
//!    convention-7 allow-list (`power`, `mission`, `environment`,
//!    `math`, `analysis` — dynamics et al. are violations).
//! 5. `p0_power_single_home_doc_pointers` — VALIDATION_MATRIX case
//!    rows, the comms architecture page, and the in-tree REUSE comments
//!    all point at the `power/energy.rs` single home, never at the
//!    legacy `comms/simulation/power.rs` shim.
//!
//! Fully deterministic: no RNG, no sleeping, no network, no SPICE (no
//! Context is ever built here).

use native_core::mission::power::{BatterySpec, SolarArrayPointing, SolarArraySpec};
use native_core::{comms, power};

/// (1) Old and new paths name the SAME items.
///
/// (a) Type identity: the identity coercion `|x| x` only compiles when
/// the two named types are equal (the `c7_reexports_reachable` idiom).
/// (b) Behavioral identity: every relocated function returns bit-equal
/// results through the new `power::` home and the legacy
/// `comms::simulation::power::` shim on identical inputs.
#[test]
fn p0_power_reexports_identity() {
    // (a) PowerFlowInput is one type across the new home, the legacy
    // deep path, the comms root, and the comms::simulation root.
    let _: fn(power::PowerFlowInput<'static>) -> comms::simulation::power::PowerFlowInput<'static> =
        |x| x;
    let _: fn(power::energy::PowerFlowInput<'static>) -> comms::PowerFlowInput<'static> = |x| x;
    let _: fn(
        power::energy::PowerFlowInput<'static>,
    ) -> comms::simulation::PowerFlowInput<'static> = |x| x;

    // (b) Behavioral identity on identical inputs, bit-exact
    // (to_bits tolerance 0 for every f64, plain equality for the bool).
    let battery = BatterySpec::new(100.0, 0.5, 1.0, 1.0).expect("battery spec should build");
    let array = SolarArraySpec::new(2.5, 0.3, SolarArrayPointing::SunTracking)
        .expect("solar array spec should build");

    // battery_delta_wh at a discharging net power.
    assert_eq!(
        power::battery_delta_wh(&battery, -77.7, 12.5).to_bits(),
        comms::simulation::power::battery_delta_wh(&battery, -77.7, 12.5).to_bits()
    );

    // battery_step_wh from a mid-range state.
    assert_eq!(
        power::battery_step_wh(&battery, 60.0, -77.7, 12.5).to_bits(),
        comms::simulation::power::battery_step_wh(&battery, 60.0, -77.7, 12.5).to_bits()
    );

    // transmit_gate_allows at the projected-exactly-on-floor boundary.
    assert_eq!(
        power::transmit_gate_allows(&battery, 52.0, 0.0, 0.0, 120.0, 60.0),
        comms::simulation::power::transmit_gate_allows(&battery, 52.0, 0.0, 0.0, 120.0, 60.0)
    );

    // solar_irradiance_w_m2 at a near-1-au range.
    assert_eq!(
        power::solar_irradiance_w_m2(1.4e8).to_bits(),
        comms::simulation::power::solar_irradiance_w_m2(1.4e8).to_bits()
    );

    // solar_input_w on a fully-lit sun-tracking geometry.
    let sc_pos = [7000.0, 0.0, 0.0];
    let sc_vel = [0.0, 7.5, 0.0];
    let sun_pos = [1.5e8, 0.0, 0.0];
    assert_eq!(
        power::solar_input_w(&array, sc_pos, sc_vel, sun_pos, [0.0; 3], 6378.137).to_bits(),
        comms::simulation::power::solar_input_w(&array, sc_pos, sc_vel, sun_pos, [0.0; 3], 6378.137)
            .to_bits()
    );
}

/// (2) The named constants are bit-frozen (1361.0 and 3600.0 exactly)
/// and bit-equal across all four public paths: the `power::` root, the
/// `power::energy::` home, the `comms::simulation::` root, and the
/// legacy `comms::simulation::power::` shim.
#[test]
fn p0_power_constants_bit_frozen() {
    // Solar constant: frozen literal, then pairwise across paths.
    assert_eq!(power::SOLAR_CONSTANT_W_M2.to_bits(), 1361.0f64.to_bits());
    assert_eq!(
        power::SOLAR_CONSTANT_W_M2.to_bits(),
        power::energy::SOLAR_CONSTANT_W_M2.to_bits()
    );
    assert_eq!(
        power::SOLAR_CONSTANT_W_M2.to_bits(),
        comms::simulation::SOLAR_CONSTANT_W_M2.to_bits()
    );
    assert_eq!(
        power::SOLAR_CONSTANT_W_M2.to_bits(),
        comms::simulation::power::SOLAR_CONSTANT_W_M2.to_bits()
    );

    // Seconds per hour: frozen literal, then pairwise across paths.
    assert_eq!(power::SECONDS_PER_HOUR.to_bits(), 3600.0f64.to_bits());
    assert_eq!(
        power::SECONDS_PER_HOUR.to_bits(),
        power::energy::SECONDS_PER_HOUR.to_bits()
    );
    assert_eq!(
        power::SECONDS_PER_HOUR.to_bits(),
        comms::simulation::SECONDS_PER_HOUR.to_bits()
    );
    assert_eq!(
        power::SECONDS_PER_HOUR.to_bits(),
        comms::simulation::power::SECONDS_PER_HOUR.to_bits()
    );
}

/// (3) The frozen C7 semantics, exercised through ONLY the new
/// `native_core::power` paths (never the comms paths in this test):
/// gate truth table, dyadic delta closed forms, bit-exact clamps at
/// non-dyadic bounds, and the sun-tracking fully-lit solar oracle.
#[test]
fn p0_energy_math_reachable_at_new_home() {
    // (a) Gate truth table. Capacity 100 Wh, DoD 0.5, unit efficiencies:
    // floor exactly 50.0 Wh (dyadic).
    let gate_battery = BatterySpec::new(100.0, 0.5, 1.0, 1.0).expect("battery spec should build");
    assert_eq!(gate_battery.floor_wh(), 50.0);

    // At exactly the floor: OFF even with abundant solar (STRICT
    // condition 1).
    assert!(!power::transmit_gate_allows(
        &gate_battery,
        50.0,
        1.0e6,
        0.0,
        0.0,
        60.0
    ));
    // Above the floor but the projected state breaches it: OFF.
    // delta = -240 W * 60 s / 3600 = -4 Wh; 52 - 4 = 48 < 50.
    assert!(!power::transmit_gate_allows(
        &gate_battery,
        52.0,
        0.0,
        0.0,
        240.0,
        60.0
    ));
    // Above the floor and the projected state stays above: ON.
    // delta = -60 W * 60 s / 3600 = -1 Wh; 52 - 1 = 51 >= 50.
    assert!(power::transmit_gate_allows(
        &gate_battery,
        52.0,
        0.0,
        0.0,
        60.0,
        60.0
    ));
    // Projected state lands EXACTLY on the floor: ON (condition 2 is
    // at-least). delta = -120 W * 60 s / 3600 = -2 Wh; 52 - 2 = 50.
    assert!(power::transmit_gate_allows(
        &gate_battery,
        52.0,
        0.0,
        0.0,
        120.0,
        60.0
    ));

    // (b) battery_delta_wh closed forms, dyadic so every op is exact:
    // charging 100 W for 3600 s at charge_efficiency 0.5 stores exactly
    // 50 Wh; discharging 100 W at discharge_efficiency 0.5 costs exactly
    // 200 Wh.
    let delta_battery = BatterySpec::new(1000.0, 0.5, 0.5, 0.5).expect("battery spec should build");
    assert_eq!(power::battery_delta_wh(&delta_battery, 100.0, 3600.0), 50.0);
    assert_eq!(
        power::battery_delta_wh(&delta_battery, -100.0, 3600.0),
        -200.0
    );

    // (c) battery_step_wh clamp lands bit-exactly on the NON-dyadic
    // bounds (capacity 123.456 Wh, DoD 0.7 gives floor 123.456 * 0.3 —
    // the min/max ASSIGNMENT clamp form guarantee).
    let clamp_battery =
        BatterySpec::new(123.456, 0.7, 0.9, 0.9).expect("battery spec should build");
    let capacity = clamp_battery.capacity_wh();
    let floor = clamp_battery.floor_wh();
    let charged = power::battery_step_wh(&clamp_battery, capacity - 1.0e-6, 1.0e6, 60.0);
    assert_eq!(charged.to_bits(), capacity.to_bits());
    let discharged = power::battery_step_wh(&clamp_battery, floor + 1.0e-6, -1.0e6, 60.0);
    assert_eq!(discharged.to_bits(), floor.to_bits());

    // (d) solar_input_w sun-tracking fully-lit oracle. The 2^27 km
    // power-of-two sun range keeps sun_dir exactly [1, 0, 0] and every
    // op exact, so the result is bit-exactly the frozen factor order
    // irradiance * area * efficiency (incidence and shadow exactly 1.0).
    let array = SolarArraySpec::new(2.5, 0.3, SolarArrayPointing::SunTracking)
        .expect("solar array spec should build");
    let d = 134_217_728.0; // 2^27 km
    let got = power::solar_input_w(
        &array,
        [8192.0, 0.0, 0.0],
        [0.0, 7.5, 0.0],
        [8192.0 + d, 0.0, 0.0],
        [0.0; 3],
        6378.137,
    );
    let expected = power::solar_irradiance_w_m2(d) * 2.5 * 0.3;
    assert_eq!(got.to_bits(), expected.to_bits());
}

/// Rust-lexer-aware source stripper for the layering audit: blanks out
/// line comments (`//`, `///`, `//!`), block comments (`/* */`, nested,
/// including doc block comments), string literals (plain, byte, and
/// raw with any `#` count), and char literals, PRESERVING newlines so
/// violation line numbers stay meaningful. Lifetimes (`'a`) are kept.
///
/// Both directions matter (the review lesson): a `//` INSIDE a string
/// literal must not truncate real code after it (the bypass), and
/// block-comment PROSE mentioning comms/serde/pyo3 must not
/// false-positive.
fn strip_comments_and_strings(source: &str) -> String {
    let bytes = source.as_bytes();
    let mut out = String::with_capacity(source.len());
    let mut i = 0;
    let n = bytes.len();
    let mut prev_is_ident = false;
    while i < n {
        let c = bytes[i];
        // Line comment: skip to end of line (newline itself is kept).
        if c == b'/' && i + 1 < n && bytes[i + 1] == b'/' {
            while i < n && bytes[i] != b'\n' {
                i += 1;
            }
            prev_is_ident = false;
            continue;
        }
        // Block comment, nested per Rust; newlines preserved.
        if c == b'/' && i + 1 < n && bytes[i + 1] == b'*' {
            let mut depth = 1_usize;
            i += 2;
            while i < n && depth > 0 {
                if bytes[i] == b'/' && i + 1 < n && bytes[i + 1] == b'*' {
                    depth += 1;
                    i += 2;
                } else if bytes[i] == b'*' && i + 1 < n && bytes[i + 1] == b'/' {
                    depth -= 1;
                    i += 2;
                } else {
                    if bytes[i] == b'\n' {
                        out.push('\n');
                    }
                    i += 1;
                }
            }
            out.push(' ');
            prev_is_ident = false;
            continue;
        }
        // Raw (and byte-raw) string literal: r"..", r#".."#, br".."
        if (c == b'r' || c == b'b') && !prev_is_ident {
            let mut j = i;
            if bytes[j] == b'b' && j + 1 < n && bytes[j + 1] == b'r' {
                j += 1;
            }
            if bytes[j] == b'r' {
                let mut k = j + 1;
                let mut hashes = 0_usize;
                while k < n && bytes[k] == b'#' {
                    hashes += 1;
                    k += 1;
                }
                if k < n && bytes[k] == b'"' {
                    k += 1;
                    while k < n {
                        if bytes[k] == b'"' {
                            let mut h = 0_usize;
                            while h < hashes && k + 1 + h < n && bytes[k + 1 + h] == b'#' {
                                h += 1;
                            }
                            if h == hashes {
                                k += 1 + hashes;
                                break;
                            }
                        }
                        if bytes[k] == b'\n' {
                            out.push('\n');
                        }
                        k += 1;
                    }
                    out.push(' ');
                    prev_is_ident = false;
                    i = k;
                    continue;
                }
            }
            // Not a raw string: fall through and emit the byte.
        }
        // Plain (or byte) string literal with escape handling.
        if c == b'"' {
            i += 1;
            while i < n {
                if bytes[i] == b'\\' {
                    i += 2;
                    continue;
                }
                if bytes[i] == b'"' {
                    i += 1;
                    break;
                }
                if bytes[i] == b'\n' {
                    out.push('\n');
                }
                i += 1;
            }
            out.push(' ');
            prev_is_ident = false;
            continue;
        }
        // Char literal vs lifetime: 'x' / '\n' are literals; 'a as in
        // `&'a T` is a lifetime and passes through.
        if c == b'\'' {
            let is_char_literal = (i + 1 < n && bytes[i + 1] == b'\\')
                || (i + 2 < n && bytes[i + 2] == b'\'' && bytes[i + 1] != b'\'');
            if is_char_literal {
                let mut k = i + 1;
                if bytes[k] == b'\\' {
                    k += 2;
                } else {
                    k += 1;
                }
                while k < n && bytes[k] != b'\'' {
                    k += 1;
                }
                i = (k + 1).min(n);
                out.push(' ');
                prev_is_ident = false;
                continue;
            }
        }
        out.push(c as char);
        prev_is_ident = c.is_ascii_alphanumeric() || c == b'_';
        i += 1;
    }
    out
}

/// Layering violations in one power-domain source text (already
/// comment/string-stripped inside): forbidden identifiers in code and
/// `crate::` path roots outside the frozen convention-7 allow-list.
/// Returns human-readable violation strings (empty = clean).
fn power_layering_violations(source: &str) -> Vec<String> {
    /// Frozen convention 7: what `power/` may import from the crate —
    /// itself, `mission/`, `environment/`, `math/` numerics, and
    /// `analysis/` contracts. NOT `comms`, NOT `dynamics`, NOT
    /// `runtime`, NOT `simulation` (`self` covers grouped
    /// `use crate::{self, ...}` forms).
    const ALLOWED_CRATE_ROOTS: [&str; 6] =
        ["power", "mission", "environment", "math", "analysis", "self"];
    const FORBIDDEN_IDENTS: [&str; 3] = ["comms", "serde", "pyo3"];

    fn is_ident_byte(b: u8) -> bool {
        b.is_ascii_alphanumeric() || b == b'_'
    }
    fn line_of(stripped: &str, offset: usize) -> usize {
        stripped[..offset].bytes().filter(|&b| b == b'\n').count() + 1
    }

    let stripped = strip_comments_and_strings(source);
    let bytes = stripped.as_bytes();
    let mut violations = Vec::new();

    // (a) Forbidden identifiers anywhere in CODE (identifier-boundary
    // matches only, so prose inside comments/strings never trips and
    // e.g. `telecomms` would not match).
    for token in FORBIDDEN_IDENTS {
        let mut from = 0;
        while let Some(pos) = stripped[from..].find(token) {
            let abs = from + pos;
            from = abs + token.len();
            let before_ok = abs == 0 || !is_ident_byte(bytes[abs - 1]);
            let end = abs + token.len();
            let after_ok = end >= bytes.len() || !is_ident_byte(bytes[end]);
            if before_ok && after_ok {
                violations.push(format!(
                    "forbidden token `{token}` in code at line {}",
                    line_of(&stripped, abs)
                ));
            }
        }
    }

    // (b) Every `crate::` path root must be on the allow-list —
    // including the roots inside grouped `use crate::{a::x, b::y}`
    // imports (split at top-level commas, brace-depth tracked).
    let mut from = 0;
    while let Some(pos) = stripped[from..].find("crate") {
        let abs = from + pos;
        from = abs + "crate".len();
        let before_ok = abs == 0 || !is_ident_byte(bytes[abs - 1]);
        let after = abs + "crate".len();
        if !before_ok || (after < bytes.len() && is_ident_byte(bytes[after])) {
            continue;
        }
        let mut j = after;
        while j < bytes.len() && bytes[j].is_ascii_whitespace() {
            j += 1;
        }
        if j + 1 >= bytes.len() || &bytes[j..j + 2] != b"::" {
            continue;
        }
        j += 2;
        while j < bytes.len() && bytes[j].is_ascii_whitespace() {
            j += 1;
        }
        let mut roots: Vec<String> = Vec::new();
        if j < bytes.len() && bytes[j] == b'{' {
            let mut depth = 1_usize;
            let mut k = j + 1;
            let mut piece_start = k;
            while k < bytes.len() && depth > 0 {
                match bytes[k] {
                    b'{' => depth += 1,
                    b'}' => {
                        depth -= 1;
                        if depth == 0 {
                            roots.push(leading_ident(&stripped[piece_start..k]));
                        }
                    }
                    b',' if depth == 1 => {
                        roots.push(leading_ident(&stripped[piece_start..k]));
                        piece_start = k + 1;
                    }
                    _ => {}
                }
                k += 1;
            }
        } else {
            roots.push(leading_ident(&stripped[j..]));
        }
        for root in roots {
            if root.is_empty() {
                continue; // trailing comma in a group, etc.
            }
            if !ALLOWED_CRATE_ROOTS.contains(&root.as_str()) {
                violations.push(format!(
                    "import of `crate::{root}` at line {} is outside the frozen \
                     convention-7 allow-list {ALLOWED_CRATE_ROOTS:?}",
                    line_of(&stripped, abs)
                ));
            }
        }
    }

    fn leading_ident(piece: &str) -> String {
        piece
            .trim_start()
            .bytes()
            .take_while(|&b| b.is_ascii_alphanumeric() || b == b'_')
            .map(char::from)
            .collect()
    }

    violations
}

/// (4) Compile-adjacent layering guard (the P0 milestone gate),
/// strengthened post-review: on comment- AND string-stripped `power/`
/// source (line comments, nested block comments, string/char literals
/// all handled — see [`strip_comments_and_strings`]) the audit rejects
/// (a) the identifiers `comms`, `serde`, `pyo3` in code (`comms` may
/// import `power`, never the reverse; serde/PyO3 live ONLY in
/// `native/config` and `native/bindings`) while comment PROSE may
/// legitimately mention them, and (b) any `crate::` path root outside
/// the frozen convention-7 allow-list (`power`, `mission`,
/// `environment`, `math`, `analysis`) — in particular `dynamics`
/// (the pre-P0 `AU_KM` import; the constant is re-homed at
/// `environment::AU_KM`). The audit self-checks against
/// bypass / false-positive / allow-list fixtures BEFORE scanning the
/// real tree, and can never pass vacuously (the directory must exist
/// and hold at least 2 files).
#[test]
fn p0_power_layering_source_audit() {
    use std::path::{Path, PathBuf};

    fn collect_rs_files(dir: &Path, files: &mut Vec<PathBuf>) {
        let entries = std::fs::read_dir(dir)
            .unwrap_or_else(|e| panic!("failed to read dir {}: {e}", dir.display()));
        for entry in entries {
            let path = entry
                .unwrap_or_else(|e| panic!("failed to read entry in {}: {e}", dir.display()))
                .path();
            if path.is_dir() {
                collect_rs_files(&path, files);
            } else if path.extension().and_then(|ext| ext.to_str()) == Some("rs") {
                files.push(path);
            }
        }
    }

    // Audit self-checks (mutation guards for the audit itself).
    // (a) BYPASS: a `//` inside a string literal must not truncate the
    // line and hide a real forbidden import after it.
    let bypass = "let url = \"https://example\"; use crate::comms::foo;";
    assert!(
        !power_layering_violations(bypass).is_empty(),
        "audit must catch a forbidden import hidden behind a string \
         literal containing `//`"
    );
    // (b) FALSE POSITIVE: block-comment prose may mention the tokens.
    let prose = "/* prose may mention comms, serde and pyo3 */\n\
                 use crate::mission::power::BatterySpec;";
    assert!(
        power_layering_violations(prose).is_empty(),
        "audit must not flag block-comment prose: {:?}",
        power_layering_violations(prose)
    );
    // (c) ALLOW-LIST: a dynamics import (the pre-P0 AU_KM path) — or
    // any other unlisted crate root — is a violation even though it is
    // none of the three forbidden tokens.
    let dynamics_import = "use crate::dynamics::dynamics::perturbations::srp::AU_KM;";
    assert!(
        !power_layering_violations(dynamics_import).is_empty(),
        "audit must reject a `crate::dynamics` import (outside the \
         frozen convention-7 allow-list)"
    );
    // (d) GROUPED imports: roots inside `use crate::{...}` are seen.
    let grouped_bad = "use crate::{environment::AU_KM, dynamics::foo::bar};";
    assert!(
        !power_layering_violations(grouped_bad).is_empty(),
        "audit must see a forbidden root inside a grouped use"
    );
    let grouped_ok = "use crate::{\n    environment::{AU_KM, eclipse::cylindrical_shadow_fraction},\n    math::numerics::math::norm3,\n    mission::power::BatterySpec,\n};";
    assert!(
        power_layering_violations(grouped_ok).is_empty(),
        "audit must accept the allow-listed grouped-use form: {:?}",
        power_layering_violations(grouped_ok)
    );

    // A moved/renamed power dir must fail loudly, never pass vacuously.
    let power_src = Path::new(env!("CARGO_MANIFEST_DIR")).join("src/power");
    assert!(
        power_src.is_dir(),
        "power domain source directory not found at {} — the layering \
         audit would be vacuous",
        power_src.display()
    );

    let mut files = Vec::new();
    collect_rs_files(&power_src, &mut files);
    assert!(
        files.len() >= 2,
        "layering audit scanned only {} file(s) under {} — expected at \
         least 2 (mod.rs + energy.rs); the audit must be non-vacuous",
        files.len(),
        power_src.display()
    );

    for file in &files {
        let text = std::fs::read_to_string(file)
            .unwrap_or_else(|e| panic!("failed to read {}: {e}", file.display()));
        let violations = power_layering_violations(&text);
        assert!(
            violations.is_empty(),
            "layering violations in {}:\n{}",
            file.display(),
            violations.join("\n")
        );
    }
}

/// (5) Single-home documentation pointers (post-review guard): after
/// the P0 move of the C7 math into `power/energy.rs`, the
/// VALIDATION_MATRIX case rows for the twelve relocated in-module unit
/// tests, the comms architecture page, and the in-tree REUSE comments
/// must all cite the new home — never locate code in (or anchor line
/// numbers into) the legacy `comms/simulation/power.rs` re-export
/// shim, which contains no tests and is scheduled for P7 deletion.
///
/// (The N4 integration test `comms_network_power_n4.rs` also carries a
/// legacy pointer in its header prose, but that file is byte-locked as
/// a P0 bit-identity golden, so it is deliberately NOT audited here;
/// its pointer is corrected when the shim is deleted in P7.)
#[test]
fn p0_power_single_home_doc_pointers() {
    use std::path::Path;

    const LEGACY_PATH: &str = "comms/simulation/power.rs";
    const NEW_HOME: &str = "power/energy.rs";
    /// The twelve in-module unit tests that moved with the math in P0.
    const MOVED_TESTS: [&str; 12] = [
        "battery_delta_wh_matches_closed_forms_exactly",
        "battery_step_wh_clamps_at_fractional_bounds_exactly",
        "transmit_gate_truth_table",
        "transmit_gate_matches_power_form_inequality",
        "solar_input_sun_tracking_fully_lit_exact",
        "solar_input_scales_inverse_square_with_sun_range",
        "solar_input_lvlh_incidence_oracles",
        "solar_input_lvlh_rotation_direction_non_identity_triad",
        "solar_input_in_shadow_cylinder_is_zero",
        "solar_input_nan_inputs_fail_soft_to_zero",
        "solar_input_degenerate_geometry_is_zero",
        "power_math_is_bit_deterministic",
    ];

    fn read(path: &Path) -> String {
        std::fs::read_to_string(path)
            .unwrap_or_else(|e| panic!("failed to read {}: {e}", path.display()))
    }

    let repo_root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");

    // (a) VALIDATION_MATRIX.md: each moved test's case row cites the
    // new home and never the shim.
    let matrix = read(&repo_root.join("validation/VALIDATION_MATRIX.md"));
    for name in MOVED_TESTS {
        let marker = format!("| `{name}`");
        let row = matrix
            .lines()
            .find(|line| line.starts_with(&marker))
            .unwrap_or_else(|| {
                panic!("VALIDATION_MATRIX.md has no case row for `{name}`")
            });
        assert!(
            row.contains(NEW_HOME),
            "VALIDATION_MATRIX row for `{name}` must cite {NEW_HOME}"
        );
        assert!(
            !row.contains(LEGACY_PATH),
            "VALIDATION_MATRIX row for `{name}` still cites the deleted-math \
             shim path {LEGACY_PATH}"
        );
    }

    // (b) comms.md: no single-home rule pointer (`path::item`) and no
    // line anchor (`path:NN`) may land inside the shim; the page must
    // name the new home. Plain prose mentions of the legacy path (the
    // move history, the shim row itself) stay legal.
    let comms_md =
        read(&repo_root.join(".agents/architecture/components/current/comms.md"));
    let mut from = 0;
    while let Some(pos) = comms_md[from..].find(LEGACY_PATH) {
        let abs = from + pos;
        from = abs + LEGACY_PATH.len();
        let tail = &comms_md[abs + LEGACY_PATH.len()..];
        let anchored = tail.starts_with("::")
            || (tail.starts_with(':')
                && tail[1..].chars().next().is_some_and(|c| c.is_ascii_digit()));
        assert!(
            !anchored,
            "comms.md still anchors a single-home pointer into the shim: \
             `...{}`",
            &comms_md[abs..(abs + LEGACY_PATH.len() + 12).min(comms_md.len())]
        );
    }
    assert!(
        comms_md.contains(NEW_HOME),
        "comms.md must name the P0 power-evaluation home {NEW_HOME}"
    );

    // (c) In-tree REUSE / single-home comments: the spec home and the
    // N4 network consumers must point at the new home, never the shim.
    for relative in [
        // P3: the spec home became a directory module (mission/power.rs
        // moved byte-verbatim to mission/power/mod.rs).
        "native/core/src/mission/power/mod.rs",
        "native/core/src/comms/network/mod.rs",
        "native/core/src/comms/network/netflow.rs",
    ] {
        let text = read(&repo_root.join(relative));
        assert!(
            !text.contains(LEGACY_PATH),
            "{relative} still points at the deleted-math shim path \
             {LEGACY_PATH} instead of the {NEW_HOME} single home"
        );
    }
    // comms/network/power.rs cites the new home as the single home and
    // may mention the shim only as the still-reachable legacy path
    // (each mention sits beside a `power/energy.rs` citation).
    let network_power =
        read(&repo_root.join("native/core/src/comms/network/power.rs"));
    assert!(
        network_power.contains(NEW_HOME),
        "comms/network/power.rs must cite the {NEW_HOME} single home"
    );
}
