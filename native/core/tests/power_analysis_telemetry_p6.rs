//! P6 analysis-layer power telemetry public-API integration tests.
//!
//! OWNER: p6-analysis-telemetry. This file compiles as a separate
//! crate: only `pub` items of native-core are reachable, so it guards
//! the `crate::analysis::power` re-export wiring of the P6 telemetry
//! contract (`PowerTelemetry`, `PowerLoadChannel`, `LoadShedEvent`)
//! plus the plan-frozen analysis-never-imports-domain layering rule.
//!
//! FROZEN conventions under test:
//! - SoC in [0,1] over FULL capacity; battery current positive =
//!   CHARGING; power channels in W, voltages in V; epochs in absolute
//!   TDB `et` seconds past J2000.
//! - `load_p_w` is the SERVED load; `load_channels` carry REQUESTED
//!   per-source loads — `validate()` never cross-checks them.
//! - The four-channel electrical group (`battery_v`, `battery_i_a`,
//!   `bus_v`, `shunt_p_w`) is OPTIONAL with the empty-Vec-means-absent
//!   convention: all-empty (EnergyBalance tier) validates, a partial
//!   group is rejected.
//! - `LoadShedEvent::from_flags` mirrors the C7
//!   `TransmitGateEvent::from_flags` algorithm VERBATIM.

use std::{
    fs,
    path::{Path, PathBuf},
};

use native_core::analysis::power::{LoadShedEvent, PowerLoadChannel, PowerTelemetry};

/// A fully consistent 5-sample Electrical-tier view: electrical group
/// populated, two load channels (frozen P5 channel names), one
/// single-sample shed run at sample 2 (dyadic values, exact in f64).
fn electrical_view() -> PowerTelemetry {
    let times_s = vec![0.0, 10.0, 20.0, 30.0, 40.0];
    let shed = vec![false, false, true, false, false];
    let shed_events = LoadShedEvent::from_flags(&times_s, &shed);
    PowerTelemetry {
        times_s,
        soc: vec![1.0, 0.875, 0.75, 0.8125, 0.875],
        battery_v: vec![28.0, 28.0, 27.5, 28.0, 28.0],
        // Positive = CHARGING; discharge samples are negative.
        battery_i_a: vec![-2.0, -1.0, 0.0, 1.5, 2.0],
        bus_v: vec![28.0; 5],
        shunt_p_w: vec![0.0, 0.0, 0.0, 4.0, 8.0],
        array_p_w: vec![0.0, 0.0, 0.0, 200.0, 200.0],
        solar_incident_w: vec![0.0, 0.0, 0.0, 800.0, 800.0],
        // SERVED load: 0 on the shed step (Electrical tier semantics).
        load_p_w: vec![50.0, 50.0, 0.0, 50.0, 50.0],
        // REQUESTED per-source loads: their sum (50 W) exceeds the
        // served load_p_w on the shed step — validate() must accept.
        load_channels: vec![
            PowerLoadChannel {
                name: "base".to_string(),
                power_w: vec![30.0; 5],
            },
            PowerLoadChannel {
                name: "comms:tx_x_band".to_string(),
                power_w: vec![20.0; 5],
            },
        ],
        shadow_fraction: vec![1.0, 1.0, 1.0, 0.0, 0.0],
        incidence: vec![0.0, 0.0, 0.0, 0.875, 0.875],
        shed,
        shed_events,
        // OPTIONAL P9 degradation group absent (empty-Vec-means-absent).
        array_degradation_factor: Vec::new(),
        battery_capacity_factor: Vec::new(),
        battery_fec: Vec::new(),
    }
}

/// A consistent EnergyBalance-tier view: electrical group all-empty,
/// no shedding.
fn energy_tier_view() -> PowerTelemetry {
    let mut view = electrical_view();
    view.battery_v = Vec::new();
    view.battery_i_a = Vec::new();
    view.bus_v = Vec::new();
    view.shunt_p_w = Vec::new();
    view.load_p_w = vec![50.0; 5];
    view.shed = vec![false; 5];
    view.shed_events = Vec::new();
    view
}

/// Assert `view` fails validation with a message containing every
/// needle (plus the mandatory `PowerTelemetry:` prefix).
fn expect_rejection(view: &PowerTelemetry, needles: &[&str]) {
    let err = view.validate().expect_err("view must be rejected");
    let message = err.to_string();
    assert!(
        message.contains("PowerTelemetry:"),
        "message {message:?} must carry the PowerTelemetry: prefix",
    );
    for needle in needles {
        assert!(
            message.contains(needle),
            "message {message:?} must contain {needle:?}",
        );
    }
}

/// Full consistent Electrical-tier view (electrical group populated,
/// two load channels, one shed run collapsed via `from_flags`)
/// validates.
#[test]
fn telemetry_happy_path_validates() {
    let view = electrical_view();
    // The single-sample shed run at t = 20 collapses to one
    // grid-quantized event with start == end.
    assert_eq!(
        view.shed_events,
        vec![LoadShedEvent {
            start_et_s: 20.0,
            end_et_s: 20.0,
        }],
    );
    view.validate()
        .expect("fully populated electrical view must validate");
}

/// EnergyBalance-tier shape (electrical group all-empty, shed
/// all-false, no events) validates — the empty-Vec-means-absent
/// regression.
#[test]
fn telemetry_energy_tier_shape_validates() {
    energy_tier_view()
        .validate()
        .expect("energy-tier shape must validate");
}

/// Populating exactly one of the four electrical channels flips the
/// group to present, so the first empty channel checked is rejected by
/// name.
#[test]
fn telemetry_rejects_partial_electrical_group() {
    type Populate = fn(&mut PowerTelemetry);
    // (populated channel, first empty channel named in the error).
    let cases: Vec<(Populate, &str)> = vec![
        (
            |v| {
                v.battery_v = vec![28.0; 5];
            },
            "battery_i_a",
        ),
        (
            |v| {
                v.battery_i_a = vec![0.0; 5];
            },
            "battery_v",
        ),
        (
            |v| {
                v.bus_v = vec![28.0; 5];
            },
            "battery_v",
        ),
        (
            |v| {
                v.shunt_p_w = vec![0.0; 5];
            },
            "battery_v",
        ),
    ];
    for (populate, named) in cases {
        let mut v = energy_tier_view();
        populate(&mut v);
        expect_rejection(&v, &[named, "expected 5"]);
    }
}

/// Duplicate and decreasing sample times are both rejected.
#[test]
fn telemetry_rejects_non_monotonic_times() {
    // Duplicate time.
    let mut v = electrical_view();
    v.times_s[2] = v.times_s[1];
    expect_rejection(&v, &["times_s", "strictly increasing"]);

    // Decreasing time.
    let mut v = electrical_view();
    v.times_s[3] = 5.0;
    expect_rejection(&v, &["times_s", "strictly increasing"]);
}

/// Shortening any per-sample channel by one entry rejects with a
/// message naming that channel.
#[test]
fn telemetry_rejects_length_mismatch_naming_channel() {
    type Truncate = fn(&mut PowerTelemetry);
    let channel_truncations: Vec<(&str, Truncate)> = vec![
        ("soc", |v| {
            v.soc.pop();
        }),
        ("array_p_w", |v| {
            v.array_p_w.pop();
        }),
        ("solar_incident_w", |v| {
            v.solar_incident_w.pop();
        }),
        ("load_p_w", |v| {
            v.load_p_w.pop();
        }),
        ("shadow_fraction", |v| {
            v.shadow_fraction.pop();
        }),
        ("incidence", |v| {
            v.incidence.pop();
        }),
        ("shed", |v| {
            v.shed.pop();
        }),
        ("battery_v", |v| {
            v.battery_v.pop();
        }),
        ("battery_i_a", |v| {
            v.battery_i_a.pop();
        }),
        ("bus_v", |v| {
            v.bus_v.pop();
        }),
        ("shunt_p_w", |v| {
            v.shunt_p_w.pop();
        }),
        ("comms:tx_x_band", |v| {
            v.load_channels[1].power_w.pop();
        }),
    ];
    for (name, truncate) in channel_truncations {
        let mut v = electrical_view();
        truncate(&mut v);
        expect_rejection(&v, &[name, "expected 5"]);
    }
}

/// Out-of-range entries reject naming the channel and index.
#[test]
fn telemetry_rejects_out_of_range_values() {
    // soc above 1.
    let mut v = electrical_view();
    v.soc[1] = 1.5;
    expect_rejection(&v, &["soc[1]", "within [0, 1]"]);

    // soc below 0.
    let mut v = electrical_view();
    v.soc[3] = -0.1;
    expect_rejection(&v, &["soc[3]", "within [0, 1]"]);

    // shadow_fraction above 1.
    let mut v = electrical_view();
    v.shadow_fraction[0] = 2.0;
    expect_rejection(&v, &["shadow_fraction[0]", "within [0, 1]"]);

    // incidence below 0.
    let mut v = electrical_view();
    v.incidence[4] = -0.5;
    expect_rejection(&v, &["incidence[4]", "within [0, 1]"]);

    // Negative served load.
    let mut v = electrical_view();
    v.load_p_w[0] = -10.0;
    expect_rejection(&v, &["load_p_w[0]", ">= 0"]);
}

/// Duplicate load-channel names reject naming the duplicated name.
#[test]
fn telemetry_rejects_duplicate_load_channel_names() {
    let mut v = electrical_view();
    v.load_channels[1].name = "base".to_string();
    expect_rejection(&v, &["load_channels[1]", "base", "duplicates"]);
}

/// Every shed-event rule rejects: non-finite epochs, inverted event,
/// event outside the sampled span, overlapping/unordered pairs.
#[test]
fn telemetry_rejects_bad_shed_events() {
    // Non-finite start.
    let mut v = electrical_view();
    v.shed_events[0].start_et_s = f64::NAN;
    expect_rejection(&v, &["shed_events[0]", "finite"]);

    // Non-finite end.
    let mut v = electrical_view();
    v.shed_events[0].end_et_s = f64::INFINITY;
    expect_rejection(&v, &["shed_events[0]", "finite"]);

    // Inverted event (start above end).
    let mut v = electrical_view();
    v.shed_events[0] = LoadShedEvent {
        start_et_s: 30.0,
        end_et_s: 20.0,
    };
    expect_rejection(&v, &["shed_events[0]", "<= end_et_s"]);

    // Outside the sampled span (before the start).
    let mut v = electrical_view();
    v.shed_events[0] = LoadShedEvent {
        start_et_s: -10.0,
        end_et_s: 0.0,
    };
    expect_rejection(&v, &["shed_events[0]", "sampled span"]);

    // Outside the sampled span (past the end).
    let mut v = electrical_view();
    v.shed_events[0] = LoadShedEvent {
        start_et_s: 40.0,
        end_et_s: 50.0,
    };
    expect_rejection(&v, &["shed_events[0]", "sampled span"]);

    // Overlapping pair: the second must start STRICTLY above the
    // first's end.
    let mut v = electrical_view();
    v.shed_events = vec![
        LoadShedEvent {
            start_et_s: 0.0,
            end_et_s: 20.0,
        },
        LoadShedEvent {
            start_et_s: 20.0,
            end_et_s: 30.0,
        },
    ];
    expect_rejection(&v, &["shed_events", "disjoint and ordered"]);

    // Unordered (swapped) pair.
    let mut v = electrical_view();
    v.shed_events = vec![
        LoadShedEvent {
            start_et_s: 30.0,
            end_et_s: 40.0,
        },
        LoadShedEvent {
            start_et_s: 0.0,
            end_et_s: 10.0,
        },
    ];
    expect_rejection(&v, &["shed_events", "disjoint and ordered"]);
}

/// `from_flags` oracles (the mirror of the comms `from_flags_oracles`
/// test): no true flags gives empty; runs at the start, middle, and
/// end map to exact sample-time intervals; a single-sample run has
/// `start_et_s == end_et_s`; adjacent runs separated by exactly one
/// false sample stay disjoint; mismatched lengths truncate to the
/// shorter slice without panicking.
#[test]
fn load_shed_event_from_flags_oracles() {
    let times: Vec<f64> = (0..8).map(|i| 10.0 + 2.0 * f64::from(i)).collect();

    // No true flags (and fully empty inputs) give no events.
    assert!(LoadShedEvent::from_flags(&times, &[false; 8]).is_empty());
    assert!(LoadShedEvent::from_flags(&[], &[]).is_empty());

    // Run at the start: samples 0..=1 -> [10, 12].
    let start_run = [true, true, false, false, false, false, false, false];
    assert_eq!(
        LoadShedEvent::from_flags(&times, &start_run),
        vec![LoadShedEvent {
            start_et_s: 10.0,
            end_et_s: 12.0,
        }],
    );

    // Run at the end: samples 6..=7 -> [22, 24] (a run open at the end
    // closes at the last sample time).
    let end_run = [false, false, false, false, false, false, true, true];
    assert_eq!(
        LoadShedEvent::from_flags(&times, &end_run),
        vec![LoadShedEvent {
            start_et_s: 22.0,
            end_et_s: 24.0,
        }],
    );

    // Middle run plus two single-sample runs separated by exactly one
    // false sample: three disjoint events, single-sample runs with
    // start == end.
    let mixed = [false, true, true, true, false, true, false, true];
    let events = LoadShedEvent::from_flags(&times, &mixed);
    assert_eq!(
        events,
        vec![
            LoadShedEvent {
                start_et_s: 12.0,
                end_et_s: 16.0,
            },
            LoadShedEvent {
                start_et_s: 20.0,
                end_et_s: 20.0,
            },
            LoadShedEvent {
                start_et_s: 24.0,
                end_et_s: 24.0,
            },
        ],
    );
    for pair in events.windows(2) {
        assert!(
            pair[1].start_et_s > pair[0].end_et_s,
            "adjacent runs must stay disjoint"
        );
    }

    // All-true flags collapse into one whole-span event.
    assert_eq!(
        LoadShedEvent::from_flags(&times, &[true; 8]),
        vec![LoadShedEvent {
            start_et_s: 10.0,
            end_et_s: 24.0,
        }],
    );

    // Length mismatch truncates to the shorter slice (both ways).
    assert_eq!(
        LoadShedEvent::from_flags(&times[..3], &[true; 8]),
        vec![LoadShedEvent {
            start_et_s: 10.0,
            end_et_s: 14.0,
        }],
    );
    assert_eq!(
        LoadShedEvent::from_flags(&times, &[true, true]),
        vec![LoadShedEvent {
            start_et_s: 10.0,
            end_et_s: 12.0,
        }],
    );
}

/// The all-empty `Default` view is rejected naming `times_s` — guards
/// the `Default` derive against silent misuse.
#[test]
fn telemetry_empty_times_rejected() {
    expect_rejection(&PowerTelemetry::default(), &["times_s", "non-empty"]);
}

// ----------------------------------------------------------------------
// Layering audit (plan-frozen convention 7): analysis/power imports
// NOTHING from the power/ domain — the mirror of the comms-analysis
// layering rule.
// ----------------------------------------------------------------------

/// Recursively collect every `.rs` file under `dir`.
fn collect_rs_files(dir: &Path, out: &mut Vec<PathBuf>) {
    let entries = fs::read_dir(dir)
        .unwrap_or_else(|e| panic!("failed to read directory {}: {e}", dir.display()));
    for entry in entries {
        let path = entry.expect("readable directory entry").path();
        if path.is_dir() {
            collect_rs_files(&path, out);
        } else if path.extension().is_some_and(|ext| ext == "rs") {
            out.push(path);
        }
    }
}

/// Drop the trailing `//` line comment (doc comments included: `///`
/// and `//!` both start with `//`) from one source line, keeping `//`
/// sequences inside string literals.
///
/// KNOWN LIMITATION (deliberate — the plan says keep this simple):
/// tracks only plain `"` string literals with backslash escapes; raw
/// strings, block comments, and `char` literals containing quotes
/// would confuse it. None of those constructs are load-bearing for
/// this audit.
fn strip_line_comment(line: &str) -> &str {
    let bytes = line.as_bytes();
    let mut in_string = false;
    let mut i = 0;
    while i < bytes.len() {
        match bytes[i] {
            b'"' => in_string = !in_string,
            b'\\' if in_string => i += 1, // skip the escaped byte
            b'/' if !in_string && i + 1 < bytes.len() && bytes[i + 1] == b'/' => {
                return &line[..i];
            }
            _ => {}
        }
        i += 1;
    }
    line
}

/// Whether `c` can be part of a Rust identifier (coarse ASCII check).
fn is_ident_char(c: char) -> bool {
    c.is_ascii_alphanumeric() || c == '_'
}

/// Whether the comment-stripped source `stripped` contains the token
/// sequence `crate :: power` (with optional whitespace around the two
/// colons), i.e. any path into the power/ domain.
fn mentions_power_domain(stripped: &str) -> bool {
    let tokens: Vec<&str> = stripped.split_whitespace().collect();
    for (index, token) in tokens.iter().enumerate() {
        // Whole sequence inside one token: `crate::power...` with a
        // word boundary before `crate`.
        if let Some(pos) = token.find("crate::power") {
            let boundary_before =
                pos == 0 || !is_ident_char(token[..pos].chars().next_back().unwrap());
            let after = &token[pos + "crate::power".len()..];
            let boundary_after = after.chars().next().is_none_or(|c| !is_ident_char(c));
            if boundary_before && boundary_after {
                return true;
            }
        }
        // Split across tokens (whitespace around the `::`): the forms
        // `crate ::power...`, `crate:: power...`, `crate :: power...`.
        let ends_with_crate = *token == "crate"
            || (token.ends_with("crate")
                && !is_ident_char(
                    token[..token.len() - "crate".len()]
                        .chars()
                        .next_back()
                        .unwrap(),
                ));
        let starts_power = |t: &str| {
            t.starts_with("power")
                && t["power".len()..]
                    .chars()
                    .next()
                    .is_none_or(|c| !is_ident_char(c))
        };
        if ends_with_crate {
            if let Some(next) = tokens.get(index + 1) {
                if next.starts_with("::") && starts_power(&next["::".len()..]) {
                    return true;
                }
                if *next == "::" && tokens.get(index + 2).copied().is_some_and(starts_power) {
                    return true;
                }
            }
        }
        if token.ends_with("crate::") && tokens.get(index + 1).copied().is_some_and(starts_power) {
            let prefix = &token[..token.len() - "crate::".len()];
            if prefix.chars().next_back().is_none_or(|c| !is_ident_char(c)) {
                return true;
            }
        }
    }
    false
}

/// Plan-frozen layering rule (the mirror of the comms-analysis rule):
/// no `.rs` file under `src/analysis/power` may reference the
/// `crate::power` domain. Scans every file recursively with comments
/// stripped and fails vacuously-safe (at least 2 files must be found).
#[test]
fn analysis_power_layering_source_audit() {
    let root = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("src")
        .join("analysis")
        .join("power");
    let mut files = Vec::new();
    collect_rs_files(&root, &mut files);
    assert!(
        files.len() >= 2,
        "expected at least 2 source files under {} (found {}) — the audit \
         must never pass vacuously",
        root.display(),
        files.len(),
    );

    // Self-check the token scanner before trusting a clean pass.
    assert!(mentions_power_domain("use crate::power::eps::Solver;"));
    assert!(mentions_power_domain("let x = crate :: power :: thing();"));
    assert!(mentions_power_domain("crate ::power"));
    assert!(mentions_power_domain("crate:: power"));
    assert!(!mentions_power_domain("use crate::runtime::errors::X;"));
    assert!(!mentions_power_domain("use other_crate::power::Y;"));
    assert!(!mentions_power_domain("crate::power_extras::Y"));
    assert!(!mentions_power_domain(
        "// crate::power (comment)".split("//").next().unwrap()
    ));

    for file in files {
        let source = fs::read_to_string(&file)
            .unwrap_or_else(|e| panic!("failed to read {}: {e}", file.display()));
        let stripped: String = source
            .lines()
            .map(strip_line_comment)
            .collect::<Vec<_>>()
            .join("\n");
        assert!(
            !mentions_power_domain(&stripped),
            "{} references crate::power — analysis/power must never import \
             the power/ domain (plan-frozen layering convention 7)",
            file.display(),
        );
    }
}
