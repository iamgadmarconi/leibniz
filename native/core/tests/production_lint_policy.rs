use std::{
    collections::BTreeMap,
    fs,
    path::{Path, PathBuf},
};

#[derive(Debug, Clone, PartialEq, Eq)]
struct ClippyException {
    level: &'static str,
    lints: Vec<String>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct PolicyError {
    line: usize,
    message: String,
}

#[test]
fn production_clippy_exceptions_are_item_scoped_and_documented() {
    let workspace = workspace_root();
    let members = workspace_members(&workspace);
    assert!(
        !members.is_empty(),
        "workspace must declare package members"
    );

    let mut rust_files = Vec::new();
    for member in members {
        let package = workspace.join(member);
        collect_rs_files(&package.join("src"), &mut rust_files);
        collect_rs_files(&package.join("examples"), &mut rust_files);
        let build_script = package.join("build.rs");
        if build_script.is_file() {
            rust_files.push(build_script);
        }
    }
    rust_files.sort();
    rust_files.dedup();
    assert!(
        !rust_files.is_empty(),
        "production Rust source set is empty"
    );

    let mut failures = Vec::new();
    let mut inventory = BTreeMap::<(String, String), usize>::new();
    for path in rust_files {
        let source = fs::read_to_string(&path)
            .unwrap_or_else(|error| panic!("failed to read {}: {error}", path.display()));
        let (exceptions, errors) = inspect_source(&source);
        for exception in exceptions {
            for lint in exception.lints {
                *inventory
                    .entry((exception.level.to_string(), lint))
                    .or_default() += 1;
            }
        }
        for error in errors {
            failures.push(format!(
                "{}:{}: {}",
                path.strip_prefix(&workspace).unwrap_or(&path).display(),
                error.line,
                error.message
            ));
        }
    }

    assert!(
        failures.is_empty(),
        "production Clippy exception policy violations:\n{}\n\ncurrent valid inventory: {inventory:#?}",
        failures.join("\n")
    );
    assert_eq!(
        inventory,
        expected_inventory(),
        "production Clippy exception inventory changed; justify the item-level change and update the architecture policy inventory"
    );
}

#[test]
fn lint_policy_parser_rejects_every_broad_or_undocumented_scope() {
    let invalid = [
        (
            "#![allow(clippy::too_many_arguments, reason = \"crate-wide\")]\nfn f() {}",
            "inner",
        ),
        (
            "#[allow(clippy::too_many_arguments, reason = \"subtree\")]\nmod nested;",
            "module",
        ),
        (
            "#[allow(clippy::too_many_arguments, reason = \"subtree\")]\nimpl Thing {}",
            "unnamed subtree",
        ),
        ("#[allow(clippy::too_many_arguments)]\nfn f() {}", "reason"),
        (
            "#[allow(clippy::too_many_arguments, reason = \"\")]\nfn f() {}",
            "non-empty",
        ),
        (
            "#[allow(clippy::all, reason = \"too broad\")]\nfn f() {}",
            "broad",
        ),
        (
            "#[allow(clippy::too_many_arguments, clippy::type_complexity, reason = \"bundled\")]\nfn f() {}",
            "exactly one",
        ),
        (
            "#[cfg_attr(test, allow(clippy::too_many_arguments, reason = \"conditional\"))]\nfn f() {}",
            "direct",
        ),
        (
            "#[expect(clippy::too_many_arguments, reason = \"statement\")]\nlet value = 1;",
            "named item",
        ),
    ];

    for (source, expected) in invalid {
        let (_, errors) = inspect_source(source);
        assert!(
            errors.iter().any(|error| error.message.contains(expected)),
            "expected {expected:?} failure, got {errors:?}"
        );
    }

    let accepted = r#"
#[expect(
    clippy::too_many_arguments,
    reason = "The external ABI names every validated field."
)]
pub fn stable_entrypoint() {}
"#;
    let (exceptions, errors) = inspect_source(accepted);
    assert!(errors.is_empty(), "unexpected policy errors: {errors:?}");
    assert_eq!(
        exceptions,
        vec![ClippyException {
            level: "expect",
            lints: vec!["too_many_arguments".to_string()],
        }]
    );
}

fn expected_inventory() -> BTreeMap<(String, String), usize> {
    [
        (("allow", "large_enum_variant"), 1),
        // The power domain's frozen min/max ASSIGNMENT clamps (NaN
        // lands on a bound instead of propagating — fail-soft).
        (("allow", "manual_clamp"), 8),
        // The power domain's frozen negated-comparison NaN guards.
        (("allow", "neg_cmp_op_on_partial_ord"), 4),
        (("allow", "new_without_default"), 4),
        (("allow", "too_many_arguments"), 34),
        (("allow", "type_complexity"), 2),
        (("expect", "large_enum_variant"), 2),
        (("expect", "neg_cmp_op_on_partial_ord"), 1),
        (("expect", "too_many_arguments"), 67),
        (("expect", "upper_case_acronyms"), 2),
    ]
    .into_iter()
    .map(|((level, lint), count)| ((level.to_string(), lint.to_string()), count))
    .collect()
}

fn workspace_root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .ancestors()
        .nth(2)
        .expect("native/core must be nested two levels below the workspace")
        .to_path_buf()
}

fn workspace_members(workspace: &Path) -> Vec<String> {
    let manifest_path = workspace.join("Cargo.toml");
    let manifest = fs::read_to_string(&manifest_path)
        .unwrap_or_else(|error| panic!("failed to read {}: {error}", manifest_path.display()));
    let members_key = manifest
        .find("members")
        .expect("workspace Cargo.toml must declare members");
    let list_start = manifest[members_key..]
        .find('[')
        .map(|offset| members_key + offset)
        .expect("workspace members must be an array");
    let list_end = manifest[list_start..]
        .find(']')
        .map(|offset| list_start + offset)
        .expect("workspace members array must close");

    manifest[list_start + 1..list_end]
        .split(',')
        .filter_map(|entry| {
            let entry = entry.trim();
            entry
                .strip_prefix('"')
                .and_then(|entry| entry.strip_suffix('"'))
                .map(str::to_owned)
        })
        .collect()
}

fn collect_rs_files(root: &Path, files: &mut Vec<PathBuf>) {
    if !root.is_dir() {
        return;
    }
    let mut entries: Vec<_> = fs::read_dir(root)
        .unwrap_or_else(|error| panic!("failed to read {}: {error}", root.display()))
        .map(|entry| entry.expect("directory entry must be readable").path())
        .collect();
    entries.sort();
    for path in entries {
        if path.is_dir() {
            collect_rs_files(&path, files);
        } else if path.extension().is_some_and(|extension| extension == "rs") {
            files.push(path);
        }
    }
}

fn inspect_source(source: &str) -> (Vec<ClippyException>, Vec<PolicyError>) {
    let lines: Vec<_> = source.lines().collect();
    let mut exceptions = Vec::new();
    let mut errors = Vec::new();
    let mut line_index = 0;

    while line_index < lines.len() {
        let trimmed = lines[line_index].trim_start();
        if !trimmed.starts_with("#[") && !trimmed.starts_with("#![") {
            line_index += 1;
            continue;
        }

        let end = attribute_end(&lines, line_index).unwrap_or(line_index);
        let attribute = lines[line_index..=end].join("\n");
        if !attribute.contains("clippy::") {
            line_index = end + 1;
            continue;
        }

        let line = line_index + 1;
        if trimmed.starts_with("#![") {
            errors.push(PolicyError {
                line,
                message: "inner crate/module Clippy suppression is forbidden".to_string(),
            });
            line_index = end + 1;
            continue;
        }

        let compact: String = attribute
            .chars()
            .filter(|character| !character.is_whitespace())
            .collect();
        let level = if compact.starts_with("#[allow(") {
            "allow"
        } else if compact.starts_with("#[expect(") {
            "expect"
        } else {
            errors.push(PolicyError {
                line,
                message:
                    "Clippy exceptions must use a direct outer allow(...) or expect(...) attribute"
                        .to_string(),
            });
            line_index = end + 1;
            continue;
        };

        let lints = clippy_lints(&compact);
        if lints.len() != 1 {
            errors.push(PolicyError {
                line,
                message: format!(
                    "each Clippy exception must name exactly one concrete lint, found {lints:?}"
                ),
            });
        }
        if lints.iter().any(|lint| {
            matches!(
                lint.as_str(),
                "all"
                    | "cargo"
                    | "complexity"
                    | "correctness"
                    | "nursery"
                    | "pedantic"
                    | "perf"
                    | "restriction"
                    | "style"
                    | "suspicious"
            )
        }) {
            errors.push(PolicyError {
                line,
                message: "broad Clippy lint groups are forbidden; name the concrete lint"
                    .to_string(),
            });
        }

        match reason_text(&attribute) {
            None => errors.push(PolicyError {
                line,
                message: "Clippy exception must include reason = \"...\"".to_string(),
            }),
            Some(reason) if reason.trim().is_empty() => errors.push(PolicyError {
                line,
                message: "Clippy exception reason must be non-empty".to_string(),
            }),
            Some(_) => {}
        }

        match next_item(&lines, end + 1) {
            None => errors.push(PolicyError {
                line,
                message: "Clippy exception must precede one concrete named item".to_string(),
            }),
            Some(item) if item.starts_with("mod ") => errors.push(PolicyError {
                line,
                message: "module-wide Clippy suppression is forbidden".to_string(),
            }),
            Some(item) if item.starts_with("impl") || item.starts_with("extern {") => {
                errors.push(PolicyError {
                    line,
                    message:
                        "Clippy exception cannot cover an unnamed subtree such as impl or extern"
                            .to_string(),
                });
            }
            Some(item) if !is_named_item(item) => errors.push(PolicyError {
                line,
                message: format!(
                    "Clippy exception must precede one concrete named item, found {item:?}"
                ),
            }),
            Some(_) => {}
        }

        exceptions.push(ClippyException { level, lints });
        line_index = end + 1;
    }

    (exceptions, errors)
}

fn attribute_end(lines: &[&str], start: usize) -> Option<usize> {
    let mut square_depth = 0_i32;
    let mut in_string = false;
    let mut escaped = false;
    for (line_index, line) in lines.iter().enumerate().skip(start) {
        for character in line.chars() {
            if in_string {
                if escaped {
                    escaped = false;
                } else if character == '\\' {
                    escaped = true;
                } else if character == '"' {
                    in_string = false;
                }
                continue;
            }
            match character {
                '"' => in_string = true,
                '[' => square_depth += 1,
                ']' => {
                    square_depth -= 1;
                    if square_depth == 0 {
                        return Some(line_index);
                    }
                }
                _ => {}
            }
        }
    }
    None
}

fn clippy_lints(compact_attribute: &str) -> Vec<String> {
    let mut remaining = compact_attribute;
    let mut lints = Vec::new();
    while let Some(index) = remaining.find("clippy::") {
        remaining = &remaining[index + "clippy::".len()..];
        let end = remaining
            .find(|character: char| !character.is_ascii_alphanumeric() && character != '_')
            .unwrap_or(remaining.len());
        if end > 0 {
            lints.push(remaining[..end].to_string());
        }
        remaining = &remaining[end..];
    }
    lints
}

fn reason_text(attribute: &str) -> Option<&str> {
    let reason = attribute.find("reason")?;
    let after_reason = attribute[reason + "reason".len()..].trim_start();
    let after_equals = after_reason.strip_prefix('=')?.trim_start();
    let quoted = after_equals.strip_prefix('"')?;
    let end = quoted.find('"')?;
    Some(&quoted[..end])
}

fn next_item<'a>(lines: &'a [&str], mut index: usize) -> Option<&'a str> {
    while index < lines.len() {
        let trimmed = lines[index].trim_start();
        if trimmed.is_empty() || trimmed.starts_with("//") {
            index += 1;
            continue;
        }
        if trimmed.starts_with("#[") {
            index = attribute_end(lines, index).map_or(index + 1, |end| end + 1);
            continue;
        }
        return Some(strip_visibility(trimmed));
    }
    None
}

fn strip_visibility(item: &str) -> &str {
    if let Some(item) = item.strip_prefix("pub ") {
        return item.trim_start();
    }
    if let Some(rest) = item.strip_prefix("pub(")
        && let Some(end) = rest.find(')')
    {
        return rest[end + 1..].trim_start();
    }
    item
}

fn is_named_item(item: &str) -> bool {
    let function = item.starts_with("fn ")
        || item.starts_with("async fn ")
        || item.starts_with("const fn ")
        || item.starts_with("unsafe fn ")
        || (item.starts_with("extern ") && item.contains(" fn "));
    function
        || [
            "const ",
            "enum ",
            "macro ",
            "macro_rules!",
            "static ",
            "struct ",
            "trait ",
            "type ",
            "union ",
        ]
        .iter()
        .any(|prefix| item.starts_with(prefix))
}
