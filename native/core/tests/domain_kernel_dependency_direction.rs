use std::{
    fs,
    path::{Path, PathBuf},
};

#[test]
fn fsw_domains_do_not_import_the_unified_simulation_kernel() {
    let manifest = Path::new(env!("CARGO_MANIFEST_DIR"));
    let mut domain_files = Vec::new();
    for relative_root in ["src/adcs", "src/dynamics/rpo"] {
        collect_rust_files(&manifest.join(relative_root), &mut domain_files);
    }

    let mut violations = Vec::new();
    for path in domain_files {
        let source = read(&path);
        for statement in use_statements(&source) {
            if statement.contains("simulation") && statement.contains("kernel") {
                violations.push(format!("{}: {statement}", path.display()));
            }
        }
    }

    assert!(
        violations.is_empty(),
        "domain FSW packages must not import the unified simulation kernel:\n{}",
        violations.join("\n")
    );
}

#[test]
fn simulation_adapters_own_kernel_to_domain_input_translation() {
    let manifest = Path::new(env!("CARGO_MANIFEST_DIR"));
    let adcs = read(&manifest.join("src/simulation/adcs.rs"));
    let rpo = read(&manifest.join("src/simulation/rpo.rs"));

    assert!(
        adcs.contains("FswTrajectoryInterval::new"),
        "the ADCS simulation adapter must translate kernel trajectory records"
    );
    assert!(
        rpo.contains("FswTrajectoryInterval::new") && rpo.contains("LocatedSafetyEvent::new"),
        "the RPO simulation adapter must translate kernel trajectory and event records"
    );
}

fn collect_rust_files(root: &Path, files: &mut Vec<PathBuf>) {
    let mut entries: Vec<_> = fs::read_dir(root)
        .unwrap_or_else(|error| panic!("failed to read {}: {error}", root.display()))
        .map(|entry| entry.expect("directory entry must be readable").path())
        .collect();
    entries.sort();
    for path in entries {
        if path.is_dir() {
            collect_rust_files(&path, files);
        } else if path.extension().is_some_and(|extension| extension == "rs") {
            files.push(path);
        }
    }
}

fn read(path: &Path) -> String {
    fs::read_to_string(path)
        .unwrap_or_else(|error| panic!("failed to read {}: {error}", path.display()))
}

fn use_statements(source: &str) -> Vec<String> {
    let mut statements = Vec::new();
    let mut current = None::<String>;
    for line in source.lines() {
        let trimmed = line.trim_start();
        let starts_use = trimmed.starts_with("use ")
            || (trimmed.starts_with("pub") && trimmed.contains(" use "));
        if starts_use {
            current = Some(trimmed.to_owned());
        } else if let Some(statement) = current.as_mut() {
            statement.push(' ');
            statement.push_str(trimmed);
        }

        if current
            .as_ref()
            .is_some_and(|statement| statement.contains(';'))
        {
            statements.push(current.take().expect("checked as present"));
        }
    }
    statements
}
