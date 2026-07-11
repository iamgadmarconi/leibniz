use std::{fs, path::Path};

fn source(relative_path: &str) -> String {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join(relative_path);
    fs::read_to_string(&path)
        .unwrap_or_else(|error| panic!("failed to read {}: {error}", path.display()))
}

#[test]
fn raw_optimization_primitives_remain_crate_private() {
    let module = source("src/math/optimization/mod.rs");
    for name in ["finite_diff", "line_search", "qp"] {
        assert!(
            module.contains(&format!("pub(crate) mod {name};")),
            "raw optimization module `{name}` must remain behind the budgeted solver facade"
        );
        assert!(
            !module.contains(&format!("pub mod {name};")),
            "raw optimization module `{name}` must not regain a public budget bypass"
        );
    }

    for (path, signature) in [
        (
            "src/math/optimization/finite_diff.rs",
            "pub(crate) fn jacobian(",
        ),
        (
            "src/math/optimization/line_search.rs",
            "pub(crate) fn backtracking_line_search(",
        ),
        ("src/math/optimization/qp.rs", "pub(crate) fn solve_qp("),
    ] {
        assert!(
            source(path).contains(signature),
            "raw primitive `{signature}` must remain crate-private in {path}"
        );
    }
}

#[test]
fn mbh_composes_the_inner_solver_work_budget() {
    let budget = source("src/math/optimization/budget.rs");
    let mbh = source("src/math/optimization/mbh.rs");
    let solver = source("src/math/optimization/solver.rs");

    assert!(
        budget.contains("inner.iterations.checked_mul(hops)")
            && budget.contains("inner.evaluations.checked_mul(hops)"),
        "MBH must charge both inner-solver iterations and evaluations per hop"
    );
    assert!(
        mbh.contains("inner.work_for_problem") && mbh.contains("validate_inner_work"),
        "MBH must preflight and enforce the wrapped solver's declared work"
    );
    assert!(
        solver.contains("iterations: result.iterations"),
        "the generic MBH adapter must report accumulated inner iterations, not hop count"
    );
}
