use std::{fs, path::Path};

fn source(relative_path: &str) -> String {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join(relative_path);
    fs::read_to_string(&path)
        .unwrap_or_else(|error| panic!("failed to read {}: {error}", path.display()))
}

#[test]
fn unsafe_callerless_interpolation_authority_is_absent() {
    let interpolation = source("src/math/numerics/interpolation.rs");
    for helper in [
        "interp_scalar_at",
        "interp_vector_at",
        "interp_matrix3_at",
        "interp_vectors",
        "interp_scalars",
    ] {
        assert!(
            !interpolation.contains(helper),
            "unsafe callerless interpolation helper `{helper}` returned"
        );
    }

    let math = source("src/math/numerics/math.rs");
    assert!(
        !math.contains("orthonormalize_rows"),
        "fallback-based row orthonormalization helper returned"
    );

    assert!(
        interpolation.contains("pub fn lerp_mat3("),
        "live element-wise matrix interpolation primitive must remain"
    );
    for raw_matrix_helper in [
        "pub fn resample_matrix(",
        "pub fn hermite_resample_matrix(",
        "pub fn hermite_resample_matrix_with_derivatives(",
        "pub fn precompute_brackets(",
    ] {
        assert!(
            !interpolation.contains(raw_matrix_helper),
            "unchecked public matrix interpolation helper `{raw_matrix_helper}` returned"
        );
    }

    let trajectory_interpolation = source("src/dynamics/trajectory/interpolation.rs");
    assert!(
        trajectory_interpolation.contains("struct InterpolationPlan"),
        "checked trajectory interpolation plan must remain"
    );
    assert!(
        trajectory_interpolation.contains("fn precompute_brackets("),
        "private bracket execution must remain behind the checked plan"
    );
    assert!(
        !trajectory_interpolation.contains("pub fn precompute_brackets("),
        "raw bracket construction must not become public"
    );
}
