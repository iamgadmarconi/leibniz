use std::env;

fn env_flag(name: &str) -> bool {
    match env::var(name) {
        Ok(v) => matches!(
            v.trim().to_ascii_lowercase().as_str(),
            "1" | "true" | "yes" | "on"
        ),
        Err(_) => false,
    }
}

fn main() {
    println!("cargo:rerun-if-env-changed=LEIBNIZ_ENABLE_NRLMSIS");
    println!("cargo:rustc-check-cfg=cfg(leibniz_nrlmsis_enabled)");

    if env_flag("LEIBNIZ_ENABLE_NRLMSIS") {
        // Full Fortran build/link wiring can be added here once the
        // local toolchain contract is finalized.
        println!("cargo:rustc-cfg=leibniz_nrlmsis_enabled");
        println!(
            "cargo:warning=LEIBNIZ_ENABLE_NRLMSIS is set; expecting external link target 'leibniz_nrlmsis21_density'"
        );
    }
}
