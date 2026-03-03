fn main() {
    println!("cargo:rerun-if-changed=src/atmosphere/nrlmsis2.1");
    println!("cargo:rerun-if-env-changed=LEIBNIZ_NRLMSIS_PARAM");
    println!("cargo:rerun-if-env-changed=LEIBNIZ_NRLMSIS_PARAM_FILE");
}
