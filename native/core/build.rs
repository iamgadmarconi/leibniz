fn main() {
    println!("cargo:rerun-if-changed=src/environment/atmosphere/nrlmsis21");
    println!("cargo:rerun-if-env-changed=LEIBNIZ_NRLMSIS_PARAM");
    println!("cargo:rerun-if-env-changed=LEIBNIZ_NRLMSIS_PARAM_FILE");
}
