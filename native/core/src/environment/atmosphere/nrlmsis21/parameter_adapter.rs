use std::{
    env,
    fs::File,
    io::Read,
    path::{Path, PathBuf},
};

use crate::environment::atmosphere::nrlmsis21::error::{Nrlmsis21Error, parameter_file_not_found};

pub(crate) struct Nrlmsis21ParameterFileAdapter;

impl Nrlmsis21ParameterFileAdapter {
    pub fn resolve_parameter_file(explicit: Option<&Path>) -> Result<PathBuf, Nrlmsis21Error> {
        if let Some(path) = explicit {
            if path.exists() {
                return Ok(path.to_path_buf());
            }
            return Err(parameter_file_not_found(path));
        }

        for env_name in ["LEIBNIZ_NRLMSIS_PARAM", "LEIBNIZ_NRLMSIS_PARAM_FILE"] {
            if let Ok(raw) = env::var(env_name) {
                let path = PathBuf::from(raw.trim());
                if path.exists() {
                    return Ok(path);
                }
            }
        }

        let rel = PathBuf::from("data/atmosphere/nrlmsis2.1/msis21.parm");
        let candidates = [
            rel.clone(),
            PathBuf::from("../").join(&rel),
            PathBuf::from("../../").join(&rel),
            PathBuf::from(env!("CARGO_MANIFEST_DIR"))
                .join("../")
                .join(rel),
            PathBuf::from(env!("CARGO_MANIFEST_DIR"))
                .join("../../")
                .join("data/atmosphere/nrlmsis2.1/msis21.parm"),
        ];

        for path in candidates {
            if path.exists() {
                return Ok(path);
            }
        }

        Err(Nrlmsis21Error::ParameterFileNotFound(
            "could not locate msis21.parm; set LEIBNIZ_NRLMSIS_PARAM to the file path".to_string(),
        ))
    }

    pub fn load_parameter_values(file_path: &Path) -> Result<Vec<f64>, Nrlmsis21Error> {
        let mut file = File::open(file_path).map_err(|e| {
            Nrlmsis21Error::io(
                format!("MSIS parameter set '{}' not found", file_path.display()),
                e,
            )
        })?;
        let mut buf = Vec::new();
        file.read_to_end(&mut buf).map_err(|e| {
            Nrlmsis21Error::io(format!("failed reading '{}'", file_path.display()), e)
        })?;
        if buf.len() % 8 != 0 {
            return Err(Nrlmsis21Error::ParameterSize(format!(
                "invalid msis21.parm byte size {}, expected multiple of 8",
                buf.len()
            )));
        }

        let mut values = Vec::with_capacity(buf.len() / 8);
        for chunk in buf.chunks_exact(8) {
            let mut arr = [0_u8; 8];
            arr.copy_from_slice(chunk);
            values.push(f64::from_le_bytes(arr));
        }
        Ok(values)
    }
}
