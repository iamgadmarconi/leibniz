//! Input helpers.

use std::io::Read;

use leibniz_config::CliError;

/// Read input from a path, or from stdin when `path == "-"`.
pub fn read_input(path: &str) -> Result<String, CliError> {
    if path == "-" {
        let mut buf = String::new();
        std::io::stdin()
            .read_to_string(&mut buf)
            .map_err(|e| CliError::config(format!("failed to read stdin: {e}")))?;
        Ok(buf)
    } else {
        std::fs::read_to_string(path)
            .map_err(|e| CliError::config(format!("failed to read '{path}': {e}")))
    }
}
