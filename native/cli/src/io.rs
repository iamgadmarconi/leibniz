//! Input helpers.

use std::io::Read;

use leibniz_config::CliError;

/// Read input from a path, or from stdin when `path == "-"`.
///
/// # Errors
///
/// Returns a [`CliError`] (config kind) when reading from stdin fails (for
/// `path == "-"`), or when the file at `path` cannot be read (missing file,
/// permission denied, invalid UTF-8, …).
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
