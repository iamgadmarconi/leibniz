//! Input helpers.

use std::io::Read;

use leibniz_config::{CliError, MAX_OPERATION_INPUT_BYTES};

fn read_utf8_limited(
    reader: impl Read,
    source: &str,
    max_bytes: usize,
) -> Result<String, CliError> {
    let probe_bytes = max_bytes.checked_add(1).ok_or_else(|| {
        CliError::config("operation input byte ceiling overflowed while preparing the reader")
    })?;
    let probe_bytes = u64::try_from(probe_bytes).map_err(|_| {
        CliError::config("operation input byte ceiling does not fit the platform reader limit")
    })?;
    let mut bytes = Vec::new();
    reader
        .take(probe_bytes)
        .read_to_end(&mut bytes)
        .map_err(|error| CliError::config(format!("failed to read {source}: {error}")))?;
    if bytes.len() > max_bytes {
        return Err(CliError::validation(format!(
            "operation input from {source} exceeds the {max_bytes}-byte ceiling"
        )));
    }
    String::from_utf8(bytes).map_err(|error| {
        CliError::config(format!(
            "failed to read {source}: input is not valid UTF-8: {error}"
        ))
    })
}

/// Read input from a path, or from stdin when `path == "-"`.
///
/// # Errors
///
/// Returns a [`CliError`] (config kind) when reading from stdin fails (for
/// `path == "-"`), or when the file at `path` cannot be read (missing file,
/// permission denied, invalid UTF-8, …).
pub fn read_input(path: &str) -> Result<String, CliError> {
    if path == "-" {
        let stdin = std::io::stdin();
        read_utf8_limited(stdin.lock(), "stdin", MAX_OPERATION_INPUT_BYTES)
    } else {
        let source = format!("'{path}'");
        let file = std::fs::File::open(path)
            .map_err(|error| CliError::config(format!("failed to read {source}: {error}")))?;
        read_utf8_limited(file, &source, MAX_OPERATION_INPUT_BYTES)
    }
}

#[cfg(test)]
mod tests {
    use std::io::{Cursor, Error, ErrorKind};

    use leibniz_config::ErrorKind as CliErrorKind;

    use super::*;

    #[test]
    fn limited_reader_accepts_exact_ceiling_and_rejects_limit_plus_one() {
        const TEST_LIMIT: usize = 32;
        let exact = read_utf8_limited(Cursor::new(vec![b'x'; TEST_LIMIT]), "test", TEST_LIMIT)
            .expect("the exact byte ceiling should pass");
        assert_eq!(exact.len(), TEST_LIMIT);

        let error = read_utf8_limited(Cursor::new(vec![b'x'; TEST_LIMIT + 1]), "test", TEST_LIMIT)
            .expect_err("one byte above the ceiling must fail");
        assert_eq!(error.kind, CliErrorKind::Validation);
        assert!(error.message.contains("32-byte ceiling"), "{error}");
    }

    #[test]
    fn limited_reader_preserves_io_and_utf8_error_taxonomy() {
        struct FailingReader;

        impl Read for FailingReader {
            fn read(&mut self, _buffer: &mut [u8]) -> std::io::Result<usize> {
                Err(Error::new(ErrorKind::Other, "test read failure"))
            }
        }

        let io_error =
            read_utf8_limited(FailingReader, "test", 8).expect_err("reader failure must propagate");
        assert_eq!(io_error.kind, CliErrorKind::Config);

        let utf8_error = read_utf8_limited(Cursor::new([0xff]), "test", 8)
            .expect_err("invalid UTF-8 must remain a config/read failure");
        assert_eq!(utf8_error.kind, CliErrorKind::Config);
    }
}
