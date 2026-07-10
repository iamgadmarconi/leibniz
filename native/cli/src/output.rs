//! Output emission.
//!
//! IO contract: stdout carries PURE machine output (a single JSON object, or
//! ndjson rows). stderr carries a human-readable summary and logs. Errors are
//! emitted by the caller as the error envelope on stdout.
//!
//! NDJSON framing: when `--format ndjson` is selected and the operation produced
//! per-row output, the stream is a `meta` header line, one compact JSON object
//! per row, then a `summary` footer line. If the operation produced no rows, the
//! ndjson stream degrades to a single compact JSON object (the full result).

use std::{
    fs::File,
    io::{BufWriter, Write},
};

use leibniz_config::{
    Backend, CliError, OperationOutput, OutputProjection, output::SimulationRowIter,
};
use serde_json::{Value, json};

/// Selected stdout format.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Format {
    /// Compact single JSON object.
    Json,
    /// Pretty-printed single JSON object.
    JsonPretty,
    /// Newline-delimited JSON rows (falls back to a single object if no rows).
    Ndjson,
}

impl Format {
    /// Parse a `--format` value.
    ///
    /// # Errors
    ///
    /// Returns a [`CliError`] (config kind) when `s` is not one of the known
    /// format names (`json`, `json-pretty`, `ndjson`).
    pub fn parse(s: &str) -> Result<Self, CliError> {
        match s {
            "json" => Ok(Format::Json),
            "json-pretty" => Ok(Format::JsonPretty),
            "ndjson" => Ok(Format::Ndjson),
            other => Err(CliError::config(format!(
                "unknown --format '{other}' (expected json, json-pretty, ndjson)"
            ))),
        }
    }

    /// Config-side projection required to emit this wire format.
    pub(crate) const fn projection(self) -> OutputProjection {
        match self {
            Self::Json | Self::JsonPretty => OutputProjection::CanonicalJson,
            Self::Ndjson => OutputProjection::NdjsonRows,
        }
    }
}

/// Per-emission metadata used to frame the NDJSON `meta` header.
#[derive(Debug, Clone, Copy)]
pub struct EmitMeta<'a> {
    /// The operation that produced the output.
    pub operation: &'a str,
    /// The active SPICE backend capability.
    pub backend: Backend,
}

impl EmitMeta<'_> {
    fn backend_str(self) -> &'static str {
        match self.backend {
            Backend::AnalyticOnly => "analytic",
            Backend::Full => "spice",
        }
    }
}

#[derive(Debug)]
enum OutputWriteError {
    Serialization(serde_json::Error),
    Io(std::io::Error),
    Operation(CliError),
}

impl From<serde_json::Error> for OutputWriteError {
    fn from(error: serde_json::Error) -> Self {
        Self::Serialization(error)
    }
}

impl From<std::io::Error> for OutputWriteError {
    fn from(error: std::io::Error) -> Self {
        Self::Io(error)
    }
}

impl From<CliError> for OutputWriteError {
    fn from(error: CliError) -> Self {
        Self::Operation(error)
    }
}

impl OutputWriteError {
    fn into_cli_error(self, target: &str) -> CliError {
        match self {
            Self::Serialization(error) if error.is_io() => {
                CliError::config(format!("failed to write {target}: {error}")).with_source(error)
            }
            Self::Serialization(error) => error.into(),
            Self::Io(error) => {
                CliError::config(format!("failed to write {target}: {error}")).with_source(error)
            }
            Self::Operation(error) => error,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum SingleObjectTerminator {
    None,
    Newline,
}

fn write_json_line<W: Write + ?Sized>(
    writer: &mut W,
    value: &Value,
) -> Result<(), OutputWriteError> {
    serde_json::to_writer(&mut *writer, value)?;
    writer.write_all(b"\n")?;
    Ok(())
}

fn write_value<W: Write + ?Sized>(
    writer: &mut W,
    value: &Value,
    format: Format,
    single_object_terminator: SingleObjectTerminator,
) -> Result<(), OutputWriteError> {
    match format {
        Format::Json => serde_json::to_writer(&mut *writer, value)?,
        Format::JsonPretty => serde_json::to_writer_pretty(&mut *writer, value)?,
        Format::Ndjson => return write_json_line(writer, value),
    }

    if single_object_terminator == SingleObjectTerminator::Newline {
        writer.write_all(b"\n")?;
    }
    Ok(())
}

/// Write the NDJSON stream: `meta` header, one row per line, `summary` footer.
///
/// Falls back to a single compact JSON object when the output carries no rows.
fn write_ndjson<W: Write + ?Sized>(
    writer: &mut W,
    out: &OperationOutput,
    meta: EmitMeta<'_>,
) -> Result<(), OutputWriteError> {
    let ok = result_ok(&out.json);
    let simulation_rows = out
        .simulation_row_source()
        .map(SimulationRowIter::new)
        .transpose()?;
    let row_count = simulation_rows
        .as_ref()
        .map(ExactSizeIterator::len)
        .or_else(|| out.rows.as_ref().map(Vec::len));
    let Some(row_count) = row_count else {
        return write_json_line(writer, &out.json);
    };
    let header = json!({
        "kind": "meta",
        "operation": meta.operation,
        "backend": meta.backend_str(),
        "ok": ok,
        "row_count": row_count,
    });
    let footer = json!({
        "kind": "summary",
        "operation": meta.operation,
        "ok": ok,
        "row_count": row_count,
    });

    write_json_line(writer, &header)?;
    if let Some(rows) = simulation_rows {
        for row in rows {
            write_json_line(writer, &row?)?;
        }
    } else if let Some(rows) = &out.rows {
        for row in rows {
            write_json_line(writer, row)?;
        }
    }
    write_json_line(writer, &footer)
}

/// Stream an [`OperationOutput`] to the chosen format.
fn write_output<W: Write + ?Sized>(
    writer: &mut W,
    out: &OperationOutput,
    format: Format,
    meta: EmitMeta<'_>,
    single_object_terminator: SingleObjectTerminator,
) -> Result<(), OutputWriteError> {
    if format == Format::Ndjson && out.has_rows() {
        return write_ndjson(writer, out, meta);
    }
    write_value(writer, &out.json, format, single_object_terminator)
}

/// Whether the result object reports success per the IO contract.
fn result_ok(json: &Value) -> bool {
    json.get("ok").and_then(Value::as_bool).unwrap_or(false)
        || json.get("status").and_then(Value::as_str) == Some("ok")
}

/// A short human summary written to stderr.
fn human_summary(out: &OperationOutput) -> String {
    let ok = result_ok(&out.json);
    if let Some(rows) = &out.rows {
        return format!("leibniz: ok={ok}, rows={}", rows.len());
    }
    if let Some(run) = out.simulation_row_source()
        && let Ok(rows) = SimulationRowIter::new(run)
    {
        return format!("leibniz: ok={ok}, rows={}", rows.len());
    }
    format!("leibniz: ok={ok}")
}

fn destination_io_error(target: &str, error: std::io::Error) -> CliError {
    CliError::config(format!("failed to write {target}: {error}")).with_source(error)
}

fn write_destination(
    out_path: Option<&str>,
    mut write: impl FnMut(&mut dyn Write, SingleObjectTerminator) -> Result<(), OutputWriteError>,
) -> Result<(), CliError> {
    match out_path {
        Some(path) => {
            let target = format!("'{path}'");
            let file = File::create(path).map_err(|error| destination_io_error(&target, error))?;
            let mut writer = BufWriter::new(file);
            write(&mut writer, SingleObjectTerminator::None)
                .map_err(|error| error.into_cli_error(&target))?;
            writer
                .flush()
                .map_err(|error| destination_io_error(&target, error))
        }
        None => {
            let stdout = std::io::stdout();
            let mut writer = BufWriter::new(stdout.lock());
            write(&mut writer, SingleObjectTerminator::Newline)
                .map_err(|error| error.into_cli_error("stdout"))?;
            writer
                .flush()
                .map_err(|error| destination_io_error("stdout", error))
        }
    }
}

/// Emit one JSON value without constructing an intermediate rendered string.
///
/// `ndjson` degrades to one compact line for values without a row stream.
///
/// # Errors
///
/// Returns a [`CliError`] when serialization, writing, or flushing fails.
pub fn emit_value(value: &Value, format: Format, out_path: Option<&str>) -> Result<(), CliError> {
    write_destination(out_path, |writer, terminator| {
        write_value(writer, value, format, terminator)
    })
}

/// Emit the stable compact error envelope, falling back to a static envelope
/// if serialization itself fails.
pub fn emit_error_envelope(value: &Value) {
    if emit_value(value, Format::Json, None).is_ok() {
        return;
    }

    const FALLBACK: &[u8] = b"{\"ok\":false,\"error\":{\"kind\":\"runtime\",\"message\":\"failed to serialize error\",\"exit_code\":1}}\n";
    let stdout = std::io::stdout();
    let mut writer = BufWriter::new(stdout.lock());
    let _ = writer.write_all(FALLBACK);
    let _ = writer.flush();
}

/// Emit an operation output.
///
/// Writes machine output to `out_path` (if given) or stdout, and a human
/// summary to stderr unless `quiet`.
///
/// # Errors
///
/// Returns a [`CliError`] when the output cannot be serialized to the selected
/// format or when writing or flushing the selected destination fails.
pub fn emit(
    out: OperationOutput,
    format: Format,
    out_path: Option<&str>,
    quiet: bool,
    meta: EmitMeta<'_>,
) -> Result<(), CliError> {
    write_destination(out_path, |writer, terminator| {
        write_output(writer, &out, format, meta, terminator)
    })?;

    if !quiet {
        eprintln!("{}", human_summary(&out));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use std::io::Cursor;

    use super::*;

    fn meta() -> EmitMeta<'static> {
        EmitMeta {
            operation: "simulate",
            backend: Backend::AnalyticOnly,
        }
    }

    fn write_to_memory(
        out: &OperationOutput,
        format: Format,
        terminator: SingleObjectTerminator,
    ) -> String {
        let mut writer = Cursor::new(Vec::new());
        write_output(&mut writer, out, format, meta(), terminator)
            .expect("output should write to memory");
        String::from_utf8(writer.into_inner()).expect("JSON output must be UTF-8")
    }

    fn write_value_to_memory(
        value: &Value,
        format: Format,
        terminator: SingleObjectTerminator,
    ) -> String {
        let mut writer = Cursor::new(Vec::new());
        write_value(&mut writer, value, format, terminator).expect("value should write to memory");
        String::from_utf8(writer.into_inner()).expect("JSON output must be UTF-8")
    }

    #[test]
    fn ndjson_frames_rows_with_meta_header_and_summary_footer() {
        let out = OperationOutput::row_stream(
            true,
            vec![json!({ "i": 0, "t": 0.0 }), json!({ "i": 1, "t": 1.0 })],
        );
        let written = write_to_memory(&out, Format::Ndjson, SingleObjectTerminator::None);
        let records: Vec<Value> = written
            .lines()
            .map(|line| serde_json::from_str(line).expect("line should be JSON"))
            .collect();

        assert_eq!(
            records,
            vec![
                json!({
                    "kind": "meta",
                    "operation": "simulate",
                    "backend": "analytic",
                    "ok": true,
                    "row_count": 2,
                }),
                json!({ "i": 0, "t": 0.0 }),
                json!({ "i": 1, "t": 1.0 }),
                json!({
                    "kind": "summary",
                    "operation": "simulate",
                    "ok": true,
                    "row_count": 2,
                }),
            ]
        );
    }

    #[test]
    fn ndjson_without_rows_degrades_to_single_object() {
        let out = OperationOutput::single(json!({ "ok": true, "value": 42 }));
        let written = write_to_memory(&out, Format::Ndjson, SingleObjectTerminator::None);

        assert_eq!(written, "{\"ok\":true,\"value\":42}\n");
    }

    #[test]
    fn json_format_writes_only_compact_primary_object() {
        let out = OperationOutput::single(json!({ "ok": true, "projection": "primary" }));
        let written = write_to_memory(&out, Format::Json, SingleObjectTerminator::Newline);

        assert_eq!(written, "{\"ok\":true,\"projection\":\"primary\"}\n");
    }

    #[test]
    fn pretty_json_writes_only_pretty_primary_object() {
        let out = OperationOutput::single(json!({ "ok": true, "value": 42 }));
        let written = write_to_memory(&out, Format::JsonPretty, SingleObjectTerminator::Newline);

        assert_eq!(written, "{\n  \"ok\": true,\n  \"value\": 42\n}\n");
    }

    #[test]
    fn file_single_object_contract_has_no_trailing_newline() {
        let out = OperationOutput::single(json!({ "ok": true }));
        let written = write_to_memory(&out, Format::Json, SingleObjectTerminator::None);

        assert_eq!(written, "{\"ok\":true}");
    }

    #[test]
    fn wire_formats_select_only_their_required_config_projection() {
        assert_eq!(
            [
                Format::Json.projection(),
                Format::JsonPretty.projection(),
                Format::Ndjson.projection(),
            ],
            [
                OutputProjection::CanonicalJson,
                OutputProjection::CanonicalJson,
                OutputProjection::NdjsonRows,
            ]
        );
    }

    #[test]
    fn standalone_machine_value_streams_in_the_selected_format() {
        let written = write_value_to_memory(
            &json!({ "catalog": ["simulate"] }),
            Format::JsonPretty,
            SingleObjectTerminator::Newline,
        );

        assert_eq!(written, "{\n  \"catalog\": [\n    \"simulate\"\n  ]\n}\n");
    }
}
