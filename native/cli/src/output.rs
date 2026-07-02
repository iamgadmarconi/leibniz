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

use leibniz_config::{Backend, CliError, OperationOutput};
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

/// Render the NDJSON stream: `meta` header, one row per line, `summary` footer.
///
/// Falls back to a single compact JSON object when the output carries no rows.
fn render_ndjson(out: &OperationOutput, meta: EmitMeta<'_>) -> Result<String, CliError> {
    let Some(rows) = &out.rows else {
        // No row stream: degrade to a single compact object.
        let mut s = serde_json::to_string(&out.json)?;
        s.push('\n');
        return Ok(s);
    };

    let ok = result_ok(&out.json);
    let header = json!({
        "kind": "meta",
        "operation": meta.operation,
        "backend": meta.backend_str(),
        "ok": ok,
        "row_count": rows.len(),
    });
    let footer = json!({
        "kind": "summary",
        "operation": meta.operation,
        "ok": ok,
        "row_count": rows.len(),
    });

    let mut s = String::new();
    s.push_str(&serde_json::to_string(&header)?);
    s.push('\n');
    for row in rows {
        s.push_str(&serde_json::to_string(row)?);
        s.push('\n');
    }
    s.push_str(&serde_json::to_string(&footer)?);
    s.push('\n');
    Ok(s)
}

/// Render an [`OperationOutput`] to the chosen format as a string for stdout.
fn render(out: &OperationOutput, format: Format, meta: EmitMeta<'_>) -> Result<String, CliError> {
    match format {
        Format::Json => Ok(serde_json::to_string(&out.json)?),
        Format::JsonPretty => Ok(serde_json::to_string_pretty(&out.json)?),
        Format::Ndjson => render_ndjson(out, meta),
    }
}

/// Whether the result object reports success per the IO contract.
fn result_ok(json: &Value) -> bool {
    json.get("ok").and_then(Value::as_bool).unwrap_or(false)
        || json.get("status").and_then(Value::as_str) == Some("ok")
}

/// A short human summary written to stderr.
fn human_summary(json: &Value, rows: &Option<Vec<Value>>) -> String {
    let ok = result_ok(json);
    match rows {
        Some(r) => format!("leibniz: ok={ok}, rows={}", r.len()),
        None => format!("leibniz: ok={ok}"),
    }
}

/// Emit an operation output.
///
/// Writes machine output to `out_path` (if given) or stdout, and a human
/// summary to stderr unless `quiet`.
///
/// # Errors
///
/// Returns a [`CliError`] when the output cannot be serialized to the selected
/// format, or (when `out_path` is `Some`) when writing the rendered output to
/// that file fails.
pub fn emit(
    out: OperationOutput,
    format: Format,
    out_path: Option<&str>,
    quiet: bool,
    meta: EmitMeta<'_>,
) -> Result<(), CliError> {
    let rendered = render(&out, format, meta)?;

    match out_path {
        Some(path) => {
            std::fs::write(path, rendered.as_bytes())
                .map_err(|e| CliError::config(format!("failed to write '{path}': {e}")))?;
        }
        None => {
            print!("{rendered}");
            if !rendered.ends_with('\n') {
                println!();
            }
        }
    }

    if !quiet {
        eprintln!("{}", human_summary(&out.json, &out.rows));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn meta() -> EmitMeta<'static> {
        EmitMeta {
            operation: "propagate",
            backend: Backend::AnalyticOnly,
        }
    }

    #[test]
    fn ndjson_frames_rows_with_meta_header_and_summary_footer() {
        let out = OperationOutput {
            json: json!({ "ok": true, "operation": "propagate" }),
            rows: Some(vec![
                json!({ "i": 0, "t": 0.0 }),
                json!({ "i": 1, "t": 1.0 }),
            ]),
        };
        let rendered = render_ndjson(&out, meta()).expect("ndjson should render");
        let lines: Vec<&str> = rendered.lines().collect();
        // meta + 2 rows + summary
        assert_eq!(lines.len(), 4, "rendered: {rendered}");

        let header: Value = serde_json::from_str(lines[0]).unwrap();
        assert_eq!(header["kind"], "meta");
        assert_eq!(header["operation"], "propagate");
        assert_eq!(header["backend"], "analytic");
        assert_eq!(header["row_count"], 2);
        assert_eq!(header["ok"], true);

        let row0: Value = serde_json::from_str(lines[1]).unwrap();
        assert_eq!(row0["i"], 0);
        let row1: Value = serde_json::from_str(lines[2]).unwrap();
        assert_eq!(row1["i"], 1);

        let footer: Value = serde_json::from_str(lines[3]).unwrap();
        assert_eq!(footer["kind"], "summary");
        assert_eq!(footer["row_count"], 2);
    }

    #[test]
    fn ndjson_without_rows_degrades_to_single_object() {
        let out = OperationOutput {
            json: json!({ "ok": true, "value": 42 }),
            rows: None,
        };
        let rendered = render_ndjson(&out, meta()).expect("ndjson should render");
        let lines: Vec<&str> = rendered.lines().collect();
        assert_eq!(lines.len(), 1);
        let obj: Value = serde_json::from_str(lines[0]).unwrap();
        assert_eq!(obj["value"], 42);
    }

    #[test]
    fn json_format_emits_compact_single_object() {
        let out = OperationOutput {
            json: json!({ "ok": true }),
            rows: Some(vec![json!({ "i": 0 })]),
        };
        let rendered = render(&out, Format::Json, meta()).expect("json should render");
        assert!(!rendered.contains('\n'), "compact json must be one line");
        let obj: Value = serde_json::from_str(&rendered).unwrap();
        assert_eq!(obj["ok"], true);
    }
}
