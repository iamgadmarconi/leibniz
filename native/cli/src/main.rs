//! `leibniz`: the agent-native CLI over `native-core`.
//!
//! Subcommands either run a JSON [`OperationEnvelope`](leibniz_config::OperationEnvelope)
//! directly (`run`) or build one with a fixed operation name from a spec file
//! (`simulate`, `propagate`, `transfer`, `cr3bp`, …). Output goes to stdout as pure machine
//! JSON; a human summary and logs go to stderr. On any error the error envelope
//! is printed to stdout and the process exits with the mapped exit code.

mod io;
mod output;
mod runtime;

use clap::{Parser, Subcommand};
use leibniz_config::{CliError, OperationEnvelope, dispatch, operations};
use output::Format;
use runtime::SpiceOptions;
use serde_json::Value;

/// Agent-native CLI for the leibniz orbital-mechanics engine.
#[derive(Debug, Parser)]
#[command(name = "leibniz", version, about)]
struct Cli {
    /// Path to the CSPICE shared library. When given, the real native SPICE
    /// backend is used instead of the analytic NullSpice.
    #[arg(long, global = true, value_name = "DLL")]
    cspice: Option<String>,

    /// Override the SPICE kernel directory.
    #[arg(long, global = true)]
    kernels_dir: Option<String>,

    /// Override the data directory (gravity coefficients, etc.).
    #[arg(long, global = true)]
    data_dir: Option<String>,

    /// NRLMSIS atmosphere parameter file.
    #[arg(long, global = true)]
    nrlmsis_param_file: Option<String>,

    /// Output format.
    #[arg(long, global = true, default_value = "json")]
    format: String,

    /// Write machine output to this file instead of stdout.
    #[arg(long, global = true)]
    out: Option<String>,

    /// Suppress the human summary on stderr.
    #[arg(long, global = true)]
    quiet: bool,

    #[command(subcommand)]
    command: Command,
}

#[derive(Debug, Subcommand)]
enum Command {
    /// Print the operation catalog as JSON.
    Operations,
    /// Run a full OperationEnvelope from a file or stdin (`-`).
    Run {
        /// Envelope JSON path, or `-` for stdin.
        file: String,
    },
    /// Run the unified spacecraft-centric simulation operation (`simulate`).
    Simulate {
        /// Spec JSON path, or `-` for stdin.
        file: String,
    },
    /// Propagate a spacecraft state (operation `propagate`).
    Propagate {
        /// Spec JSON path, or `-` for stdin.
        file: String,
    },
    /// Run a simulate-adcs operation from a JSON spec file
    Adcs {
        /// Spec JSON path, or `-` for stdin.
        file: String,
    },
    /// Run a simulate-rpo operation from a JSON spec file
    Rpo {
        /// Spec JSON path, or `-` for stdin.
        file: String,
    },
    /// Run an assess-payload operation from a JSON spec file
    Assess {
        /// Spec JSON path, or `-` for stdin.
        file: String,
    },
    /// Run a transfer operation. The spec must select the transfer kind.
    Transfer {
        /// Spec JSON path, or `-` for stdin.
        file: String,
    },
    /// Run a CR3BP operation (`cr3bp-<sub>`).
    Cr3bp {
        /// Sub-operation (e.g. `libration-points`, `manifold`).
        sub: String,
        /// Spec JSON path, or `-` for stdin.
        file: String,
    },
    /// Compute access windows (operation `access`).
    Access {
        /// Spec JSON path, or `-` for stdin.
        file: String,
    },
    /// Run a coverage operation (`coverage-<sub>` / `ground-track`).
    Coverage {
        /// Sub-operation (e.g. `grid`).
        sub: String,
        /// Spec JSON path, or `-` for stdin.
        file: String,
    },
    /// Run a comms operation (`comms-<sub>`, e.g. `link-budget`;
    /// `simulate` maps to `simulate-comms`).
    Comms {
        /// Sub-operation (e.g. `link-budget`, `contacts`, `simulate`).
        sub: String,
        /// Spec JSON path, or `-` for stdin.
        file: String,
    },
    /// Build a mission/maneuver plan (operation `plan`), or list the recipes
    /// applicable to an objective with `--list-recipes` (operation
    /// `list-recipes`). Both read the same planning spec.
    Plan {
        /// Spec JSON path, or `-` for stdin.
        file: String,
        /// Enumerate the applicable recipes instead of solving the objective.
        #[arg(long)]
        list_recipes: bool,
    },
    /// Differential correction (operation `correct`).
    Correct {
        /// Spec JSON path, or `-` for stdin.
        file: String,
    },
    /// Numerical continuation (operation `continuation`).
    Continuation {
        /// Spec JSON path, or `-` for stdin.
        file: String,
    },
    /// Print the JSON schema for an operation (or all). Phase 2.
    Schema {
        /// Operation name; omit for the full catalog schema.
        operation: Option<String>,
    },
    /// Print an example envelope for an operation. Phase 2.
    Example {
        /// Operation name.
        operation: String,
    },
    /// Validate an envelope without running it. Phase 2.
    Validate {
        /// Envelope JSON path, or `-` for stdin.
        file: String,
    },
}

impl Cli {
    fn spice_options(&self) -> SpiceOptions<'_> {
        SpiceOptions {
            cspice: self.cspice.as_deref(),
            kernels_dir: self.kernels_dir.as_deref(),
            data_dir: self.data_dir.as_deref(),
            nrlmsis_param_file: self.nrlmsis_param_file.as_deref(),
        }
    }
}

/// Parse a spec file into raw JSON and wrap it in an envelope with a fixed
/// operation name.
fn envelope_from_spec(operation: String, file: &str) -> Result<OperationEnvelope, CliError> {
    let text = io::read_input(file)?;
    let spec: Value = serde_json::from_str(&text)?;
    Ok(OperationEnvelope {
        schema_version: "1".to_string(),
        operation,
        spec,
        output: Default::default(),
    })
}

/// Map a transfer spec's `type` tag onto its `transfer-*` catalog operation.
///
/// The CLI `transfer` subcommand is strategy-agnostic; the concrete operation
/// is chosen by the `type` discriminant inside the spec so a single
/// `leibniz transfer <file>` invocation routes to the right handler.
fn transfer_operation_from_spec(spec: &Value) -> Result<String, CliError> {
    let kind = spec.get("type").and_then(Value::as_str).ok_or_else(|| {
        CliError::validation(
            "transfer spec must carry a string `type` field selecting the strategy \
             (lambert | porkchop | flyby | tisserand | mga_enumeration | mga_named | \
             mga_propagation | manifold)",
        )
        .at("/spec/type")
    })?;
    let operation = match kind {
        "lambert" => "transfer-lambert",
        "porkchop" => "transfer-porkchop",
        "flyby" => "transfer-flyby",
        "tisserand" => "transfer-tisserand",
        "mga_enumeration" => "transfer-mga-enumeration",
        "mga_named" => "transfer-mga-named",
        "mga_propagation" => "transfer-mga-propagation",
        "manifold" => "transfer-manifold",
        other => {
            return Err(
                CliError::validation(format!("unknown transfer type '{other}'")).at("/spec/type"),
            );
        }
    };
    Ok(operation.to_string())
}

/// Run an envelope through dispatch and emit its output.
fn run_envelope(cli: &Cli, envelope: OperationEnvelope, format: Format) -> Result<(), CliError> {
    let rt = runtime::build_runtime(&cli.spice_options())?;
    let backend = rt.backend();
    let ctx = rt.context();
    let out = dispatch(
        &envelope.operation,
        envelope.spec,
        ctx,
        backend,
        &envelope.output,
    )?;
    let meta = output::EmitMeta {
        operation: &envelope.operation,
        backend,
    };
    output::emit(out, format, cli.out.as_deref(), cli.quiet, meta)
}

/// Core command handling, returning a CliError on any failure.
fn run(cli: &Cli) -> Result<(), CliError> {
    let format = Format::parse(&cli.format)?;

    match &cli.command {
        Command::Operations => {
            let json = serde_json::to_value(operations())?;
            // `operations` is a pure catalog dump: a JSON array straight to stdout.
            let rendered = match format {
                Format::JsonPretty => serde_json::to_string_pretty(&json)?,
                _ => serde_json::to_string(&json)?,
            };
            println!("{rendered}");
            if !cli.quiet {
                eprintln!("leibniz: {} operations", operations().len());
            }
            Ok(())
        }
        Command::Run { file } => {
            let text = io::read_input(file)?;
            let envelope: OperationEnvelope = serde_json::from_str(&text)?;
            run_envelope(cli, envelope, format)
        }
        Command::Simulate { file } => {
            let env = envelope_from_spec("simulate".to_string(), file)?;
            run_envelope(cli, env, format)
        }
        Command::Propagate { file } => {
            let env = envelope_from_spec("propagate".to_string(), file)?;
            run_envelope(cli, env, format)
        }
        Command::Adcs { file } => {
            let env = envelope_from_spec("simulate-adcs".to_string(), file)?;
            run_envelope(cli, env, format)
        }
        Command::Rpo { file } => {
            let env = envelope_from_spec("simulate-rpo".to_string(), file)?;
            run_envelope(cli, env, format)
        }
        Command::Assess { file } => {
            let env = envelope_from_spec("assess-payload".to_string(), file)?;
            run_envelope(cli, env, format)
        }
        Command::Transfer { file } => {
            // The concrete transfer strategy is selected by the spec's `type`
            // tag; map it onto the corresponding `transfer-*` catalog operation.
            let text = io::read_input(file)?;
            let spec: Value = serde_json::from_str(&text)?;
            let operation = transfer_operation_from_spec(&spec)?;
            let env = OperationEnvelope {
                schema_version: "1".to_string(),
                operation,
                spec,
                output: Default::default(),
            };
            run_envelope(cli, env, format)
        }
        Command::Cr3bp { sub, file } => {
            let env = envelope_from_spec(format!("cr3bp-{sub}"), file)?;
            run_envelope(cli, env, format)
        }
        Command::Access { file } => {
            let env = envelope_from_spec("access".to_string(), file)?;
            run_envelope(cli, env, format)
        }
        Command::Coverage { sub, file } => {
            // `grid` -> coverage-grid; `ground-track` stays as-is.
            let operation = if sub == "ground-track" {
                "ground-track".to_string()
            } else {
                format!("coverage-{sub}")
            };
            let env = envelope_from_spec(operation, file)?;
            run_envelope(cli, env, format)
        }
        Command::Comms { sub, file } => {
            // `simulate` -> simulate-comms (the catalog name is not
            // comms-prefixed, mirroring the coverage `ground-track` case);
            // everything else maps to comms-<sub>.
            let operation = if sub == "simulate" {
                "simulate-comms".to_string()
            } else {
                format!("comms-{sub}")
            };
            let env = envelope_from_spec(operation, file)?;
            run_envelope(cli, env, format)
        }
        Command::Plan { file, list_recipes } => {
            let operation = if *list_recipes {
                "list-recipes"
            } else {
                "plan"
            };
            let env = envelope_from_spec(operation.to_string(), file)?;
            run_envelope(cli, env, format)
        }
        Command::Correct { file } => {
            let env = envelope_from_spec("correct".to_string(), file)?;
            run_envelope(cli, env, format)
        }
        Command::Continuation { file } => {
            let env = envelope_from_spec("continuation".to_string(), file)?;
            run_envelope(cli, env, format)
        }
        Command::Schema { operation } => {
            let schema = leibniz_config::schema_for(operation.as_deref())?;
            let rendered = match format {
                Format::JsonPretty => serde_json::to_string_pretty(&schema)?,
                _ => serde_json::to_string(&schema)?,
            };
            println!("{rendered}");
            if !cli.quiet {
                match operation {
                    Some(op) => eprintln!("leibniz: JSON Schema for operation '{op}'"),
                    None => eprintln!("leibniz: JSON Schema for the operation envelope"),
                }
            }
            Ok(())
        }
        Command::Example { operation } => match leibniz_config::registry::example(operation) {
            Some(env) => {
                let rendered = match format {
                    Format::JsonPretty => serde_json::to_string_pretty(&env)?,
                    _ => serde_json::to_string(&env)?,
                };
                println!("{rendered}");
                if !cli.quiet {
                    eprintln!("leibniz: example envelope for '{operation}'");
                }
                Ok(())
            }
            None => Err(CliError::unsupported(format!(
                "no example envelope is available for operation '{operation}'"
            ))),
        },
        Command::Validate { file } => {
            let text = io::read_input(file)?;
            let envelope: OperationEnvelope = serde_json::from_str(&text)?;
            // Run the full into_core constructor chain WITHOUT invoking the
            // (expensive) service. On success emit a tiny success envelope; on
            // failure the structured CliError propagates to `main` and exits 2.
            leibniz_config::registry::validate(&envelope.operation, envelope.spec)?;
            let json = serde_json::json!({ "ok": true, "valid": true });
            let rendered = match format {
                Format::JsonPretty => serde_json::to_string_pretty(&json)?,
                _ => serde_json::to_string(&json)?,
            };
            println!("{rendered}");
            if !cli.quiet {
                eprintln!("leibniz: '{}' spec is valid", envelope.operation);
            }
            Ok(())
        }
    }
}

fn main() {
    let cli = Cli::parse();
    match run(&cli) {
        Ok(()) => {}
        Err(err) => {
            // Error envelope to stdout (machine), human line to stderr.
            let json = err.to_json();
            match serde_json::to_string(&json) {
                Ok(s) => println!("{s}"),
                Err(_) => println!(
                    "{{\"ok\":false,\"error\":{{\"kind\":\"runtime\",\"message\":\"failed to serialize error\",\"exit_code\":1}}}}"
                ),
            }
            if !cli.quiet {
                eprintln!("leibniz: {err}");
            }
            std::process::exit(err.exit_code());
        }
    }
}

#[cfg(test)]
mod tests {
    use leibniz_config::ErrorKind;
    use serde_json::json;

    use super::*;

    #[test]
    fn transfer_operation_maps_every_known_kind() {
        let cases = [
            ("lambert", "transfer-lambert"),
            ("porkchop", "transfer-porkchop"),
            ("flyby", "transfer-flyby"),
            ("tisserand", "transfer-tisserand"),
            ("mga_enumeration", "transfer-mga-enumeration"),
            ("mga_named", "transfer-mga-named"),
            ("mga_propagation", "transfer-mga-propagation"),
            ("manifold", "transfer-manifold"),
        ];
        for (kind, expected) in cases {
            let spec = json!({ "type": kind });
            let op = transfer_operation_from_spec(&spec)
                .unwrap_or_else(|e| panic!("kind '{kind}' should map: {e}"));
            assert_eq!(op, expected, "kind '{kind}'");
        }
    }

    #[test]
    fn transfer_operation_rejects_missing_type() {
        let spec = json!({ "not_type": "lambert" });
        let err = transfer_operation_from_spec(&spec).expect_err("missing type must error");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/type"));
    }

    #[test]
    fn transfer_operation_rejects_non_string_type() {
        // A non-string `type` is treated as missing (as_str yields None).
        let spec = json!({ "type": 7 });
        let err = transfer_operation_from_spec(&spec).expect_err("non-string type must error");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/type"));
    }

    #[test]
    fn transfer_operation_rejects_unknown_type() {
        let spec = json!({ "type": "warp_drive" });
        let err = transfer_operation_from_spec(&spec).expect_err("unknown type must error");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/type"));
        assert!(
            err.message.contains("warp_drive"),
            "message should name the unknown type: {}",
            err.message
        );
    }

    #[test]
    fn format_parse_accepts_known_formats() {
        assert_eq!(Format::parse("json").unwrap(), Format::Json);
        assert_eq!(Format::parse("json-pretty").unwrap(), Format::JsonPretty);
        assert_eq!(Format::parse("ndjson").unwrap(), Format::Ndjson);
    }

    #[test]
    fn format_parse_rejects_unknown_format() {
        let err = Format::parse("yaml").expect_err("unknown format must error");
        assert_eq!(err.kind, ErrorKind::Config);
    }
}
