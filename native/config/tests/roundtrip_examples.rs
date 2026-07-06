//! Round-trip integration test: every operation the catalog advertises as
//! `implemented = true` must ship a canonical `example` envelope whose `spec`
//! deserializes into its mirror DTO and passes `validate` without error.
//!
//! This is the contract that keeps the discovery surface honest: an agent that
//! runs `leibniz example <op>` gets a payload it can immediately feed back
//! through `leibniz validate` (and, given the right backend, `run`).

use leibniz_config::{OperationEnvelope, operations, registry};

/// For every implemented operation: `example(op)` exists, decodes into an
/// [`OperationEnvelope`] whose `operation` field matches, and whose `spec`
/// passes `validate(op, spec)`.
#[test]
fn every_implemented_op_example_validates() {
    let mut checked = 0usize;
    for info in operations().iter().filter(|o| o.implemented) {
        let op = info.operation;

        let env_val = registry::example(op).unwrap_or_else(|| {
            panic!("implemented operation '{op}' must ship an example envelope")
        });

        let env: OperationEnvelope = serde_json::from_value(env_val).unwrap_or_else(|e| {
            panic!("example for '{op}' must deserialize into OperationEnvelope: {e}")
        });

        assert_eq!(
            env.operation, op,
            "example envelope for '{op}' carries the wrong operation name"
        );
        assert_eq!(
            env.schema_version, "1",
            "example envelope for '{op}' must declare schema_version \"1\""
        );

        registry::validate(op, env.spec).unwrap_or_else(|e| {
            panic!(
                "example spec for implemented op '{op}' failed validate: kind={:?} msg={} path={:?}",
                e.kind, e.message, e.path
            )
        });

        checked += 1;
    }

    assert!(
        checked > 0,
        "expected at least one implemented operation to round-trip"
    );
    // Guard against silently dropping coverage if the catalog shrinks.
    assert_eq!(
        checked,
        operations().iter().filter(|o| o.implemented).count(),
        "every implemented operation must have been round-tripped"
    );
}

/// Operations advertised as NOT implemented must be honest: `dispatch`-facing
/// `validate` for a not-implemented-but-known op reports `unsupported`, never a
/// spurious success. (We check `validate` because it needs no backend.)
#[test]
fn unimplemented_ops_report_unsupported() {
    for info in operations().iter().filter(|o| !o.implemented) {
        let op = info.operation;
        // These ops may or may not ship an example; the contract is only that
        // they do not silently validate as if they were runnable.
        let spec = registry::example(op)
            .and_then(|env| serde_json::from_value::<OperationEnvelope>(env).ok())
            .map(|env| env.spec)
            .unwrap_or(serde_json::Value::Null);

        match registry::validate(op, spec) {
            Err(e) => assert_eq!(
                e.kind,
                leibniz_config::ErrorKind::Unsupported,
                "unimplemented op '{op}' should validate as Unsupported, got {:?}",
                e.kind
            ),
            Ok(()) => panic!(
                "operation '{op}' is marked implemented=false but validate() accepted it; \
                 the catalog flag or the validate wiring is dishonest"
            ),
        }
    }
}

#[test]
fn retired_simulation_ops_are_not_registry_surfaces() {
    let advertised: Vec<&str> = operations().iter().map(|info| info.operation).collect();

    for op in [
        "propagate",
        "simulate-adcs",
        "simulate-rpo",
        "simulate-comms",
        "simulate-comms-network",
    ] {
        assert!(
            !advertised.contains(&op),
            "retired operation '{op}' must not be advertised"
        );
        assert!(
            registry::example(op).is_none(),
            "retired operation '{op}' must not ship an example envelope"
        );

        let err = registry::validate(op, serde_json::Value::Null)
            .expect_err("retired operation must be rejected");
        assert_eq!(
            err.kind,
            leibniz_config::ErrorKind::Unsupported,
            "retired operation '{op}' should be reported as unsupported"
        );
        assert!(
            err.message.contains("unknown operation"),
            "retired operation '{op}' should be absent, got message: {}",
            err.message
        );
    }
}
