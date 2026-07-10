# Native Architecture Conventions

This document records the architecture decisions for the Rust code under `native/`.

`native/` is organized as a small workspace:
- `core`: reusable transport-neutral Rust logic.
- `python`: thin PyO3 adapter that exposes `leibniz._native`.

## Layering
- `bindings`: transport adapters only. Convert Python inputs into plain Rust DTOs and marshal outputs back to Python. These live in the `python` crate.
- application modules such as `propagation`, `frames`, and `maneuvers`: own validated service inputs, context-backed preparation, orchestration, and canonical service boundaries.
- domain modules such as `dynamics`, `atmosphere`, and frame/perturbation models: own domain behavior and transport-neutral validation.
- infrastructure helpers: support domain/application execution, but do not define transport-facing aliases or public service contracts.

Dependency direction:

`bindings -> application -> domain`

Infrastructure helpers may be consumed by application or domain code, but they must remain boundary-neutral and never become a transport or orchestration layer.

Domain code must not depend on PyO3 parsing, Python naming aliases, transport-specific defaults, or request-wrapper conventions that belong to the outer service boundary.

## Sampled-series authority

- A physical sample series owns one explicit finite, strictly increasing epoch
  axis with exact value cardinality. Epochs are never reconstructed from value
  count, endpoints, array indices, or a neighboring series.
- Interpolation is fallible and confined to the closed stored interval unless
  a domain contract explicitly names another extrapolation policy.
- Missing reference values, velocities, derivatives, or basis geometry are
  errors. Zero values, endpoint clamps, fixed axes, and singleton repetition
  are not recovery policies.
- Transport adapters may reject malformed shapes early, but native core owns
  the same invariants and remains authoritative when called without an adapter.

## Registry-backed physical authority

- A frame or dynamics model that names celestial bodies resolves those exact
  `BodyRegistryKey` values through the runtime registry before using physical
  parameters.
- Real-ephemeris CR3BP mass ratios are derived only from the registered finite
  positive gravitational parameters under canonical primary/secondary
  ordering and a finite sum. Missing or invalid registry physics is an error;
  an equal-mass or other numeric fallback is forbidden.

## Environment-resolution boundaries

- A validated propagation request has one `EnvironmentDemand`; downstream
  layers consume that value rather than independently rediscovering provider
  needs from spacecraft, maneuver, torque, or actuator configuration.
- The scenario force world and Provider World are separate facets. Only the
  force world may select scenario dynamics and perturbations. Provider-only
  resolution may materialize body metadata, ephemerides, and rotations, but
  must carry no synthetic dynamics family or perturbation configuration.
- Unified-kernel compilation remains free of provider calls and stateful
  runtime initialization. The scheduler resolves one run world after execution
  begins, initializes every lane's dynamics against it, then initializes FSW
  and performs seed-time integration.
- Shared provider and gravity-coefficient cache counters are observability
  data. Access order cannot become a state dependency, state record,
  `SpacecraftRun` field, or canonical `SimulationRun` transport field.

## Naming
- `*Config`: raw external or user-provided configuration.
- `ScenarioSpec`: typed declarative scenario input used for context-backed preparation.
- `EnvironmentDemand`: symbolic force-world selection plus exact provider facets derived from one validated propagation request.
- `ProviderWorldSpec`: force-model-free provider-resolution input; it never implies scenario dynamics or perturbations.
- `ResolvedProviderWorld`: prepared body/provider-only runtime object with no force-model authority.
- `ProviderWorldQuery`: object-safe body/provider-only contract used by detached and provider-only paths.
- `ResolvedEnvironment`: prepared full-scenario force-world query object; `EnvironmentQuery` extends `ProviderWorldQuery` with dynamics and perturbations.
- `SharedPropagationContext`: invariant-bearing scenario model plus full force environment.
- `PreparedPropagation`: canonical prepared propagation boundary returned by the propagation service.
- `ManeuverPlan`: canonical maneuver command plan carried through planning and propagation requests.
- `*Request`: validated executable application input when the transport boundary still exposes an explicit request type.
- `*Service`: canonical orchestration boundary for a module.
- `*Registry` / `*Descriptor`: extension surface for closed sets.
- `*Builder`: reserved for true stateful or fluent construction.

Prefer transport-neutral names at the application/domain boundary. Avoid pass-through namespace modules that only re-export another module's API, and avoid introducing parallel wrapper types when the canonical prepared/request type already exists.

## Clippy exception policy

The workspace lint table denies `clippy::all`, but a lint exception is still an
architecture decision rather than a module setting. Production Rust source may
use `allow(clippy::...)` or `expect(clippy::...)` only when all of these hold:

- the outer attribute names exactly one concrete Clippy lint;
- it is attached directly to one named function, type, constant, static, trait,
  union, or macro;
- it contains a non-empty `reason = "..."` that states the contract or invariant;
- it is not attached to a module, `impl`, `extern` block, statement, or other
  subtree, and it is not hidden in `cfg_attr`;
- it does not name a lint group such as `all`, `pedantic`, `nursery`, or
  `restriction`.

Inner crate/module suppressions are forbidden. A frozen numerical or transport
contract may justify a local exception; it does not justify changing scientific
arithmetic, regenerating a baseline, or suppressing a package subtree.

`native/core/tests/production_lint_policy.rs` discovers every workspace member
from the root manifest and scans its `src`, `examples`, and `build.rs` production
targets. It rejects policy violations and freezes the reviewed exception
inventory. The S06B inventory contains 105 item-level attributes: 39 `allow` and
66 `expect`. By lint, these are 93 `too_many_arguments`, 4
`new_without_default`, 3 `large_enum_variant`, 2 `type_complexity`, 2
`upper_case_acronyms`, and 1 `neg_cmp_op_on_partial_ord`. Any inventory change
must update the item reason, this record, and the gate expectation together.

Canonical policy gate:

```powershell
cargo test -p native-core --test production_lint_policy
```

This source-level gate is deliberately ordinary Rust compilation and test
execution. The audit-remediation constraint forbids invoking Clippy itself.
