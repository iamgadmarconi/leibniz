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

## Naming
- `*Config`: raw external or user-provided configuration.
- `ScenarioSpec`: typed declarative scenario input used for context-backed preparation.
- `ResolvedEnvironment`: prepared runtime environment produced from scenario resolution.
- `PreparedPropagation`: canonical prepared propagation boundary returned by the propagation service.
- `ManeuverPlan`: canonical maneuver command plan carried through planning and propagation requests.
- `*Request`: validated executable application input when the transport boundary still exposes an explicit request type.
- `*Service`: canonical orchestration boundary for a module.
- `*Registry` / `*Descriptor`: extension surface for closed sets.
- `*Builder`: reserved for true stateful or fluent construction.

Prefer transport-neutral names at the application/domain boundary. Avoid pass-through namespace modules that only re-export another module's API, and avoid introducing parallel wrapper types when the canonical prepared/request type already exists.
