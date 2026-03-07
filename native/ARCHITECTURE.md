# Native Architecture Conventions

This document records the architecture decisions for the Rust code under `native/`.

`native/` is organized as a small workspace:
- `core`: reusable transport-neutral Rust logic.
- `python`: thin PyO3 adapter that exposes `leibniz._native`.

## Layering
- `bindings`: transport adapters only. Convert Python inputs into plain Rust DTOs and marshal outputs back to Python. These live in the `python` crate.
- application modules such as `propagation` and `frames`: own validated request types, orchestration, and service entry points.
- domain modules such as `dynamics`, `atmosphere`, and frame/perturbation models: own domain behavior and transport-neutral validation.
- infrastructure helpers: support domain/application execution, but do not define transport-facing aliases.

Dependency direction:

`bindings -> application -> domain -> infrastructure helpers`

Domain code must not depend on PyO3 parsing, Python naming aliases, or transport-specific defaults.

## Naming
- `*Config`: raw external or user-provided configuration.
- `*Spec`: typed declarative domain input.
- `*Request`: validated executable application input.
- `*Service`: orchestration boundary.
- `*Registry` / `*Descriptor`: extension surface for closed sets.
- `*Builder`: reserved for true stateful or fluent construction.

Avoid pass-through namespace modules that only re-export another module's API.

## Module Ownership
- `crate::dynamics::providers` is the canonical owner of provider specs.
- `crate::dynamics::perturbations` is the canonical owner of perturbation configs and build entry points.
- `crate::atmosphere::nrlmsis21` is the canonical Rust module name for the NRLMSIS 2.1 implementation.

Compatibility aliases such as external input strings belong at parse boundaries only, not in internal module names or imports.

## Cross-Cutting Responsibilities
- `observability` is the canonical facade for timing helpers, service-level completion logging, runtime tracing init, and metrics emission.
- the Python crate owns when runtime observability is initialized; the shared implementation lives in `core`.
- cache implementations expose shared `CachePolicy`, `CacheStats`, `CacheSnapshot`, and `CacheRegistry` types from `crate::dynamics::cache`.
- cache implementations emit hits, misses, evictions, and entry-count metrics through `observability`, rather than ad hoc logging at cache call sites.
- process-wide caches such as EGM loaders may be summarized by application services, but do not leak new transport-facing DTOs.
- model-specific caches such as NRLMSIS invalidation logic keep their domain-specific semantics while reporting through the shared cache policy/stats surface.
- authentication, authorization, and request metrics are out of scope for `native/`; those concerns belong to outer process boundaries.
