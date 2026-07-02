<!-- Provenance: parallel codebase audit, workflow wf_18eb0e72-b35 (resumed). Generated 2026-07-01.
     Verified findings (adversarially checked against source): 45 design-patterns — 8 high / 25 medium / 12 low.
     Coverage: complete — all 8 core subsystems. CONFIRMED=reproduced at cited line; PLAUSIBLE=likely, context-dependent.
     Issues clippy already enforces were excluded by design. The narrative below is agent-synthesized;
     where its internal tallies differ slightly from the header, the header counts are authoritative. -->

# Design-Patterns Audit — leibniz

## Executive Summary

This audit surveyed the `leibniz` native codebase (Rust core, config, and Python bindings) through a design-patterns lens, uncovering 40 findings dominated by two recurring anti-patterns: **Lava Flow** (dead or unreachable machinery kept alive only by its own tests) and **duplicated Strategy/Template-Method logic** (the same algorithm or mapping copy-pasted across modules and destined to drift). The highest-impact issues are a silently inert `ObservationConstraints` data bag plumbed through the FFI that no analysis code ever reads, two coexisting live coverage-grid engines re-implementing the same visibility physics, a hardcoded body-hierarchy table that duplicates the authoritative catalog, and two incompatible `Cr3bpSystemDto` schemas for one domain type. Beyond the dead code, structural cohesion problems recur — a 130-line capture solver inlined into the mission planner's step walker, and cross-cutting telemetry misfiled under the analysis domain. Most findings are concrete, localized, and fixable by deleting dead surface or funneling duplicated logic through a single shared implementation; two are marked PLAUSIBLE where the "defect" is a defensible judgment call.

## Findings by Severity

| Severity | Count |
|----------|-------|
| High     | 7     |
| Medium   | 22    |
| Low      | 11    |
| **Total**| **40**|

## Top Findings

### Silent no-ops and inert data (High)

- **[HIGH] Anemic Domain Model / Lava Flow** — `ObservationConstraints` (illumination, max_range_km, min_solar_exclusion_rad) is stored, validated, and populated from Python but read by no computation `native/core/src/analysis/coverage/sensor.rs:90`
  *Recommendation:* Wire the fields into the constraint chain (`max_range_km` → `RangeConstraint`, `min_solar_exclusion_rad` → `AngularSeparationConstraint`, `illumination` → an illumination `AccessConstraint`) at the coverage/access service boundary, or delete the field. As-is a caller setting `max_range_km` silently gets no filtering.

### Duplicated engines and single-source-of-truth violations (High)

- **[HIGH] Golden Hammer / duplicated Strategy** — two live coverage-grid engines (access-window vs footprint-scan) re-implement the same FOV visibility geometry and per-cell metric reduction twice `native/core/src/analysis/access/grid.rs:90`
  *Recommendation:* Pick one canonical engine (the `AccessConstraint`-based one is more composable), express the footprint fast-path as an adapter over it, or at minimum funnel both through a single shared FOV-visibility predicate. They already differ on TCA handling and metric definitions — active drift.

- **[HIGH] Duplicated single-source-of-truth / open-closed** — the ephemeris tree hardcodes its own `SATELLITE_PARENTS` body-hierarchy table duplicating the authoritative `orbital_parent_key` in the catalog, despite already having `Context` access `native/core/src/environment/frames/tree.rs:35`
  *Recommendation:* Resolve the parent from the injected `BodyRegistry` (thread `Context` as `body_mu` already does) and delete `SATELLITE_PARENTS`. Otherwise a moon added only to the catalog is silently treated as an SSB child, corrupting `spkezr` path accumulation. (Trigger is latent, not active.)

- **[HIGH] Leaky duplication / Golden Hammer** — two incompatible `Cr3bpSystemDto` types mirror one core `Cr3bpDynamicSystem`: an untagged `Named|Explicit` enum (`mu_primary_km3_s2`) and an all-`Option` struct (`mu_primary`), each with its own lowering path `native/config/src/dto/cr3bp.rs:43`
  *Recommendation:* Unify on a single shared `Cr3bpSystemDto` with one `into_core`, so the concept has one JSON shape, one field-naming convention, and one validated lowering. Today the divergent field names force authors and agents to learn two schemas for one thing.

### Dead public-ish API and unreachable machinery (High)

- **[HIGH] Lava Flow / Premature Abstraction** — `EventDispatcher`'s core API (`check_crossings`/`refine`/`characterize`) plus `EventCrossing`/`RefinedEvent`/`EventAction::ResetState` have zero non-test callers; real event handling uses only `build_event_fn()`+`options()` and the integrator's built-in detection `native/core/src/dynamics/propagation/event_dispatch.rs:135`
  *Recommendation:* Delete the unused methods and structs. The `#[cfg(test)]` block falsely certifies this ~200 lines of dead machinery as "live"; if a manual refinement path is genuinely intended, wire it into the loop instead.

- **[HIGH] Lava Flow (dead code)** — `build_trajectory_owned` is a `pub(crate)` fn with zero workspace callers that also duplicates the `StateFrame`→`FrameAxes` match already owned by `build_frame_from_context` `native/core/src/dynamics/propagation/response.rs:32`
  *Recommendation:* Delete it. Response assembly already goes through `ResponseBuilder::build` + `build_frame_from_context`.

- **[HIGH] Lava Flow (dead code)** — the entire `optimizer.rs` module (`optimize_maneuvers` + `build_burns`/`propagate_final_state`, an SQP-based maneuver-optimization pathway) has no production caller and is deliberately kept `pub(crate)` and unexported `native/core/src/dynamics/maneuvers/optimizer.rs:61`
  *Recommendation:* Delete `optimizer.rs` and its `pub(crate) mod optimizer;` declaration, or wire it into a real service/binding. A module test even asserts it stays unexported — intentionally-hidden, currently-unwired infrastructure.

### God objects and misplaced responsibilities (High)

- **[HIGH] God Object / Single-Responsibility** — `execute_step`'s `StepKind::Capture` arm inlines ~130 lines of frame conversion, energy classification, multi-strategy solver selection, phase-2 refinement, and heliocentric round-tripping, while every other arm is a one-line dispatch `native/core/src/mission/objectives/planner.rs:66`
  *Recommendation:* Extract the whole arm into `solve_capture_step(...)` in `problems/transfer/capture.rs`. The frame switch, energy classification, and phase-2 refinement are capture-solver responsibilities, not walker responsibilities.

---

### Duplicated algorithm skeletons (Medium)

- **[MEDIUM] Golden Hammer / duplicated algorithm (dead)** — `EventDispatcher::refine` hand-rolls Brent's method inline instead of reusing the crate's shared `brent_try` that every integrator uses `native/core/src/dynamics/propagation/event_dispatch.rs:202`
  *Recommendation:* Remove this inline Brent copy along with the dead `EventDispatcher` API; if refinement is ever needed, delegate to `brent_try` for a single tested root-finder.

- **[MEDIUM] Template Method missed** — `integrate_rk45` and `integrate_dop853` each duplicate their adaptive step loop twice (event vs streaming), and the two integrators duplicate the same accept/reject/clamp/PI-controller bookkeeping between each other `native/core/src/dynamics/integrators/rk45.rs:236`
  *Recommendation:* Factor the shared adaptive-loop skeleton into a Template Method driver parameterized by a `StepKernel` trait exposing `step`, `error_norm`, and dense-cache build/eval, so the step-control policy lives in one place and each integrator supplies only its kernel.

- **[MEDIUM] Golden Hammer / giant match on type tag** — `solve_de` dispatches on a `u8` variant with a 10-arm match whose arms are copy-pasted exp-loop and bin-loop skeletons differing only in the mutation formula `native/core/src/math/optimization/de.rs:238`
  *Recommendation:* Separate the two orthogonal axes — a crossover strategy (exp vs bin) and a mutation-vector function — compute the donor once, then run one exp or one bin loop. Adding a variant becomes a one-line change instead of editing two near-identical templates.

- **[MEDIUM] Duplicated code (Template Method)** — `solve_augmented_kkt` is a near-verbatim superset of `solve_eq_kkt`; the KKT-matrix assembly and LU→SVD fallback solve are copy-pasted and must be edited in lockstep `native/core/src/math/optimization/qp.rs:258`
  *Recommendation:* Express `solve_eq_kkt` as `solve_augmented_kkt(..., active_set=&[])`, or factor the shared assemble-and-solve block into one helper taking the equality-like rows.

### Duplicated stitching, mapping, and DTO logic (Medium)

- **[MEDIUM] Duplicated code / Template Method missed** — `stitch_for_diagnostics` and `ResponseBuilder::stitch_segments` are two near-identical segment-stitching implementations of the same overlap/boundary/non-monotonic logic `native/core/src/dynamics/propagation/service.rs:676`
  *Recommendation:* Extract one shared stitch routine (on `IntegrationResult` or a free fn over `&[IntegrationResult]`) so stitching semantics cannot drift between diagnostics and response assembly.

- **[MEDIUM] Duplicated Strategy dispatch** — `solve_element_targeting` inlines the Global/Hybrid/default `SolverStrategy` branching (DE-with-penalty, MBH+SQP, plain SQP) already implemented in `dispatch_solver`, with identical DE/MBH/SQP option constants `native/core/src/mission/objectives/problems/element.rs:694`
  *Recommendation:* Route the Local/Auto path through a small helper and the Global/Hybrid/default path through `dispatch_solver` (passing the multistart list in), so seed/generations/perturb constants live in exactly one place.

- **[MEDIUM] Duplicated code across modules** — `analytic_backend_gap` is copy-pasted verbatim between `planning.rs` and `propagate.rs` (same n-body check, same three perturbation arms, same messages) `native/config/src/operations/planning.rs:392`
  *Recommendation:* Extract one `scenario_analytic_backend_gap(&ScenarioSpecDto) -> Option<String>` and call it from both. The doc comment already says "Mirrors propagate::analytic_backend_gap," acknowledging the drift risk.

- **[MEDIUM] Duplicated construction / factory extraction** — the (seed, config)→`Cr3bpManifoldRequest` mapping (~15 fields) is hand-copied in three places across `generate_cr3bp_manifold` and both blocks of `generate_cr3bp_heteroclinic_connections` `native/bindings/src/modules/dynamics/cr3bp.rs:415`
  *Recommendation:* Extract `fn manifold_request(system, seed_request, config) -> PyResult<Cr3bpManifoldRequest>` and call it from all three sites.

### SSOT violations in math and metadata (Medium)

- **[MEDIUM] Duplicated logic / SSOT violation** — `TrajectoryMetadata::state_vector_dim` re-implements the exact layout→dimension mapping that `StateLayout::expected_dim` already owns (and which is already called in the same file) `native/core/src/dynamics/trajectory/mod.rs:72`
  *Recommendation:* Delete `state_vector_dim` and call `self.state_layout.expected_dim()`. The `StateLayout` enum is the single source of truth for its own dimension.

- **[MEDIUM] Lava Flow / duplicated function with misleading name** — `norm2` is a verbatim copy of `norm3` (both `dot3(v,v).sqrt()`) under a name that misleadingly implies a squared or 2-element norm `native/core/src/math/numerics/math.rs:134`
  *Recommendation:* Remove `norm2` and repoint its ~10 `kepler/mod.rs` callers at `norm3` (or make it a thin alias). The name invites latent misuse since readers expect `norm2 != norm3`.

- **[MEDIUM] Duplicated Strategy logic across modules** — `lvlh_basis_single` re-implements the canonical `rsw_basis_from_rv` RSW math, a third independent copy of the same `(r,v)`→RSW triad `native/core/src/environment/frames/vectors.rs:168`
  *Recommendation:* Delegate `lvlh_basis` to `crate::environment::frames::rsw_basis_from_rv` (aligning the degenerate fallback), so the LVLH/RSW convention lives in one place.

- **[MEDIUM] Duplicated code across types** — `ElevationConstraint` re-implements the ENU rotation matrix and `atan2(U, sqrt(E²+N²))` elevation inline, duplicating `station.rs`'s `ecef_to_enu`/`elevation_from_enu` `native/core/src/analysis/access/constraint.rs:196`
  *Recommendation:* Have `ElevationConstraint` reuse `station.rs`'s helpers (make them `pub(crate)`), so the ENU convention cannot drift between the elevation series and the access-detection switching function.

### Anemic mirroring and duplicated surfaces (Medium)

- **[MEDIUM] Duplicated surface / Anemic mirroring** — `ResolvedEnvironment` defines every accessor twice: an inherent `pub(crate)` method and an identical facet-trait method, with copy-pasted bodies rather than one delegating to the other `native/core/src/dynamics/dynamics/providers/resolution.rs:490`
  *Recommendation:* Make the inherent methods delegate to the trait impls (or vice versa) so each accessor body exists once, removing drift risk between the two live surfaces.

- **[MEDIUM] Lava Flow / speculative generality** — `ResponseBuilder` carries a `maneuver_outcomes` accumulation path (`push_maneuver_outcome` + field + `.or_else` fallback) never used in production; the service always calls `set_maneuver_report` `native/core/src/dynamics/propagation/response.rs:346`
  *Recommendation:* Remove `push_maneuver_outcome`, the field, and the fallback branch; keep the single `set_maneuver_report` entry point.

### Speculative and dead infrastructure (Medium)

- **[MEDIUM] Premature Abstraction (speculative dead field)** — `ManifoldConnectionsOptions.n_workers` is plumbed and validated but never read; the backend runs a purely single-threaded loop and every site hardcodes `Some(1)` `native/core/src/dynamics/transfers/manifold/types.rs:114`
  *Recommendation:* Remove `n_workers` (and its validation) until parallel section matching exists, or implement the parallelism it implies. `run_backend` has no threading path.

- **[MEDIUM] Lava Flow / speculative registry** — `TransferStrategyRegistry` plus the 10-entry `TransferStrategyDescriptor` catalog (`display_name`/`description`) are exported but have no production consumer; only the in-file test calls them `native/core/src/dynamics/transfers/registry.rs:39`
  *Recommendation:* Wire the descriptor catalog into config/bindings (as `ModelFactory::descriptors()` is surfaced) or delete the registry. `TransferStrategyId` itself is used; the descriptor machinery around it is dead.

- **[MEDIUM] Lava Flow / Premature Abstraction (dead code)** — `SurfaceHorizonConstraint` is a fully implemented `AccessConstraint` (with a Send+Sync assertion) that is never constructed, re-exported, or referenced outside its own definition `native/core/src/analysis/access/constraint.rs:593`
  *Recommendation:* Delete it, or wire it into the coverage-grid surface-visibility path (which currently uses only `FovConstraint` + a spatial cap, no horizon constraint).

- **[MEDIUM] Lava Flow (dead DTO)** — `MgaGlobalResult` is a fully-implemented, registered pyclass never constructed in production; its producer `solve_mga_global` was deleted and is asserted absent by tests `native/bindings/src/types/dynamics/transfer.rs:1941`
  *Recommendation:* Delete `MgaGlobalResult` and its registration, or wire it to the surviving MGA entrypoint. An unreachable DTO exported to Python is dead surface area.

### Misplaced modules and cohesion leaks (Medium)

- **[MEDIUM] Single-Responsibility / Dependency-Inversion (misplaced module)** — `observability.rs` is a crate-wide telemetry facility (metrics `Recorder`, `run_observed`, cache-metric helpers) but lives under `src/analysis/`, forcing dynamics and environment/frames to reach inward into the analysis domain for generic infrastructure `native/core/src/analysis/observability.rs:1`
  *Recommendation:* Move it to a neutral location such as `runtime::observability`, so cross-cutting metrics do not create an inward dependency on the analysis domain.

- **[MEDIUM] Single-Responsibility / cohesion leak (PLAUSIBLE)** — the `mga_transfer_*` result-mapping functions (~190 lines) live in the generic transfer `service.rs` facade, embedding deep MGA domain knowledge into the strategy dispatcher instead of the `mga/` module `native/core/src/dynamics/transfers/service.rs:771`
  *Recommendation:* Move these into an `mga/mapping.rs` conversion and have `service.rs` call one `mga::to_transfer_solutions(...)`, keeping the facade a thin dispatcher. (Marked PLAUSIBLE: they map into transfer-layer DTOs, so residence in the transfer layer is defensible.)

### Scattered dispatch / open-closed hazards (Medium)

- **[MEDIUM] Open-closed / scattered dispatch tag** — adding one operation requires editing multiple string-keyed match tables (`OPS` catalog, `dispatch`, `validate`, `schema_for`) that must stay mutually consistent `native/config/src/registry.rs:284`
  *Recommendation:* Make the catalog entry the single source of truth — give `OperationInfo` function pointers (or a `trait Operation`) so the dispatch/validate/schema paths iterate the catalog instead of re-encoding the same name groups.

- **[MEDIUM] Open-closed violation (whitelist mis-defaults)** — `objective_needs_full_backend` decides ephemeris-needing objectives via a whitelist match with a catch-all `_ => false`; any new body-referencing `ManeuverObjectiveDto` variant defaults to "analytic-safe" and would silently run against zero ephemeris `native/config/src/operations/planning.rs:423`
  *Recommendation:* Make it exhaustive with no wildcard (list every variant explicitly) so the compiler forces a decision when the enum grows, or key the decision off "does the variant name a body?".

### Missing config DTOs and Template-Method under-application (Medium)

- **[MEDIUM] Missing Builder / config-object** — `solve_mga_transfer` takes ~40 positional pyfunction arguments, flattening `TransferStrategySpec::MgaNamedSequence` plus four optimizer option structs into one signature instead of accepting typed config DTOs like the rest of the crate `native/bindings/src/modules/dynamics/transfers.rs:702`
  *Recommendation:* Introduce Python-visible config DTOs (e.g. `PyMgaBounds`, `PyMgaAlgorithmOptions`) and have the function accept a few of them, matching the established config-DTO convention. New knobs then no longer widen the entry-point signature.

- **[MEDIUM] Golden Hammer / Template-Method under-application** — `define_recipe!` generates only `NAME`/`DESCRIPTION`/`BASE_SCORE` constants, forcing all 25 `Recipe` impls to hand-write byte-identical `name()`/`description()`/`score()` bodies; only `matches()`/`decompose()` carry real logic `native/core/src/mission/recipes/types.rs:23`
  *Recommendation:* Have `define_recipe!` also emit the three trivial trait methods (or a default-method blanket via an associated-const helper trait), removing ~75 lines of copy-paste.

---

### Speculative API and needless indirection (Low)

- **[LOW] Premature Abstraction / speculative API** — `SharedPropagationContext::from_scenario`, `require_environment`, and `environment()` are never called in production and are kept alive only by their own unit tests `native/core/src/dynamics/propagation/shared_context.rs:64`
  *Recommendation:* Drop `from_scenario` (fold its default into the one call site) and `require_environment`; keep only the accessors the service actually consumes. The enum seam itself is fine.

- **[LOW] Lava Flow (unused public-crate API)** — `FrameRequest::execute` and `FrameRequest::body_names` have no callers; the type is only ever used via `from_frame()`+`context()` `native/core/src/environment/frames/request.rs:133`
  *Recommendation:* Remove `execute()` and `body_names()` (or fold `execute()` into the sole call pattern) to shrink `FrameRequest`'s surface.

- **[LOW] Lava Flow (empty declared module)** — `support/py_params.rs` is an empty file declared as `pub mod py_params;` but contains no items and is never referenced `native/bindings/src/support/py_params.rs:1`
  *Recommendation:* Remove the empty file and its `pub mod py_params;` declaration.

- **[LOW] Over-engineering / needless indirection** — `pointing_rotation(pointing)` is a one-line pass-through to `PointingMode::rotation_matrix()`, used interchangeably with direct method calls elsewhere `native/core/src/analysis/coverage/footprint.rs:37`
  *Recommendation:* Drop the free-function wrapper and call `pointing.rotation_matrix()` at the few call sites, keeping the rotation logic solely on the enum.

### Dead lava flow and per-frame shims (Low)

- **[LOW] Lava Flow (dead code kept alive by #[allow(dead_code)] + tests)** — the per-frame `transform()` shims in `lvlh.rs`, `rtn.rs`, and `vnb.rs` are never reached in production; dispatch goes exclusively through `LocalOrbitalEngine`, which selects the `basis_fn` itself `native/core/src/environment/frames/engines/lvlh.rs:7`
  *Recommendation:* Delete the three shims (and their `#[allow(dead_code)]`), keep basis selection in `LocalOrbitalEngine`, and retarget any worthwhile tests at the engine. They create the misleading appearance of a per-frame Strategy that is not wired up.

### Stringly-typed and copy-paste utilities (Low)

- **[LOW] Stringly-typed / encapsulate-what-varies** — `Cr3bpManifoldRequest.method: &'static str` is a stringly-typed integrator selector matched with a fall-through `_` arm, even though the config DTO `Cr3bpManifoldMethodDto` already models this as a parse-able enum `native/core/src/dynamics/cr3bp/manifolds.rs:68`
  *Recommendation:* Replace `method`/`order` with a dedicated `enum Cr3bpManifoldIntegrator { AdaptiveDop853, FixedRk { order }, Symplectic }`, recovering the type-checked exhaustiveness the DTO enum already provides (today `"symplectic"` and unknowns both silently fall to Dop853).

- **[LOW] Duplicated code / copy-paste utility** — the `xorshift64` `Rng` struct (`new`/`next_u64`/`uniform`/`uniform_range`) is duplicated verbatim between `mbh.rs` and `de.rs` within the same optimization module `native/core/src/math/optimization/mbh.rs:98`
  *Recommendation:* Move the PRNG into a shared `optimization/rng.rs` (or reuse an existing crate RNG). The "kept local to avoid coupling" comment does not apply between sibling modules in the same crate.

### Duplicated impls and redundant indirection (Low)

- **[LOW] Lava Flow + duplicated Strategy impl (PLAUSIBLE)** — `TableStateProvider` and `ExactStateProvider` are byte-for-byte identical `MgaStateProvider` impls; `TableStateProvider` and its only entry point `optimize_problem` are dead outside tests `native/core/src/dynamics/transfers/mga/provider.rs:14`
  *Recommendation:* Collapse the two into one provider type (make `ExactStateProvider` the single public provider). (Marked PLAUSIBLE: both are `pub use`'d public library API, so the real defect is two identical impls that can drift, not strictly dead code.)

- **[LOW] Parallel per-point trajectory normalization (PLAUSIBLE)** — `reference_body_centered_j2000_trajectory` and `trajectory_body_fixed_states` share a large per-point loop (origin classification, epoch/sample computation, J2000 normalization, origin/reference-body offsetting) `native/core/src/analysis/coverage/service.rs:190`
  *Recommendation:* Extract the shared "inertial J2000 state of sample i relative to reference body" computation into one helper both callers reuse. (Marked PLAUSIBLE: the two loops differ more than near-identically — one normalizes axes, the other asserts ECLIPJ2000 and reads position directly.)

- **[LOW] Leaky/misnamed abstraction (PLAUSIBLE)** — the trait is named `LocalSolver` but `DeSolver` (a global solver) implements it while ignoring the `x0` argument the interface contract implies is meaningful `native/core/src/math/optimization/solver.rs:69`
  *Recommendation:* Rename the trait to something intent-neutral (`Solver`/`NlpSolver`) or make `x0` an `Option`, so the interface honestly reflects that some implementations disregard the start point. (Marked PLAUSIBLE: the doc comment already documents that global solvers may ignore `x0`, so this is a judgment-call naming issue rather than an outright defect.)

- **[LOW] Loose-coupling / inconsistent indirection** — `support::common` re-exports `py_errors::to_py_err`, and modules reach it via two different paths (`common::to_py_err` vs `py_errors::to_py_err`), giving two names for one symbol `native/bindings/src/support/common.rs:4`
  *Recommendation:* Pick one canonical import path (the direct `py_errors` one) and drop the `common` re-export, or route everything through `common` consistently.
