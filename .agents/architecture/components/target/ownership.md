# Ownership Appendix

Classifies every module in the repo as **targeted** (has a target doc),
**frozen** (no changes in this refactoring), or **exempt** (out of scope).

This is the single source of truth for boundary ownership. If a module is
not listed, it is frozen by default.

---

## Targeted (changes prescribed by a target doc)

| Module path | Target doc | Change type |
|-------------|-----------|-------------|
| `native/core/src/dynamics/dynamics/mod.rs` | trait-contracts.md §1-2 | Add `model_spec()`, `TimeReversal<M>` |
| `native/core/src/dynamics/dynamics/providers/` | trait-contracts.md §3, environment.md | Facet traits, validation extraction, EGM resolver |
| `native/core/src/dynamics/propagation/service.rs` | propagation.md | FiniteBurnExecutor, EventDispatcher, ResponseBuilder extraction |
| `native/core/src/dynamics/maneuvers/event_conditions.rs` | maneuver.md, cleanup.md §2 | EventCondition match extraction |
| `native/core/src/dynamics/dynamics/perturbations/drag.rs` | perturbations.md §1 | Duplication elimination |
| `native/core/src/dynamics/dynamics/perturbations/gravity.rs` | perturbations.md §1b | Duplication elimination |
| `native/core/src/dynamics/dynamics/perturbations/build.rs` | perturbations.md §2-3, trait-contracts.md §3 | PerturbationProviders, facet adoption |
| `native/core/src/dynamics/dynamics/perturbations/registry.rs` | perturbations.md §3, trait-contracts.md §3 | Config type refinement, facet adoption |
| `native/core/src/dynamics/dynamics/perturbations/srp.rs` | perturbations.md §3, trait-contracts.md §3 | Config type refinement, facet adoption |
| `native/core/src/dynamics/dynamics/perturbations/gravity_egm2008.rs` | perturbations.md §3, trait-contracts.md §3 | Config type refinement, facet adoption |
| `native/core/src/dynamics/cr3bp/manifolds.rs` | trait-contracts.md §2, cr3bp.md | Replace TimeReversedCr3bp |
| `native/core/src/dynamics/center_manifold/map.rs` | cr3bp.md | Parameter bundling |
| `native/core/src/dynamics/center_manifold/types.rs` | cleanup.md §2 | CenterSectionCoord match extraction |
| `native/core/src/dynamics/trajectory/mod.rs` | trajectory.md | TrajectoryMetadata enrichment |
| `native/core/src/dynamics/transfers/kepler/` | transfers.md | OrbitalElements struct, constants |
| `native/core/src/dynamics/transfers/lambert/` | transfers.md | LambertSolver trait |
| `native/core/src/dynamics/transfers/mga/provider.rs` | transfers.md | ExactStateProvider SRP split |
| `native/core/src/dynamics/transfers/tisserand/` | transfers.md, cleanup.md §3 | Named constants |
| `native/core/src/dynamics/hamiltonian/recurrences.rs` | hamiltonian.md | T/R/A polynomial builders |
| `native/core/src/dynamics/hamiltonian/assembly.rs` | hamiltonian.md | Hamiltonian assembly |
| `native/core/src/dynamics/hamiltonian/shared.rs` | hamiltonian.md | Shared term-selection function |
| `native/core/src/dynamics/hamiltonian/center.rs` | hamiltonian.md | Shared term-selection function |
| `native/core/src/dynamics/hamiltonian/normal.rs` | hamiltonian.md | Shared term-selection function |
| `native/core/src/environment/frames/engines/mod.rs` | frames.md, trait-contracts.md §4 | FrameEngine registry |
| `native/core/src/environment/frames/service.rs` | frames.md, trait-contracts.md §4 | Runtime dispatch through FrameEngine registry |
| `native/core/src/environment/frames/types.rs` | frames.md §2 | FrameContext decomposition |
| `native/core/src/environment/atmosphere/nrlmsis21/state.rs` | cleanup.md §6 | MsisState decomposition |
| `native/core/src/environment/atmosphere/nrlmsis21/calc.rs` | cleanup.md §6 | Update field access for MsisState sub-structs, MsisCalcCache methods |
| `native/core/src/environment/atmosphere/nrlmsis21/gfn.rs` | cleanup.md §6 | Update field access for MsisState sub-structs |
| `native/core/src/environment/atmosphere/nrlmsis21/dfn.rs` | cleanup.md §6 | Update field access for MsisState sub-structs |
| `native/core/src/environment/atmosphere/nrlmsis21/tfn.rs` | cleanup.md §6 | Update field access for MsisState sub-structs |
| `native/core/src/environment/atmosphere/nrlmsis21/api.rs` | cleanup.md §6 | Update field access for MsisState sub-structs |
| `native/core/src/mission/recipes/registry.rs` | recipes.md §1 | Self-registration pattern |
| `native/core/src/mission/recipes/types.rs` | recipes.md §2 | define_recipe! macro |
| `native/core/src/mission/objectives/types.rs` | planning.md §2 | Arc<dyn EnvironmentQuery> field |
| `native/core/src/mission/objectives/service.rs` | planning.md §1 | Facet adoption |
| `native/core/src/analysis/access/service.rs` | analysis.md §1, spacecraft.md | Facet adoption, wrapper cleanup |
| `native/core/src/analysis/access/grid.rs` | analysis.md §4 | Access-primitive coverage grid hot path |
| `native/core/src/analysis/coverage/grid.rs` | analysis.md §4 | Explicit body-fixed coverage grid path |
| `native/core/src/analysis/coverage/mod.rs` | analysis.md §4 | Coverage module export boundary |
| `native/core/src/analysis/coverage/service.rs` | analysis.md §2, §4 | Facet adoption, coverage-grid frame normalization |
| `native/core/src/math/numerics/math.rs` | analysis.md §4 | Domain-free matrix helper for analysis hot path |
| `native/core/src/dynamics/transfers/scan.rs` | trait-contracts.md §3 | Facet adoption |
| `native/core/src/dynamics/transfers/service.rs` | trait-contracts.md §3 | Facet adoption |
| `native/core/src/dynamics/dynamics/request.rs` | trait-contracts.md §3 | Facet adoption (DynamicsQuery) |
| `native/core/src/dynamics/dynamics/service.rs` | trait-contracts.md §3 | Facet adoption (DynamicsQuery) |
| `native/core/src/dynamics/propagation/shared_context.rs` | trait-contracts.md §3 | Facet adoption (EnvironmentQuery) |
| `native/core/src/mission/objectives/planner.rs` | trait-contracts.md §3, planning.md | Facet adoption |
| `native/core/src/mission/objectives/problems/transfer/mod.rs` | trait-contracts.md §3, planning.md | Facet adoption |
| `native/core/src/environment/frames/request.rs` | frames.md §2 | FrameContext construction site |
| `native/core/src/environment/frames/batch.rs` | frames.md §2 | FrameContext construction site |
| `native/core/src/environment/frames/vectors.rs` | frames.md §2 | FrameContext construction site (line 290) |
| `native/core/src/environment/frames/engines/sun_inertial.rs` | frames.md §1 | Add FrameEngine impl |
| `native/core/src/environment/frames/engines/body_inertial.rs` | frames.md §1 | Add FrameEngine impl |
| `native/core/src/environment/frames/engines/cr3bp_rotating.rs` | frames.md §1 | Add FrameEngine impl |
| `native/core/src/environment/frames/engines/body_orbital_rotating.rs` | frames.md §1 | Add FrameEngine impl |
| `native/core/src/environment/frames/engines/body_fixed_rotating.rs` | frames.md §1 | Add FrameEngine impl |
| `native/core/src/environment/frames/engines/local_orbital.rs` | frames.md §1 | Add FrameEngine impl |
| `native/core/src/environment/frames/engines/lvlh.rs` | frames.md §1 | Local-orbital axis helper |
| `native/core/src/environment/frames/engines/rtn.rs` | frames.md §1 | Local-orbital axis helper |
| `native/core/src/environment/frames/engines/vnb.rs` | frames.md §1 | Local-orbital axis helper |
| `native/core/src/mission/recipes/body.rs` | recipes.md §1 | Add register() function |
| `native/core/src/mission/recipes/element.rs` | recipes.md §1 | Add register() function |
| `native/core/src/mission/recipes/transfer.rs` | recipes.md §1 | Add register() function |
| `native/core/src/mission/recipes/escape_capture.rs` | recipes.md §1 | Add register() function |
| `native/core/src/mission/recipes/wait.rs` | recipes.md §1 | Add register() function |
| `native/core/src/mission/recipes/composite.rs` | recipes.md §1 | Add register() function |
| `native/core/src/math/jit/vm.rs` | cleanup.md §4 | Stack bounds check |
| `native/core/src/math/numerics/mod.rs` | cleanup.md §2 | amsterdam_try dedup |
| `native/bindings/src/support/py_arrays.rs` | cleanup.md §5 | Centralized array parsing |
| `native/bindings/src/modules/dynamics/transfers.rs` | cleanup.md §5-7 | Array parsing delegation, naming |
| `native/bindings/src/modules/analysis/coverage.rs` | cleanup.md §5 | Array parsing delegation |
| `native/bindings/src/modules/environment/frame_input.rs` | cleanup.md §5 | Array parsing delegation |
| `native/bindings/src/modules/environment/vectors.rs` | cleanup.md §5 | Array parsing delegation |
| `native/bindings/src/types/dynamics/trajectory.rs` | cleanup.md §5, §7 | Inline array validation → py_arrays, rename `from_core_public` → `from_core` |
| `native/bindings/src/types/mission/spacecraft.rs` | cleanup.md §7 | Conversion method naming |
| `native/bindings/src/types/dynamics/propagation_request.rs` | cleanup.md §7 | Rename `to_core_request` → `to_core` |
| `native/bindings/src/types/mission/scenario_spec.rs` | cleanup.md §7 | Rename `to_core_scenario` → `to_core` |
| `native/bindings/src/modules/dynamics/propagation.rs` | cleanup.md §5, §7 | Inline array validation → py_arrays, rename call sites |
| `native/bindings/src/modules/mission/objectives.rs` | cleanup.md §7 | Update call sites for renamed methods |
| `native/bindings/src/modules/analysis/access.rs` | cleanup.md §7 | Update call sites for renamed methods |
| `native/bindings/src/modules/analysis/groundtrack.rs` | cleanup.md §7 | Update call sites for renamed methods |
| `native/core/src/dynamics/dynamics/two_body.rs` | trait-contracts.md §1 | Add model_spec() impl (Phase 2) |
| `native/core/src/dynamics/dynamics/n_body.rs` | trait-contracts.md §1 | Add model_spec() impl (Phase 2) |
| `native/core/src/dynamics/dynamics/hamiltonian.rs` | trait-contracts.md §1 | Add model_spec() impl (Phase 2) |
| `native/core/src/dynamics/dynamics/cr3bp.rs` | trait-contracts.md §1 | Add model_spec() impl (Phase 2) |
| `native/core/src/dynamics/propagation/mod.rs` | propagation.md §1-3 | Add `mod finite_burn; mod event_dispatch; mod response;` |
| `native/core/src/dynamics/hamiltonian/mod.rs` | hamiltonian.md | Add `mod recurrences; mod assembly;`, tolerance constants |
| `native/core/src/dynamics/correctors/types.rs` | cleanup.md §3 | Extract ARMIJO_C1, ARMIJO_SHRINK constants |
| `native/core/src/dynamics/continuation/types.rs` | cleanup.md §1 | ContinuationPoint/ContinuationResult enrichment |
| `native/core/src/math/linalg/mod.rs` | cleanup.md §1 | EigenResult enrichment |
| `native/core/src/dynamics/transfers/mga/mod.rs` | transfers.md | Add `mod custom_target;` declaration |
| `native/core/src/dynamics/transfers/mga/results.rs` | cleanup.md §1 | MgaResult/MgaLegResult/MgaFlybyResult enrichment |
| `native/core/src/dynamics/transfers/tisserand/types.rs` | cleanup.md §1 | TisserandBodySpec enrichment |

## New Files Created

| Module path | Target doc | Purpose |
|-------------|-----------|---------|
| `native/core/src/dynamics/propagation/finite_burn.rs` | propagation.md §1 | FiniteBurnExecutor |
| `native/core/src/dynamics/propagation/event_dispatch.rs` | propagation.md §2 | EventDispatcher |
| `native/core/src/dynamics/propagation/response.rs` | propagation.md §3 | ResponseBuilder |
| `native/core/src/dynamics/hamiltonian/recurrences.rs` | hamiltonian.md | T/R/A polynomial builders |
| `native/core/src/dynamics/hamiltonian/assembly.rs` | hamiltonian.md | Hamiltonian assembly |
| `native/core/src/dynamics/transfers/mga/custom_target.rs` | transfers.md | CustomTargetStateAdapter |
| `native/core/src/dynamics/dynamics/providers/validation.rs` | environment.md §2 | Extracted validators |
| `native/core/src/environment/gravity/path_resolver.rs` | environment.md §3 | Gravity coeff path resolver (already compliant) |
| `native/core/src/dynamics/hamiltonian/shared.rs` | hamiltonian.md | Shared term-selection function |
| `native/core/src/environment/frames/engines/interpolation.rs` | frames.md §3 | Shared bracket/lerp helpers |
| `native/core/src/analysis/coverage/scan.rs` | analysis.md §4 | Shared coverage grid scan helpers |

## Frozen (no changes)

These modules are stable and must not be modified in this refactoring:

| Module path | Reason |
|-------------|--------|
| `native/core/src/mission/scenario.rs` | scenario.md: no structural changes |
| `native/core/src/mission/spacecraft.rs` | spacecraft.md: no structural changes |
| `native/core/src/mission/constellation/` | Out of scope for trait migration |
| `native/core/src/runtime/state_layout.rs` | Enum definition is stable |
| `native/core/src/runtime/validation.rs` | Validated<T> pattern is stable |
| `native/core/src/runtime/units.rs` | Newtype wrappers are stable |
| `native/core/src/runtime/errors.rs` | Error types are stable |
| `native/core/src/dynamics/correctors/` (except `types.rs`) | Uses concrete Cr3bp intentionally; `types.rs` is targeted for constant extraction |
| `native/core/src/dynamics/continuation/` (except `types.rs`) | Uses concrete CorrectionService; `types.rs` is targeted for enrichment |
| `native/core/src/dynamics/poincare/` | Internal leaf module |
| `native/core/src/dynamics/gve/` | Internal leaf module |
| `native/core/src/dynamics/events/` | Internal leaf module |
| `native/core/src/dynamics/integrators/` | Internal leaf module |
| `native/core/src/environment/bodies/` | Body registry is stable |
| `native/core/src/environment/coordinates/` | Pure math is stable |
| `native/core/src/environment/spice/` | SPICE backend is stable |
| `native/core/src/math/linalg/` (except `mod.rs`) | Internal leaf module; `mod.rs` is targeted for EigenResult enrichment |
| `native/core/src/math/polynomial/` | Internal leaf module |
| `native/core/src/math/optimization/` | Internal leaf module |
| `native/bindings/src/modules/mission/constellation.rs` | Out of scope |
| `native/bindings/src/lib.rs` | Module registration is stable |
| `python/src/leibniz/api/mission/constellation.py` | Out of scope |
| `python/src/leibniz/api/dynamics/elements.py` | Python types are stable |

## Migration Ordering

Cross-doc dependency DAG. Arrows mean "must complete before."
Independent groups can be parallelized.

```
Phase 0 — Independent (no cross-doc dependencies):
  ├── cleanup.md §2 (match extraction: EventCondition, CenterSectionCoord, amsterdam_try)
  ├── cleanup.md §3 (magic constants: all 6 module targets)
  ├── cleanup.md §4 (JIT VM safety)
  ├── cleanup.md §5 (bindings array parsing)
  ├── cleanup.md §6 (NRLMSIS decomposition)
  ├── cleanup.md §7 (bindings naming)
  ├── hamiltonian.md (recurrences.rs + assembly.rs split, term-selection dedup, tolerances)
  ├── transfers.md §1-4 (OrbitalElements, LambertSolver, ExactStateProvider, Tisserand)
  ├── cr3bp.md §2-3 (CenterSectionCoord extraction, parameter bundling)
  ├── frames.md §2-3 (FrameContext decomposition, interpolation helpers)
  ├── recipes.md §1-3 (self-registration, define_recipe!, decompose)
  ├── environment.md §2-3 (validation extraction, gravity coeff resolver — §3 already compliant)
  └── propagation.md §1-3 (FiniteBurnExecutor, EventDispatcher, ResponseBuilder)

Phase 1 — Trait definitions (trait-contracts.md §1-4):
  Additive only (no existing code changes). Can run in parallel with Phase 0.

Phase 2 — Trait implementations (trait-contracts.md Phase 2):
  Depends on: Phase 1

Phase 3 — Consumer migration (trait-contracts.md Phase 3):
  Depends on: Phase 2
  Steps 8-14 are independent of each other (parallelizable).
  ├── perturbations.md §2-3 (PerturbationProviders, config refinement)
  ├── analysis.md §1-2, §4 (access/coverage facet adoption and grid hot path)
  ├── planning.md §1-2 (objectives facet adoption, Arc<dyn> field)
  ├── maneuver.md §1 (EventCondition facet adoption)
  └── cleanup.md §1 (anemic enrichment — independent of facet migration)

Phase 4 — Cleanup / replacement finalization (trait-contracts.md Phase 4):
  Depends on: Phase 3
  ├── cr3bp.md §1 (TimeReversal replaces TimeReversedCr3bp)
  ├── trait-contracts.md §1 final (replace registered_model_spec downcast chain)
  ├── frames.md §1 (FrameEngine registry replaces match)
  └── spacecraft.md (wrapper cleanup — after analysis.md facet adoption)
```

An implementer starting the full migration should:
1. Begin Phase 0 and Phase 1 in parallel
2. After Phase 1, proceed to Phase 2 (additive impls)
3. After Phase 2, proceed to Phase 3 (consumer migration, parallelizable)
4. After Phase 3, proceed to Phase 4 (cleanup/replacement)

Each phase is independently revertible per the rollback rule in
trait-contracts.md.

## Exempt (construction/resolution/validation sites)

These files construct or validate `ResolvedEnvironment` and are exempt from
the consumer facet migration. They may reference the concrete type:

- `native/core/src/dynamics/dynamics/providers/resolution.rs`
- `native/core/src/dynamics/dynamics/providers/validation.rs`
- `native/core/src/dynamics/dynamics/providers/mod.rs`
- `native/core/src/runtime/context.rs`
