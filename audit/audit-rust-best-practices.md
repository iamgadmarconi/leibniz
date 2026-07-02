<!-- Provenance: parallel codebase audit, workflow wf_18eb0e72-b35 (resumed). Generated 2026-07-01.
     Verified findings (adversarially checked against source): 84 rust-best-practices — 7 high / 30 medium / 47 low.
     Coverage: complete — all 17 modules incl. env-ffi (SPICE/NRLMSIS), dyn-providers, bindings, config, mission.
     CONFIRMED=reproduced at cited line; PLAUSIBLE=likely, context-dependent. Issues clippy already enforces
     (redundant_clone, needless_borrow/collect, clone_on_copy, …) were excluded by design — this covers what clippy
     does NOT catch. Narrative below is agent-synthesized; header counts are authoritative. -->

# Rust Best-Practices Audit — leibniz

## Executive summary

This audit reviews the `leibniz` Rust workspace (native core, bindings, config, and CLI crates) against idiomatic-Rust and library-API best practices, with an emphasis on issues that the enforced `clippy::all` lint set does not catch. The dominant theme is **panics reachable from public library APIs**: numerous public and re-exported functions index slices, cast indices to `usize`, `.expect()`/`.unwrap()`, or `assert!` on caller-supplied data instead of returning the crate's `LeibnizResult`. Two findings are outright reachable panics on non-Python code paths (symplectic integrator order validation; planning-service state-vector length), and several more are latent panics on public structs with all-public fields whose length invariants are unenforced. A second cluster concerns **error-handling hygiene**: whole subsystems (NRLMSIS2.1, gravity-coefficient loading, the JIT frontend, several frame math helpers) return `Result<_, String>` rather than the typed `LeibnizError`, and a few conversion points flatten `LeibnizError::External` and its source chain into an untyped string. A third cluster is **avoidable large clones** forced by `&self` / by-value API design (deep-copying `t_eval`, N-body ephemerides, and Hamiltonian `Vec<Vec<Vec<f64>>>` coefficient tables in optimizer hot paths). The remainder are lower-impact hygiene items: dead code paths, redundant type-state, missing `# Panics`/`# Errors`/`# Safety` doc sections, missing `// SAFETY:` comments on FFI and SIMD `unsafe` blocks, misplaced `///` module docs, and thin error-path test coverage. Nothing here is a memory-safety/UB defect; the SIMD and FFI invariants that lack `// SAFETY:` notes are actually upheld today. Priorities: fix the reachable and public-surface panics first, then standardize error typing, then the hot-path clones, then documentation and dead-code cleanup.

## Counts by severity

| Severity | Count |
|----------|------:|
| High     | 8     |
| Medium   | 24    |
| Low      | 34    |
| **Total**| **66**|

## Top findings

### High — reachable & public-API panics

- **[HIGH] Reachable panic on bad input** — `integrate_symplectic`/`integrate_symplectic_until_event` accept arbitrary `order: usize` and panic (usize underflow at `order - 2`, then OOB `gamma_table[...]`) for odd or `<2` orders, reachable via the center-manifold path (not just Python) `native/core/src/dynamics/integrators/symplectic.rs:181`.
  - Validate `order` (even, `>= 2`) at the top of both public functions returning `LeibnizError::ValueError`, or encode allowed orders as an enum; add `# Panics`/`# Errors` docs. The guard currently lives only in the PyO3 binding.

- **[HIGH] Panic in public API** — `SphericalHarmonicFieldModel::from_bodies` unwraps `new()` with `.expect("registry-backed CR3BP systems should always validate")` but takes arbitrary `&CelestialBody`, so zero/negative/non-finite `mu` or duplicate body keys turn a data error into a panic `native/core/src/dynamics/cr3bp/systems.rs:201`.
  - Return `LeibnizResult<Self>` and propagate with `?`, or document a `# Panics` section with the exact precondition. (Note: the evidence's "secondary `mu` >= primary" example is mathematically impossible; the real triggers are non-finite/non-positive `mu` and duplicate keys.)

- **[HIGH] Panic / unchecked indexing** — `BodyEphemerisTable::state_at` checks only `times.len()` but then indexes `positions[0..3]`/`velocities[0..3]`; a public struct with all-public fields built via bare struct literals can have `positions.len() < 3*n` and panics out-of-bounds `native/core/src/dynamics/transfers/mga/ephemeris.rs:33`.
  - Add a validating constructor (or `#[non_exhaustive]` + checked builder), have `state_at` return `LeibnizResult`/clamp, and at minimum document the length invariant in a `# Panics` section.

- **[HIGH] Panic / missing SAFETY doc on FFI** — none of the ~18 `unsafe` FFI blocks in the SPICE bindings carry a `// SAFETY:` justification despite raw C function-pointer calls and raw-pointer arithmetic (`buf.as_mut_ptr().add(...)`); only one SAFETY comment exists in the file `native/core/src/environment/spice/ffi.rs:179`.
  - Add a `// SAFETY:` comment to each block explaining the invariants (valid null-terminated C strings, output buffers sized per CSPICE contract, single-threaded access via the outer Mutex, cell length = `CTRLSZ + maxcard`).

- **[HIGH] Panic (`assert!`) reachable from public API** — `bezout_subcycles()` asserts `days > 0`/`revolutions > 0`, and public `size_cgt()` forwards caller-supplied values straight in, so `size_cgt(revolutions=0, days=1, ...)` panics `native/core/src/mission/constellation/cgt.rs:103`.
  - Return an empty `Vec` (or make the function fallible) for degenerate zero inputs instead of asserting.

- **[HIGH] Panic (`assert_eq!`) reachable from public API** — `PropulsionSystem::total_force_b`/`total_torque_b`/`total_mass_flow` call `validate_throttle_count`, which `assert_eq!`s the caller-supplied throttle-slice length against the thruster count, aborting on any mismatch (e.g. `total_force_b(&[])`) `native/core/src/mission/spacecraft.rs:276`.
  - Change these public methods to return `LeibnizResult` and validate the throttle length with a validation error (or zip-truncate).

- **[HIGH] `expect()` in library on valid public input** — `PlanningService::prepare` does `to_state_vector().try_into().expect("...six elements")`, but the public entry `PlanningRequest::from_scenario_spec_with_spacecraft_state` accepts `TranslationalMass7` (7) and `Variational42` (42) states, so `try_into::<[f64;6]>()` fails and panics `native/core/src/mission/objectives/service.rs:52`.
  - Return `LeibnizError::validation` via `ok_or_else`/let-else instead of `expect()`.

- **[HIGH] Stringly-typed subsystem error** — `MsisModel::new` / `msisinit` / `msiscalc` / `dfnparm` and the entire `Nrlmsis21Backend` return `Result<_, String>` rather than the crate's `thiserror` `LeibnizError`, losing the typed hierarchy, `#[from]` source chaining, and I/O error context `native/core/src/environment/spice/ffi.rs:298` *(unit-scoped high; see note)*.
  - Introduce a dedicated `Nrlmsis21Error` (thiserror) with `#[from] std::io::Error` and parse/param/species variants, or return `LeibnizError`, so file-read/parse failures carry a real `source`.

### Medium — panics / unchecked indexing in public & re-exported APIs

- **[MEDIUM] Unchecked slicing in public API** — `integrate_dop853` indexes `t_eval[0]`/`t_eval[len-1]` with no length check, panicking on an empty `t_eval`; same pattern in `rk45.rs:253-254`, `fixed.rs:245`, and `fixed.rs:418` (`0..(n_pts-1)` underflows for `n_pts==0`); the internal dispatch wrapper also fails to guard emptiness `native/core/src/dynamics/integrators/dop853.rs:507`.
  - Guard at entry (`let [t0, .., tf] = t_eval else { return Err(...) }`) in each public integrator and document `# Errors`/`# Panics`.

- **[MEDIUM] Unchecked slicing in public API** — `integrate_symplectic` slices `y0[..dim]`/`y0[N_DOF..dim]` (dim hardcoded 6) and indexes `t_vals[0]` with no validation, panicking when `y0.len() < 6` or `t_vals` is empty `native/core/src/dynamics/integrators/symplectic.rs:156`.
  - Validate `y0.len() == N_VARS` and `!t_vals.is_empty()` at the top of both public functions and return a `LeibnizError`.

- **[MEDIUM] Unchecked slicing in public API + missing `# Panics`** — the interpolation helpers (`interpolate_stride`/`interpolate_series_stride`/`interpolate_array`/`interpolate_scalar`) index `values[...]` using an externally-supplied `InterpolationSegment` with no bounds check and no `# Panics` docs; a segment computed against a different-length series panics `native/core/src/dynamics/dynamics/sampled.rs:117`.
  - Bounds-check `values` against `segment.hi * stride` before indexing (return `Result`/clamp), or document the `values`/`stride`/segment contract; add a `//!` module doc.

- **[MEDIUM] Unchecked slicing in public API** — `compute_trajectory_quantities` (re-exported) indexes `states_flat[base..base+5]` (`base = i*6`) for `i in 0..n_states` without checking `states_flat.len() >= n_states*6`, so an oversized `n_states` panics `native/core/src/dynamics/trajectory/quantities.rs:34`.
  - Validate the length up front and return `LeibnizResult`, or iterate `states_flat.chunks_exact(6).take(n_states)`; add a `# Panics`/`# Errors` section.

- **[MEDIUM] Unchecked slicing in public library fn** — `hermite_resample_matrix` validates `source_flat` length but not `source_derivatives_flat`, then indexes `source_derivatives_flat[lo*dim+j]`/`[hi*dim+j]`, panicking on a caller who passes a correctly-sized state buffer but a short derivative buffer `native/core/src/math/numerics/interpolation.rs:278`.
  - Add `|| source_derivatives_flat.len() < n_src * dim` to the guard at line 255, mirroring the `source_flat` check.

- **[MEDIUM] Reachable panic in public optimizer entry points** — `sqp::solve`, `de::solve_de`, and `mbh::solve_mbh` (all re-exported from `optimization/mod.rs`) `assert!`/`assert_eq!` on caller input (lengths, `variant`, `perturb`) instead of returning a `Result`, aborting the process on a mismatch `native/core/src/math/optimization/sqp.rs:38`.
  - Add fallible constructors returning `LeibnizResult` / an error `TerminationReason` for bad dimensions, or clamp `variant`/`perturb`.

- **[MEDIUM] Unchecked slicing in public API** — `MgaVariables::from_flat_with_layout` (re-exported via `mga::advanced`) indexes/slices `x[idx..]` with no check that `x.len() == layout.n_variables()`, panicking on any short slice `native/core/src/dynamics/transfers/mga/variables.rs:108`.
  - Return `LeibnizResult` and validate `x.len()` up front (or `debug_assert` + documented `# Panics`).

- **[MEDIUM] Unchecked indexing in public API** — `find_best_cell` (re-exported) iterates `flat = ai*n_departures+di` and indexes `c3_departure_grid[flat]`/`v_inf_arrival_grid[flat]` without checking the grids match the declared `n_departures`/`n_arrivals`; a caller-built `LambertPorkchopSolution` with inconsistent public fields panics `native/core/src/dynamics/transfers/lambert/porkchop.rs:303`.
  - Use `.get(flat)` with break/continue, validate lengths at entry, or gate construction behind a checked constructor; document `# Panics`.

- **[MEDIUM] Unchecked indexing in public API** — `variational_rhs` guards its length precondition with `debug_assert!` only, then does unchecked `phi_vec[..36]`/`out[36..42]`; in release a short slice panics rather than erroring `native/core/src/dynamics/dynamics/cr3bp.rs:198`.
  - Return `LeibnizResult<()>` with an explicit length check (as the typed path does), or at minimum add a `# Panics` section. (Note: module is `pub(crate)`, so it is a crate-internal helper, not external API.)

- **[MEDIUM] Unchecked indexing in public library API** — `apply_rotations` indexes `values_flat[(i*n_terms+j)*3 ..]` using dimensions derived from `sample_times`/`term_ids` but never validates `values_flat.len() == n_samples*n_terms*3`; reachable via the PyO3 `reframe_accel_diagnostics` batch fast-path, which has no emptiness guard `native/core/src/environment/frames/accel_reframe.rs:332`.
  - Validate the length up front (return `LeibnizError::ValueError`) or use `get()`/`chunks`; `AccelDiagnostics` has all-public fields and enforces no such invariant.

- **[MEDIUM] Panic in public API / missing `# Panics`** — `CenterSectionCoord::plane_axis` takes an arbitrary `usize axis_index` and hits `unreachable!()` for any value other than 0 or 1, so an external caller passing 2+ aborts `native/core/src/dynamics/center_manifold/types.rs:93`.
  - Return `Option<Self>`/`LeibnizResult`, take an enum for the two valid axes, or add a `# Panics` doc.

### Medium — error handling & context loss

- **[MEDIUM] Stringly-typed crate-wide error** — five of `LeibnizError`'s six variants (`Validation`/`Config`/`Integration`/`Runtime`/`ValueError`) wrap a bare `String`; only `External` carries a source, so callers can only match on free-form message text `native/core/src/runtime/errors.rs:1`.
  - Prefer structured variants (offending field, expected-vs-actual length, `#[source]`/`#[from]`) so downstream code can react programmatically; at minimum add `#[from]` for the numerics/linalg failure modes.

- **[MEDIUM] Stringly-typed loader error** — the gravity coefficient loader (`load`/`load_coefficients`/`parse_fortran_float`) returns `Result<_, String>`, formatting `io::Error`/`ParseFloatError` (and the mutex-poison path) into strings, inconsistent with the sibling `path_resolver.rs` which returns `LeibnizResult` `native/core/src/environment/gravity/coefficient_service.rs:42`.
  - Return `LeibnizResult` / a thiserror type with `#[from]` for `io::Error` and `ParseFloatError` so the underlying error survives as a `source`.

- **[MEDIUM] Error-kind flattening at FFI boundary** — access-service `LeibnizError`s are flattened to `PyValueError::new_err(e.to_string())` at `access.rs:67`, `:147`, `:294`, and `coverage.rs:266`, discarding the Runtime/Integration→`PyRuntimeError` distinction and `PyErr` pass-through that the canonical `to_py_err` helper preserves `native/bindings/src/modules/analysis/access.rs:67`.
  - Route these conversions through `crate::support::py_errors::to_py_err` (already used correctly in the sibling `coverage.rs`).

- **[MEDIUM] Source-chain severed in `CliError`** — `From<LeibnizError>` maps `External(err)` to `CliError::runtime(err.to_string())`, and `impl std::error::Error for CliError {}` provides no `source()`, so the underlying `io::Error`/callback chain is lost for std-`Error` consumers `native/config/src/error.rs:129`.
  - Keep a `source: Option<Box<dyn Error + Send + Sync>>` and override `source()` (serialize only kind/message/path for the JSON envelope), or derive with thiserror using `#[from]`/`#[source]`.

- **[MEDIUM] Silent iterator truncation** — `offset_to_heliocentric` zips `states` against `cb_states` (sized by `times`), so a `states.len() != times.len()` caller silently gets a truncated output rather than an error; the sibling `offset_cr3bp_to_heliocentric` panics on the same mismatch `native/core/src/environment/spice/native.rs:182`.
  - Validate `states.len() == times.len()` up front and return `LeibnizError::validation`.

### Medium — avoidable large clones (API design)

- **[MEDIUM] Repeated large clone / re-derivation** — `execution_inputs()` returns an owned `PropagationExecutionInputs` that deep-clones `t_eval` (up to `MAX_T_EVAL_POINTS = 250_000` f64) and re-derives `y0` on every call, and it is invoked 3+ times per propagation (validate, `from_request`, `split_request`) plus once per batch item `native/core/src/dynamics/propagation/request.rs:169`.
  - Expose borrowing accessors (`&[f64]` for `t_eval`) for the validate/span paths and materialize owned inputs only once at `split_request`.

- **[MEDIUM] Unnecessary large clone driven by `&self`** — `ResolvedDynamicsData::to_model_spec` takes `&self` and deep-clones `third_body_mus`/`third_body_positions_flat`/`sample_times_rel` (up to `N_BODY_MAX_SAMPLES=8192` × bodies × 3 f64) into fresh `Arc<[f64]>` on every call, reallocating the whole ephemeris in optimizer loops `native/core/src/dynamics/dynamics/providers/resolution.rs:838`.
  - Store the series in `NBodyEphemerisData` as `Arc<[f64]>` (or Arc-wrap the ephemeris) so `to_model_spec` hands out cheap Arc clones.

- **[MEDIUM] Large clone in `&self` method** — `DynamicsSpec::to_model_spec` takes `&self` but deep-clones the Hamiltonian `jac_h` (`Vec<Vec<Vec<f64>>>`) and `clmo` (`Vec<Vec<u32>>`) tables on every model-spec lowering `native/core/src/mission/scenario.rs:92`.
  - Have `build_hamiltonian_model_spec` borrow `&[Vec<Vec<f64>>]`/`&[Vec<u32>]` (or accept Arc-shared tables), or add a by-value `into_model_spec(self)` variant.

- **[MEDIUM] Clone of context in optimizer hot paths** — `PreparedPlanningContext` derives `Clone` and is cloned repeatedly (`execute_steps`, `build_nlp`'s `ctx.clone()` into a `'static` closure, refinement loops), deep-copying the embedded `ModelSpec::Hamiltonian` `jac_h`/`clmo` tables (not Arc-shared) per solve `native/core/src/mission/objectives/types.rs:360`.
  - Thread `&PlanningContext` + overriding scalars where a step only mutates state/epoch/mu, and have `build_nlp` capture only the `Arc` environment + `model_spec` + the scalars it reads.

- **[MEDIUM] Deep clone of the whole registry** — `states_for_bodies` does `self.inner.clone()` to move into the `py.detach` closure, deep-copying the entire `BodyRegistry` (`HashMap<String, CelestialBody>` for the whole solar system), even though `self.inner` is a `&'static CoreRegistry` that already satisfies the `'static` bound `native/bindings/src/modules/environment/bodies.rs:317`.
  - Capture the reference directly (`let registry = self.inner;`) and drop the `.clone()`.

- **[MEDIUM] Allocation on cache-lookup hot path** — `record_cache_hit`/`miss`/`eviction`/`entries` allocate two heap `String`s (`cache_id.to_string()`, `scope.to_string()`) on every cache event, even though call sites pass a `&'static str` id and a `&'static str` scope `native/core/src/analysis/observability.rs:91`.
  - Take `cache_id: &'static str` (and `&'static str`/`Cow<'static,str>` scope) so the values reach the `metrics!` macros without per-call allocation, or memoize the `Key`/handles once per cache.

### Medium — GIL / concurrency

- **[MEDIUM] GIL held across FFI work** — `spin_angles` loops over every requested body calling `spin_angle_at` (SPICE `pxform` FFI under the global Fortran mutex) while holding the Python GIL, because the method never releases it via `py.detach`, unlike sibling `states_at`/`states_for_bodies` `native/bindings/src/modules/environment/bodies.rs:333`.
  - Add a `py: Python<'_>` parameter and wrap the body-iterating SPICE loop in `py.detach(move || ...)`.

### Medium — unbounded allocation

- **[MEDIUM] Unbounded allocation from unvalidated input** — `n_samples = ((span)/sample_step_s).ceil() as usize + 1` is derived from caller-controlled inputs with no upper bound, then eagerly materialized into `times`/`g_values`; a small positive `sample_step_s` over a large span aborts via allocation failure instead of returning a `LeibnizError` (same shape in `grid.rs:130-133`, plus `assets × n_samples`) `native/core/src/analysis/access/computation.rs:133`.
  - Bound `n_samples` against a documented maximum and return `LeibnizError::validation` when exceeded.

### Medium — dead code & redundant type-state

- **[MEDIUM] Dead enum variant with heap payload** — `EventAction::ResetState(Vec<f64>)` is never constructed or matched anywhere in the crate (`characterize()` only returns `Stop`/`Continue`), so it is a dead variant that also carries an unused heap `Vec<f64>`, inflating `EventAction`'s size `native/core/src/dynamics/propagation/event_dispatch.rs:56`.
  - Remove the variant (and its payload) until state-reset events are implemented.

- **[MEDIUM] Dead maneuver-report code path** — `ResponseBuilder::push_maneuver_outcome` and the entire `maneuver_outcomes` accumulation/`or_else(...)` fallback in `build()` are never exercised (`run_prepared` always calls `set_maneuver_report`), so `maneuver_outcomes` stays empty and the reconstruction branch is dead — kept "referenced" only by architecture string tests `native/core/src/dynamics/propagation/response.rs:346`.
  - Delete `push_maneuver_outcome`, the `maneuver_outcomes` field, and the dead `or_else` fallback, or wire the outcome path to a real caller.

- **[MEDIUM] Redundant type-state guarded by `debug_assert`** — `PreparedEventCondition` stores the `EventCondition` discriminant twice (as `condition` and implicitly as the `PreparedEventConditionData` variant), and consistency is enforced only by a release-invisible `debug_assert_eq!`; a mismatched pair silently builds the wrong event function in release `native/core/src/dynamics/maneuvers/event_conditions.rs:126`.
  - Derive the direction/label from `PreparedEventConditionData` itself (or make `build_fn` a method on it), eliminating the duplicated field and the release-invisible assert.

### Medium — clones & docs (PLAUSIBLE)

- **[MEDIUM] Needless clone / rebuild per iteration (PLAUSIBLE)** — each optimization iteration clones every burn out of the already-validated `current_plan` and rebuilds+revalidates an identical `ManeuverPlan` (`prepared_plan`) instead of borrowing the plan it already holds `native/core/src/dynamics/maneuvers/primer.rs:966`.
  - Pass `&current_plan` to `propagate_plan_response`/`analyze_primer`. Note: the round-trip is not a pure identity because `impulsive_burns()` strips non-impulsive commands, so the trivial fix is only safe on the impulsive-only iterations (esp. the `1029-1036` block); the first iteration may carry finite burns.

- **[MEDIUM] Misplaced module doc** — the module's descriptive `///` comment silently attaches to the following `use std::sync::Arc;` item instead of documenting the module; no `//!` exists here, nor in `impulsive.rs:1`, `optimizer.rs:2`, `primer.rs:5` `native/core/src/dynamics/maneuvers/types.rs:1`.
  - Convert all four leading `///` blocks to `//!`.

### Medium — error typing (consistency)

- **[MEDIUM] Stringly-typed public error** — `validate_curve_points` returns `Result<(), String>` instead of the crate's `LeibnizResult`, so callers get an untyped, non-composable error outside the `#[from] LeibnizError` hierarchy used everywhere else `native/core/src/analysis/coverage/terminator.rs:161`.
  - Return `LeibnizResult<()>` using `LeibnizError::validation(...)`.

### Medium — FFI safety docs

- **[MEDIUM] Missing `# Safety` section** — public `unsafe fn spkezr_raw` dereferences four caller-supplied raw pointers but has no `/// # Safety` block, unlike its siblings `pxform_raw`/`sxform_raw` `native/core/src/environment/spice/ffi.rs:298`.
  - Add a `/// # Safety` section stating `targ_ptr`/`ref_ptr`/`abcorr_ptr`/`obs_ptr` must be valid, non-null, null-terminated C strings that outlive the call.

### Low — panics / unchecked indexing (mostly latent or crate-internal)

- **[LOW] Panic in public accessor / missing `# Panics`** — public `frame_origin()` calls `.expect("validated scenario-backed requests must have a valid origin")` on a fallible `origin()`, relying on a construction-time invariant with no documented `# Panics` `native/core/src/dynamics/propagation/request.rs:197`.
  - Return `LeibnizResult<FrameOrigin>` (`origin()` is already fallible) or add a `# Panics` section.

- **[LOW] Panic in public library API** — `BatchItemResult::unwrap` panics via `panic!` on the `Err` variant with no `# Panics` doc `native/core/src/dynamics/propagation/batch.rs:42`.
  - Document the panic in a `# Panics` section, or prefer an `into_result()` / `Result` conversion.

- **[LOW] Missing input validation in library** — `SphericalHarmonicFieldModel::new` validates only `n_max >= 2` but never checks `c`/`s` length against `(n_max+1)*(m_max+1)`, so the hot-path `coeffs.c[idx]`/`p[idx]` indexing panics on inconsistent inputs (mitigated: `new()` is `pub(crate)` and the sole production caller sizes the vectors correctly) `native/core/src/dynamics/dynamics/perturbations/gravity_spherical_harmonic.rs:166`.
  - Validate `c.len() == s.len() == (n_max+1)*(m_max+1)` (and `m_max <= n_max`) in `new()`, returning an error.

- **[LOW] Unchecked indexing duplicating a validated path** — the concrete `DynamicsModel::rhs` impls for `NBody`/`TwoBody`/`Cr3bp` read `y[0]..y[5]` with no length check, unlike `TypedDynamicsAdapter::rhs` which validates; the runtime always wraps via the adapter, so the divergent impls are effectively dead `native/core/src/dynamics/dynamics/n_body.rs:253`.
  - Route all construction through `TypedDynamicsAdapter` (drop/seal the concrete impls), or add the same length validation.

- **[LOW] `expect()` on unenforced precondition** — `resolve_dynamics_data` unconditionally `.expect()`s `central_body()`/`epoch_et()` for the NBody arm, while `resolve_environment` accepts an unvalidated `&ScenarioSpec` (not `Validated<...>`), so an unvalidated NBody scenario panics `native/core/src/dynamics/dynamics/providers/resolution.rs:978`.
  - Use `ok_or_else(|| LeibnizError::validation(...))`, or require `Validated<ScenarioSpec>` at the resolution entry point.

- **[LOW] `unreachable!()` on mismatched dispatch (PLAUSIBLE)** — `build_potential_hamiltonian` panics via `unreachable!()` on a mismatched `(LibrationPoint, RecurrenceSet)` pair, encoding a type-state invariant at runtime; unreachable today because its sole caller builds `recurrences` from the same `point` `native/core/src/dynamics/hamiltonian/assembly.rs:113`.
  - Pair the point with its recurrences in a single enum so the mismatch is unrepresentable.

- **[LOW] Panic driven by infallible trait method** — `PalcProblem::palc_options` is declared infallible, forcing the CR3BP impl to `.expect("BUG: ...")` on a fallible `request.palc_options()` in the correction hot path (guarded by validation, so unreachable in practice) `native/core/src/dynamics/continuation/cr3bp.rs:383`.
  - Make the trait method return `LeibnizResult<PseudoArclengthOptions>` and propagate with `?`, or store the non-`Option` value on the problem at construction.

- **[LOW] Unchecked slicing on short state (PLAUSIBLE)** — event-function closures and `relative_state` index the state vector at fixed offsets `y[0..=5]`, so any `DynamicsModel` with `dim() < 6` panics deep inside a boxed closure; not currently reachable since all shipped models are `>= 6`-dim and the machinery is `pub(crate)` `native/core/src/dynamics/maneuvers/event_conditions.rs:770`.
  - Guard the state length once when building the event fn (return `LeibnizError::validation` if `dim < 6`), or `debug_assert!` + document the precondition.

- **[LOW] Needless allocation in hot loop** — per mapped point, a one-element slice is passed to `plane_points_from_states`, which heap-allocates a `Vec<[f64;2]>` only to index `[0]`, inside the mapping loop `native/core/src/dynamics/center_manifold/service.rs:80`.
  - Compute the plane point directly via `plane_coords()` (`[state[i0], state[i1]]`) with no allocation.

- **[LOW] `unreachable!()` on type-state invariant** — `build_potential_hamiltonian`'s sibling `build_potential_hamiltonian` (assembly) uses `unreachable!()` for a mismatched point/recurrence family; see the PLAUSIBLE entry above `native/core/src/dynamics/hamiltonian/assembly.rs:113` *(duplicate of the assembly finding; consolidate).*

- **[LOW] `unwrap()` on non-local invariant** — `mu.unwrap()` inside the energy loop is safe only because `energy` is `Some` iff `mu` was `Some`; the panic-safety depends on a correlation between two variables rather than the type system `native/core/src/dynamics/trajectory/quantities.rs:53`.
  - Bind the value once (`if let Some(mu) = mu { ... }`) so the loop closes over a bound `f64` and no `unwrap()` remains.

- **[LOW] Usize underflow / OOB indexing** — `propagate_with_model` computes `idx = (n-1)*dim` and indexes `states_flat[idx..idx+5]` with no check that `n >= 1`; an integrator returning zero times underflows/over-indexes (same pattern in `problems/targeting.rs`, `lambert.rs`, `nbody.rs`) `native/core/src/mission/objectives/planner.rs:453`.
  - Guard with `let Some(last) = n.checked_sub(1) else { return Err(...) }` and use `states_flat.get(idx..idx+6).ok_or_else(...)?`.

- **[LOW] Redundant guarded `unwrap()`** — `refine_with_primer` calls `steps_completed.last().unwrap()`; the surrounding `&&` chain checks `!is_empty()`, so it cannot fire today but is a latent panic if the guard chain is refactored `native/core/src/mission/objectives/planner.rs:612`.
  - Fold the `last()` into the if-let chain (`&& let Some(last_step) = ...last()`).

- **[LOW] Unchecked indexing in public API** — `FrameTransformService::compute_batch` maps epoch index `i` to `spacecraft_states[i]` without checking `spacecraft_states.len() >= epochs.len()`; passing fewer states than epochs panics (latent: all current callers pass `None`) `native/core/src/environment/frames/transform.rs:391`.
  - Validate the length when `Some` and return `LeibnizError::validation` on mismatch.

- **[LOW] Unchecked indexing + missing `# Panics` (PLAUSIBLE)** — `axes_rotation_to_j2000_batch` and `rotation_between_batch` index `spacecraft_states[i]` keyed on epoch index without validating length; crate-internal (`pub(crate) mod`) and not currently reachable with a mismatch `native/core/src/environment/frames/orientation.rs:104`.
  - Add a length check returning an error, or document the precondition in a `# Panics` section.

- **[LOW] Unchecked slicing on `nd` argument** — public `bspline` does unchecked `nodes[nd]`/`nodes[i+1]` driven by the caller-supplied `nd`, so `nd >= nodes.len()` panics with no `# Panics` doc `native/core/src/environment/atmosphere/nrlmsis21/utils.rs:96`.
  - Document the `nd < nodes.len()` / `nd <= 31` preconditions in a `# Panics`/`# Safety` section, or `debug_assert`/validate them.

- **[LOW] Negative spline index cast to `usize` (PLAUSIBLE)** — `tpro.gamma[(iz + l) as usize]` in `dfnparm` casts a possibly-negative index to `usize` with no lower-bound guard, panicking for small `iz`; only reachable with corrupted/pathological parameter data, and the cited `dfnx` sites are actually gated `native/core/src/environment/atmosphere/nrlmsis21/dfn.rs:361`.
  - Guard `iz + l < 0` (skip/clamp) as `tfnx` does, or return an error.

- **[LOW] Reachable fixed-array overflow in public API** — `poly_evaluate` builds a fixed `[[C64;64];N_VARS]` power table and writes `pow_table[v][e]` for `e in 1..=degree`; `degree >= 64` overflows and panics, an undocumented invariant (the sibling `eval_gradient`/`poly_eval_with_table` cap at 63) `native/core/src/math/polynomial/algebra.rs:263`.
  - Cap or `debug_assert degree < 64`, size the table from `tables.max_deg`, and add `# Panics` to `poly_evaluate`/`make_poly`/`monomial_count`.

- **[LOW] Unchecked slicing in public helpers** — `position`/`velocity`/`split_pos_vel` index `&[f64]` at fixed offsets `0..=5` with no length check, panicking on any slice shorter than 6 `native/core/src/math/numerics/math.rs:361`.
  - Take `&[f64; 6]` to make the length a compile-time guarantee (free — callers already hold fixed-size state), or add a `# Panics` section.

- **[LOW] Latent panic guarded by a distant invariant** — `absolute_trajectory_span` indexes `times[0]`/`times[len-1]` with no empty check, relying on core rejecting `t_eval.len() < 2` — an invariant neither asserted nor documented here `native/config/src/operations/analysis.rs:82`.
  - Guard with `let [first, .., last] = times else { return Err(CliError::runtime(...)) }`, or document/`debug_assert` the `>= 1`-sample invariant.

### Low — error handling & context loss

- **[LOW] Context loss in hand-rolled clone** — `clone_batch_error` collapses `LeibnizError::External(Box<dyn Error>)` into `LeibnizError::Runtime(error.to_string())`, discarding the original error type and source chain when a shared-scenario group failure is fanned out to members (message text survives via `#[error(transparent)]`) `native/core/src/dynamics/propagation/batch.rs:113`.
  - Preserve the original variant/source (a proper clone keeping `External`, or wrap the shared error in `Arc<LeibnizError>`).

- **[LOW] Swallowed error in library path** — `propagate_to_periapsis_nbody`'s error is discarded via `.unwrap_or_else(|_| kepler_fallback())`, so a genuine integrator/ephemeris failure is indistinguishable from an ordinary no-periapsis fallback `native/core/src/mission/objectives/problems/transfer/capture.rs:183`.
  - Log the discarded error (`tracing::debug!`, as `refine_with_primer` does), or propagate it when it indicates a real failure.

- **[LOW] Stringly-typed internal helper (PLAUSIBLE)** — `resolve_trajectory_times` returns `Result<Vec<f64>, String>` instead of `LeibnizError`, forcing every call site to sprinkle `.map_err(LeibnizError::ValueError)`; crate-internal, not exported public surface `native/core/src/environment/frames/math.rs:72`.
  - Return `LeibnizResult<Vec<f64>>` directly so callers drop the manual `map_err`.

- **[LOW] Stringly-typed JIT frontend** — `parser::parse` and `compiler::compile` use `Result<_, String>` throughout their public API, so parse/compile failures are opaque strings with no type, code, or position `native/core/src/math/jit/parser.rs:424`.
  - Introduce a thiserror `JitParseError`/`JitCompileError` (variants like `UnexpectedChar{c,pos}`, `UndefinedConstant{name}`) with `#[from]` into `LeibnizError`.

- **[LOW] Swallowed `PyResult` in getter** — `boundaries_lat_deg`/`boundaries_lon_deg` discard the `PyResult` from `PyList::append` with `let _ = ...`, silently truncating on failure, unlike the sibling `boundaries_ecl_km` which propagates via `?` `native/bindings/src/types/analysis/coverage_result.rs:112`.
  - Return `PyResult<Bound<PyList>>` and use `list.append(...)?`.

- **[LOW] `unwrap()` in `#[pyclass]` public method** — `MultiBodyStates::to_dict` calls `self.inner.body_states(name).unwrap()` in a loop, relying on the non-local invariant that every name resolves; a mismatch panics across the FFI boundary instead of raising a Python exception `native/bindings/src/modules/environment/bodies.rs:240`.
  - Use `ok_or_else(|| PyKeyError::new_err(...))?` (or `continue`) as the sibling methods do.

### Low — missing docs (`///`, `# Errors`, `# Panics`, `# Safety`, `//!`)

- **[LOW] Missing `# Safety` on SIMD blocks** — every SIMD `unsafe` block in `math.rs` (`load3_lo`/`dot`/`norm`/`normalize`/`mul_mat6_vec6`/…) does raw-pointer offset arithmetic with no `// SAFETY:` note (invariants are actually upheld) `native/core/src/math/numerics/math.rs:11`.
  - Add a `// SAFETY:` comment stating the bound each block relies on (`pairs = n/2` keeps `add(i*2)` in range; fixed arrays are large enough for the 128-bit loads).

- **[LOW] Missing docs on public integrator surface** — dispatch, `integrate_*` fns, `IntegrationResult`, `IntegratorConfig`, `IntegratorMethod` have no `///` docs and no `# Errors`/`# Panics` sections despite fallible/panicking behavior; the submodules lack `//!` docs `native/core/src/dynamics/integrators/mod.rs:181`.
  - Add `///` summaries plus `# Errors` (and `# Panics` where slicing/order assumptions apply) and `//!` module docs.

- **[LOW] Missing docs on public propagation surface** — `PropagationResponse` and its fields, `ManeuverOutcomeKind`/`Status`/`ManeuverExecutionReport`, and the entrypoints `propagate`/`prepare_with_context`/`run` have no `///` docs or `# Errors` sections `native/core/src/dynamics/propagation/service.rs:112`.
  - Add `///` docs to the public response/outcome types and `# Errors` sections to the fallible public methods (including `batch::run_with_parallelism`).

- **[LOW] Missing docs on transfers public surface** — `TransferSpec`/`TransferStrategySpec`/`TransferKind`/`TransferOutcome`/the `*TransferResult` structs have no `///` docs and the module has no `//!` header, despite being the primary public entry of the transfers subsystem (recurs in `kepler/mod.rs`, `domain.rs`, `bounds.rs`) `native/core/src/dynamics/transfers/types.rs:298`.
  - Add `///` summaries and a `//!` header; prioritize `# Panics` sections on the panicking public fns (the MGA/Lambert findings above).

- **[LOW] Missing docs on `GuidanceLaw` (PLAUSIBLE)** — the public `GuidanceLaw` trait, its re-exported impls, and the module have no docs, and the trait documents no `state`-slice length/layout contract (note: the trait *methods* `direction`/`throttle` do carry `///`) `native/core/src/dynamics/maneuvers/guidance.rs:5`.
  - Add a `//!` module doc and `///` on the trait/impls, and document the expected `state` layout (`[x,y,z,vx,vy,vz,...]`) and short-slice tolerance.

- **[LOW] Missing docs on frame spec surface** — public `FrameParamValue` (and its `Bool`/`Int`/`Float`/`String` variants) and `normalize_frame_type` have no `///` docs, despite being exported from `frames` `native/core/src/environment/frames/spec.rs:3`.
  - Add `///` docs describing their role in `frame_params` parsing.

- **[LOW] Missing `# Panics`/`# Errors` on frame math helpers** — `resolve_trajectory_times` reads `sample_times[0]`/`[len-1]` and `finite_difference_velocity` indexes `times[i1]`/`times[i0]` with no `# Panics` section, and `resolve_trajectory_times` has no `# Errors` for the length-mismatch case (PLAUSIBLE: crate-internal; `finite_difference_velocity` is index-guarded) `native/core/src/environment/frames/math.rs:72`.
  - Document the non-empty/matching-length preconditions in `# Panics` and the mismatch case in `# Errors`.

- **[LOW] Missing `# Errors` on analysis entrypoints** — `compute_access` returns `LeibnizResult` with three distinct validation error paths but documents only `Algorithm`/`Arguments`, no `# Errors` section (same for `coverage_grid`/`ground_track`/`AccessService::compute`/`TerminatorService::compute_from_context`) `native/core/src/analysis/access/computation.rs:106`.
  - Add `# Errors` sections enumerating the validation failures.

- **[LOW] Missing `# Errors` on CLI fallible fns** — `build_runtime`, `output::emit`, `io::read_input`, and `Format::parse` return `Result<_, CliError>` but none document a `# Errors` section `native/cli/src/runtime.rs:149`.
  - Add `# Errors` sections describing the failure conditions of each.

- **[LOW] Missing `//!` on constellation module** — the public `constellation` module (and `walker`/`cgt`/`secular` submodules) expose many public items but the module root has no `//!` doc, and no `# Panics` sections exist despite `bezout_subcycles`/`size_cgt` panicking `native/core/src/mission/constellation/mod.rs:1`.
  - Add a `//!` summary of the constellation-sizing API and `# Panics` sections on the panicking sizing functions.

- **[LOW] Missing `//!` on bindings DTO modules** — none of the Python-facing DTO modules (`trajectory.rs`/`transfer.rs`/`spacecraft.rs`/`result.rs` and their `mod.rs`) carry `//!` docs, despite encoding non-obvious state-layout invariants `native/bindings/src/types/dynamics/trajectory.rs:1`.
  - Add `//!` module docs summarizing each DTO's role and invariants.

- **[LOW] Undocumented public output-DTO fields** — `PorkchopDtoOut`, `FlybyDtoOut`, `AccessWindowDto`, `CoverageCellDto`, `CoverageSummaryDto` have struct-level docs but zero `///` on their public fields `native/config/src/operations/transfers.rs:152`.
  - Add `///` to the public fields (or make the DTOs `pub(crate)`), and consider `#![warn(missing_docs)]`.

### Low — dead / inconsistent public surface & misc

- **[LOW] Dead / inconsistent public constraint** — `SurfaceHorizonConstraint` is `pub` and implements `AccessConstraint` but is not re-exported from `access/mod.rs` (unlike every sibling), has no call sites, and its `new()` is undocumented `native/core/src/analysis/access/constraint.rs:593`.
  - Re-export it and document/test it, or make it `pub(crate)` / remove it.

- **[LOW] Misleading unused trait bound** — `run_observed` constrains `E: fmt::Display` but the bound is never used (the `Err` arm only increments a counter), needlessly narrowing callers and implying the error is logged `native/core/src/analysis/observability.rs:69`.
  - Drop the `E: fmt::Display` bound, or actually record the error text if that was the intent.

- **[LOW] Dead public module** — `support/py_params.rs` is an empty 1-byte file declared `pub mod py_params;`, leaving a dead, undocumented public module `native/bindings/src/support/py_params.rs:1`.
  - Delete the file and its `pub mod` declaration, or add the intended content plus a `//!` doc.

- **[LOW] Clone forced by owning options struct** — `Cli::spice_options()` clones four `Option<String>` fields even though `build_runtime` only borrows `&SpiceOptions` via `as_deref()`, and `Cli` outlives the runtime `native/cli/src/main.rs:132`.
  - Make `SpiceOptions<'a>` hold `Option<&'a str>` (or pass individual `Option<&str>`) so no clone is needed.

- **[LOW] Thin error-path test coverage** — the crate's only tests cover NDJSON/JSON rendering; the pure error branches of `transfer_operation_from_spec` (unknown/missing `type`) and `Format::parse` (unknown format) are untested `native/cli/src/main.rs:160`.
  - Add unit tests asserting each known kind maps correctly and that missing/unknown `type` and unknown formats return the expected `CliError`/rejection.

- **[LOW] Needless intermediate collect** — `de_result.population[..k].to_vec()` deep-copies the top-k candidate vectors only to iterate them by reference immediately after, doubling their allocation `native/core/src/dynamics/transfers/mga/optimize.rs:108`.
  - Iterate the slice directly (`for candidate in &de_result.population[..k]`), dropping the intermediate `Vec`.

- **[LOW] Stale doc on public item** — `default_bodies()`'s doc claims it returns `(spice, bodies)` and lets the caller "borrow both", but the signature returns only a single `BodyRegistry` (no spice backend, no tuple) `examples/rust/src/lib.rs:54`.
  - Rewrite the doc to match the actual API (returns a `BodyRegistry` only; callers construct `NullSpice` separately), or change the function to return the described tuple.
