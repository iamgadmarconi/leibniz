# Target: Cross-Cutting Cleanup

Addresses systemic issues found across multiple modules: anemic domain
models, match block extraction, magic constants, JIT VM safety, NRLMSIS
state bloat, and bindings consistency.

## Industry Precedent

- **Orekit `SpacecraftState`**: Immutable value object composing `Orbit` +
  `Attitude` + mass + `DataDictionary`. Domain methods live ON the state
  (`.getA()`, `.getKeplerianPeriod()`), not in free functions. This is the
  model for our anemic enrichment.
- **Nyx `State` trait**: `to_vector()`, `set()`, `epoch()`, `orbit()`,
  `stm()`, `value(param)`. Both `Orbit` and `Spacecraft` implement it.
  Domain queries are methods, not external match blocks.
- **GMAT `Spacecraft`**: Supports six orbit representations via
  `enum MultipleReps` with conversion methods on the type. The enum-dispatch
  pattern for coordinate representations maps to our `StateLayout` enrichment.

Cross-references:
- [../current/dynamics.md](../current/dynamics.md)
- [../current/trajectory.md](../current/trajectory.md)
- [../current/spacecraft.md](../current/spacecraft.md)
- [../current/maneuver.md](../current/maneuver.md)

---

## 1. Anemic Model Enrichment

The following types are pure data containers with no domain methods.
Behavior that logically belongs to them lives in free functions elsewhere.

Each entry names: the type, its file, the methods to add, and where the
logic currently lives.

### Tier 1 — High traffic, enrich first

**`ManeuverOutcome`**
- File: `native/core/src/dynamics/propagation/service.rs` (stays in
  service.rs; the propagation.md ResponseBuilder extraction does not move
  the type definition itself, only the assembly logic)
- Add: `fn is_executed(&self) -> bool` (derives from `self.status`),
  `fn total_delta_v_magnitude(&self) -> Option<f64>` (derives from
  `self.delta_v_mps` via norm)
- Note: `scheduled_epoch_et` is already a public `Option<f64>` field — do
  NOT add a getter for it. The enrichment adds computed properties, not
  field accessors. Exception: trivial delegation accessors are allowed
  when they provide semantic meaning at call sites (e.g.,
  `result.is_feasible()` reads better than `result.feasible` in
  conditional contexts). This exception applies only to boolean/aggregate
  queries, not to raw field getters like `fn total_dv(&self) -> f64`.
- Logic currently in: `maneuver_outcome_kind()` and
  `record_command_outcome()` helper functions in `service.rs`

**`TrajectoryMetadata`**
- File: `native/core/src/dynamics/trajectory/mod.rs`
- Add: `fn is_variational(&self) -> bool`,
  `fn supports_frame_conversion(&self) -> bool`,
  `fn state_vector_dim(&self) -> Option<usize>`
- Canonical definition (return values per variant, doc comment):
  [trajectory.md](trajectory.md)
- Logic currently in: repeated `match self.metadata.state_layout { ... }`
  blocks across 4 methods in `Trajectory` (lines 427, 512, 605, 933)

**`MgaResult` / `MgaLegResult` / `MgaFlybyResult`**
- File: `native/core/src/dynamics/transfers/mga/results.rs`
- Add to `MgaResult`:
  - `fn total_delta_v(&self) -> f64` — returns `self.total_dv` (the
    pre-computed field, not a re-aggregation).
  - `fn is_feasible(&self) -> bool` — returns `self.feasible` (which is
    already the conjunction of all leg and flyby feasibility at
    construction time). This method exists for semantic clarity in
    consumer code, not for re-computation.
- Logic currently in: `mga/objective.rs` objective function reading
  `result.total_dv` and `mga/constraints.rs` checking `result.feasible`

### Tier 2 — Moderate traffic

**`ContinuationPoint` / `ContinuationResult`**
- File: `native/core/src/dynamics/continuation/types.rs`
- Add: `fn is_converged(&self) -> bool`
- Logic currently in: free functions in `cr3bp.rs`

**`EigenResult`**
- File: `native/core/src/math/linalg/mod.rs`
- Add: `fn validate_correspondence(&self) -> bool`
- Logic currently in: implicit caller assumptions

**`TisserandBodySpec`**
- File: `native/core/src/dynamics/transfers/tisserand/types.rs`
- Add: `fn validate(&self) -> LeibnizResult<()>` (orbit feasibility)
- Logic currently in: caller-side checks

### Scope

Both Tier 1 and Tier 2 are in scope for this refactoring.

### Rule

When enriching, move only the logic that operates solely on the type's own
fields. Do not pull in external dependencies. If the logic requires
`Context`, `ResolvedEnvironment`, or other external state, it stays as a
free function.

### Acceptance

- Each listed type has the specified `impl` methods.
- The free functions that previously held the logic either delegate to the
  new methods or are deleted.
- No new external dependencies introduced on the enriched types.

---

## 2. Match Block Extraction

Modules with 5+ match arms on the same enum should extract the dispatch
into `impl` methods on the enum itself.

### Specific targets

**`EventCondition` dispatch in
`native/core/src/dynamics/maneuvers/event_conditions.rs`**
- `prepare_event_condition()` — 11 arms
- `build_event_fn()` — 11 arms
- Target: `impl EventCondition { fn prepare(&self, env: &impl ProviderQuery + BodyQuery) -> ...; fn build_fn(&self, prepared: &PreparedEventCondition) -> ...; }`
- Note: `prepare()` uses facet traits from [trait-contracts.md section 3](trait-contracts.md), not the full `EnvironmentQuery` supertrait. Event
  conditions need body lookups + providers, not dynamics or perturbation
  config.
- The service calls `condition.prepare(env)` instead of matching externally.

**`CenterSectionCoord` dispatch in
`native/core/src/dynamics/center_manifold/types.rs`**
- 8 match blocks repeating the same structural pattern
- Target: `impl CenterSectionCoord { fn index(&self) -> usize; fn extract(&self, state: &[f64]) -> f64; }`

**`amsterdam_try` sign handling in
`native/core/src/math/numerics/rootfinding.rs`**
- ~100 LOC duplicated for `fa > 0` (lines 102-160) vs `fa < 0`
  (lines 161-216). The two blocks differ only in inequality direction
  and bracket assignment (positive values update `a` vs `c`).
- Target: Extract a helper parameterized by sign convention, called
  twice from `amsterdam_try`:

```rust
/// Single iteration of the Amsterdam method.
/// `sign` is +1.0 when `fa > 0` (positive bracket tracks `a`)
/// or -1.0 when `fa < 0` (negative bracket tracks `a`).
/// Returns `Ok(true)` when converged.
fn amsterdam_iteration<E>(
    f: &mut impl FnMut(f64) -> Result<f64, E>,
    a: &mut f64,
    c: &mut f64,
    fa: &mut f64,
    fc: &mut f64,
    b: &mut f64,
    xtol: f64,
    sign: f64,
) -> Result<bool, E>;
```

### Rule

A match block is a target for extraction when:
1. It has 5+ arms, AND
2. The same enum is matched in 2+ locations in the same module, OR
3. A single match exceeds 50 LOC

After extraction, the match lives inside `impl EnumType` and callers use
a method call.

### Acceptance

- `prepare_event_condition()` and `build_event_fn()` are each < 15 lines.
- `CenterSectionCoord` match blocks are replaced by 2 method calls.
- `amsterdam_try` contains one iteration loop, not two mirrored copies.
- All tests pass.

---

## 3. Magic Constant Centralization

Modules with hardcoded numeric tolerances must extract them to named
constants at module scope.

### Specific targets

| Module | Constants to extract | Authoritative doc |
|--------|---------------------|-------------------|
| `dynamics/transfers/kepler/` | `ECCENTRICITY_THRESHOLD`, `NEAR_CIRCULAR_TOL`, `CONVERGENCE_TOL` | [transfers.md](transfers.md) |
| `dynamics/transfers/tisserand/` | `AU_KM`, `MU_SUN`, `NEWTON_MAX_ITER`, `NEWTON_CONVERGENCE_TOL`, `NEWTON_STEP_TOL` | [transfers.md](transfers.md) |
| `dynamics/hamiltonian/` | `COEFF_ZERO_TOL`, `SMALL_DIVISOR_TOL` | [hamiltonian.md](hamiltonian.md) |
| `math/numerics/` | `BRENT_TOL`, `AMSTERDAM_TOL`, `GOLDEN_SECTION_TOL` | this doc |
| `dynamics/correctors/` | `ARMIJO_C1`, `ARMIJO_SHRINK` | this doc |
| `math/jit/vm.rs` | `STACK_SIZE` (already a constant, but document it) | this doc |

Note: Where a module-specific target doc exists (transfers.md,
hamiltonian.md), it is authoritative for exact constant names. This
table is a cross-cutting index. If names conflict, the module-specific
doc wins.

### Rule

A numeric literal is a target for extraction when:
1. It appears in a conditional (`if x < 1e-12`) and controls algorithm
   behavior, OR
2. The same value appears in 2+ locations

The constant name must describe its role, not its value:
- Yes: `const ECCENTRICITY_THRESHOLD: f64 = 1e-6;`
- No: `const SMALL_NUMBER: f64 = 1e-6;`

### Acceptance

- Each listed module has named `const` declarations for its tolerances.
- No bare `1e-N` literals in conditionals (algorithm-controlling paths).
- All tests pass.

---

## 4. JIT VM Safety Fix

### Current

`native/core/src/math/jit/vm.rs` binary operations decrement the stack
pointer (`sp -= 1`) without checking `sp >= 1`. Malformed bytecode could
cause an out-of-bounds array access.

### Target

Add a bounds check before every binary operation:

```rust
// Before each binary op (Add, Sub, Mul, Div, Pow, etc.):
if sp < 1 {
    return Err(JitError::StackUnderflow);
}
```

Or use a helper:

```rust
fn pop_binary(stack: &mut [f64], sp: &mut usize) -> LeibnizResult<(f64, f64)> {
    if *sp < 2 {
        return Err(LeibnizError::validation("JIT stack underflow"));
    }
    *sp -= 1;
    let b = stack[*sp];
    *sp -= 1;
    let a = stack[*sp];
    Ok((a, b))
}
```

### Acceptance

- No binary operation in `vm.rs` decrements `sp` without a bounds check.
- A test passes invalid bytecode (binary op with empty stack) and gets
  an error, not a panic or undefined behavior.

---

## 5. Bindings Array Parsing Consolidation

### Current

`read_positions_2d()`, `read_vec3()`, `read_state_samples()`,
`py_states_to_vec()` logic is duplicated across binding modules.

**Named helper duplication** (explicit parsing functions):
- `native/bindings/src/modules/dynamics/transfers.rs` (`read_vec3`,
  `read_state_samples`)
- `native/bindings/src/modules/analysis/coverage.rs` (`read_positions_2d`)
- `native/bindings/src/modules/environment/frame_input.rs`
  (`py_states_to_vec`)
- `native/bindings/src/modules/environment/vectors.rs` (array utilities)

**Inline validation duplication** (shape/finiteness checks without named helpers):
- `native/bindings/src/modules/dynamics/propagation.rs` (line 58: 2D
  shape validation, contiguity check in `resample_trajectory`)
- `native/bindings/src/types/dynamics/trajectory.rs` (line 146: shape
  validation, finiteness check in `PyTrajectory::new`)

Each module re-implements shape validation, bounds checking, and finiteness
checking for NumPy array inputs.

### Target

Centralize in `native/bindings/src/support/py_arrays.rs`:

```rust
pub(crate) fn parse_positions_2d(
    arr: &Bound<'_, PyArray2<f64>>,
) -> PyResult<Vec<[f64; 3]>>;

pub(crate) fn parse_vec3(
    arr: &Bound<'_, PyArray1<f64>>,
) -> PyResult<[f64; 3]>;

pub(crate) fn parse_state_samples(
    arr: &Bound<'_, PyArray2<f64>>,
    expected_dim: usize,
) -> PyResult<Vec<Vec<f64>>>;

pub(crate) fn validate_finite_array(
    arr: &Bound<'_, PyArray1<f64>>,
    name: &str,
) -> PyResult<Vec<f64>>;
```

All 6 modules (4 named-helper + 2 inline-validation) import from
`crate::support::py_arrays` instead of implementing their own parsing.

### Migration

1. Audit all array parsing call sites across binding modules (both
   named helpers and inline validation).
2. Extract the superset of validation logic into `py_arrays.rs`.
3. Replace each inline implementation with a call to the shared function.
4. Delete the inline implementations.

### Acceptance

- `py_arrays.rs` contains all array parsing helpers.
- No binding module outside `support/` contains inline shape validation
  for NumPy arrays.
- All Python binding tests pass.

---

## 6. NRLMSIS State Decomposition

### Current

`MsisState` in `native/core/src/environment/atmosphere/nrlmsis21/state.rs`
contains ~24 fields mixing 3 unrelated concerns:
- Boolean flag arrays (`specflag`, `massflag`, `zsfx`, `tsfx`, `psfx`,
  `smod`, `swg`, plus scalar bools) controlling which species to compute
- Float arrays and matrices (`masswgt`, `swleg`, `swc`, `sav`, `eta_*`)
  for model parameters
- Scalar initialization state (`initflag`, `haveparmspace`, `nvertparm`,
  `hrfact_*`)

`MsisCalcCache` exposes all 11 fields as public with no encapsulation of
invariants (`last_day`, `last_utsec`, `last_z` must stay coherent).

### Target

Split `MsisState` into 3 sub-structs:

```rust
// native/core/src/environment/atmosphere/nrlmsis21/state.rs

/// Species selection flags (all bool/bool-array fields from MsisState).
pub(crate) struct MsisFlags {
    pub initflag: bool,
    pub haveparmspace: bool,
    pub zaltflag: bool,
    pub specflag: [bool; NSPEC],
    pub massflag: [bool; NSPEC],
    pub n2rflag: bool,
    pub zsfx: [bool; MBF + 1],
    pub tsfx: [bool; MBF + 1],
    pub psfx: [bool; MBF + 1],
    pub smod: [bool; NL + 1],
    pub swg: [bool; MAXNBF],
}

/// Loaded parameter tables (all float-array fields from MsisState).
pub(crate) struct MsisParameters {
    pub params: MsisParams,
    pub masswgt: [f64; NSPEC],
    pub swleg: [f64; 25],
    pub swc: [f64; 25],
    pub sav: [f64; 25],
    pub eta_tn: [[f64; 5]; 31],
    pub eta_o1: [[f64; 5]; 31],
    pub eta_no: [[f64; 5]; 31],
}

/// Composite state — owns flags + parameters + init metadata.
pub(crate) struct MsisState {
    pub flags: MsisFlags,
    pub params: MsisParameters,
    pub initialized: bool,
    pub init_options: MsisInitOptions,
}
```

Encapsulate `MsisCalcCache` behind methods. The cache has two
independent invalidation domains (altitude-dependent splines and
globe-dependent profiles), so it exposes separate check/store methods
for each rather than a single `is_valid_for`/`update` pair:

```rust
impl MsisCalcCache {
    pub fn invalidate(&mut self);

    // --- altitude-dependent cache ---
    pub fn altitude_matches(&self, z: f64) -> bool;
    pub fn store_altitude_spline(&mut self, z: f64, sz: SplineTable, iz: isize);
    pub fn altitude_spline(&self) -> (&SplineTable, isize);

    // --- globe-dependent cache ---
    pub fn globe_matches(&self, input: &MsisCalcInput) -> bool;
    pub fn store_globe_state(
        &mut self,
        input: &MsisCalcInput,
        gf: [f64; MAXNBF],
        tpro: TnProfile,
        dpro: Vec<DnProfile>,
    );
    pub fn globe_factors(&self) -> &[f64; MAXNBF];
    pub fn temperature_profile(&self) -> &TnProfile;
    pub fn density_profile(&self, ispec: usize) -> &DnProfile;

    // --- telemetry ---
    pub fn record_hit(&mut self);
    pub fn record_miss(&mut self);
    pub fn stats(&self) -> CacheStats;
    pub fn snapshot(&self) -> CacheSnapshot;
}
```

### Precedent

Basilisk's atmosphere models use small, focused structs per physical
concern (e.g., `ExponentialAtmosphere` holds only density parameters).
GMAT's `AtmosphereModel` is owned by `CelestialBody` with clean separation
of model configuration from evaluation state.

### Migration

1. Refactor `native/core/src/environment/atmosphere/nrlmsis21/state.rs`
   (file already exists — this is a restructure, not a new file).
2. Split `MsisState` fields into `MsisFlags`, `MsisParameters`, and the
   reduced `MsisState` that composes them.
3. Make `MsisCalcCache` fields private; add the 3 methods above.
4. Update `calc.rs` and `gfn.rs` to access fields through the sub-structs.
5. `dfn.rs`, `tfn.rs`, and `api.rs` also access `MsisState` fields
   directly (e.g., `state.smod`, `state.params.*`, `state.eta_*`).
   After decomposition, these become `state.flags.smod`,
   `state.params.params.*`, `state.params.eta_*` etc. These files need
   mechanical find-and-replace for the new access paths.

### Acceptance

- `MsisState` has <= 8 direct fields (composing sub-structs + scalars).
- `MsisCalcCache` has zero public fields; all access through methods.
- All NRLMSIS atmosphere tests pass.
- `msiscalc()` signature changes from 3 mutable references to structured
  state access:

  **Before** (calc.rs:91):
  ```rust
  pub fn msiscalc(
      state: &mut MsisState,
      gcache: &mut GfnCache,
      cache: &mut MsisCalcCache,
      input: MsisCalcInput,
  ) -> Result<MsisCalcOutput, String>
  ```

  **After:**
  ```rust
  pub fn msiscalc(
      state: &mut MsisState,  // now composes MsisFlags + MsisParameters
      gcache: &mut GfnCache,
      cache: &mut MsisCalcCache,  // now has private fields, accessed via methods
      input: MsisCalcInput,
  ) -> Result<MsisCalcOutput, String>
  ```

  The function signature itself is unchanged — the difference is that
  `state.specflag` becomes `state.flags.specflag` and `cache.last_day`
  becomes `cache.is_valid_for(day, utsec, z)` etc. inside the body.

---

## 7. Bindings Conversion Naming

### Current

Type conversion methods across binding types use inconsistent names:
- `from_core()`, `from_core_public()`, `from_core_state()`, `from_basis()`
- `to_core_spacecraft()`, `to_core_scenario()`, `to_core_request()`

### Target

Standardize to two conventions:

- **`from_core(inner: CoreType) -> Self`** — default for wrapping a core
  type into a binding type.
- **`to_core(&self) -> CoreType`** — default for unwrapping a binding type
  into a core type.

Named variants are allowed only when the same binding type can be
constructed from multiple distinct core types:
- `from_core_trajectory(...)` vs `from_core_state(...)` on a type that
  wraps either.

The suffix `_public` is never used. If a type has both internal and public
construction paths, the public one is `from_core()` and the internal one
is `pub(crate) fn from_core_internal()`.

Exception: `from_basis` on basis-vector result types is a genuine domain
concept (the input is computed basis matrices, not a core domain type).
These types stay as-is:
- `FrameXyzBasisResult::from_basis` (`frame_result.rs:363`)
- `LvlhBasisResult::from_basis` (`frame_result.rs:411`)

The decision criterion: if the source data is a core domain type, use
`from_core`. If the source data is raw computation output (basis vectors,
raw arrays), use a descriptive name.

### Migration

1. Rename all `from_core_public` to `from_core`.
2. `from_basis` exists on `FrameXyzBasisResult` and `LvlhBasisResult`
   (both in `frame_result.rs`, both constructing from basis matrices).
   These stay as-is — no rename needed.
3. Rename `to_core_spacecraft`, `to_core_scenario`, `to_core_request`
   to `to_core()` when the binding type converts to exactly one core type.
   Keep the suffix when the binding type has multiple `to_core_*` methods
   converting to different core types (e.g., a type that converts to both
   `Spacecraft` and `SpacecraftState` keeps both suffixes).
4. Update all call sites.

### Acceptance

- `grep -r "from_core_public" native/bindings/` returns zero results.
- `from_basis` exists ONLY on `FrameXyzBasisResult` and
  `LvlhBasisResult` (both in `frame_result.rs`; domain concept: source
  is basis matrices, not a core type).
- All binding tests pass.
