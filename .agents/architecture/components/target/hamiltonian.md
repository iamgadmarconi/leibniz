# Hamiltonian Architecture — Target State

## Purpose

Hamiltonian support is split into two code paths:

- domain math in `native/core/src/dynamics/hamiltonian/**`
- runtime dynamics in `native/core/src/dynamics/dynamics/hamiltonian.rs`

## Industry Precedent

No SOTA astrodynamics library provides a comparable polynomial Hamiltonian
normal-form engine. This is a novel capability. The architectural targets
below follow general software engineering principles (DRY, SRP, magic
constant extraction) rather than domain-specific precedent. The closest
analogues are:

- **Nyx `dual_eom()`**: Automatic differentiation baked into the dynamics
  trait via hyperdual numbers. Different approach to the same problem
  (computing variational equations). Validates the idea of separating the
  derivative computation concern from the integration concern.
- **Orekit `DSSTForce`**: DSST averaging theory uses polynomial
  approximations internally, but the implementation is monolithic per force
  model. Leibniz's factored approach (recurrences vs. assembly) is cleaner.

## Cross-Doc Context

- [../current/scenario.md](../current/scenario.md) — declarative scenario ownership
- [../current/dynamics.md](../current/dynamics.md) — runtime model selection and `StateLayout`
- [../current/propagation.md](../current/propagation.md) — `PropagationService`
- [../current/trajectory.md](../current/trajectory.md) — Trajectory materialization
- [../current/spacecraft.md](../current/spacecraft.md) — `SpacecraftState`
- [../current/cr3bp.md](../current/cr3bp.md) — CR3BP services consuming Hamiltonian artifacts
- [cleanup.md](cleanup.md) — magic constant centralization

## Domain Math vs Runtime Dynamics

Keep the split strict:

- `native/core/src/dynamics/hamiltonian/**` owns domain artifacts:
  polynomial systems, transforms, Lie-series operations,
  center-manifold / normal-form helpers.
- `native/core/src/dynamics/center_manifold/**` and
  `native/core/src/dynamics/cr3bp/**` consume those artifacts for analysis.
- `native/core/src/dynamics/dynamics/hamiltonian.rs` owns the executable
  model that participates in propagation.

Bindings and Python transport typed Hamiltonian input into native boundaries.
They do not define a separate public Hamiltonian runtime engine.

## New Targets

### Term Selection Deduplication

`center.rs` and `normal.rs` in `native/core/src/dynamics/hamiltonian/`
duplicate term-selection logic 3 times. Extract into a shared function:

```rust
// native/core/src/dynamics/hamiltonian/shared.rs

pub(super) fn select_and_accumulate_terms(
    hamiltonian: &Poly,
    degree: usize,
    predicate: impl Fn(&C64, &[usize]) -> bool,
    tables: &IndexTables,
) -> Poly;
```

Both `center.rs` and `normal.rs` call this with their respective predicates.

### Tolerance Centralization

Magic tolerances (`1e-14`, `1e-30`) scattered across 4 files must become
named constants in a shared config:

```rust
// native/core/src/dynamics/hamiltonian/mod.rs

pub(crate) const COEFF_ZERO_TOL: f64 = 1e-14;
pub(crate) const SMALL_DIVISOR_TOL: f64 = 1e-30;
```

Use named constants, not a config struct. These are algorithm internals
that should not be user-configurable. A config struct would be premature
abstraction for fixed mathematical thresholds.

### construction.rs Decomposition

`construction.rs` (9 public functions / 430 LOC: `build_t_polynomials`,
`build_r_polynomials`, `build_a_polynomials`, `build_potential_u`,
`build_kinetic_energy`, `build_rotational_terms`,
`build_hamiltonian_collinear`, `build_hamiltonian_triangular`,
`build_lindstedt_poincare_rhs`) must split into exactly 2 files:

**File 1: `native/core/src/dynamics/hamiltonian/recurrences.rs`**

Owns T, R, A polynomial recurrence construction:

```rust
pub(super) fn build_t_recurrence(
    tables: &IndexTables,
    max_degree: usize,
) -> Poly;

pub(super) fn build_r_recurrence(
    tables: &IndexTables,
    max_degree: usize,
) -> Poly;

pub(super) fn build_a_recurrence(
    tables: &IndexTables,
    max_degree: usize,
    mu: f64,
) -> Poly;
```

**File 2: `native/core/src/dynamics/hamiltonian/assembly.rs`**

Owns kinetic energy, potential energy, rotation terms, and final
Hamiltonian assembly:

```rust
pub(super) fn build_kinetic_hamiltonian(
    tables: &IndexTables,
    max_degree: usize,
) -> Poly;

pub(super) fn build_potential_hamiltonian(
    t: &Poly,
    r: &Poly,
    a: &Poly,
    tables: &IndexTables,
    max_degree: usize,
) -> Poly;

pub(super) fn build_rotational_terms(
    tables: &IndexTables,
    max_degree: usize,
) -> Poly;

pub(super) fn assemble_cr3bp_hamiltonian(
    kinetic: &Poly,
    potential: &Poly,
    rotation: &Poly,
    tables: &IndexTables,
) -> Poly;
```

### Function Rename Mapping

The target signatures use clarified names. Old functions are renamed,
not preserved as dead code:

| Current name (construction.rs) | Target name | Target file |
|-------------------------------|------------|-------------|
| `build_t_polynomials` | `build_t_recurrence` | recurrences.rs |
| `build_r_polynomials` | `build_r_recurrence` | recurrences.rs |
| `build_a_polynomials` | `build_a_recurrence` | recurrences.rs |
| `build_kinetic_energy` | `build_kinetic_hamiltonian` | assembly.rs |
| `build_potential_u` | `build_potential_hamiltonian` | assembly.rs |
| `build_rotational_terms` | `build_rotational_terms` (unchanged) | assembly.rs |
| `build_hamiltonian_collinear` | `assemble_cr3bp_hamiltonian` | assembly.rs |
| `build_hamiltonian_triangular` | (merged into `assemble_cr3bp_hamiltonian` via parameter) | assembly.rs |
| `build_lindstedt_poincare_rhs` | `build_lindstedt_poincare_rhs` (unchanged) | assembly.rs |

All callers of the old names must be updated. After migration,
`grep -r "build_t_polynomials\|build_potential_u\|build_kinetic_energy"` returns zero hits.

### Migration

1. Create `recurrences.rs` and `assembly.rs` in
   `native/core/src/dynamics/hamiltonian/`.
2. Move and rename T/R/A builder functions from `construction.rs` to `recurrences.rs`.
3. Move and rename kinetic, potential, rotation, and assembly functions to
   `assembly.rs`.
4. Delete `construction.rs`. Do not keep it as a re-export shell — the
   parent `hamiltonian/mod.rs` declares the submodules directly.
5. Add `mod recurrences; mod assembly;` to `hamiltonian/mod.rs`.
6. `build_lindstedt_poincare_rhs()` goes into `assembly.rs` (it assembles
   RHS polynomials from recurrence data, same concern as final assembly).

### Acceptance

- `center.rs` and `normal.rs` share term-selection via `select_and_accumulate_terms()`.
- Zero bare `1e-N` tolerance literals in algorithm-controlling conditionals.
- `construction.rs` does not exist as a monolithic file. `recurrences.rs`
  and `assembly.rs` exist with the function signatures above.
- Each file is under 250 LOC (430 total / 2 files; small overhead from
  new module headers and imports).
- All Hamiltonian / normal-form tests pass.
