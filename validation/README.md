# Leibniz Validation Suite

This directory contains mission-analysis validation cases for `leibniz`.
The intent is to follow the same validation shape used by GMAT and Orekit:
compare against independent truth when possible, then keep accepted results as
non-regression baselines with explicit tolerances and source metadata.

## Test Classes

- `analytic`: closed-form or invariant-based checks, such as harmonic
  oscillators, two-body conics, frame identity, and CR3BP Jacobi conservation.
- `external`: checks against published data, SPICE kernels, Orekit, GMAT,
  Vallado, or model reference files.
- `regression`: frozen `leibniz` outputs that were accepted after review.
- `slow`: large matrix or long-duration cases intended for nightly runs.

## Execution Layers

- Native correctness lives in `native/core/tests/validation.rs`.
- Python public API validation lives in `python/tests/validation/`.
- Case metadata lives in `validation/cases/`.
- Source metadata lives in `validation/sources.yml`.
- Baseline data should be placed under `validation/baselines/<source>/`.
- Manifest-driven trajectory baselines live in
  `validation/baselines/trajectory_cases.json` and are executed by
  `python/tests/validation/test_trajectory_baselines.py`.
- Manifest-driven event baselines live in
  `validation/baselines/event_cases.json` and are executed by
  `python/tests/validation/test_event_baselines.py`.
- The consolidated user-facing validation catalogue lives in
  `validation/VALIDATION_MATRIX.md`.

## Acceptance Rules

Every validation case should state:

- a stable `id`;
- the model family under test;
- the source or rationale for expected values;
- the numerical tolerance and units;
- whether it is fast enough for per-commit CI.

Every change that adds, removes, renames, or changes the acceptance criteria for
a validation test must update `validation/VALIDATION_MATRIX.md` in the same
change, including the latest measured result row for manifest-driven baseline
cases. `python/tests/validation/test_validation_documentation.py` enforces that
all registered case ids are listed there and all manifest-driven cases have a
latest-results entry.

For translated Orekit or GMAT cases, preserve behavior and tolerances rather
than copying implementation structure. If a case has no redistributable truth
data, record the independent validation run that accepted the baseline.

## Best Workflow For GMAT/Orekit Translations

1. Normalize trajectory exports to the seven-column CSV format documented in
   `validation/baselines/README.md`; normalize event exports to the event JSON
   format documented there.
2. Add a manifest case that describes the Leibniz propagation request and the
   expected baseline path.
3. Add or update the case id in `validation/cases/`.
4. Update `validation/VALIDATION_MATRIX.md` with the new test and acceptance
   criteria.
5. Keep source/version details in `validation/sources.yml`.
6. Run the validation pytest target. The same runner should handle all
   trajectory comparisons; only source adapters and manifests should vary.
