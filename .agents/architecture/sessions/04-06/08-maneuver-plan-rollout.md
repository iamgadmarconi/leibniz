# Session 08 - Maneuver Plan Rollout

## Goal

Propagation consumes `ManeuverPlan` instead of raw burn side data, planner output is distinct from the planning report, and the typed propagation boundary is ready for later finite-burn work.

## Preconditions

- Sessions 00 through 07 are complete.
- Typed propagation is the only propagation path left.

## Scope

- Modify `native/core/src/propagation/request.rs`; replace the temporary typed impulsive-burn payload with `ManeuverPlan`.
- Modify `native/core/src/propagation/service.rs`; prepare and execute maneuvers from `ManeuverPlan`.
- Modify `native/core/src/maneuvers/types.rs`; expand `ManeuverPlan` only as needed to be the propagation input contract instead of a bare burn list.
- Create `native/python/src/types/maneuver_plan.rs`; introduce `PyManeuverPlan`.
- Modify `native/python/src/types/mod.rs`; register `PyManeuverPlan`.
- Modify `native/python/src/types/propagation_request.rs`; carry `PyManeuverPlan` instead of burn side data.
- Modify `native/python/src/bindings/propagation.rs`; remove burn-specific request wiring and accept maneuver plans only.
- Modify `native/python/src/types/objectives.rs` and `native/python/src/bindings/objectives.rs`; keep the planning report separate from the executable plan object.
- Modify `python/leibniz/api/planner.py`; separate executable plan ownership from report data and stop converting plans back into raw burn lists for propagation.
- Modify `python/leibniz/api/propagator.py` and `python/leibniz/api/simulation.py`; consume `ManeuverPlan` instead of raw `_native.ImpulsiveBurn` lists.
- Create `python/tests/api/test_planner.py`; add planner-to-propagator parity coverage and report-vs-plan separation checks.
- Modify `python/tests/api/test_propagator.py` and `python/tests/api/test_simulation.py`; verify maneuver propagation works only through `ManeuverPlan`.

## Constraints

- Do not reintroduce burn dict parsing or new propagation entrypoints.
- Keep existing planner objective-solving physics and report fields stable unless a failing test forces a documented rename.
- Do not start finite-burn execution work beyond what `ManeuverPlan` needs to be the single maneuver input contract.

## Acceptance criteria

- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- `pytest python/tests/api/test_planner.py python/tests/api/test_propagator.py python/tests/api/test_simulation.py` passes.
- `git grep -n "PyManeuverPlan" -- native/python/src/types native/python/src/bindings python/leibniz/api` returns matches in the new plan path.
- `git grep -n "to_burn_specs" -- python/leibniz/api/planner.py` returns no matches.
- `git grep -n "ImpulsiveBurn" -- python/leibniz/api/propagator.py python/leibniz/api/simulation.py` returns no matches.

## Out of scope

- Finite-burn thrust modeling beyond plan plumbing.
- Objective dict-schema cleanup beyond what is required to separate plan from report.
- New planner features unrelated to propagation input ownership.

