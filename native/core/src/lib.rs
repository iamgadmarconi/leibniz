pub mod adcs;

// Grandfathered clippy suppressions (M4 integration, 2026-07-02).
//
// The workspace denies `clippy::all`, and the pinned channel is a floating
// nightly, so newly stabilized lints periodically start firing on long-frozen
// code. The current nightly (clippy 0.1.98) reports ~200 findings in the
// pre-ADCS modules below — validated numerics code (integrators, NRLMSIS,
// frames, transfers) whose bit-identical behavior is a test invariant and
// which the ADCS milestones must not rewrite. Each module carries exactly the
// lint set it triggers today; `adcs` (and `runtime`) stay fully linted.
// Remove entries as the legacy modules are cleaned up.
#[allow(clippy::too_many_arguments, clippy::type_complexity)]
pub mod analysis;
pub mod comms;
#[allow(
    clippy::clone_on_copy,
    clippy::collapsible_if,
    clippy::deref_addrof,
    clippy::doc_lazy_continuation,
    clippy::doc_overindented_list_items,
    clippy::double_ended_iterator_last,
    clippy::empty_line_after_doc_comments,
    clippy::field_reassign_with_default,
    clippy::get_first,
    clippy::inconsistent_digit_grouping,
    clippy::items_after_test_module,
    clippy::len_zero,
    clippy::manual_clamp,
    clippy::manual_contains,
    clippy::manual_is_multiple_of,
    clippy::manual_memcpy,
    clippy::module_inception,
    clippy::needless_range_loop,
    clippy::ptr_arg,
    clippy::redundant_clone,
    clippy::too_many_arguments,
    clippy::type_complexity,
    clippy::unnecessary_map_or,
    clippy::useless_vec
)]
pub mod dynamics;
#[allow(
    clippy::approx_constant,
    clippy::collapsible_if,
    clippy::doc_overindented_list_items,
    clippy::excessive_precision,
    clippy::field_reassign_with_default,
    clippy::inconsistent_digit_grouping,
    clippy::manual_memcpy,
    clippy::map_clone,
    clippy::needless_range_loop,
    clippy::redundant_clone,
    clippy::too_many_arguments,
    clippy::type_complexity,
    clippy::unnecessary_map_or
)]
pub mod environment;
#[allow(
    clippy::empty_line_after_doc_comments,
    clippy::manual_find,
    clippy::needless_range_loop,
    clippy::ptr_arg,
    clippy::redundant_clone,
    clippy::too_many_arguments,
    clippy::type_complexity
)]
pub mod math;
#[allow(
    clippy::collapsible_if,
    clippy::iter_cloned_collect,
    clippy::manual_clamp,
    clippy::redundant_clone,
    clippy::too_many_arguments
)]
pub mod mission;
pub mod power;
pub mod runtime;
pub mod simulation;
