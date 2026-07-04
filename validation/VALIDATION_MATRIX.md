# Leibniz Validation Matrix

This document is the user-facing catalogue for Leibniz validation coverage. It
summarizes the validation cases, acceptance criteria, comparison error metrics,
known validation status, and the maintenance rule for adding new cases.

## Maintenance Rule

Every change that adds, removes, renames, or changes the acceptance criteria for
a validation test must update this document in the same change.

The rule is enforced by
`python/tests/validation/test_validation_documentation.py`: every case id in
`validation/cases/*.yml`, `validation/baselines/trajectory_cases.json`, and
`validation/baselines/event_cases.json` must be listed in this document.

## How To Run

```powershell
python -m pytest python\tests\validation -q
cargo test -p native-core --test validation
```

The Python validation target runs manifest-driven trajectory and event
comparisons against stored baseline data. The native validation target runs core
invariants and reference checks without requiring the Python package layer.

## Acceptance Metrics

| Metric | Meaning |
| --- | --- |
| `time_abs_s` | Maximum absolute sample-time or event-time error, seconds. |
| `position_rss_km` | Maximum root-sum-square position error, kilometers. |
| `velocity_rss_km_s` | Maximum root-sum-square velocity error, kilometers per second. |
| `surface_abs_km` | Event surface residual, kilometers, for plane or sphere crossing surfaces. |
| `state_abs` | Maximum absolute state component error in the native units of the test. |
| `position_abs_km` | Maximum absolute position component error, kilometers. |
| `velocity_abs_km_s` | Maximum absolute velocity component error, kilometers per second. |
| `energy_abs_km2_s2` | Absolute specific orbital-energy drift, km^2/s^2. |
| `angular_momentum_rel` | Relative specific angular-momentum drift. |
| `jacobi_abs` | Absolute CR3BP Jacobi constant drift. |
| `error_ratio_min` | Minimum expected convergence-error reduction ratio. |
| `basis_abs` | Maximum absolute basis-vector orthonormality or alignment error. |
| `delta_v_abs_mps` | Absolute maneuver delta-v error, meters per second. |

Trajectory baseline failures report the maximum time, position RSS, and velocity
RSS errors. Event baseline failures report event edge, event time, position RSS,
velocity RSS, and event-surface residual errors. Analytic/native failures report
the domain-specific metric listed in the case table.

## Current Validation Status

As of 2026-07-03, the validation acceptance targets are expected to pass:

| Target | Expected Result |
| --- | --- |
| `python -m pytest python\tests\validation -q` | `34 passed`. |
| `cargo test -p native-core --test validation` | `11 passed`. |

Known non-validation issue observed during recent work: the broader
`cargo test -p native-core --lib` target has an unrelated barycenter-frame unit
test failure involving a missing positive gravitational parameter for Earth.
That failure is not part of the validation acceptance target above.

Recent validation errors caught and fixed:

| Area | Error Found | Validation Signal |
| --- | --- | --- |
| SRP | Cannonball SRP acceleration used inconsistent area units and the wrong sign. | `orekit_srp_cannonball_geo_short_arc` exceeded the Orekit position tolerance. |
| EGM/tesseral gravity | Non-zonal normalized associated Legendre terms were low by sqrt(2). | `orekit_egm2008_8x8_leo_short_arc` exceeded the Orekit position tolerance. |
| J2 | Native J2 sign convention was corrected before the higher-order cases were added. | Orekit J2/J3/J4 comparisons provide regression coverage. |

## Latest Measured Results

These are the measured maximum comparison errors from the latest accepted
manifest-driven validation run on 2026-05-15. Scientific notation is in the
units shown in the column headers.

### Trajectory Baselines

| Case | Max Time Abs (s) | Max Position RSS (km) | Max Velocity RSS (km/s) | Result |
| --- | ---: | ---: | ---: | --- |
| `baseline_harness_two_body_circular_quarter_arc` | 0.000e+00 | 1.591e-11 | 8.028e-15 | PASS |
| `orekit_two_body_leo_circular_one_period` | 0.000e+00 | 6.963e-11 | 5.518e-14 | PASS |
| `orekit_two_body_eccentric_one_period` | 0.000e+00 | 9.921e-10 | 8.785e-13 | PASS |
| `orekit_two_body_geo_circular_one_period` | 0.000e+00 | 1.849e-09 | 1.140e-13 | PASS |
| `orekit_two_body_molniya_one_period` | 0.000e+00 | 1.479e-08 | 1.232e-11 | PASS |
| `orekit_zonal_j2_leo_one_day` | 0.000e+00 | 7.431e-08 | 7.856e-11 | PASS |
| `orekit_zonal_j2_j3_j4_short_arc` | 0.000e+00 | 4.982e-11 | 2.425e-14 | PASS |
| `orekit_drag_exponential_leo_short_arc` | 0.000e+00 | 1.130e-11 | 5.227e-15 | PASS |
| `orekit_egm2008_8x8_leo_short_arc` | 0.000e+00 | 1.754e-11 | 1.331e-14 | PASS |
| `orekit_third_body_moon_leo_six_hours` | 0.000e+00 | 2.094e-08 | 1.714e-11 | PASS |
| `orekit_srp_cannonball_geo_short_arc` | 0.000e+00 | 8.078e-11 | 1.986e-15 | PASS |

### Event Baselines

| Case | Detected Edge | Time Abs (s) | Position RSS (km) | Velocity RSS (km/s) | Surface Abs (km) | Result |
| --- | --- | ---: | ---: | ---: | ---: | --- |
| `orekit_event_ascending_node_eccentric` | `rising` | 2.001e-11 | 1.598e-11 | 3.019e-14 | 5.684e-14 | PASS |
| `orekit_event_descending_node_eccentric` | `falling` | 2.728e-12 | 1.386e-11 | 3.468e-15 | 0.000e+00 | PASS |
| `orekit_event_radius_outbound_eccentric` | `rising` | 6.139e-12 | 3.569e-11 | 3.669e-14 | 1.819e-12 | PASS |
| `orekit_event_radius_inbound_eccentric` | `falling` | 1.692e-10 | 2.496e-10 | 1.579e-13 | 0.000e+00 | PASS |

### Non-Manifest Validation Results

The remaining analytic, public API, contract, and native validation tests are
assertion-based rather than baseline-comparison based. Their latest accepted
result is PASS through the validation commands above. When one of these tests
fails, pytest or Cargo reports the measured assertion value in the failure
message, using the acceptance metric listed in the analytic/native tables below.

## External Orekit Baselines

These cases compare Leibniz output against independently generated Orekit
baselines. Baseline files live under `validation/baselines/orekit/` or
`validation/baselines/orekit_events/`.

| Case | What It Validates | Acceptance Criteria |
| --- | --- | --- |
| `orekit_two_body_leo_circular_one_period` | Keplerian propagation for a circular LEO over one period. | `time_abs_s <= 1e-9`, `position_rss_km <= 1e-3`, `velocity_rss_km_s <= 1e-6`. |
| `orekit_two_body_eccentric_one_period` | Keplerian propagation for an eccentric Earth orbit over one period. | `time_abs_s <= 1e-9`, `position_rss_km <= 1e-3`, `velocity_rss_km_s <= 1e-6`. |
| `orekit_two_body_geo_circular_one_period` | Keplerian propagation for a near-equatorial GEO-radius circular orbit. | `time_abs_s <= 1e-9`, `position_rss_km <= 1e-3`, `velocity_rss_km_s <= 1e-6`. |
| `orekit_two_body_molniya_one_period` | Keplerian propagation for a Molniya-like eccentric inclined orbit. | `time_abs_s <= 1e-9`, `position_rss_km <= 1e-3`, `velocity_rss_km_s <= 1e-6`. |
| `orekit_zonal_j2_leo_one_day` | Holmes-Featherstone J2 gravity over one day. | `time_abs_s <= 1e-9`, `position_rss_km <= 1e-3`, `velocity_rss_km_s <= 1e-6`. |
| `orekit_zonal_j2_j3_j4_short_arc` | Holmes-Featherstone J2/J3/J4 gravity over a short LEO arc. | `time_abs_s <= 1e-9`, `position_rss_km <= 1e-3`, `velocity_rss_km_s <= 1e-6`. |
| `orekit_egm2008_8x8_leo_short_arc` | EGM2008 8x8 gravity with SPICE IAU_EARTH rotation over a LEO arc. | `time_abs_s <= 1e-9`, `position_rss_km <= 2e-3`, `velocity_rss_km_s <= 2e-6`. |
| `orekit_drag_exponential_leo_short_arc` | DragForce with an exponential co-rotating Earth atmosphere. | `time_abs_s <= 1e-9`, `position_rss_km <= 1e-3`, `velocity_rss_km_s <= 1e-6`. |
| `orekit_third_body_moon_leo_six_hours` | Lunar third-body perturbation using SPICE Moon ephemerides. | `time_abs_s <= 1e-9`, `position_rss_km <= 2e-3`, `velocity_rss_km_s <= 2e-6`. |
| `orekit_srp_cannonball_geo_short_arc` | Solar radiation pressure for a sunlit cannonball spacecraft. | `time_abs_s <= 1e-9`, `position_rss_km <= 2e-3`, `velocity_rss_km_s <= 2e-6`. |
| `orekit_event_ascending_node_eccentric` | Ascending-node event timing and state for an eccentric orbit. | `time_abs_s <= 1e-3`, `position_rss_km <= 5e-3`, `velocity_rss_km_s <= 5e-6`, `surface_abs_km <= 1e-6`. |
| `orekit_event_descending_node_eccentric` | Descending-node event timing and state for an eccentric orbit. | `time_abs_s <= 1e-3`, `position_rss_km <= 5e-3`, `velocity_rss_km_s <= 5e-6`, `surface_abs_km <= 1e-6`. |
| `orekit_event_radius_outbound_eccentric` | Outbound radius-crossing event timing and state. | `time_abs_s <= 1e-3`, `position_rss_km <= 5e-3`, `velocity_rss_km_s <= 5e-6`, `surface_abs_km <= 1e-6`. |
| `orekit_event_radius_inbound_eccentric` | Inbound radius-crossing event timing and state. | `time_abs_s <= 1e-3`, `position_rss_km <= 5e-3`, `velocity_rss_km_s <= 5e-6`, `surface_abs_km <= 1e-6`. |

## Analytic And Contract Cases

These cases use closed-form solutions, invariants, API contracts, GMAT-style
validation patterns, SPICE contracts, or published reference values.

| Case | What It Validates | Acceptance Criteria |
| --- | --- | --- |
| `analytic_harmonic_oscillator_dop853` | DOP853 on `x'' = -x` over one period. | `state_abs <= 1e-10`. |
| `hamiltonian_oscillator_public_api_closed_form` | Public Hamiltonian API quarter-period oscillator state. | `state_abs <= 1e-10`. |
| `gmat_style_two_body_forward_backward_closure` | Forward/backward two-body propagation closes on the initial state. | `position_abs_km <= 1e-6`, `velocity_abs_km_s <= 1e-9`. |
| `fixed_rk4_harmonic_oscillator_order` | Fixed-step RK4 fourth-order convergence trend. | `error_ratio_min >= 12`. |
| `two_body_eccentric_orbit_invariants` | Eccentric two-body energy and angular-momentum conservation. | `energy_abs_km2_s2 <= 1e-9`, `angular_momentum_rel <= 1e-10`. |
| `orekit_style_two_body_one_period_closure` | Circular Earth orbit closure on an analytic period grid. | `position_rss_km <= 1e-3`, `velocity_rss_km_s <= 1e-6`. |
| `baseline_harness_two_body_circular_quarter_arc` | Manifest CSV trajectory comparison harness canary. | `time_abs_s <= 1e-9`, `position_rss_km <= 1e-3`, `velocity_rss_km_s <= 1e-6`. |
| `event_plane_crossing_refinement` | Linear event crossing refinement to analytic event time and state. | `event_time_abs_s <= 1e-12`, `event_state_abs <= 1e-12`. |
| `frame_inertial_round_trip` | J2000 to ecliptic J2000 to J2000 frame round trip. | `state_abs <= 1e-12`. |
| `spice_body_state_contract` | Body state lookup uses numeric NAIF IDs and observer-relative SPICE state. | `state_abs <= 0`. |
| `lambert_vallado_single_revolution` | Vallado single-revolution Lambert reference velocities. | `velocity_abs_km_s <= 1e-9`. |
| `keplerian_cartesian_round_trip` | Public API round-trip from Keplerian elements to Cartesian state. | `semi_major_axis_abs_km <= 1e-8`, `eccentricity_abs <= 1e-12`, `angle_abs_deg <= 1e-10`. |
| `cr3bp_jacobi_conservation` | CR3BP Jacobi constant conservation over a short Earth-Moon arc. | `jacobi_abs <= 1e-9`. |
| `cr3bp_triangular_libration_geometry` | Earth-Moon L4/L5 triangular libration point geometry. | `position_abs_nd <= 1e-12`, `rhs_abs_nd <= 1e-12`. |
| `j2_zonal_gravity_raan_regression` | J2 RAAN regression sign and approximate one-day scale. | `raan_abs_deg_per_day <= 0.7`. |
| `degree_four_zonal_gravity_short_arc` | Degree-4 zonal gravity produces finite short-arc departure from J2-only. | `position_delta_range_km` in `[1e-3, 1]`, `velocity_delta_range_km_s` in `[1e-7, 1e-3]`. |
| `srp_conical_eclipse_shadow_suppression` | Conical eclipse suppresses SRP in Earth shadow relative to sunlight. | `shadow_to_sunlight_ratio_max <= 0.1`. |
| `exponential_drag_low_orbit_energy_decay` | Exponential drag decreases specific orbital energy in low orbit. | `energy_drop_min_km2_s2 >= 1e-3`. |
| `nbody_third_body_moon_sun_perturbation` | Earth-only N-body matches two-body while Moon/Sun perturbations depart measurably. | `earth_only_state_abs <= 1e-12`, `third_body_position_delta_min_km >= 1e-3`. |
| `spice_time_utc_round_trip` | SPICE UTC-to-ET and ET-to-UTC round trip and J2000 offset. | `j2000_et_abs_s <= 1e-3`. |
| `lvlh_basis_orthonormal_public_api` | Public LVLH basis is orthonormal and radial axis tracks spacecraft position. | `basis_abs <= 1e-12`. |
| `impulsive_maneuver_epoch_delta_v` | Epoch-triggered VNB impulsive burn reports requested delta-v and alters along-track state. | `delta_v_abs_mps <= 1e-12`, `velocity_abs_km_s <= 1e-5`, `position_abs_km <= 1e-3`. |
| `access_elevation_geometry_raw` | Raw spherical-body elevation geometry for zenith, below-horizon, and nadir cases. | `elevation_abs_deg <= 1e-12`. |

## Native Validation Target

The native Rust validation target currently exercises these core cases:

| Test Function | Acceptance Criteria |
| --- | --- |
| `analytic_harmonic_oscillator_dop853_matches_closed_form_solution` | Final oscillator state component error below `1e-10`. |
| `fixed_rk4_harmonic_oscillator_order_error_scales_at_fourth_order` | Error reduction ratio greater than `12`. |
| `gmat_style_two_body_forward_backward_closure_returns_to_initial_state` | Position closure below `1e-6 km`; velocity closure below `1e-9 km/s`. |
| `two_body_eccentric_orbit_invariants_preserve_energy_and_angular_momentum` | Energy drift below `1e-9 km^2/s^2`; angular-momentum relative drift below `1e-10`. |
| `orekit_style_two_body_one_period_closure_closes_on_analytic_period` | Position RSS below `1e-3 km`; velocity RSS below `1e-6 km/s`. |
| `frame_inertial_round_trip_preserves_translational_trajectory` | Frame round-trip state error below `1e-12`. |
| `spice_body_state_contract_uses_naif_ids_and_observer_relative_state` | Exact mock-SPICE observer-relative state contract. |
| `event_plane_crossing_refinement_refines_linear_root_to_reference_time` | Event time and state error below `1e-12`. |
| `lambert_vallado_single_revolution_matches_departure_and_arrival_velocities` | Departure and arrival velocity component errors below `1e-9 km/s`. |
| `cr3bp_jacobi_conservation_preserves_jacobi_constant_over_short_arc` | Jacobi drift below `1e-9`. |
| `cr3bp_triangular_libration_geometry_l4_has_zero_rotating_frame_rhs` | L4 rotating-frame RHS components below `1e-12`. |

## ADCS Foundations (M0) Native Cases

These cases are in-module `cargo test -p native-core` unit tests (`#[cfg(test)]`
modules inside `native/core/src/math/numerics/quaternion.rs`,
`native/core/src/math/rng.rs`, `native/core/src/mission/attitude.rs`, and
`native/core/src/analysis/adcs/`), not part of the
`cargo test -p native-core --test validation` target above. M0 adds no
`validation/cases/*.yml` case ids and no baseline entries, so the
documentation-guard scan is unaffected. External attitude baselines
(Basilisk / NASA-42 / Orekit attitude) arrive in M12.

| Test Function | Acceptance Criteria |
| --- | --- |
| `quat_mul_matches_nalgebra_product_for_fixed_pairs` | Canonicalized Hamilton products match the nalgebra oracle within `1e-14` per component over 20+ fixed pairs. |
| `quat_mul_conjugate_yields_identity` | `q ⊗ q*` equals identity within `1e-14` per component. |
| `quat_to_dcm_matches_nalgebra_rotation_matrix` | DCM entries match nalgebra within `1e-14`. |
| `quat_to_dcm_produces_orthonormal_matrix_with_unit_determinant` | `C·Cᵀ = I` and `det(C) = 1` within `1e-14`. |
| `quat_from_dcm_roundtrips_fixed_set_and_branch_stress_cases` | Roundtrip error angle below `1e-14 rad`, including 179.9-degree Shepperd branch-stress cases. |
| `quat_body_to_inertial_convention_rotates_x_to_y` | Frozen sign contract (exact geometry): +90 degrees about body +z maps body +x to inertial +y within `1e-15`, and `quat_rotate_inv` inverts it. |
| `quat_rotate_matches_dcm_and_inverse_roundtrips` | `quat_rotate` matches the DCM product and rotate/rotate-inv roundtrips within `1e-14`. |
| `quat_kinematics_rk4_propagation_matches_closed_form_z_spin` | RK4-propagated `q̇ = ½ q ⊗ (0, ω_B)` matches the closed-form z-spin within `1e-9 rad`. |
| `quat_kinematics_matches_body_rate_right_multiplication_oracle` | Frozen kinematics convention guard: `q̇` matches the explicit right-multiplication oracle `½ q ⊗ (0, ω)` within `1e-14` over the fixed non-identity set, and the flipped (inertial-rate, left-multiplication) order provably disagrees for a generic attitude. |
| `quat_kinematics_rk4_propagation_from_generic_attitude_matches_closed_form` | RK4 from a non-identity attitude with `ω` not parallel to the initial rotation axis matches `q0 ⊗ exp(½ ω t)` within `1e-9 rad`; the flipped-convention closed form is separated by > 0.1 rad, so a multiplication-order flip fails. |
| `quat_angle_and_rotation_vector_recover_axis_angle_inputs` | Angle recovered within `1e-14 rad`; rotation vector within `1e-13` per component, including the small-angle branch. |
| `quat_from_dcm_rejects_non_orthonormal_and_improper_matrices` | Scaled, reflected (`det = -1`), and non-finite matrices raise validation errors (exact). |
| `stream_seed_42_matches_frozen_regression_values` | First 8 xorshift64 outputs for seed 42 are bit-exact against frozen constants. |
| `stream_seed_0_is_whitened_well_defined_and_distinct_from_seed_42` | Seed-0 stream is bit-exact, nonzero, and distinct from the seed-42 stream. |
| `gaussian_seed_7_matches_frozen_bit_patterns` | First 6 Gaussian draws for seed 7 are bit-exact via `f64::to_bits` (tolerance 0 — this is the replay invariant). |
| `substreams_are_deterministic_and_decorrelated` | Same-named substreams are bit-identical for 100 draws; different names or master seeds diverge within 4 draws. |
| `gaussian_pair_caching_consumes_two_uniforms_per_pair` | Frozen draw order: 3 Gaussians advance the stream by exactly 4 uniforms (bit-exact stream alignment). |
| `fixed_seed_statistics_are_sane` | Over 200k draws: Gaussian `abs(mean) < 0.01`, `abs(stddev - 1) < 0.01`; uniform samples in `[0, 1)` with mean within `0.005` of `0.5`. |
| `mass_properties_diagonal_spd_passes_and_reports_principal_moments` | Diagonal SPD inertia accepted; principal moments within `1e-12 kg·m²`. |
| `mass_properties_off_diagonal_spd_matches_nalgebra_eigenvalues` | Off-diagonal SPD principal moments match nalgebra `SymmetricEigen` within `1e-10`. |
| `mass_properties_rejects_non_symmetric_inertia` | Asymmetric inertia rejected (exact accept/reject). |
| `mass_properties_rejects_negative_definite_inertia` | Non-positive principal moment rejected with a positive-definite error. |
| `mass_properties_rejects_triangle_inequality_violation` | `I1 + I2 < I3` rejected with a triangle-inequality error. |
| `attitude_subsystem_rejects_duplicate_wheel_names` | Duplicate per-category component names rejected; cross-category duplicates allowed (`attitude_subsystem_allows_duplicate_names_across_categories`). |
| `spacecraft_with_attitude_carries_subsystem_through` | `Spacecraft::with_attitude` validates and exposes the subsystem via `Spacecraft::attitude` (exact). |
| `validate_accepts_well_formed_three_sample_view` | Well-formed `AdcsTelemetryView` passes contract validation (exact). |
| `validate_rejects_malformed_views` | Non-monotonic/repeated times, wrong channel lengths, non-unit quaternions, malformed wheel channels, bad or chronologically unsorted desat/mode records all raise validation errors (exact). |
| `wheel_accessors_use_sample_major_flat_indexing` | `wheel_momentum_at`/`wheel_torque_at` follow `[sample * wheel_count + wheel]` indexing (exact). |
| `constant_offset_series_and_stats_match_closed_form` | Constant cross-boresight offset: per-sample total/cross/about and mean/RMS/max/p95 within `1e-12 rad`; `total² = cross² + about²` within `1e-15`. |
| `pure_boresight_roll_is_entirely_about_component` | Pure roll: about-boresight equals the roll angle and cross equals zero within `1e-12 rad`. |
| `sampled_sinusoid_stats_match_analytic_values` | Rectified-sinusoid error: RMS `A/sqrt(2)` and max `A` within `1e-3` relative; nearest-rank p95 within `2e-3` relative. |
| `compliance_step_yields_exact_fraction_and_interval` | Step compliance: pairwise-compliant-time fraction exactly `49/100`, single interval `(0, 49) s`, `accuracy_pass = false` (exact). |
| `inertial_direction_errors_match_cone_geometry` | Spin-cone geometry: aligned boresight error `0`, offset boresight error equals the cone half-angle within `1e-12 rad`. |
| `constant_rate_stability_windows_match_closed_form` | Constant-rate error growth against a held reference: windowed rate RMS equals `ω` within `1e-12 rad/s`; windowed error-boresight drift equals `ω·window` within `1e-9 rad`; pass/fail flips with the drift bound. |
| `perfect_tracking_of_commanded_motion_has_zero_drift_and_rate_rms` | Perfectly tracked commanded-motion profile (`q_true == q_ref` rotating at orbital-like rate): windowed drift and rate RMS are zero (within `1e-10`/`1e-12`) and pass arbitrarily tight stability bounds — drift is measured relative to the reference, not as absolute inertial motion. |
| `inertial_direction_reference_drift_is_absolute_boresight_motion` | Inertial-direction reference: windowed drift equals the absolute inertial boresight motion `ω·window` within `1e-9 rad` (the target direction is fixed). |
| `non_uniform_grid_statistics_are_time_weighted` | Non-uniform sample grid: pointing mean/RMS and the windowed rate RMS equal the trapezoidal time-weighted closed forms within `1e-12` (not the biased arithmetic sample means). |
| `fully_compliant_non_uniform_grid_passes_accuracy_exactly` | Fully compliant run on an irregular accumulated-tick grid: `accuracy_pass = Some(true)` (sample-level verdict, no float equality on the accumulated fraction) and `compliant_fraction` stays inside `[0, 1]`. |
| `assess_agility_commanded_angle_matches_transition_quaternions_exactly` | Commanded slew angle from `q_from`/`q_to` within `1e-12 rad`. |
| `assess_agility_exponential_decay_matches_analytic_entry_and_settle` | Exponential settle closed form: first entry lands on the first grid time at or after `tau·ln(theta0/tol)` (exact to the sample grid, compared within `1e-12`); settle coincides with entry for monotonic decay. |
| `assess_agility_re_excursion_delays_settle_and_sets_post_entry_peak` | Re-excursion pushes settle to the first grid time after the last out-of-tolerance sample; post-entry peak error equals the excursion amplitude within `1e-12`. |
| `assess_agility_two_transitions_split_segments_without_leakage` | Segment-per-transition: per-slew entry/settle/peak-rate and max/mean settle aggregates match hand values within `1e-12` with no cross-segment leakage. |
| `assess_agility_never_settling_and_short_hold_yield_none` | Never-settling and hold-window-does-not-fit cases return `None` for entry/settle (exact). |
| `assess_budgets_sinusoid_momentum_peak_and_fraction` | Sinusoidal momentum: peak `A` and momentum fraction `A/cap` within `1e-12`; no saturation below capacity; fraction `None` without capacities. |
| `assess_budgets_torque_rms_matches_sinusoid_closed_form` | Time-weighted torque RMS matches `A/sqrt(2)` within `1e-3` relative over 5 exact periods; peak within `1e-3` relative. |
| `assess_budgets_non_uniform_grid_metrics_are_time_weighted` | Non-uniform sample grid: torque RMS and mean power equal the trapezoidal time-weighted closed forms within `1e-12` (dense sampling of one interval does not skew the budgets). |
| `assess_budgets_counts_saturation_runs_and_time` | Two 10-sample saturated runs on a 1 s grid: exactly 2 saturation events and 18 s saturated time (exact). |
| `assess_budgets_power_matches_linear_ramp_closed_form` | Power model `P = abs(τ·ω_w)/η + P_idle` on a linear momentum ramp: mean 3 W and peak 4 W within `1e-12`; `None` without a power model. |
| `assess_budgets_summarizes_desat_events` | Desat summary: count 3, mean interval 200 s (exact), total removed momentum `Σ abs(Δh) = 1.5 N·m·s` within `1e-12`; interval `None` for < 2 events; out-of-order desat logs rejected by contract validation (never a negative cadence). |
| `assess_budgets_validates_config_and_required_channels` | Wrong-length/non-positive limits and out-of-range efficiency rejected; missing momentum channel with `wheel_count > 0` rejected; two-wheel RSS momentum peak `5.0` within `1e-12` (axis-agnostic aggregate). |

## Rigid-Body Attitude Dynamics (M1) Native Cases

These cases are in-module `cargo test -p native-core` unit tests (`#[cfg(test)]`
modules inside `native/core/src/dynamics/attitude/`,
`native/core/src/dynamics/dynamics/service.rs`,
`native/core/src/runtime/rigid_body_layout.rs`, and
`native/core/src/mission/spacecraft.rs`), plus the
`native/core/tests/rigid_body_layout_audit.rs` public-API integration file
(`cargo test -p native-core --test rigid_body_layout_audit`), not part of the
`cargo test -p native-core --test validation` target above. M1 adds no
`validation/cases/*.yml` case ids and no baseline entries, so the
documentation-guard scan (`python/tests/validation/test_validation_documentation.py`)
is unaffected. External attitude baselines (Basilisk / NASA-42 / Orekit
attitude) arrive in M12. Two M1 cases were renamed when M3 extended them and
now live in the M3 section below: `constructor_rejections_cover_m1_limits`
became `constructor_rejections_cover_m3_limits`, and
`propagation_service_rejects_rigid_body_initial_state_with_clear_error`
became `propagation_service_rejects_rigid_body_initial_state_without_spec`.

| Test Function | Acceptance Criteria |
| --- | --- |
| `torque_free_axisymmetric_top_matches_analytic_precession` | Torque-free axisymmetric top (`J = diag(10, 10, 6) kg·m²`, `ω_0 = [0.1, 0, 1] rad/s`): attitude error vs the closed-form precession/spin composition `q(t) = q_H(αt) ⊗ q_z(βt)` below `1e-9 rad` and body rates within `1e-10 rad/s` per component at every 10 s sample over 1000 s. |
| `torque_free_tri_inertial_conserves_energy_and_momentum` | Torque-free tri-inertial body from a generic attitude: relative drift of inertial angular momentum `H_I = C_BI(q/‖q‖)·(Jω)` and rotational kinetic energy `T = ½ω·Jω` at or below `1e-10` at every 5 s sample over 2000 s; raw quaternion norm drift `≤ 1e-9`. |
| `dzhanibekov_intermediate_axis_flip_conserves_invariants` | Intermediate-axis spin (`ω_y = 1 rad/s` + `0.02 rad/s` seed): the flip occurs in both signs (`min ω_y < -0.9`, subsequent `max ω_y > 0.9 rad/s`) over 300 s while `H_I` and `T` relative drift stay at or below `1e-10`. |
| `gravity_gradient_libration_frequency_matches_linearized_analytic` | Attitude-only gravity-gradient pitch libration (0.5 deg offset from LVLH on a circular 7000 km orbit): zero-crossing-estimated frequency within `1e-3` relative of the linearized analytic `n·sqrt(3(I_x - I_z)/I_y)`; out-of-plane roll/yaw error `≤ 1e-6 rad`; amplitude bounded by twice the initial offset. |
| `gg_torque_matches_closed_form_at_45_degrees` | Gravity-gradient torque at 45 deg off principal axes: `τ_y = 3μ/r³ · (I_1 - I_3)/2` within `1e-12` relative; off-plane components `≤ 1e-25 N·m` absolute. |
| `gg_torque_vanishes_for_principal_axis_alignment` | Zero torque (exact `0.0` per component) for nadir along each principal axis. |
| `gg_torque_vanishes_for_spherical_inertia` | Zero torque (exact `0.0` per component) for spherical inertia at a generic attitude/position. |
| `gg_torque_scales_with_inverse_cube` | Doubling the orbit radius scales the torque by exactly `1/8` within `1e-12` relative. |
| `gg_torque_rotates_position_into_body_frame` | Frozen body-to-inertial convention guard: torque matches the hand-rotated `u_B` closed form within `1e-12` relative (residuals `≤ 1e-19` on zero components). |
| `prepared_rigid_body_two_body_passthrough_preserves_translational_state` | `prepare_dynamics`-composed coupled rigid body over two-body: translational block matches a plain `Translational6` run componentwise within `1e-12 km / km/s` on a shared fixed-step RK8 grid over 3600 s. |
| `rigid_body_wraps_perturbed_base_with_perturbations_inside` | Frozen composition order: J2-perturbed coupled rigid body declares the composed `pert.*` accel term and matches the plain perturbed translational run within `1e-12` on the shared fixed-step grid. |
| `attitude_only_request_routes_through_prepare_dynamics` | Attitude-only request prepares to a 7-dim model with `StateLayout::RigidBody`; torque-free propagation keeps the quaternion norm drift `≤ 1e-9` over 600 s. |
| `torque_diagnostics_report_gravity_gradient_term_along_trajectory` | Torque diagnostics declare exactly `torque.gravity_gradient.0`, sample every trajectory point with finite values, and the `t = 0` sample matches a direct `GravityGradientTorque` evaluation within `1e-12` relative. |
| `rigid_body_request_validation_rejects_unsupported_combinations` | Layout/spec mismatch, non-RigidBody request layout, maneuver forces, and attitude-only perturbations all rejected with named errors (exact accept/reject). |
| `coupled_rigid_body_delegates_translational_rhs_exactly` | Coupled RHS blocks are bit-exact: translational prefix equals a fresh two-body RHS, quaternion block equals `quat_kinematics(q, ω)`, omega block equals `-J⁻¹(ω × Jω)` (tolerance 0). |
| `layout_dims_and_offsets_cover_all_block_combinations` | `RigidBodyLayout` dims/offsets match hand-computed expectations over all coupled/mass/wheel/gimbal combinations (exact). |
| `layout_rejects_mass_without_coupling` | `has_mass && !coupled` rejected (exact reject). |
| `state_layout_expected_dim_delegates_to_rigid_body_layout` | `StateLayout::RigidBody(layout).expected_dim() == Some(layout.dim())`; layouts with different counts are distinct under `Eq` (exact). |
| `codec_roundtrips_bit_exactly_for_all_modes` | `RigidBodyState` decode/encode/encode_into roundtrips bit-exactly for coupled+mass+wheels+gimbals, coupled-without-mass, and attitude-only layouts (tolerance 0). |
| `codec_rejects_wrong_length_and_mismatched_blocks` | Wrong vector lengths, wheel/gimbal vector length mismatches, and mass-block presence mismatches rejected (exact reject). |
| `normalized_quat_projects_and_rejects_degenerate` | Project-on-read: scaled quaternion normalizes within `1e-15`; zero-norm block rejected as degenerate; structural decode accepts drifting norms (exact). |
| `rigid_body_state_roundtrips_through_state_vector` | `SpacecraftState::rigid_body` encodes the canonical block order `[r, v][m][q, ω][h]` exactly and `from_state_vector` roundtrips to an equal state (tolerance 0). |
| `attitude_only_rigid_body_state_roundtrips_without_translational_block` | Attitude-only state encodes to the 7-element `[q, ω]` vector, roundtrips exactly, and `translational_components()` rejects with an attitude-only error (exact). |
| `rigid_body_state_rejects_invalid_inputs` | Non-unit quaternion (norm error `1e-3` vs `1e-9` tolerance), missing/forbidden translational block, mass-block mismatches, and wrong wheel/gimbal lengths rejected (exact reject). |
| `kepler_reference_orbit_matches_closed_form_circular_motion` | `ReferenceOrbit::Kepler` circular-orbit samples match the closed form within `1e-8 km` / `1e-11 km/s`. |
| `sampled_reference_orbit_reads_back_trajectory_knots` | `ReferenceOrbit::Sampled` returns trajectory knot r/v exactly; non-translational layouts rejected by `validate` (exact). |
| `rigid_body_spec_validation_rejects_inconsistent_shapes` | Coupled-with-orbit, attitude-only-without-orbit, layout/suite wheel-count disagreement (both counts named; a matching suite accepts), layout-gimbal/suite-CMG-count disagreement (both counts named; a matching CMG suite accepts — the M6 rule that replaced the M3 gimbal freeze), invalid actuator suites, invalid torque configs, and invalid reference orbits rejected (exact accept/reject). |
| `compose_entry_points_enforce_layout_mode` | `compose_rigid_body` yields the 13-dim decorator and rejects attitude-only specs; `build_attitude_only` yields the 7-dim model and rejects coupled specs; M3: a 1-wheel suite plus a held command source composes to the layout's full dimension (8 attitude-only, 14 coupled) and commands without a suite are rejected by both entries (exact). |
| `trajectory_state_at_materializes_rigid_body_states` | Audit (public API): `Trajectory::new` accepts RigidBody metadata (dim = `layout.dim()`); `state_at(mid)` yields a `StateLayout::RigidBody` state with `attitude()` present and translational components within `1e-12` of the linear interpolant. |
| `trajectory_frame_conversion_rejects_rigid_body_layout` | Audit (public API): `supports_frame_conversion()` is `false` for RigidBody metadata; `transform_frame` and `to_target_frame` toward an inertial target frame reject with layout-naming errors (exact reject). |
| `transfer_requests_reject_rigid_body_trajectories` | Audit (public API): `TransferRequest::from_spec` with a Lambert trajectory-lookup spec over rigid-body trajectories returns an error containing "rigid-body" (exact reject). |
| `rigid_body_state_vector_dimension_mismatches_reject` | Audit (public API): `SpacecraftState::from_state_vector` rejects a wrong-length rigid-body vector and a correct-length vector with a non-unit quaternion (norm error `1e-3`) (exact reject). |
| `spacecraft_state_rigid_body_roundtrip_is_public_api` | Audit (public API): `SpacecraftState::rigid_body` plus `to_state_vector`/`from_state_vector` roundtrips bit-exactly through the public seam (tolerance 0; keeps the M3/M4 seam open). |

## Environmental Torques (M2) Native Cases

These cases are in-module `cargo test -p native-core` unit tests (`#[cfg(test)]`
modules inside `native/core/src/environment/magnetics/`,
`native/core/src/environment/eclipse/`,
`native/core/src/dynamics/attitude/torques/`, and
`native/core/src/dynamics/dynamics/perturbations/srp.rs`), not part of the
`cargo test -p native-core --test validation` target above. M2 adds no
`validation/cases/*.yml` case ids and no baseline entries, so the
documentation-guard scan (`python/tests/validation/test_validation_documentation.py`)
is unaffected. The eclipse geometry was ported bit-identically from
`perturbations/srp.rs`, so the existing external Orekit SRP baselines double
as regression coverage for the shared shadow home. External field/torque
baselines (full IGRF, Basilisk / NASA-42 / Orekit attitude) arrive in M12.

| Test Function | Acceptance Criteria |
| --- | --- |
| `dipole_equator_point_matches_spherical_harmonic_closed_form` | ECEF field at `[7000, 0, 0] km` matches the degree-1 Schmidt semi-normalized closed form (`B_x = 2C·g11`, `B_y = -C·h11`, `B_z = -C·g10`, `C = (a/r)³`) within `1e-12` relative per component. |
| `dipole_axis_and_equator_magnitudes_and_ratio` | Along the dipole axis at `r = 2a`: `abs(B) = 2·abs(m)·(a/r)³` parallel to `m̂`; perpendicular: half that magnitude, antiparallel; pole/equator ratio exactly 2 and `1/8` scaling on doubling `r` — all within `1e-12` relative. |
| `dipole_secular_rates_shift_coefficients_linearly` | `g10/g11/h11` recovered from the epoch-2030 field equal the epoch-2025 values plus 5 years of secular rates within `1e-12` relative. |
| `dipole_surface_magnitude_is_geophysical` | Surface `abs(B)` over 8 directions inside the geophysical band `[2.2e-5, 7.0e-5] T`. |
| `dipole_inertial_field_matches_hand_rotated_ecef` | Inertial evaluation matches the hand-rotated `R3(θ)` ECEF composition within `1e-14` relative; `abs(B)` rotation-invariant within `1e-14`. |
| `dipole_is_fail_soft_and_validates` | Non-finite positions, radii below 1 km, and non-finite `t_s` (inertial path) return exact `[0, 0, 0]`; out-of-window (`2019`, `2036`) and non-finite construction inputs rejected (exact accept/reject). |
| `config_validate_accepts_and_rejects_epoch_window` | Epoch window `[2020, 2035]`: interior point and both inclusive endpoints accepted; `2019`, `2036`, non-finite epochs, and non-finite `gmst0_rad` rejected (exact accept/reject). |
| `build_magnetic_field_constructs_dipole` | Registry builds the dipole config into a model with `model_id` exactly `dipole_igrf14_deg1`. |
| `cylindrical_full_sun_umbra_and_cylinder_edge` | Cylindrical closed forms are exact: sun-side point `1.0`, anti-sun axis point `0.0`, point outside the cylinder radius `1.0`. |
| `conical_umbra_penumbra_and_annular_closed_forms` | Deep umbra exactly `0.0`, unobstructed exactly `1.0`; annular fraction equals `1 − (α_body/α_sun)²` within `1e-12`; a sun-to-umbra transect is monotonically non-increasing, takes at least one value strictly inside `(0, 1)`, and ends exactly at `0.0`. |
| `shadow_fraction_dispatch_is_bit_exact` | `shadow_fraction` dispatch equals the direct cylindrical/conical functions bit-exactly via `f64::to_bits` (tolerance 0) at lit/umbra/penumbra/edge points. |
| `zero_radii_disable_shadowing` | Umbra geometry with a zero occulting-body or sun radius returns exactly `1.0` (shadowing disabled). |
| `shadow_fractions_fail_soft_to_fully_lit_on_non_finite_inputs` | Umbra geometry poisoned one input at a time (NaN/inf spacecraft, sun, body positions; NaN radii): both cylindrical and conical models return exactly `1.0` via `f64::to_bits` (never NaN, models agree on degenerate input). |
| `magnetic_torque_matches_hand_cross_product_bit_exactly` | Torque equals the hand-computed `m_res × quat_rotate_inv(q, B_I)` oracle bit-exactly (tolerance 0). |
| `magnetic_torque_is_perpendicular_to_field` | Over 3 fixed cases: `abs(τ·B_B) <= 1e-15·abs(τ)·abs(B_B)` and `abs(τ·m_res) <= 1e-15·abs(τ)·abs(m_res)` (exact-cancellation bound `1e-15` times the norm product), with nonzero torque. |
| `magnetic_torque_vanishes_for_aligned_dipole` | Dipole parallel to the body-frame field: every torque component at or below `1e-18 N·m`. |
| `magnetic_torque_is_fail_soft` | Non-finite positions and non-finite attitude quaternions each return exact `[0, 0, 0]`; NaN residual dipole rejected at construction (exact accept/reject). |
| `aero_torque_matches_drag_force_times_cp_offset` | Force/torque consistency: torque equals the drag-perturbation force (reconstructed in N from the `km/s²` acceleration) crossed with the CP offset within `1e-12` relative per component over 2 LEO states, all components nonzero. |
| `aero_torque_matches_drag_force_with_providers` | Force/torque consistency with the SAME ephemeris (position re-centering) and rotation (body-fixed lat/lon) providers as the drag force path over a lat/lon-dependent atmosphere: torque equals the reconstructed drag force crossed with the CP offset within `1e-12` relative per component, and differs from the provider-free fallback. |
| `aero_torque_magnitude_matches_si_closed_form_at_400km` | `abs(τ)` for a unit CP offset orthogonal to the force equals `½·ρ·c_d·A·v²` (SI, `v = 7670 m/s`, `ρ = 2.36e-12 kg/m³`) within `1e-3` relative. |
| `aero_force_opposes_relative_wind_with_corotation` | The force direction recovered from two CP offsets opposes the corotating relative wind `v − ω × r`: normalized dot equals `-1` within `1e-15`. |
| `aero_torque_zero_below_surface_and_in_vacuum` | Sub-surface altitude, zero density, and `r < 1 km` each return exact `[0, 0, 0]`. |
| `aero_torque_zero_for_zero_cp_offset` | Zero CP offset gives exact `[0, 0, 0]`. |
| `aero_torque_fail_soft_non_finite` | Non-finite position or velocity returns exact `[0, 0, 0]`. |
| `aero_constructor_rejects_degenerate_inputs` | Non-positive/non-finite `cd`/area, NaN CP offset, negative/NaN radius, NaN omega rejected; zero body radius (airless point body) accepted (exact accept/reject). |
| `srp_torque_matches_force_path_times_cp_offset` | Force/torque consistency: torque equals the SRP-perturbation force (reconstructed in N) crossed with the CP offset within `1e-12` relative per component over 2 positions, all components nonzero. |
| `srp_torque_zero_for_zero_cp_offset` | Zero CP offset gives exact `[0, 0, 0]`. |
| `srp_torque_zero_in_umbra` | Cylindrical umbra geometry gives exact `[0, 0, 0]`. |
| `srp_torque_sign_is_anti_sunward_lever` | Sun on `+x` at 1 AU, CP offset `+z`, identity attitude: `τ_x = τ_z = 0` exactly; `τ_y` matches the hand cross product `cp × [-P·c_r·A, 0, 0]` within `1e-15` relative and is negative. |
| `srp_torque_fail_soft` | Sun distance below 1 km, non-finite position, and non-finite quaternion each return exact `[0, 0, 0]`. |
| `srp_acceleration_is_zero_in_cylindrical_umbra` | Force path: cylindrical umbra acceleration is exactly `[0, 0, 0]` (shared shadow home wired into the perturbation). |
| `srp_conical_penumbra_scales_acceleration_by_nu` | Force path: penumbral acceleration equals `ν` times the unshadowed acceleration within `1e-12` relative per component, with `ν` strictly inside `(0, 1)` from the shared `conical_shadow_fraction`. |
| `srp_acceleration_fails_soft_on_non_finite_position` | Force path: NaN/±inf position components leave the acceleration accumulator at exact `[0, 0, 0]` (no NaN ingestion; mirrors the torque path's fail-soft guards). |
| `config_validate_rejects_invalid_magnetic_aero_srp_fields` | Exact accept/reject via `matches!` on `LeibnizError::Validation`: Magnetic NaN dipole and out-of-window epoch `2019.0` (delegated `MagneticFieldConfig::validate`) rejected; Aero `cd 0.0`, negative area, NaN CP offset, negative body radius, NaN omega rejected; Srp `cr 0.0`, negative area, NaN CP offset, negative radii rejected; well-formed variants of all four accepted. |
| `build_constructs_magnetic_and_aero_models_without_environment` | Magnetic + Aero configs build with `environment = None`; term ids exactly `[magnetic, aero]` (exact). |
| `build_srp_requires_resolved_environment` | Srp config with `environment = None` returns a validation error whose message contains "resolved environment" (exact reject). |
| `build_subtracts_com_offset_from_cp_offsets` | Reference-point conversion: with a nonzero COM offset, Aero/SRP configs whose CP offset equals the COM offset produce exactly `[0, 0, 0]` torque (zero lever arm) while the zero-COM build is nonzero; a nonzero lever arm matches a direct construction with `cp − com` bit-exactly. |
| `build_threads_environment_providers_into_aero_torque` | The built Aero torque matches a direct construction carrying the environment's central-body ephemeris + rotation providers bit-exactly, and differs from the provider-free fallback (force/torque atmosphere consistency). |
| `build_rejects_magnetic_torque_on_non_earth_central_body` | Magnetic config over a moon-centered environment returns a validation error naming the Earth-only constraint and the offending central body; Earth-centered and environment-free builds accept (exact accept/reject). |
| `build_constructs_all_four_torque_models_with_environment` | With a resolved environment carrying a fixed sun provider (single sample at `[1.495978707e8, 0, 0] km`), configs `[GravityGradient, Magnetic, Aero, Srp]` build with term ids exactly `[gravity_gradient, magnetic, aero, srp]` (exact). |
| `attitude_only_magnetic_torque_reports_diagnostics` | Attitude-only magnetic torque over a circular 7000 km Kepler orbit, RK4 600 s: diagnostics declare exactly `torque.magnetic.0`; every sampled value finite; quaternion norm drift at or below `1e-9`; the `t = 0` sample equals a direct `MagneticTorque` evaluation within `1e-12` relative. |
| `coupled_rigid_body_with_all_m2_torques_prepares_through_service` | Coupled rigid-body request with torques `[GravityGradient, Srp, Aero]` and a sun-provider environment prepares through `prepare_dynamics` to dim 13 with a finite RHS at a LEO state; the concrete construction declares channels exactly `[torque.gravity_gradient.0, torque.srp.1, torque.aero.2]` (exact). |
| `attitude_only_srp_without_environment_fails_cleanly` | `prepare_dynamics` on an attitude-only request whose spec carries an Srp torque and whose environment is `None` returns a validation error containing "resolved environment" (exact reject, no panic). |
| `torque_stack_is_bit_identical_across_rebuilds` | Deterministic-replay invariant: the four-model stack built twice from identical inputs yields bit-identical torques via `f64::to_bits` (tolerance 0) at 3 fixed snapshots (M2 uses no RNG). |

## Actuators and ZOH Command Segmentation (M3) Native Cases

These cases are in-module `cargo test -p native-core` unit tests (`#[cfg(test)]`
modules inside `native/core/src/dynamics/attitude/commands.rs`,
`native/core/src/dynamics/attitude/actuators/`,
`native/core/src/dynamics/attitude/rigid_body.rs`,
`native/core/src/dynamics/attitude/composition.rs`,
`native/core/src/dynamics/dynamics/request.rs`, and
`native/core/src/dynamics/propagation/`), plus the public-API integration
files `native/core/tests/rigid_body_layout_audit.rs` and
`native/core/tests/attitude_actuators_m3.rs`
(`cargo test -p native-core --test attitude_actuators_m3`), not part of the
`cargo test -p native-core --test validation` target above. M3 adds no
`validation/cases/*.yml` case ids and no baselines, so the
documentation-guard scan (`python/tests/validation/test_validation_documentation.py`)
is unaffected. External attitude baselines arrive in M12.

| Test Function | Acceptance Criteria |
| --- | --- |
| `zoh_lookup_is_right_continuous_and_holds_last_command` | Frozen right-continuous ZOH lookup over ticks `[0, 10, 25]`: `None` strictly before the first tick; command `k` at exactly `tick_k` (inclusive) and up to but excluding `tick_{k+1}`; the NEXT command at an interior boundary; the last command held at and arbitrarily far after the last tick (`t = 1e9`); `discontinuity_times()` equals the tick times (exact `Some`/`None` equality). |
| `zoh_binary_search_matches_linear_scan_reference` | 50 fixed non-uniform ticks: the `partition_point` binary-search lookup equals an independent linear-scan reference at 500 probe times spanning before/inside/after the schedule AND at every exact tick time (exact equality). |
| `zoh_construction_rejects_malformed_schedules` | `ZohCommandSchedule::new` rejects with `LeibnizError::Validation` naming the offense: empty vectors, times/commands length mismatch, equal/decreasing/NaN/infinite tick times, NaN wheel torque (naming tick index and field), RCS throttles above 1.0 or below 0.0, and ragged per-device counts across ticks (exact reject). |
| `segment_hold_resolves_lookups_at_the_segment_start` | Per-segment ZOH hold: with `begin_segment_hold(t_a)` active, `commands_at` returns the command active at `t_a` for every queried time including the segment's closed right endpoint (where the raw right-continuous lookup would return the NEXT command); a hold before the first tick resolves to `None`; `end_segment_hold` restores the frozen right-continuous lookup; clones never inherit a transient hold (exact `Some`/`None` equality). |
| `zoh_construction_rejects_oversized_tick_count` | `ZohCommandSchedule::new` rejects tick counts above `MAX_ZOH_COMMAND_TICKS = 250_000` with a validation error naming the limit (`MAX_T_EVAL_POINTS` spirit: every tick becomes an integration segment) and accepts a schedule exactly at the cap (exact accept/reject). |
| `actuator_commands_zeros_and_validate_cover_ranges` | `ActuatorCommands::zeros(2, 3, 1)` sizes each per-device vector exactly; `validate()` accepts the inclusive throttle bounds 0.0 and 1.0 and signed torques/dipoles (exact accept). |
| `zoh_device_count_accessors_report_first_command_shape` | `wheel_count`/`mtq_count`/`rcs_count` report the first command's per-device shape exactly (2/3/1). |
| `suite_spec_validation_covers_device_and_field_consistency` | Magnetorquers without a `magnetic_field` and a field without magnetorquers rejected with named errors; wheel-only, MTQ-plus-field, and RCS-only suites accepted; Earth-only guard: an `ActuatorSuite::build` over a moon-centered environment rejected naming the Earth-only constraint and the offending body, while Earth-centered and environment-free builds accept (exact accept/reject). |
| `wheel_torque_clamping_and_momentum_saturation` | A 0.5 N·m command on a 0.2 N·m wheel realizes `hdot == 0.2` and platform reaction exactly `-axis * 0.2` (`assert_eq`); at `h = ±max_momentum` torque into the saturated direction is zeroed while desaturation stays allowed (exact); with `commands == None`, `hdot == 0` and internal momentum equals `axis * h` exactly. |
| `mtq_torque_matches_hand_cross_product_and_clamps` | Three-orthogonal-MTQ torque equals the hand-accumulated `m_B × B_B` cross product bit-for-bit (`assert_eq`, same accumulation order); a 2×-limit dipole command produces a torque bit-identical to commanding the limit; `abs(τ·B_B) <= 1e-15·abs(τ)·abs(B_B)` with nonzero torque. |
| `rcs_evaluation_matches_propulsion_system_about_com` | Pure-couple RCS: net force exactly `[0, 0, 0]`, torque exactly `τ_origin − com × F` (`assert_eq`), mass flow reported exactly; with a nonzero COM offset the COM-referenced torque differs from the origin-referenced value and force/mass flow are reported exactly (exact). |
| `delta_inertia_and_command_length_validation` | The suite's `Δ = Σ_i I_ws,i s_i s_iᵀ` equals the hand-built outer-product sum exactly (`assert_eq`); wheel/MTQ/RCS command-length mismatches each rejected as `LeibnizError::Validation` and matching lengths accepted (exact accept/reject). |
| `wheel_rhs_blocks_match_hand_computed_euler_equation` | Actuated 8-dim RHS blocks are bit-exact (`assert_eq`): wheel slot carries `hdot = u`, quaternion block equals `quat_kinematics(q, ω)`, omega block equals `J_eff⁻¹(τ_act − ω × (J_eff ω + s·h))` hand-computed with the same helpers; `J_eff` equals `diag(10, 10, 8 − 0.05)`; the actuator-free path reproduces the M1 RHS bit-exactly (tolerance 0). |
| `h_inertial_conserved_through_wheel_spinup` | Three-wheel constant spin-up over 500 s (DOP853): relative drift of `H_I = C_BI(q/‖q‖)(J_eff ω + Σ s_i h_i)` at or below `1e-10` at every 5 s sample; rotational kinetic energy changes by more than `1e-6` relative (wheels do work); unclamped constant commands integrate to `h = u·T` within `1e-12`. |
| `bang_bang_wheel_slew_matches_analytic` | Rest-to-rest bang-bang wheel slew (±0.1 N·m, 10 s + 10 s, quaternion renormalized at the switch): final attitude error vs the analytic `θ = u_max T² / (4 J_eff,zz)` about +z at or below `1e-9` rad; final `ω` and wheel momentum at or below `1e-12`; `‖H_I‖ <= 1e-10` of the 1 N·m·s peak exchanged momentum at every sample of both legs. |
| `bdot_open_loop_detumble_dissipates_rotational_energy` | Tick-driven open-loop B-dot (gain 2e6, 10 s ticks, ~2 near-polar orbits, dipole field): final rotational kinetic energy at most `0.5` of the initial; the zero-gain control run conserves energy within `1e-8` relative at every tick (zero dipoles exert exactly zero torque). |
| `constructor_rejections_cover_m3_limits` | Exact accept/reject with named errors: layout wheel count vs suite wheel count disagreement (both counts named), layout gimbal count vs suite CMG count disagreement (both counts named — since M6 gimbal states are live and this layout/suite cmg-count agreement rule replaced the old "CMG support (M6)" rejection), commands without an actuator suite, a wheel rotor breaking `J_eff` positive definiteness ("wheel rotor axial inertia exceeds the spacecraft inertia"), mass-carrying base under a massless layout, CR3BP (non-inertial) bases, and coupled-layout `attitude_only` construction. |
| `rigid_body_service_zoh_matches_manual_segment_reference` | `PropagationService` two-tick ZOH run (wheel ±0.05 N·m at 0/50 s over 100 s, DOP853 rtol 1e-12) lands exactly on the requested grid and matches a manual per-segment `prepare_dynamics` + `integrators::dispatch` reference (same per-segment command hold, same boundary renormalization) within `1e-9` per state component at every sample. |
| `rigid_body_service_zoh_holds_exact_wheel_momentum_bookkeeping` | Plan M3 ZOH oracle across INTERIOR command boundaries (4 ticks at 0/50/100/150 s, torques 0.05/−0.03/0.02/−0.05 N·m, DOP853, 20 s output grid deliberately off two of the boundaries): propagated wheel momentum equals the exact ZOH bookkeeping `h(t) = Σ_j u_j·dt_j` within `1e-10` at every sample — without the per-segment hold, endpoint-stage leakage of the NEXT command leaves an irreducible ~1e-7 N·m·s artifact per boundary and the test fails (mutation-checked). |
| `rigid_body_zoh_dense_rows_scale_with_grid_share_not_tick_count` | `coast_rigid_body_segments` over 50 ticks × 501 requested grid points produces one segment per ZOH interval and total dense-output rows at most `t_eval.len() + 3·tick_count` (= 651; measured ~550) — the pre-fix flat per-segment floor of `t_eval.len()` produced 25,050 rows, i.e. `O(tick_count × t_eval.len())` memory (mutation-checked). |
| `rigid_body_request_rejects_schedule_disjoint_from_span` | Time-base mismatch guard: schedules with every tick before `t_start` (last command silently held over the whole span), every tick after `t_end` (schedule silently ignored), or straddling with no tick inside the closed span are rejected with a validation error naming the span intersection and time base; ticks exactly at `t_start` or `t_end` stay valid (exact accept/reject, mutation-checked). |
| `rigid_body_service_conserves_h_and_wheel_momentum` | Service-level constant 0.05 N·m wheel spin-up over 600 s: final wheel momentum equals `u·T = 30 N·m·s` within `1e-9`; `H_I` relative drift at or below `1e-10` at every sample; final quaternion norm unit within `1e-9`. |
| `rigid_body_response_resamples_to_requested_grid` | A 5-tick ZOH run whose segment boundaries densify the stitched output lands back exactly on the requested grid; every output quaternion row is unit within `1e-9` (`Trajectory::sample_at` renormalizes rigid-body quaternion blocks). |
| `rigid_body_request_validation_covers_m3_combinations` | `PropagationRequest::validate` exact accept/reject with named errors: rigid-body state without a spec ("with_rigid_body"), spec/state layout mismatch, attitude-only specs ("dynamics layer"), non-empty maneuver plans (translational-only guard naming the layout), attitude commands without an actuator suite, schedule/suite wheel-count mismatch (field and both counts named), cr3bp scenarios ("two_body or n_body"); the coupled 1-wheel ZOH fixture validates. |
| `renormalize_rigid_body_handoff_projects_and_rejects_degenerate` | The segment-boundary hook projects a norm-2 quaternion block back to exactly `[1, 0, 0, 0]`; a zero-norm block errors with the frozen "degenerated at a command segment boundary" message (exact accept/reject). |
| `promote_runtime_mass_state_handles_rigid_body_layouts` | Drag over a `has_mass = false` rigid-body layout rejected naming `has_mass`; a `has_mass = true` layout passes with `y0` unchanged (no re-promotion); a wrong-length state vector rejected structurally; without mass-sensitive perturbations rigid-body parts pass through untouched (exact). |
| `attitude_commands_require_actuator_suite` | `DynamicsRequest` attitude commands without any rigid-body spec, and against a spec without actuators, rejected with errors naming "actuator suite"; a 1-wheel suite plus a 1-wheel schedule validates (exact accept/reject). |
| `propagation_service_rejects_rigid_body_initial_state_without_spec` | Audit (public API): a coupled rigid-body initial state without an attached `RigidBodySpec` is rejected by the service boundary with an error containing "rigid-body" (exact reject; batch propagation covered transitively — construction defers validation to the service). |
| `public_rigid_body_propagation_with_wheel_schedule_round_trips` | Audit (public API): coupled 1-wheel spec + two-tick ±0.05 N·m ZOH schedule over a two-body scenario (RK45 rtol/atol 1e-12, kept for integrator-diversity coverage; the per-segment command hold makes the boundary exact for any integrator) lands exactly on the requested grid with all-finite states; every quaternion row unit within `1e-9`; `H_I` relative drift at or below `1e-10` per sample; equal-and-opposite pulses cancel the final wheel momentum to within `1e-9`. |
| `service_bdot_replay_matches_per_tick_chain_and_is_deterministic` | Public-API cross-stack case (600 ticks × 10 s, DOP853 rtol 1e-10/atol 1e-12, wall time well under 60 s, so the spec's 300-tick fallback was not needed): (a) the per-tick B-dot chain of 600 `PropagationService` calls halves rotational kinetic energy (final at most `0.5` of initial); (b) the ONE-request 600-tick ZOH replay matches the per-tick reference chain's final state within `1e-9` per component (position km, velocity km/s, quaternion, omega) — under the service's per-segment command hold the replay's segment `k` integrates entirely under `cmd_k` (exact ZOH), so the recorded-command reference chain (two-tick sub-schedules `[cmd_k, cmd_{k+1}]`, single-tick for the last) is command-identical to the generating chain; (c) two replay runs are bit-identical via `f64::to_bits` on the trajectory `states_flat` (M3 uses no RNG). |
| `zoh_schedule_public_surface_holds_frozen_lookup_semantics` | Public contract lock (deliberately duplicating crate-internal coverage): `None` before tick 0; command 0 at exactly 0 and just below 10; command 1 at exactly 10 and at `1e12`; `discontinuity_times`/`tick_times_s` equal `[0, 10]`; equal and decreasing tick times and ragged device counts rejected as `LeibnizError::Validation` naming the ragged field (exact accept/reject). |

## Closed-Loop ADCS with Perfect Navigation (M4) Native Cases

These cases are in-module `cargo test -p native-core` unit tests (`#[cfg(test)]`
modules inside `native/core/src/adcs/simulation/`,
`native/core/src/adcs/pipeline.rs`, `native/core/src/adcs/estimation/`,
`native/core/src/adcs/sensors/`, `native/core/src/adcs/guidance/`,
`native/core/src/adcs/control/`, and `native/core/src/adcs/allocation/`),
plus the public-API integration file
`native/core/tests/adcs_closed_loop_m4.rs`
(`cargo test -p native-core --test adcs_closed_loop_m4`), not part of the
`cargo test -p native-core --test validation` target above. M4 adds no
`validation/cases/*.yml` case ids and no baselines, so the
documentation-guard scan (`python/tests/validation/test_validation_documentation.py`)
is unaffected. External attitude baselines arrive in M12.

| Test Function | Acceptance Criteria |
| --- | --- |
| `rest_to_rest_settles_within_analytic_pd_settle_time` | MILESTONE KEY TEST: 10° rest-to-rest inertial hold (three body-axis wheels, critically damped PD with `omega_n = 0.1 rad/s`, 300 ticks × 1 s): the initial pointing error equals the 10° offset within `1e-9` rad; the pointing error is below 0.01° (`1.7453292519943295e-4` rad) at EVERY sample from 120 s onward — the analytic critical-damping envelope `theta(t) = theta_0 (1 + omega_n t) exp(-omega_n t)` reaches the 1e-3 ratio at `omega_n t ~ 9.2334`, i.e. 92.3 s, and the 1.3× discretization margin puts the asserted boundary at 120 s; no wheel command exceeds the 0.2 N·m limit (the scenario never clamps). |
| `closed_loop_momentum_bookkeeping_is_consistent` | MILESTONE KEY TEST (same run): (a) per wheel, the momentum change over the run equals the sum of the ZOH-held wheel torque commands times dt within `1e-9` N·m·s (exact ZOH bookkeeping — the M3 invariant carried into the closed loop; the terminal sample repeats the still-active hold and is excluded from the sum); (b) with zero environmental torque the total inertial angular momentum `H_I = C_BI(q)(J_eff ω + Σ s_i h_i)` starts at exactly zero and its magnitude stays at most `1e-9` N·m·s at EVERY sample (internal wheel torques conserve total angular momentum). |
| `lvlh_hold_tracks_rotating_reference` | LVLH hold over one 7000 km circular orbit (1170 ticks × 5 s = 5850 s, just over the 5828.5 s period), started exactly on the rotating reference: the tracking error versus the telemetry `q_ref` is below 0.01° at every live tick sample; the terminal sample's apparent error equals the repeated-reference lag `n·dt` within the same 0.01° bound (pins the recorder's FROZEN terminal-repeat contract instead of exempting it silently). |
| `two_identical_runs_are_bit_identical` | MILESTONE KEY TEST: two requests built independently from the same fixture produce bit-identical telemetry via `f64::to_bits` (tolerance 0) on every channel — `times_s`, `q_true_bi`, `q_ref_bi`, `omega_true_b_rad_s`, `omega_ref_b_rad_s`, `torque_cmd_b_nm`, `torque_achieved_b_nm`, `wheel_momentum_nms`, `wheel_torque_nm` — and on `final_state_flat` (M4 draws nothing from the seeded sensor substream, and the seed plumbing must not perturb anything either). |
| `mode_timeline_switch_emits_one_transition` | A two-entry timeline (inertial hold from 0 s, LVLH hold from 150 s) over 300 ticks emits EXACTLY one `ModeTransitionRecord`: `time_s == 150.0`, `from_mode == "inertial_hold"`, `to_mode == "lvlh_hold"` (exact equality). |
| `lvlh_generic_state_matches_rsw_oracle` | Representative unit case (`adcs/guidance/modes.rs`): for a generic (non-axis-aligned) orbit state the LVLH reference `C_BI` reconstructed from `q_ri` matches the transpose of the independent `rsw_basis_from_rv` oracle entrywise within `1e-12` (quaternion unit within `1e-12`); the reference rate matches the hand-computed `(r × v)/(r · r)` mapped into reference axes within `1e-15` per component. |
| `pd_matches_hand_computed_law_bit_for_bit` | Representative unit case (`adcs/control/pd.rs`): the PD output reproduces the frozen law `tau_i = -kp_i e_i - kd_i (ω - ω_ref)_i` recomputed with the identical quaternion helpers (`quat_error`, `quat_rotation_vector`, `sub3`) bit for bit via `f64::to_bits` (tolerance 0). |
| `four_wheel_pyramid_matches_nalgebra_pinv_oracle` | Representative unit case (`adcs/allocation/mod.rs`): the four-wheel pyramid allocation `u = -A_pinv tau` matches the nalgebra Moore–Penrose `pseudo_inverse` oracle within `1e-12` per wheel; the achieved torque equals the request within `1e-13` per axis; the singularity measure equals `sqrt(2)` within `1e-15`. |
| `null_space_unload_adds_zero_torque_and_bleeds_momentum` | Representative unit case (`adcs/allocation/mod.rs`): a pure null-space unload command (`tau = 0`, `k = 0.05`) realizes a net body torque residual at most `1e-13` per axis while commanding nonzero wheel torques with `h · u <= 0` (unloading never grows the stored momentum); `k = 0` produces EXACTLY zero commands (no rounding residue from the projector product). |

## Sensors + MEKF (M5) Native Cases

These cases are (a) in-module `cargo test -p native-core` unit tests
(`#[cfg(test)]` modules inside `native/core/src/adcs/estimation/mekf.rs`,
`native/core/src/adcs/estimation/triad.rs`, and the
`native/core/src/adcs/sensors/`, `native/core/src/adcs/simulation/`, and
`native/core/src/adcs/pipeline.rs` modules) and (b) public-API integration
tests in five files, run via `cargo test -p native-core --test
adcs_sensors_gyro_m5`, `--test adcs_sensors_vector_m5`, `--test
adcs_mekf_m5`, `--test adcs_closed_loop_m5`, and `--test
adcs_closed_loop_m5_montecarlo`. None are part of the
`cargo test -p native-core --test validation` target above. M5 adds no
`validation/cases/*.yml` case ids and no baseline entries, so the
documentation-guard scan
(`python/tests/validation/test_validation_documentation.py`) is unaffected
(no new ids). External attitude baselines (Basilisk / NASA-42 / Orekit
attitude) arrive in M12.

The M5 statistical cases are deterministic: every seeded substream is
bit-frozen (`math/rng.rs`), so the ensemble/Monte-Carlo bands below are
frozen regression guards on fixed seed blocks, not fresh hypothesis tests
per run.

| Test Function | Acceptance Criteria |
| --- | --- |
| `arw_ensemble_angle_variance_grows_linearly` | MILESTONE KEY (`--test adcs_sensors_gyro_m5`): over 400 seeded runs of a 10 Hz gyro (`sigma_v = 1e-4`), the ensemble integrated-angle variance at `T = 10 s` is within `[0.7, 1.3]` of `sigma_v^2 * T = 1e-7` per axis, and the `Var(T)/Var(T/2)` growth ratio is within `[1.5, 2.5]` (linear-in-time). |
| `rrw_ensemble_bias_variance_grows_linearly` | MILESTONE KEY (`--test adcs_sensors_gyro_m5`): 400 runs (`sigma_u = 1e-5`), the ensemble bias variance after `K - 1 = 100` walk increments is within `[0.7, 1.3]` of `sigma_u^2 * dt * 100 = 1e-9`, growth `Var(101)/Var(51)` within `[1.5, 2.5]`; each sample's measured rate equals the walked true bias bit-for-bit (zero ARW, zero truth rate). |
| `initial_bias_ensemble_variance` | `--test adcs_sensors_gyro_m5`: first-measurement variance over 400 runs (`sigma_b0 = 2e-4`) within `[0.7, 1.3]` of `sigma_b0^2 = 4e-8`. |
| `draw_order_is_bit_frozen` | PUBLIC REPLAY CONTRACT (`--test adcs_sensors_gyro_m5`): the frozen 6-draw order (first sample 3 initial-bias then 3 ARW; second 3 RRW-walk then 3 ARW) reproduces every measured component and `true_gyro_bias_rad_s` bit-for-bit via `f64::to_bits` (tolerance 0) against a cloned substream. |
| `star_tracker_noise_free_roundtrips_mounting` | `--test adcs_sensors_vector_m5`: with zero noise, the measured `q_bi` round-trips the sensor-to-body mounting to within `1e-13` per component of truth. |
| `star_tracker_cross_roll_sigma_mapping` | `--test adcs_sensors_vector_m5`: 400 runs, the per-axis rotation-vector variance of the measurement error is within `[0.7, 1.3]` of `[sigma_cross^2, sigma_cross^2, sigma_roll^2]` (`sigma_cross = 1e-4`, `sigma_roll = 4e-4`). |
| `star_tracker_dropouts_consume_zero_draws` | `--test adcs_sensors_vector_m5`: sun-exclusion, earth-exclusion, and rate-limit dropouts each return `None` and consume ZERO draws (post-dropout `uniform()` bit-identical to a fresh identically-seeded substream). |
| `star_tracker_r_matrix_rotates_with_mounting` | `--test adcs_sensors_vector_m5`: the `r_att_rad2` riding on the measurement equals the hand-computed `C_bs diag(sigma_cross^2, sigma_cross^2, sigma_roll^2) C_bs^T` within `1e-15`. |
| `star_tracker_zero_sigma_sample_still_consumes_three_draws` | `--test adcs_sensors_vector_m5`: a produced sample consumes EXACTLY 3 Gaussian draws even at zero sigma (frozen draw count independent of parameter values; bit-replayed). |
| `magnetometer_zero_noise_is_exact` | `--test adcs_sensors_vector_m5`: zero-noise body field equals `mount * quat_rotate_inv(q, b_I) + bias` bit-for-bit; the measurement carries `b_ref_i_t == b_I` and the per-axis `sigma_t` (frozen M5 seam). |
| `magnetometer_without_field_model_drops_out` | `--test adcs_sensors_vector_m5`: an environment without a field model yields a fail-soft dropout consuming ZERO draws. |
| `sun_sensor_eclipse_and_fov_dropouts` | `--test adcs_sensors_vector_m5`: full umbra (`shadow_factor = 0.0`) and out-of-FOV each drop out with ZERO draws; penumbra above the frozen `0.5` threshold (`shadow_factor = 0.6`) with the sun on the boresight still produces a sample. |
| `sun_sensor_angular_noise_ensemble` | `--test adcs_sensors_vector_m5`: 400 runs, mean squared measurement angle within `[0.7, 1.3]` of `2 * sigma^2` (two transverse DOF, `sigma = 1e-3`). |
| `orbit_truth_passthrough_and_gps_noise` | `--test adcs_sensors_vector_m5`: `Truth` passes position/velocity through bit-for-bit with ZERO draws; `GpsNoise` per-component variances (400 runs) within `[0.7, 1.3]` of the sigmas, with the frozen draw order (3 position then 3 velocity, exactly 6 draws) bit-replayed. |
| `suite_rejects_duplicate_names_and_mixed_gyro_rates` | `--test adcs_sensors_vector_m5`: cross-category duplicate sensor names and non-identical gyro sample rates are rejected, the error naming the offending sensor. |
| `suite_build_order_is_frozen` | `--test adcs_sensors_vector_m5`: `build_sensor_suite` yields the frozen order `[gyro, star tracker, magnetometer, sun sensor, orbit_knowledge]`; the orbit sensor samples every control tick (`rate = 1 / control_dt_s`, bit-exact). |
| `static_covariance_recursion_matches_scalar_replay` | `adcs/estimation/mekf.rs`: 1000 zero-rate propagation steps reproduce an independent per-axis scalar `2x2` covariance recursion within `1e-12` relative for the attitude variance, bias variance, and attitude/bias cross-covariance. |
| `joseph_update_keeps_spd` | `adcs/estimation/mekf.rs`: over 1000 propagate+star-update steps `P` stays symmetric (max asymmetry below `1e-15` times the max diagonal) and Cholesky-factorable (positive definite) at every step. |
| `star_update_converges_from_5_degrees` | `adcs/estimation/mekf.rs`: 20 star-tracker updates from a ~5-degree initial error drive the attitude error below `1e-3 rad`. |
| `gating_rejects_outlier_bitwise` | `adcs/estimation/mekf.rs`: a chi-square-gated outlier (NIS above the `16.266` gate) leaves `q_ref`, `b_est`, and `P` bit-identical via `f64::to_bits` (tolerance 0), and is recorded as `accepted = false`. |
| `dropout_degrades_covariance` | KEY (`adcs/estimation/mekf.rs`): after a 100 s star-tracker outage the attitude-covariance trace is at least `3x` the update-phase trace; resuming 1 Hz star updates drops it back below `1.5x` the update-phase trace. |
| `triad_init_path` | `adcs/estimation/mekf.rs`: a stale sun observation must NOT pair with a later magnetometer; a same-epoch sun+magnetometer pair initializes within `1e-6 rad` and resets the covariance diagonal to the configured prior bit-exactly; a solitary star-tracker quaternion initializes within `1e-12 rad` (NIS exactly `0.0`). |
| `vector_updates_reduce_attitude_error` | `adcs/estimation/mekf.rs`: 10 steps of sun + magnetometer updates shrink the attitude error by more than `50x` and reconstruct the sun reference direction within `1e-4` per component. |
| `update_dispatch_no_ops` | `adcs/estimation/mekf.rs`: `GyroRate` and `OrbitState` measurement updates leave the full filter state (`q_ref`, `b_est`, `P`) bit-identical and produce no update records. |
| `triad_recovers_exact_attitude_for_100_random_rotations` | `adcs/estimation/triad.rs`: 100 random noise-free two-vector observations recover the true attitude within `1e-9 rad`. |
| `triad_rejects_degenerate_parallel_pair` | `adcs/estimation/triad.rs`: exactly-parallel and near-parallel observation pairs (cross norm below `1e-9`) are rejected with a validation error. |
| `mekf_synthetic_consistency_10_seeds` | `--test adcs_mekf_m5`: 10-seed synthetic self-consistency with a matched prior (true initial attitude/bias errors drawn from the assumed initial covariance): (a) the cross-seed mean of the per-seed time-averaged 6-dof NEES is within `[3.0, 10.2]` (`0.5x..1.7x` of dof = 6); (b) the pooled steady-state per-axis 3-sigma attitude containment is at least `0.97`. |
| `two_identical_m5_runs_are_bit_identical` | `--test adcs_closed_loop_m5`: two independent 100-tick runs (50 Hz gyro + 10 Hz star tracker + MEKF) are bit-identical via `f64::to_bits` (tolerance 0) on every main telemetry channel, every navigation channel (including update records and dropouts field-by-field), and `final_state_flat`; the run exercised full M5 machinery (covariance-family channels full, star-tracker updates fused). |
| `closed_loop_dropout_degrades_covariance` | KEY (`--test adcs_closed_loop_m5`): 200 ticks with the boresight staring at the sun (0.3 rad exclusion) drops one star-tracker sample per control tick (200 dropouts, all named `star_tracker`); the final attitude covariance is at least `5x` the sun-behind run on every axis and grows monotonically over the last 50 ticks, while the sun-behind run drops nothing and fuses updates. |
| `perfect_nav_still_draws_nothing` | `--test adcs_closed_loop_m5`: with an empty sensor suite and `PerfectNav`, two runs at DIFFERENT master seeds are bit-identical (no substreams, no draws) and the covariance-family navigation channels stay empty (empty-equals-absent). |
| `perf_smoke_segment_overhead` | KEY / plan risk item (`--test adcs_closed_loop_m5`): a 600-tick run at 10 Hz with a 50 Hz interior gyro (3000 interior sub-samples) and a 1 Hz star tracker (divisor 10), MEKF, completes in under `30 s` wall time (generous O(n^2) segment-overhead guard); nav rows `= 600`, telemetry length `= 601`. |
| `three_sigma_containment` | MILESTONE KEY (`--test adcs_closed_loop_m5_montecarlo`): 25-seed Monte Carlo (master seeds `76..=100`) pooled over the 100-tick steady-state window and 3 attitude axes, the fraction of samples with `|attitude_err|` within 3 filter sigmas is at least `0.985`. |
| `nees_within_chi_square_95_band` | MILESTONE KEY (`--test adcs_closed_loop_m5_montecarlo`): the per-tick cross-seed (25-seed) mean 6-dof NEES lies within `[4.7194, 7.4320]` (the chi-square 150-dof 95 percent band, quantiles `117.985 / 185.800`, divided by 25) for at least 85 of the 100 steady-state ticks, and the window-wide grand mean also lies within that band. |

## Full ADCS + CMG + Coupled 6DOF (M6) Native Cases

These cases are (a) in-module `cargo test -p native-core` unit tests
(`#[cfg(test)]` modules inside
`native/core/src/dynamics/attitude/actuators/cmg.rs`,
`native/core/src/dynamics/attitude/actuators/mod.rs`,
`native/core/src/dynamics/attitude/rigid_body.rs`,
`native/core/src/dynamics/attitude/composition.rs`, the
`native/core/src/adcs/guidance/`, `native/core/src/adcs/control/`, and
`native/core/src/adcs/allocation/` modules, `native/core/src/adcs/pipeline.rs`,
and `native/core/src/adcs/simulation/`) and (b) public-API integration tests
in two files, run via `cargo test -p native-core --test attitude_cmg_rcs_m6`
and `--test adcs_closed_loop_m6`. None are part of the
`cargo test -p native-core --test validation` target above. M6 adds no
`validation/cases/*.yml` case ids and no baseline entries, so the
documentation-guard scan
(`python/tests/validation/test_validation_documentation.py`) is unaffected
(no new ids). External attitude baselines (Basilisk / NASA-42 / Orekit
attitude) arrive in M12.

| Test Function | Acceptance Criteria |
| --- | --- |
| `cmg_kinematics_match_rodrigues_oracle` | CMG kinematics closed form: over 48 gimbal angles on a non-axis-aligned CMG, `s(δ)` and `t(δ)` match the independent Rodrigues-rotation oracle within `1e-15` absolute per component; `abs(s·t) <= 1e-15`; both stay unit within `1e-15`. |
| `realized_gimbal_rate_clamps_and_respects_stops` | Gimbal-rate realization: a 2x-limit command realizes exactly the limit and in-range commands pass through bitwise (`assert_eq`); at/beyond a stop, rate INTO the stop is exactly `0.0` while motion away passes; no stops means clamp only (exact). |
| `cmg_evaluation_matches_hand_kinematics_and_realized_rates` | `ActuatorSuite::evaluate` CMG stage: torque `-h_r·δ̇·t(δ)` and internal momentum `h_r·s(δ)` equal a hand computation with the same helpers (`assert_eq`); clamp/stop realization lands in `gimbal_rate_out`; momentum contributes with `commands == None`; gimbal buffer length mismatches rejected (exact). |
| `h_inertial_conserved_through_cmg_gimbal_motion` | MILESTONE KEY TEST: torque-free 4-CMG pyramid under 200 s of nonzero ZOH gimbal-rate commands (DOP853 rtol 1e-12 / atol 1e-14): relative drift of `H_I = C_BI(q)(J_eff ω + h_cmg(δ))` at or below `1e-10` at every 2 s sample (gimbal torques are INTERNAL); unclamped stop-free gimbal angles integrate to `δ = rate·T` within `1e-10`; ω visibly changes (> `1e-4` rad/s, non-vacuous). |
| `gimbal_rate_clamp_and_stops_realize_in_dy` | RHS-level clamp/stop semantics: a 2x-limit command realizes exactly the limit in the dy gimbal entry (bit-compare via `to_bits`); at the max stop a positive rate is zeroed while a negative passes, symmetric at the min stop (exact). |
| `pure_couple_rcs_applies_torque_with_zero_net_force` | MILESTONE KEY TEST: a two-thruster pure couple at full throttle on the coupled mass-carrying stack applies torque but exactly zero net force — velocity derivatives match the command-free model within `1e-15` per component; the mass derivative equals minus the total mass flow bitwise (`to_bits`); `ω̇` differs (the couple torques the body). |
| `off_axis_rcs_couples_force_and_breaks_h_conservation` | Single-thruster coupled force oracle: the velocity-derivative increment equals `quat_rotate(q, F_b) / m * 1e-3` BITWISE (same operation order as the RHS named conversion point); the off-axis thruster's external torque breaks `H_I` conservation (drift over 100 s above `1e-6`). |
| `coupled_rcs_requires_mass_state_and_attitude_only_stays_torque_only` | Coupled + RCS + `has_mass == false` rejected naming `has_mass`; an attitude-only RCS suite still builds at dim 7 (torque-only, exactly as M3) with only q/ω derivatives filled (exact accept/reject). |
| `cmg_spec_surface_is_frozen_for_m6` | Audit (public API): the `CmgSpec` accessor surface and a CMG-carrying `ActuatorSuiteSpec` validate exactly as frozen (exact). |
| `gimbal_states_require_matching_cmg_suite` | Audit (public API): gimbal states without a CMG suite are rejected naming both counts ("gimbal_count 1" / "CMG count 0" — the old "pending M6" gate is gone); a matching wheel+CMG suite validates (exact accept/reject). |
| `propagation_service_smoke_coupled_mass_wheels_and_cmgs` | Audit (public API): `PropagationService` runs a coupled mass-carrying layout (3 wheels + 2 gimbals, dim 19) under a 3-tick ZOH schedule; all outputs finite on the requested grid; quaternion rows unit within `1e-9`; the mass state stays `500 kg` within `1e-9` (no RCS); wheel momenta and gimbal angles match the exact ZOH bookkeeping (`h = Σ u·dt`, `δ = Σ rate·dt`) within `1e-9`. |
| `sr_steering_matches_nalgebra_pinv_oracle_at_zero_lambda` | CMG SR steering vs oracle at `λ0 = 0`: gimbal rates match `-pinv(A)·τ` from the nalgebra Moore–Penrose oracle within `1e-12`; achieved torque equals the command within `1e-12`; the singularity measure matches nalgebra's `sqrt(det)` of the unit-column gramian within `1e-13`. |
| `singularity_measure_decreases_and_sr_damping_keeps_rates_finite` | MILESTONE KEY TEST: driving the 4-CMG pyramid toward the coplanar 90-degree configuration, the reported singularity measure decreases monotonically to below `0.05`; with `λ0 = 1e-4` the commanded rates stay finite and within the rate limit at every step (no NaN/inf), and the achieved-vs-commanded torque error grows smoothly (each step at most 10x the previous). |
| `clamp_and_stop_rules_match_the_truth_runtime` | Allocator-side rate realization equals the shared truth-runtime rule (`CmgRuntime::realized_gimbal_rate`): clamped and stop-zeroed rates match, saturation is flagged, achieved torque recomputes AFTER clamping (exact). |
| `rejections_cover_shape_output_and_config` | CMG allocator rejections: fewer than 3 CMGs, gimbal-angle length mismatches, `Dipole`/`Both` outputs (route to the MTQ allocator), non-finite torque, and invalid `CmgSteeringConfig` entries (exact accept/reject). |
| `orthogonal_triad_dipoles_equal_the_request_bitwise` | MTQ allocator: on the orthogonal triad, per-device dipoles equal the requested total dipole componentwise bitwise (`to_bits`; the pseudoinverse is the identity split). |
| `skewed_four_device_set_matches_nalgebra_pinv_oracle` | MTQ allocator: a skewed 4-device set matches the nalgebra pseudoinverse oracle within `1e-12` per device. |
| `achieved_torque_is_cross_of_realized_dipole_and_field_bitwise` | MTQ achieved-torque reporting equals `cross(A·d_clamped, B_body)` bitwise (`to_bits`) with a field sample, and exact zeros without one (no field means no KNOWN torque). |
| `unclamped_nonnegative_request_matches_nalgebra_pinv_oracle` | RCS allocator: an unclamped nonnegative request matches the nalgebra pseudoinverse oracle over the COM-referenced torque columns within `1e-12` per thruster. |
| `negative_pinv_components_clamp_to_zero_and_achieved_recomputes` | RCS allocator: negative pseudoinverse components clamp to exactly `0` (unidirectional thrusters), saturation is flagged, and the achieved torque recomputes from the FINAL throttles (exact). |
| `min_duty_zeroes_small_throttles_exactly` | RCS minimum-impulse-bit: throttles strictly below `min_duty` are zeroed EXACTLY (quantization, not saturation — the flag stays false) (exact). |
| `com_offset_shifts_the_torque_columns` | RCS named COM conversion point: a nonzero COM offset shifts each torque column by exactly `-com × force` (the same reference-point conversion as `ActuatorSuite::evaluate`) (exact). |
| `body_torque_only_routes_to_the_primary_with_empty_optional_channels` | Composite dispatch: `BodyTorque` engages only the primary; absent MTQ/RCS stages contribute empty channels; primary telemetry passes through (exact). |
| `dipole_with_wheel_primary_zero_fills_wheel_commands` | Composite dispatch: a `Dipole` output routes to the MTQ allocator with the primary's wheel channel ZERO-FILLED to the declared count (suite-shaped commands on a dipole-only tick) (exact). |
| `both_merges_primary_and_mtq_channels_and_sums_achieved` | Composite dispatch: `Both` splits torque to the primary and dipole to the MTQ; merged achieved torque is the fixed-order sum primary + MTQ (+ RCS); the singularity measure is the PRIMARY's (frozen telemetry contract) (exact). |
| `saturation_is_the_or_of_engaged_components` | Composite telemetry: the saturation flag is the OR of the engaged components (exact). |
| `slew_respects_rate_and_accel_limits_trapezoid_branch` | MILESTONE KEY TEST: 2000-point sweep of a trapezoid-branch eigenaxis slew: `‖ω_ref‖ <= max_rate·(1 + 1e-12)` and `‖α_ref‖ <= max_accel·(1 + 1e-12)` at every sample; total duration matches the closed form `θ/w + w/a` within `1e-12`; `s(T) = θ` within `1e-12`; the end reference equals `q_to` within `1e-12` with exactly zero rates, and past-end references are the planned end quaternion bitwise. |
| `slew_respects_rate_and_accel_limits_triangle_branch` | Same MILESTONE KEY criteria on the triangle branch (`θ < w²/a`): peak rate `sqrt(θ·a)`, duration `2·sqrt(θ/a)` within `1e-12`, end angle within `1e-12`. |
| `slew_from_generic_attitude_lands_on_target` | A slew planned between generic attitudes lands on the captured target quaternion (end reference within `1e-12`, past-end bitwise) (exact). |
| `slew_plan_rejects_near_zero_rotation` | `EigenaxisSlew::plan` rejects rotations at or below `SLEW_SKIP_ANGLE_RAD = 1e-9` with a validation error (the mode manager SKIPS the slew for those) (exact reject). |
| `mode_manager_wraps_transition_in_eigenaxis_slew` | Slew wrapping semantics: the transition record is emitted ONCE at slew start; while the slew runs the resolved reference follows the profile and `active_mode_id` reports the TARGET mode's id; at/after the end time the target mode takes over (exact). |
| `zero_angle_transition_with_slew_config_skips_the_slew` | A transition whose attitude step is at or below the skip threshold behaves exactly like the M5 unshaped path (no slew planned) (exact). |
| `slew_config_none_preserves_m5_transition_bit_exactly` | With `slew: None` the mode-manager resolution is bit-identical to the M5 behavior (`to_bits`, tolerance 0). |
| `shaped_slew_respects_the_rate_limit_and_settles` | MILESTONE KEY TEST (closed-loop half, `--test adcs_closed_loop_m6`): a 60-degree shaped slew under PD tracking emits exactly one transition record at the 100 s switch (time bitwise); the truth peak `abs(omega)` stays at most `1.1x` the 0.02 rad/s slew rate limit (10 percent feedback margin); the final pointing error stays below 0.01 deg over the last 20 samples. |
| `sun_pointing_maps_boresight_onto_sun_direction` | Sun pointing: the reconstructed `C_BI` maps `boresight_b` onto the sun direction within `1e-12` per component; reference rates exactly zero. |
| `sun_pointing_missing_sun_is_a_validation_error_naming_sun` | Sun pointing self-guard: a context without a sun direction is a validation error naming the sun (never a silent identity hold) (exact reject). |
| `velocity_aligned_maps_boresight_onto_unit_velocity` | Velocity-aligned: the boresight maps onto the unit velocity direction (TRIAD construction); reference rates exactly zero. |
| `ground_target_overhead_boresight_is_minus_unit_r` | Ground-target track: directly overhead the boresight is `-r_hat` within `1e-9` per component. |
| `ground_target_overhead_rate_matches_analytic_los_rate` | Ground-target FROZEN rate model (central difference, h = 0.1 s, linearized state): the overhead reference rate matches the analytic line-of-sight rate within relative `1e-3`. |
| `ground_target_rate_is_continuous_across_time` | Ground-target rate continuity: adjacent-sample reference-rate jumps stay at or below `1e-6` rad/s (no sign-flip/branch discontinuity). |
| `profile_mid_segment_matches_nalgebra_slerp_oracle` | Quaternion profile: mid-segment references match the nalgebra slerp oracle within `1e-12` per component (constant-eigenaxis interpolation). |
| `profile_omega_is_constant_eigenaxis_rate` | Quaternion profile: inside a segment `omega_ref` equals `axis·θ/dt` within `1e-12`; `alpha_ref` exactly zero. |
| `profile_hemisphere_continuity_handles_antipodal_knots` | FROZEN hemisphere continuity: a configured `q`/`-q` knot pair never produces a pi jump (stored knots sign-aligned; interpolation stays short-way) (exact). |
| `profile_endpoint_clamping_is_bit_exact_with_zero_rates` | Profile clamping: at/before the first knot and at/after the last the reference is the knot bitwise with exactly zero rates. |
| `detumble_echoes_nav_attitude_bit_for_bit_with_zero_rates` | Detumble echo semantics: the reference echoes the canonicalized navigation attitude bitwise (`to_bits`) with exactly zero rates; a degenerate nav quaternion is rejected (`detumble_rejects_degenerate_nav_quaternion`). |
| `lqr_gains_match_offline_care_baseline` | MILESTONE KEY TEST: the solved LQR gains equal the offline CARE baseline — `kp` exactly `0.1` per axis and `kd` equal to the hardcoded `sqrt(2.1)` / `sqrt(1.7)` constants within relative `1e-12`; an INDEPENDENT residual oracle reconstructs `P` and checks every entry of `A^T P + P A - P B (1/r) B^T P + Q` has absolute value at most `1e-12`; `P` is positive definite (stabilizing branch). |
| `lqr_runtime_bit_matches_pd_with_solved_gains_and_reset_is_pure` | The LQR runtime law is bit-identical (`to_bits`) to the M4 PD evaluated with the solved gains, and `reset()` changes nothing (memoryless). |
| `pid_with_zero_ki_bit_matches_pd` | PID with `ki = 0` on every axis emits torques bit-identical (`to_bits`) to the PD with the same kp/kd. |
| `pid_integral_accumulates_constant_error` | PID integral law: under a constant attitude error the integral state advances by `e·dt` per call and the torque gains exactly the `-ki·s` term (closed-form comparison within `1e-15`-scale exactness). |
| `pid_antiwindup_clamps_and_reset_replays_bitwise` | Clamping anti-windup: the integral state saturates exactly at `integral_limit_rad_s` (torque contribution bounded by `ki·limit`); `reset()` then replaying the same inputs reproduces the sequence bitwise (`to_bits`). |
| `bdot_filter_recursion_bit_matches_hand_recursion` | B-dot filter recursion: over a fixed 6-sample field sequence the dipole sequence bit-matches (`to_bits`) an independent hand recursion with identical operation order; the first call emits exactly zero (filter priming); `reset()` then replay reproduces the sequence bitwise. |
| `bdot_torque_power_is_dissipative` | B-dot dissipation sign: for a body spinning in a constant inertial field, the commanded dipole's magnetic torque has nonpositive rotational power `τ·ω <= 0` once the filter has converged (Cauchy–Schwarz argument). |
| `bdot_rejects_missing_field_and_non_finite_inputs` | B-dot self-guards: a missing `b_field_b_t`, non-finite field/nav/reference components, and non-positive `dt_s` are rejected BEFORE computing (exact reject). |
| `momentum_manager_config_validation_covers_the_frozen_rules` | Momentum-manager config: trigger strictly positive finite; `0 <= target < trigger`; `k_mtq_per_s >= 0`; RCS gain positive when present; at least one desaturation authority required (exact accept/reject). |
| `hysteresis_window_opens_closes_and_reopens_with_one_record` | Momentum-manager hysteresis: a `2.9, 3.1, 2.0, 0.9, 3.5` momentum sequence against trigger 3 / target 1 opens, holds, closes, and reopens the window; exactly ONE `DesatEventRecord` on close with exact open/close tick times and `delta_momentum_nms = 2.2` within `1e-12`; the closing tick stages nothing. |
| `mtq_cross_product_dipole_matches_the_hand_value` | Momentum-manager MTQ law (named no-conversion point, `(1/s)·(N·m·s)·T/T² = A·m²`): the staged dipole equals `k·cross(h_b, B_b)/dot(B_b, B_b)` within relative `1e-15` of the same-helper value and within relative `1e-12` of an independent hand value (~266.667 A·m² within `1e-9`). |
| `below_trigger_the_primary_output_passes_through_bit_identically` | Below the trigger (and on the closing tick) the primary controller output passes through the momentum stage bit-identically (`to_bits`). |
| `rcs_request_is_minus_k_times_h_componentwise` | While a window is open with an RCS stage, `rcs_torque_b_nm` equals `-k_per_s · h_b` componentwise (exact). |
| `degenerate_field_skips_the_dipole_but_keeps_the_window` | A field sample at or below `1e-9` T skips the desat dipole for that tick (no unbounded `1/dot(B,B)` dipole) while the hysteresis window stays open (exact). |
| `reset_clears_the_window_without_an_event` | `reset()` clears an open window WITHOUT emitting an event record (and a window still open at run end emits none) (exact). |
| `momentum_stage_runs_between_control_and_allocate_and_surfaces_desat` | Pipeline stage order: the momentum stage runs between CONTROL and ALLOCATE — the staged dipole reaches the allocator merged into the controller output, the body-torque component survives the merge, and the completed desat event surfaces in `FswTickOutput` with `delta_momentum_nms` within `1e-12`. |
| `momentum_none_is_bit_identical_to_a_never_triggering_manager` | With no momentum manager the tick output is bit-identical (`to_bits`) to a run with a never-triggering manager (the stage is skipped bit-identically). |
| `allocation_feedback_carries_the_estimated_body_field_and_truth_channels` | Pipeline context population: `AllocationFeedback` carries the FSW body field `quat_rotate_inv(nav.q_bi, B_I)` bitwise (`to_bits`), the truth gimbal angles and dt, and no RCS request without a manager (exact). |
| `coupled_layout_and_coupled_config_must_pair` | Request validation: a coupled layout without `request.coupled` and a coupled config on an attitude-only layout are both rejected with directional messages (exact accept/reject). |
| `coupled_mass_slot_must_pair_with_has_mass` | Request validation: `coupled.mass0_kg` must be `Some` exactly when the layout carries a mass state (exact accept/reject). |
| `coupled_config_reuses_the_kepler_orbit_geometry_guards` | `CoupledTruthConfig::validate` reuses the `ReferenceOrbit::Kepler` geometry guards (rectilinear / exactly-parabolic / degenerate states rejected — single home) (exact accept/reject). |
| `coupled_rcs_without_mass_state_rejected_naming_has_mass` | Request validation: an RCS suite under coupled truth without a mass state is rejected naming `has_mass` (exact reject). |
| `mtq_and_rcs_suites_are_allowed_in_attitude_only_truth` | The M4/M5 no-MTQ/no-RCS request gate is gone: MTQ and RCS suites validate under attitude-only truth (exact accept). |
| `cmg_allocator_pairing_rules` | Primary-allocator rule: `cmg_allocator` requires at least 3 gimbal states backed by a matching CMG suite (wheels become optional); without it the wheel primary requires at least 3 wheels (exact accept/reject). |
| `bdot_requires_environment_field_and_magnetorquers` | B-dot pairing: `ControllerConfig::Bdot` requires `environment.magnetic_field` AND at least one suite magnetorquer (exact accept/reject). |
| `momentum_manager_requires_wheels_and_an_authority` | Momentum-manager pairing: a non-empty wheel suite plus at least one desaturation authority (MTQ path: gain, magnetorquers, environment field; or RCS path: stage config plus RCS suite) (exact accept/reject). |
| `sun_pointing_timeline_without_environment_sun_rejected` | SunPointing pairing: a `SunPointing` timeline entry without `environment.sun` is rejected (exact reject). |
| `bdot_detumble_reaches_the_frozen_rate_bound` | MILESTONE KEY TEST (`--test adcs_closed_loop_m6`): B-dot + MTQ closed-loop detumble from 5 deg/s (0.087266 rad/s) over 3300 ticks x 5 s reaches a final truth rate at most `1.7453e-3` rad/s (0.1 deg/s, the frozen milestone bound); successive 200-tick window maxima never grow beyond `1.05x` the previous window (monotone-ish, no divergence); the Dipole-only controller leaves every wheel momentum and torque sample exactly zero (`to_bits`). |
| `coupled_truth_base_is_unperturbed_by_the_attitude_stack` | Coupled-truth Kepler agreement: after 200 ticks of LVLH wheel control on the coupled mass-carrying layout (dim 17), the translational block matches the analytic Kepler oracle within `1e-6` km per position component and `1e-9` km/s per velocity component; the mass stays exactly `mass0` bitwise (no RCS); per wheel, the momentum change equals the summed ZOH torque commands times dt within `1e-9` N·m·s (coupled ZOH bookkeeping). |
| `mtq_desaturation_unloads_wheel_momentum_and_records_the_event` | End-to-end MTQ desaturation (`--test adcs_closed_loop_m6`): starting at 4 N·m·s stored momentum with trigger 3 / target 1, at least one desat window completes with `delta_momentum_nms >= 1.5`; the final wheel-momentum RSS is at most `1.5` N·m·s; the telemetry-isolated MTQ torque never exceeds the clamped-dipole bound `sqrt(3)·100·B_max` (per-device clamp respected). |
| `detumble_run_is_bit_identical_across_independent_requests` | MILESTONE KEY TEST — M6 determinism: two INDEPENDENTLY built detumble requests produce bit-identical responses via `f64::to_bits` (tolerance 0) on every main telemetry channel, every mode-transition and desat-event record field, every navigation channel, and `final_state_flat`. |
| `m4_shaped_request_still_validates_and_replays_bit_identically` | Regression: an M4-shaped request (wheel-only suite, PD, inertial hold, no sensors, all M6 fields `None`) still validates, produces `tick_count + 1` samples with empty desat/transition logs, and replays bit-identically (`to_bits`, tolerance 0) — the M6 additions do not perturb the M4/M5 surface. |

## ADCS User Surface (M7) Cases

These cases are (a) in-module `cargo test -p native-core` unit tests
(`#[cfg(test)]` blocks inside `native/core/src/adcs/control/scripted.rs`
and `native/core/src/adcs/simulation/batch.rs`), (b) public-API
integration tests in two files, run via
`cargo test -p native-core --test adcs_scripted_controller_m7` and
`--test adcs_batch_m7`, (c) `leibniz-config` transport tests
(`native/config/tests/roundtrip_examples.rs` and
`native/config/tests/adcs_golden.rs`, run via
`cargo test -p leibniz-config`), and (d) Python-level tests
(`python/tests/api/test_adcs.py`, run via `.venv/bin/maturin develop`
followed by `.venv/bin/python -m pytest python/tests/api/test_adcs.py`).
None are part of the `cargo test -p native-core --test validation` target
above. These are Test Function / Acceptance Criteria rows, not manifest
yml cases: M7 adds no `validation/cases/*.yml` case ids and no baseline
entries, so the documentation-guard scan
(`python/tests/validation/test_validation_documentation.py`) is unaffected
(no new ids). External attitude baselines arrive in M12.

Python-runtime verification for this section ran with the repo `.venv`
(maturin 1.14.1 build of `leibniz._native`, pytest 9.1.1):
`python/tests/api/test_adcs.py` — 10 passed.

| Test Function | Acceptance Criteria |
| --- | --- |
| `scripted_pd_parity_every_channel_bit_identical` | MILESTONE KEY TEST (`--test adcs_scripted_controller_m7`): a scripted controller expressing the PD law (`-kp_i*y[4+i] - kd_i*y[7+i]` with the plan-frozen gains as params) run through the full closed loop is bit-identical via `f64::to_bits` (tolerance 0) to the native `QuaternionFeedbackPd` on EVERY telemetry channel — `times_s`, `q_true_bi`, `q_ref_bi`, `omega_true_b_rad_s`, `omega_ref_b_rad_s`, `torque_cmd_b_nm`, `torque_achieved_b_nm`, `wheel_momentum_nms`, `wheel_torque_nm` — and on `final_state_flat`. |
| `input_vector_slots_match_the_frozen_table_bit_exactly` | FROZEN input-vector regression: for each slot `k` in `0..22`, a probe expression `y[k]` reads back the documented slot value EXACTLY (bit-compare via `f64::to_bits` against values recomputed with the same public quaternion helpers, including the first-call integral `e_k*dt`, the wheel-momentum RSS `5.0` from momenta `[3, 4]`, `t_in_mode = 0.0` on the first call, and `dt_s`); the probe `t` reads `inputs.t_s` bit-exactly. |
| `integral_slot_leaks_clamps_and_resets` | Scripted integral law (update-then-evaluate): the leaky recursion `i_new = (1 - leak*dt)*i_old + e*dt` replays against a hand recursion, the clamp saturates exactly at `±integral_limit_rad_s`, and `reset()` then replay reproduces the first-call value bit-exactly (`to_bits`). |
| `t_in_mode_starts_at_zero_accumulates_and_resets` | `y[20]` reads exactly `0.0` on the first call after construction AND after `reset()`, and accumulates by exactly `dt_s` per call (bit-compare). |
| `outputs_clamp_to_the_per_axis_limit_for_both_output_kinds` | Per-axis output clamp: values beyond `±output_limit[axis]` clamp exactly to the limit for BOTH `body_torque` and `dipole` output kinds (exact). |
| `validation_rejections_name_the_axis_or_field` / `runtime_infinity_rejected_at_control_not_passed_through` | Scripted validation/fail-fast: unparsable expressions, `y[22]` out-of-range references, unknown identifiers, non-finite/duplicate params, negative leak, non-positive integral/output limits each rejected naming the axis/field/index; a runtime `1/0` (inf) is a validation error at `control()` naming the axis — never passed into the ZOH seam (exact reject). |
| `registry_builds_scripted_and_propagates_invalid_configs` | `ControllerConfig::Scripted` registry arm: `ControllerRegistry::build` yields a controller with id `scripted`; invalid configs propagate the validation rejection (exact accept/reject). |
| `scripted_dipole_request_requires_magnetorquers` | M7 request pairing: a Scripted controller with output `Dipole` requires at least one suite magnetorquer (rejected naming Scripted/Dipole/magnetorquer); with magnetorquers wired it validates, and a `BodyTorque` scripted request validates without them; the environment magnetic field is NOT required (`y[16..19]` legally read zeros) (exact accept/reject). |
| `milestone_key_seed_sweep_is_bit_identical_across_runs_and_thread_counts` | MILESTONE KEY TEST (`--test adcs_batch_m7`): a 4-seed sweep run TWICE through `BatchAocsSimulationService::run` is per-item bit-identical via `f64::to_bits` (tolerance 0) on every telemetry channel and `final_state_flat`; sequential (`Some(1)`) vs the global rayon pool (`None`) is per-item bit-identical the same way (thread-count independence). |
| `sweep_items_are_bit_identical_to_single_simulations` | Each sweep item is bit-identical (`to_bits`, tolerance 0) to the same request run alone through `AocsSimulationService::simulate` (batch composition never perturbs an item). |
| `bounded_pool_matches_sequential_and_zero_threads_is_rejected` | A bounded `Some(2)` pool matches the sequential `Some(1)` run bit-identically; `max_threads == Some(0)` is a validation error naming `max_threads` (exact). |
| `results_preserve_input_order` | Per-item results come back in exactly the input request order (seeds echoed per item, exact). |
| `per_item_failures_are_captured_without_aborting_the_batch` | Failure isolation with exact counts: a 3-item batch whose middle item is invalid (`tick_count = 0`) succeeds as a whole with `results.len() == 3`, items 0 and 2 `Ok`, item 1 a captured `LeibnizError::Validation`, `success_count() == 2`, `failure_count() == 1`. |
| `empty_batch_returns_empty_results` / `oversize_batch_is_rejected_with_the_limit_in_the_message` | Whole-batch guards: an empty batch returns immediately with zero results; `MAX_ADCS_BATCH_SIZE + 1` items are rejected with a validation error naming the `10000` limit (exact). |
| `every_implemented_op_example_validates` (roundtrip auto-cover) | `cargo test -p leibniz-config --test roundtrip_examples`: the `simulate-adcs` example (like every implemented op) deserializes into an `OperationEnvelope`, matches its operation name, declares `schema_version` `"1"`, and passes `registry::validate` (exact). |
| `golden_fixture_matches_and_double_dispatch_is_bit_exact` | `cargo test -p leibniz-config --test adcs_golden`: the fixed-seed `simulate-adcs` dispatch matches the committed golden fixture (`fixtures/simulate_adcs_golden.json`, envelope `schema_version` `"1"`) with every stored float within `1e-9` relative or `1e-12` absolute (platform-safe for libm trig differences), and an in-process double dispatch produces byte-identical serialized JSON bodies AND rows. |
| `test_seeded_runs_are_bit_exact` | `pytest python/tests/api/test_adcs.py`: two Python-facade runs of the same seeded spec agree via `np.array_equal` (exact) on `times_s`, `q_true`, `omega_true`, `torque_cmd`, and `wheel_momentum`. |
| `test_scripted_pd_matches_native_pd_bit_for_bit` | Python-level scripted parity: the facade-built scripted PD agrees with the native PD via `np.array_equal` (exact) on `q_true` and `torque_cmd`. |
| `test_python_callback_controller_matches_native_pd` | Python-callback agreement: a Python PD control law injected via `AdcsSimulation.run(controller=...)` matches the native PD final pointing error within `1e-6` rad and the commanded torque within `rtol 0.0 / atol 1e-9`; `test_python_controller_returning_nan_raises_value_error` proves a NaN-returning law raises `ValueError` instead of leaking into the loop. |
| `test_run_sweep_is_deterministic_and_matches_single_runs` | Python sweep determinism: two `run_sweep` invocations agree via `np.array_equal` (exact) per item on `times_s`, `q_true`, `omega_true`, `torque_cmd`, `wheel_momentum`; each sweep item equals the corresponding single `run()` and the `max_threads=1` sequential sweep the same way; `test_run_sweep_preserves_order_with_explicit_sims` pins input-order preservation. |

## RPO Foundations (M8) Native Cases

These cases are (a) in-module `cargo test -p native-core` unit tests
(`#[cfg(test)]` modules inside `native/core/src/dynamics/rpo/cw.rs`,
`native/core/src/dynamics/rpo/relative.rs`,
`native/core/src/dynamics/rpo/target_ephemeris.rs`,
`native/core/src/math/numerics/quaternion.rs` (the `quat_slerp` addition),
and `native/core/src/mission/spacecraft.rs` (DockingPort / pointing /
PayloadSpec extension)) and (b) public-API integration tests in three
files, run via `cargo test -p native-core --test rpo_cw_m8`,
`--test rpo_relative_m8`, and `--test rpo_target_ephemeris_m8`. None are
part of the `cargo test -p native-core --test validation` target above.
M8 adds no `validation/cases/*.yml` case ids and no baseline files, so the
documentation-guard scan
(`python/tests/validation/test_validation_documentation.py`) needs no new
ids and is unaffected; the in-module and integration cases below are
listed for humans. The verification command is the existing
`cargo test -p native-core`. External RPO baselines are not part of M8
(closed-loop RPO validation arrives with M9/M10; external attitude
baselines with M12).

| Test Function | Acceptance Criteria |
| --- | --- |
| `cw_stm_matches_linear_ode_at_machine_precision_over_one_period` | MILESTONE KEY TEST (`--test rpo_cw_m8`): the closed-form CW STM propagation over one full orbit period matches an independent RK4 integration (0.5 s steps) of the linear HCW ODE at machine precision — every position component within `1e-9` km and every velocity component within `1e-11` km/s. |
| `cw_error_vs_nonlinear_truth_scales_quadratically` | MILESTONE KEY TEST (`--test rpo_cw_m8`): CW-vs-nonlinear-truth error scaling — against RK4 two-body truth for target and chaser, the absolute CW position error at quarter period is below `1e-4` km at the 0.1 km offset scale, and the error ratio between the 1.0 km and 0.1 km offset scales falls in the window `[30, 300]` (quadratic linearization-error scaling; exact factor 100 up to cross terms). |
| `two_impulse_vbar_hop_is_self_consistent` | Two-impulse STM self-consistency (in-module `cw.rs`): applying `dv1` to the v-bar hop initial state and coasting the CW dynamics for the TOF reaches the target position with per-axis miss below `1e-12` km and matches the reported arrival velocity within `1e-12` km/s; after `dv2` the state is a CW equilibrium (a further 1000 s coast drifts below `1e-9` km per axis). |
| `cw_two_impulse_solution_hits_target_in_nonlinear_truth` | Two-impulse targeting executed in nonlinear truth (`--test rpo_cw_m8`): the CW-planned `dv1`/`dv2`, rotated to inertial through the RSW basis at each burn epoch and coasted through RK4 two-body truth, reaches the target relative position with miss below `5e-3` km; the reported `total_dv_km_s` is finite positive and the transfer departure velocity equals `v0 + dv1` exactly. |
| `two_impulse_rejects_singular_and_invalid_tof` | Singular-TOF guard (in-module `cw.rs`): `solve_two_impulse` rejects transfers at exactly half and one full orbit period (`n·tof = π, 2π` where `sin(n·t)` vanishes, `abs(det(n·N)) <= 1e-9`) and rejects zero and negative TOFs, all as validation errors (exact reject). |
| `stm_at_zero_dt_is_exact_identity` / `stm_satisfies_semigroup_property` / `stm_determinant_is_unity_volume_preserving` | CW STM structure (in-module `cw.rs`): `stm(0)` is the exact identity (difference exactly `0.0`); `stm(t1 + t2)` equals `stm(t2)·stm(t1)` within `1e-10` per entry; `det(stm(P/4))` equals 1 within `1e-9` (volume preservation). |
| `constructors_reject_invalid_inputs` / `propagate_and_stm_reject_non_finite_inputs` | CW constructor/input rejections (in-module `cw.rs`): zero/negative/NaN mean motion, mu, and radius all rejected; non-finite STM dt and non-finite state components rejected; negative dt is legal for the STM (backwards mapping) (exact accept/reject). |
| `lvlh_engine_cross_validates_relative_state` | MILESTONE KEY TEST (`--test rpo_relative_m8`): `RelativeState::compute` (exact transport rate `cross3(r, v)/r²`) cross-validates against the independent `frames/engines/local_orbital.rs` finite-difference engine — a two-trajectory analytic circular-orbit pair sampled every 10 s over one period, transformed via `Trajectory::transform_frame` into target LVLH, agrees at every interior knot (over 500 checked; 2 skipped at each end where the engine one-sides its finite differences) within `1e-9` km per position component and `1e-6` km/s per velocity component. |
| `same_circular_orbit_phase_offset_is_stationary_in_rsw` | Exact transport-theorem case (in-module `relative.rs`): two spacecraft on the same circular orbit separated by a phase offset are stationary in RSW — relative LVLH velocity below `1e-12` km/s per component, range rate below `1e-12` km/s, and range constant across epochs within `1e-12` km. |
| `identical_chaser_and_target_gives_zero_relative_state` / `radial_offset_maps_to_lvlh_x` / `leading_along_track_offset_gives_positive_y` | LVLH frame convention (in-module `relative.rs`): identical states give exactly zero relative state with identity `q_rel`; a pure radial offset lands on LVLH x within `1e-12` km; a leading along-track offset gives positive y within `1e-12` km (frozen x radial / y along-track / z cross-track ordering). |
| `yawed_chaser_reproduces_axis_angle_q_rel` / `same_attitude_and_body_rate_gives_zero_omega_rel` | Relative attitude/rate (in-module `relative.rs`): a chaser yawed 90° about body z reproduces the yaw quaternion in `q_rel` within `1e-12` rad of attitude error; equal attitudes and body rates give `omega_rel` below `1e-15` rad/s. |
| `aligned_docking_geometry` | Port-to-port geometry (in-module `relative.rs`): a docking-facing chaser 10 m along the target port axis reports axial offset `10.0` m, lateral offset, misalignment, and roll error each below `1e-9`; a pure approach velocity `v` reports `closing_rate_m_s = 1e3·v` within `1e-9` (the named km-to-meters conversion point); a 45° roll about the port axis reports roll error `π/4` within `1e-9`. |
| `closing_rate_includes_point_velocity_term` | Rigid-body point-velocity term (in-module `relative.rs`): with a spinning target and a lever-armed port, the closing rate matches the central finite difference of the port separation within `1e-6` m/s and equals the pure spin contribution `(ω × p_b)` of `0.01` m/s within `1e-12` (translational velocities identical, so the term is non-vacuous). |
| `rejects_degenerate_inputs` / `roll_reference_parallel_to_approach_axis_is_rejected` | Relative-state rejections (in-module `relative.rs`): zero target position (`abs(r) <= 1e-6` km), parallel r/v (angular momentum `<= 1e-12`), NaN components, and zero-norm quaternions rejected; a roll reference projecting onto the approach axis below `1e-9` rejected (exact reject). |
| `quat_slerp_matches_nalgebra_oracle_for_fixed_pairs` | `quat_slerp` nalgebra oracle (in-module `quaternion.rs`): over 5 fixed hardcoded unit-quaternion pairs at `u = 0.25, 0.5, 0.75`, the interpolant matches nalgebra's shortest-arc slerp within `1e-14` per component (compared up to overall sign). |
| `quat_slerp_endpoints_return_inputs_up_to_sign` / `quat_slerp_midpoint_of_quarter_turn_is_eighth_turn` | Slerp endpoints and midpoint: `u = 0` returns `a` and `u = 1` returns `b` sign-fixed onto the shortest arc within `1e-15`; the identity-to-90° midpoint is the 45° rotation within `1e-14`. |
| `quat_slerp_is_robust_at_the_antipode_and_in_the_nlerp_limit` | Slerp robustness: antipodal inputs (`q` vs `−q`, the same rotation) yield a midpoint within `1e-9` rad of that rotation; nearly identical inputs hit the nlerp branch and stay unit-norm within `1e-15`. |
| `quat_slerp_rejects_invalid_parameters_and_degenerate_inputs` | Slerp rejections: `u` outside `[0, 1]`, NaN/inf `u`, and zero-norm or non-finite quaternions each rejected as validation errors (exact reject). |
| `trajectory_backed_state_matches_analytic_circular_orbit` | `TrajectoryTargetEphemeris` translational fidelity (`--test rpo_target_ephemeris_m8`): off-knot Hermite-interpolated states on a 10 s grid match the analytic circular orbit within `1e-6` km and `1e-6` km/s per component; out-of-span queries are rejected; `time_bounds` and the docking port round-trip exactly. |
| `construction_rejects_bad_layout_units_and_axes` | Construction rejections mirroring `ReferenceOrbit::Sampled` (`--test rpo_target_ephemeris_m8`): Hamiltonian6 layout, nondimensional units, and CR3BP-synodic (non-inertial) axes each rejected as validation errors (exact reject). |
| `lvlh_hold_attitude_columns_are_the_rsw_basis_vectors` | LVLH hold correctness (`--test rpo_target_ephemeris_m8`): at 10 knot times, the `C_BI(q)` columns equal the analytic R/S/W basis vectors within `1e-12` per component, and the body rate equals the exact planar-Keplerian `[0, 0, abs(h)/r²]` within `1e-12` rad/s. |
| `scripted_attitude_rates_are_kinematically_consistent` | MILESTONE KEY TEST (`--test rpo_target_ephemeris_m8`): for the `LvlhHold` and `Spin` scripted modes at 4 off-knot times, the sign-aligned central finite difference of `attitude_at` (h = 0.1 s) matches `quat_kinematics(q, angular_rate_at)` within `1e-7` per quaternion-derivative component (the frozen `q̇ = ½ q ⊗ (0, ω_B)` convention). |
| `spin_mode_executes_a_quarter_turn_in_sixty_seconds` | Spin mode: at the commanded rate `2π/240` rad/s the attitude at `t = 60` s equals the quarter-turn quaternion within `1e-12`, and the body rate is exactly constant at every sampled time. |
| `sun_point_boresight_tracks_the_sun_direction` | Sun-point TRIAD mode: the rotated body boresight equals the unit sun direction within `1e-12` per component at 6 times; the finite-difference rate is finite and matches an independent attitude finite difference within `1e-6` rad/s; parallel boresight/reference is rejected at construction. |
| `recorded_attitude_interpolates_between_knots` | Recorded attitude interpolation: exact stored values at knots; the midpoint of a 90° knot pair is the 45° rotation within `1e-12` (shortest-arc `quat_slerp`); rates interpolate componentwise-linearly within `1e-15`; out-of-span and NaN times rejected. |
| `recorded_attitude_survives_sign_flipped_knot_chains` | Recorded sign-chain canonicalization (`--test rpo_target_ephemeris_m8`): with a knot stored as `−q`, interpolation never crosses the antipode — the maximum 10 s attitude step stays below `0.05` rad against the 0.3 rad knot spacing (a crossing would show a near-π jump). |
| `recorded_source_pre_canonicalizes_the_sign_chain` | In-module twin (`target_ephemeris.rs`): a sign-flipped knot is stored sign-fixed onto the previous knot's hemisphere (exact equality with the unflipped quaternion). |
| `recorded_source_rejects_malformed_inputs` | `RecordedAttitudeSource::new` rejections (in-module `target_ephemeris.rs`): mismatched array lengths, empty arrays, non-increasing times, non-finite times, non-unit quaternions (beyond `1e-9`), and non-finite rates each rejected (exact reject). |
| `recorded_span_must_cover_the_trajectory_span` | Span-coverage rule (`--test rpo_target_ephemeris_m8`): a recorded span `[0, 1800]` under a `[0, 3600]` trajectory is rejected with an error naming both spans; a covering span `[−60, 3660]` is accepted (exact accept/reject). |
| `inertial_hold_rejects_non_unit_quaternion_and_holds_attitude` / `spin_mode_rejects_bad_axis_rate_and_reference_quat` | Scripted-mode constructor rejections (in-module `target_ephemeris.rs`): non-unit `InertialHold.q_bi`, non-unit spin axis, NaN spin rate, infinite `t0_s`, and non-unit `q0_bi` each rejected; a valid inertial hold returns the held quaternion exactly with exactly zero rates. |
| `lvlh_hold_rejects_degenerate_orbit_geometry` / `sun_point_rejects_parallel_boresight_and_reference` | Per-time and construction degeneracies (in-module `target_ephemeris.rs`): a rectilinear trajectory (`abs(r × v) = 0`) builds but rejects LVLH attitude/rate queries at query time; nearly parallel sun-point boresight/reference (`abs(cos) > 0.99`) rejected at construction (exact reject). |
| `docking_port_round_trips_through_the_ephemeris` | Ephemeris port plumbing (in-module `target_ephemeris.rs`): a supplied `DockingPort` round-trips through `docking_port()` by equality; an ephemeris without a port returns `None` (exact). |
| `independently_constructed_ephemerides_are_bit_identical` | M8 determinism: two INDEPENDENTLY constructed `TrajectoryTargetEphemeris` instances (LvlhHold and SunPoint modes) produce bit-identical `state_at` / `attitude_at` / `angular_rate_at` outputs via `f64::to_bits` (tolerance 0) at 20 off-knot times each. |
| `docking_port_accepts_valid_port_and_getters_round_trip` | DockingPort accept matrix (in-module `spacecraft.rs`): a valid port (non-empty name, finite meters lever arm, unit orthogonal boresight/reference) constructs and every getter round-trips exactly. |
| `docking_port_rejects_empty_or_whitespace_name` / `docking_port_rejects_non_unit_boresight_naming_boresight` / `docking_port_rejects_non_unit_reference` / `docking_port_rejects_non_orthogonal_boresight_reference_pair` / `docking_port_rejects_nan_lever_arm` | DockingPort reject matrix (in-module `spacecraft.rs`): empty/whitespace names, non-unit boresight (error names `boresight_b`), non-unit reference, non-orthogonal boresight/reference (dot product named), and NaN lever-arm components each rejected as validation errors (exact reject). |
| `spacecraft_with_docking_ports_accepts_distinct_ports_in_order` / `spacecraft_with_docking_ports_rejects_duplicate_trimmed_names` / `spacecraft_with_empty_docking_ports_accepted_and_clone_equal` | `Spacecraft::with_docking_ports` matrix (in-module `spacecraft.rs`): distinct ports are stored in input order; duplicate trimmed names (`"port-a"` vs `" port-a "`) rejected naming the duplicate; an empty port list is accepted and clones compare equal (backward compatibility, exact accept/reject). |
| `pointing_stability_rejects_vacuous_requirement_with_both_bounds_absent` / `pointing_stability_rejects_invalid_window` / `pointing_stability_rejects_negative_bound` / `pointing_stability_accepts_valid_single_bound` | `PointingStabilityRequirement` matrix (in-module `spacecraft.rs`): both bounds absent rejected (vacuous requirement); non-positive/non-finite windows rejected; negative bounds rejected; a single valid bound is accepted with getters round-tripping (exact accept/reject). |
| `pointing_requirement_rejects_invalid_accuracy` / `pointing_requirement_accepts_valid_accuracy_and_chains_stability` | `PointingRequirement` matrix (in-module `spacecraft.rs`): zero/negative/non-finite accuracy and accuracy at or above π rejected; a valid accuracy accepts and `with_stability` chains a validated stability requirement (exact accept/reject). |
| `payload_spec_new_stays_backward_compatible_with_all_extensions_none` / `payload_spec_full_builder_chain_round_trips_through_getters` | `PayloadSpec` extension accept matrix (in-module `spacecraft.rs`): `PayloadSpec::new` still builds a name-only payload with every M8 extension `None` (backward compatible); the full `with_boresight`/`with_reference`/`with_fov`/`with_pointing` chain round-trips through every getter exactly. |
| `payload_spec_rejects_reference_before_boresight_naming_ordering` / `payload_spec_rejects_non_unit_boresight` / `payload_spec_rejects_non_orthogonal_reference` / `payload_spec_rejects_out_of_range_fov_with_sensor_spec_bound` | `PayloadSpec` extension reject matrix (in-module `spacecraft.rs`): `with_reference` before `with_boresight` rejected naming the ordering; non-unit boresight rejected; non-orthogonal reference rejected (dot product named); FOV angles outside the open interval (0, π/2) rejected with exactly the `SensorSpec::validate` bounds (exact reject). |

## RPO Guidance and Operation (M9) Native Cases

These cases are (a) in-module `cargo test -p native-core` unit tests
(`#[cfg(test)]` modules inside `native/core/src/dynamics/rpo/glideslope.rs`
and `native/core/src/dynamics/rpo/profiles.rs` — closed-form
duration/range checks and `ApproachProfile` interpolation/rejection
matrices, listed for humans, not tabulated below), (b) public-API
integration tests in four files, run via
`cargo test -p native-core --test rpo_guidance_m9
--test rpo_attitude_modes_m9 --test rpo_sequencer_m9
--test rpo_simulation_m9`, (c) `leibniz-config` transport tests (the
`simulate-rpo` operation's inline tests in
`native/config/src/operations/rpo.rs` plus the
`native/config/tests/roundtrip_examples.rs` auto-cover of the
`simulate-rpo` example), run via `cargo test -p leibniz-config`, and (d)
Python-level tests (`python/tests/api/test_rpo.py`, run via
`.venv/bin/maturin develop` followed by
`.venv/bin/python -m pytest python/tests/api/test_rpo.py`). None are part
of the `cargo test -p native-core --test validation` target above. These
are Test Function / Acceptance Criteria rows, not manifest yml cases: M9
adds no `validation/cases/*.yml` case ids and no baseline files, so the
documentation-guard scan
(`python/tests/validation/test_validation_documentation.py`) needs no new
ids and is unaffected. External RPO baselines are not part of M9
(external attitude baselines arrive in M12).

| Test Function | Acceptance Criteria |
| --- | --- |
| `hablani_glideslope_matches_exponential_profile_and_stays_on_line` | MILESTONE KEY TEST (`--test rpo_guidance_m9`): the impulsive Hablani glideslope (2 km v-bar, 8 impulses) fires all 8 glide impulses plus the terminal null at exactly the first-tick-at-or-after epochs (exact tick equality); the closed-form duration matches the hand formula `T = ln(rho_dot_T/rho_dot_0)/a` within `1e-12` relative; at every impulse epoch the simulated distance-to-go matches the closed-form exponential profile `rho(t)` within `1e-6` relative error and the lateral deviation off the glideslope line stays below `1e-9` km; after the terminal impulse the relative speed is below `1e-9` km/s, the position miss below `1e-6` km, and every later command is `Coast`; the total delta-v is finite, positive, and BIT-FROZEN (`f64::to_bits` equals the committed `HABLANI_TOTAL_DV_KM_S_BITS` regression lock). |
| `hablani_glideslope_replay_is_bit_identical` | Two identical Hablani runs agree bit-for-bit (`to_bits`, tolerance 0) on every impulse epoch, every delta-v axis, and the total delta-v. |
| `rbar_hold_dv_matches_analytic_station_keeping` | MILESTONE KEY TEST (`--test rpo_guidance_m9`): an r-bar hold at `x0 = 0.5` km over two orbit periods with correction period `P/10` spends a total delta-v within 30 percent of the analytic impulsive station-keeping cost `3 n² x0 T` (the CW residual acceleration at a radial hold integrated over the run), and the position error at every tick stays below the per-leg CW hop excursion bound `(3 n² x0) τ²/4`. |
| `vbar_hold_point_needs_no_dv` | A v-bar hold sitting exactly on its hold point (a CW equilibrium) spends EXACTLY zero delta-v (`== 0.0`), commands `Coast` at every tick, and the final CW state equals the start exactly. |
| `fly_around_injects_closed_relative_orbit` | Fly-around: exactly one injection impulse then `Coast`; the radial semi-axis equals `amplitude/2` within `1e-9` km; along 100 CW steps over one period the drift-free condition `vy = −2 n x` holds within `1e-12`, the along-track oscillation center is invariant within `1e-9` km, and the semi-axis stays constant within `1e-9` km; the period-return state matches the post-injection state within `1e-9` km per position axis and `1e-12` km/s per velocity axis. |
| `transfer_to_hold_hits_point_in_model` | CW transfer-to-hold, with and without mid-course: exactly 2 (or 3) impulses at epochs `0`, (`tof/2`,) `tof` (exact tick equality); the arrival miss at the null tick is below `1e-9` km and the post-null relative speed below `1e-12` km/s. |
| `profiled_approach_respects_rate_profile` | Profiled approach: at 6 probe ranges (interior brackets, exact knots, above/below the span) the profile rate matches the hand interpolation/clamping within `1e-15`; the commanded setpoint magnitude equals the profiled rate within `1e-15` and is aligned with the line of sight (lateral component below `1e-12`); at (essentially) zero range the setpoint is exactly zero. |
| `glideslope_continuous_commands_profile_rate_and_damps_lateral_error` | Continuous glideslope: at activation the commanded along-line rate reconstructs `rho_dot_0` within `1e-17` per axis; off the line the setpoint equals `(a·rho + rho_dot_T)` along the line minus the frozen `0.01` 1/s lateral-damping gain times the lateral offset, within `1e-15` per axis. |
| `registry_builds_every_config_variant` | Every `TranslationalGuidanceConfig` variant validates and builds through `TranslationalGuidanceRegistry` with its frozen mode id (`coast`, `hold_point`, `transfer_to_hold`, `glideslope_impulsive`, `glideslope_continuous`, `profiled_approach`, `fly_around`, `retreat`); the retreat command is exactly the constant open-loop setpoint `direction · rate`. |
| `validation_rejects_degenerate_configurations` | Reject matrix (`--test rpo_guidance_m9`): bad glideslope rate pairs (non-closing, opening, `a >= 0`) and `impulse_count` below 2 rejected by BOTH config validation and the registry; singular leg / correction-period / transfer TOFs (CW `n·tof = k·π` windows) pass structural validation but are rejected at registry build with the CW model's own error; a glideslope anchored on its arrival point rejected at build; structural rejections (NaN hold points, non-positive periods/TOFs/amplitudes/rates, single-knot / unsorted / opening-rate profiles, non-unit retreat directions); a fly-around whose activation radial offset exceeds `amplitude/2` rejected at build (exact accept/reject). |
| `target_pointing_boresight_hits_line_of_sight` | `TargetPointing` (`--test rpo_attitude_modes_m9`): at 4 sample times the reference quaternion is unit within `1e-12` and rotates the body boresight onto the chaser-to-target line of sight within `1e-12` per component; `alpha_ref` is exactly zero. |
| `target_pointing_rate_is_kinematically_consistent` | At 4 sample times the sign-aligned central finite difference (h = 0.1 s) of the reference quaternion matches `quat_kinematics(q_ri, omega_ref_b_rad_s)` within `1e-6` per quaternion-derivative component (the frozen `q̇ = ½ q ⊗ (0, ω_B)` convention). |
| `port_alignment_anti_aligns_port_axes` | `PortAlignment` against a fixed 30°-rotated target: the reference quaternion is unit within `1e-12`; on inertial axes the chaser docking boresight ANTI-aligns with the target port boresight and the chaser reference aligns with the port reference, each within `1e-12` per component; a static target commands a zero reference rate within `1e-15` and exactly zero `alpha_ref`. |
| `port_alignment_rate_tracks_spinning_target` | Against a target spinning at `0.02` rad/s: `omega_ref_b_rad_s` equals the exact rigid-chase rate `Aᵀ ω_target` within `1e-12` at 4 times, and the finite-difference quaternion-rate consistency holds within `1e-6` (h = 0.1 s). |
| `missing_slot_and_missing_port_error` | Both RPO modes reject a missing `GuidanceContext` target slot with a validation error NAMING the mode; `PortAlignment` additionally rejects a slot without docking-port geometry; `TargetPointing` evaluates fine without a port (exact accept/reject). |
| `registry_builds_and_validates_new_variants` | `GuidanceModeRegistry` builds the `TargetPointing` / `PortAlignment` variants with their frozen ids; non-unit boresights and (anti-)parallel axis pairs are rejected by BOTH `GuidanceModeConfig::validate` and the registry build (exact accept/reject). |
| `mode_manager_resolve_through_slot` | A single-entry `ModeManager` timeline resolves `target_pointing` through a slot-carrying context (no transition record on first activation, unit reference quaternion within `1e-12`, active mode id `target_pointing`); with the slot absent the mode's validation error surfaces through the manager (the `simulate-adcs` rejection path). |
| `sequencer_advances_on_range_below_and_completes` | `RpoSequencer` (`--test rpo_sequencer_m9`): `RangeBelow` fires at the FIRST step whose range is strictly below the threshold, emitting a full transition record (time, from/to phase, `RuleSatisfied { rule_index: 0 }`); the LAST phase's `ElapsedInPhase` does NOT fire one second early and completes the sequence exactly at its dwell with the frozen terminal record (`to_phase` equals `from_phase`, `complete`, phase index unchanged). |
| `hold_box_requires_continuous_containment` | Hold-box dwell (5 s steps, 60 s dwell): a position-box exit injected at t = 30 s RESETS the timer — the rule must NOT fire 60 s after the first entry and fires exactly 60 s after the SECOND entry (t = 95 s). |
| `hold_box_speed_violation_resets_timer` | A relative-speed violation INSIDE the position box also resets the dwell timer (same 95 s schedule) — containment requires position AND speed. |
| `budget_exceeded_routes_to_abort_phase` | Abort routing: under budget nothing happens; a budget breach OUTSIDE the abort phase transitions DIRECTLY into it with `ExitReason::DvBudgetExceeded` (full record); a further breach INSIDE the abort phase terminates the run (`aborted`, no record); the aborted state is latched across further steps (exact). |
| `timeout_without_abort_phase_terminates` | Phase timeout: elapsed time EQUAL to `max_duration_s` does not time out (strict compare); strictly above it terminates the run (`aborted`, no transition record) when no abort phase is declared. |
| `exit_rules_or_semantics_first_index_wins` | OR semantics: with only rule 1 satisfied the record reports `rule_index` 1; with rules 0 and 1 simultaneously satisfied the LOWER index (0) wins (exact). |
| `constructor_rejections` | `RpoSequencer::new` reject matrix: empty phase list; `abort_phase_index` equal to `phases.len()`; non-finite/non-positive rule values (`RangeBelow`/`RangeAbove`/`ElapsedInPhase` and every `HoldBox` field); whitespace-only phase names; non-positive `max_duration_s`; non-positive delta-v budgets; invalid nested attitude (non-unit quaternion) and translational (non-finite retreat) configs — each a validation error (exact reject). |
| `truth_navigation_is_exact_passthrough` | `TruthRelativeNavigation` (id `truth`, built through `build_relative_navigation`): the estimate equals `RelativeState::compute` on the truth inputs field-for-field via `f64::to_bits` (tolerance 0) on positions, velocities, rates, range, range rate, and `q_rel`. |
| `burn_executor_conversion_round_trips` | `BurnExecutor` on the exact-RSW circular case (R/S/W = identity rows): an along-track `dv_lvlh = [0, −1e-3, 0]` maps to `−1e-3` times the S row within `1e-15` per component (the frozen transpose conversion); the impulse lands EXACTLY (`to_bits`) on the velocity block (indices 3..6) with every other state entry bit-unchanged; after 3 burns the ledger total equals the sum of magnitudes within `1e-15`, records carry the kind/phase metadata, and `into_records` returns the chronological ledger. |
| `burn_executor_rejections` | `BurnExecutor::execute` reject matrix: attitude-only layouts (no translational block), wrong-length flat states, non-finite delta-v, zero-magnitude delta-v (below `1e-15` km/s; the state stays bit-unchanged), and degenerate target states (undefined LVLH frame) — each rejected with NOTHING recorded (empty ledger, zero total). |
| `sequencer_and_ledger_are_deterministic` | Two identical scripted sequencer+executor runs (range ramp, a burn per tick, budget policy) produce equal transition records and a bit-identical ledger — every `t_s`, `dv_lvlh_km_s`, `dv_inertial_km_s`, `dv_mag_km_s`, and the total via `to_bits` (tolerance 0). |
| `vbar_approach_reaches_hold_box` | MILESTONE KEY TEST (`--test rpo_simulation_m9`): the end-to-end v-bar run (2 km glideslope approach into a hold phase) ends `SequenceComplete` BEFORE the span end; at the completion sample the chaser sits inside the hold box (half extents `0.03` km per axis around `[0, −0.25, 0]` km) with relative speed at or below `5e-5` km/s; the total delta-v is positive finite and below `0.01` km/s; every burn's `dv_mag_km_s` equals its inertial delta-v norm within `1e-12` and the total equals the ledger sum within `1e-12`; the transitions are exactly the approach-to-hold record plus the frozen terminal completion record (`to_phase` equals `from_phase`), chronological. |
| `replay_is_bit_identical` | MILESTONE KEY TEST (`--test rpo_simulation_m9`): two 250-tick runs of the identical request agree via `f64::to_bits` (tolerance 0) on EVERY channel — the full RPO telemetry (times, LVLH position/velocity, range, range rate, phase indices, target/chaser inertial truth), the full ADCS telemetry view, the navigation telemetry (times, estimates, NEES), `final_chaser_state_flat`, `total_dv_km_s`, `t_final_s`, the outcome, the transitions, and every burn record. |
| `truth_nonlinearity_is_bounded` | Over the first glideslope leg the PRE-burn relative position at the leg's arrival tick misses the CW-planned closed-form waypoint by below `5e-3` km at the 2 km offset scale (nonlinear two-body truth vs the CW planning model — the M8 CW-vs-truth tolerance class). |
| `abort_on_budget` | With a `1e-4` km/s budget (breached by the first glideslope departure burn alone) and no abort phase, the run ends `Aborted` with a reason NAMING the breached budget at the NEXT sequencer poll (the frozen one-tick-late enforcement); the run stops early, the validated telemetry's terminal sample sits at `t_final_s`, and the total delta-v exceeds the budget. |
| `validation_gates` | `RpoSimulationRequest::validate` gates: an attitude-only chaser layout (no translational block for burns), an empty phase list, a non-unit initial chaser quaternion, and a non-unit target spin axis are each rejected as validation errors (exact reject). |
| `target_slot_reaches_guidance` | The RPO guidance-target slot reaches the ADCS guidance layer: a `Coast` phase with `TargetPointing` attitude records a reference quaternion whose rotated boresight lands on the chaser-to-target line of sight computed from the recorded truth geometry at the same tick, within `1e-6` rad (with `PerfectNav` the construction is exact to rounding). |
| `test_shapes_and_channels` | `pytest python/tests/api/test_rpo.py`: a sequence-complete facade run records one row per executed tick plus the terminal row (`t_final_s` approx 60.0 for the 60 s exit at `dt` 2 s); a span-complete run records exactly `tick_count + 1` rows; the outcome string comes from the frozen set `sequence_complete` / `span_complete` / `aborted`; the total delta-v equals the burn-ledger sum within `1e-12` absolute. |
| `test_to_dict_passthrough` | `RpoResult.to_dict` round-trips the outcome, seed, times length, burns, and phase transitions exactly. |
| `test_seeded_determinism_is_bit_exact` | Two same-seed facade runs agree via `np.array_equal` (bit-exact) on every float channel (times, LVLH position/velocity, range, range rate, `q_true_bi`, `q_ref_bi`, phase indices) plus burns, transitions, outcome, and total delta-v. |
| `test_different_seed_changes_a_nav_dependent_channel` | Seeded-substream plumbing guard: an MEKF run over a noisy gyro/star-tracker suite replays bit-exactly under the same seed and CHANGES `q_true_bi` under a different seed (the noisy estimates feed the PD commands, which steer the true attitude). |
| `test_vbar_glideslope_reaches_hold_box` | Compact v-bar scenario (1 km glideslope toward a 400 m hold point, 4 impulses, then station-keep): outcome `sequence_complete`; the final LVLH position sits inside the `0.03` km hold box per axis; at least `impulse_count` burns executed; the first transition exits the `approach` phase. |
| `test_validation_errors_surface` | A non-unit initial quaternion raises `ValueError` carrying the `/spec` JSON pointer; an unknown phase translational tag (`"warp"`) fails deserialization inside the single frozen transport schema (exact reject). |
| `test_missing_blocks_raise_value_error` | Building a spec without the required blocks raises `ValueError` naming the missing required blocks. |
| `test_native_binding_exports` | Registration-drift guard: `leibniz._native` exposes a callable `simulate_rpo` and the `PyRpoResult` class. |

## RPO Safety, Docking, and 6DOF Burns (M10) Native Cases

These cases are (a) in-module `cargo test -p native-core` unit tests (the
`#[cfg(test)]` module inside `native/core/src/dynamics/rpo/rcs_burns.rs` —
burn-model config limits, planner thruster-count rejection, degenerate plan
inputs, and the `ActiveRcsBurn` last-tick throttle scaling — listed for
humans, not tabulated below) and (b) public-API integration tests in five
files, run via `cargo test -p native-core --test rpo_safety_m10
--test rpo_docking_m10 --test rpo_rcs_burns_m10 --test rpo_noisy_nav_m10
--test rpo_simulation_m10`. None are part of the
`cargo test -p native-core --test validation` target above. These are
Test Function / Acceptance Criteria rows, not manifest yml cases: M10 adds
no `validation/cases/*.yml` case ids and no baseline files, so the
documentation-guard scan
(`python/tests/validation/test_validation_documentation.py`) needs no new
ids and is unaffected. External RPO baselines remain M12 scope (external
attitude baselines arrive in M12). The verification command is
`cargo test -p native-core`.

| Test Function | Acceptance Criteria |
| --- | --- |
| `bisection_locates_analytic_koz_crossing_epoch_to_nanoseconds` | MILESTONE KEY TEST (`--test rpo_safety_m10`): on a constant-rate radial approach (`g(t) = x0 − v·t − R`, closed-form root exactly 1500 s) the sphere `koz_margin` reproduces the analytic `g` within `1e-15` on the inbound leg, and `bisect_margin_crossing` (frozen `xtol` `1e-9` s, 80 iterations) locates the crossing epoch within `1e-9` s of the closed form. |
| `bisection_locates_analytic_cone_crossing_epoch_to_nanoseconds` | MILESTONE KEY TEST (`--test rpo_safety_m10`): a constant-rate in-plane rotation crosses the 0.2 rad corridor cone at exactly 200 s; the bisected `corridor_margin` crossing epoch is within `1e-9` s of that closed form (the range-gate term verified negative throughout). |
| `sphere_koz_margin_is_exact_signed_distance` / `ellipsoid_koz_margin_is_zero_on_surface_and_sign_consistent` / `corridor_margin_on_cone_boundary_is_max_of_zero_and_range_gate` / `closing_rate_margin_is_exact_at_knot_points` | Margin closed forms: the sphere margin at a norm-5 point with radius 4 equals `1.0` within `1e-12` and is exactly zero-set on the surface; the ellipsoid surrogate is zero on the surface within `1e-12` with the correct sign just inside/outside; the on-cone corridor margin is `0` within `1e-12` inside the activation range, the range-gate value (`2.0`) within `1e-12` outside it, and exactly `half_angle` within `1e-15` at the degenerate at-target position; the closing-rate margin is exactly zero at an envelope knot and reproduces the hand values within `1e-12` (all positive-safe sign conventions exact). |
| `event_closure_margin_matches_koz_margin_over_real_ephemeris` | `build_safety_event_fn` self-consistency: over a real `TrajectoryTargetEphemeris`, the closure's minimum armed margin matches the independently computed `koz_margin` of the reconstructed truth relative state (frozen coupled layout `r = y[0..3]`, `v = y[3..6]`); an empty snapshot returns `+inf` and ephemeris-span errors propagate. |
| `boundary_step_terminate_fires_at_margin_exactly_zero` / `boundary_step_abort_fires_once_then_latches` | Monitor semantics: a margin of exactly `0` (the boundary) fires Terminate (at-or-below-zero is VIOLATED — exact sign convention); an Abort violation fires once, LATCHES, and never re-fires while the margin stays nonpositive or re-crosses (one-shot latching, exact). |
| `range_crossing_records_event_and_is_never_armed` / `range_crossing_with_abort_policy_is_rejected_at_validate` | Range crossings: a directional crossing records a `RangeCrossing` event with the frozen `range_crossing[i]` id but never arms or aborts; a non-Log range-crossing policy is rejected at validation (exact accept/reject). |
| `condition_ids_use_the_config_list_index` | The frozen id format `koz[i]` / `corridor[i]` / `closing_rate[i]` / `range_crossing[i]` uses the condition's `SafetyConfig::conditions` index (exact string equality). |
| `passive_abort_screen_matches_independent_cw_sample_minimum` | `passive_abort_min_margin` equals an independently coded CW-coast sample minimum over the same horizon grid (bitwise agreement of the minimum margin), skipping latched zones and returning `+inf` when every zone is latched. |
| `structural_validation_rejects_malformed_safety_inputs` | Safety reject matrix (`--test rpo_safety_m10`): non-positive/non-finite radii and semi-axes, non-unit corridor axes, half angles outside (0, pi/2), non-positive activation ranges, envelopes with fewer than 2 knots / non-increasing ranges / non-positive rates, bad crossing directions, out-of-range passive-abort sample counts, and a passive screen without any keep-out zone — each a validation error (exact reject). |
| `each_criterion_individually_violated_prevents_capture` | MILESTONE KEY TEST (`--test rpo_docking_m10`): starting from an all-satisfied baseline port state, violating each capture criterion INDIVIDUALLY (axial, lateral, closing-rate window low and high, misalignment, roll, relative rate) yields no capture and names exactly that criterion id in the frozen evaluation order (exact). |
| `hold_time_fires_exactly_at_hold_time` / `hold_timer_resets_on_mid_hold_violation` | Hold-time exactness: with entry at `t = 0` and `hold_time_s = 5`, steps at `t = 0..5` stay uncaptured until `t = 5` where `t − entry >= hold_time_s` captures EXACTLY (`t_capture_s = 5.0`, entry `0.0`, exact); a violated step mid-hold resets the timer so capture fires exactly `hold_time_s` after the SECOND entry. |
| `capture_latches_against_later_violations` / `limits_are_inclusive` / `non_finite_port_fields_fail_safe_violated` | Latch and inclusivity: once captured, later violating steps still report captured (latched, exact); a port value exactly AT each limit (axial max and zero, lateral max, both closing-rate edges, misalignment, roll, relative rate) SATISFIES (inclusive — frozen); NaN port fields report the corresponding criterion id without panicking (fail-safe violated, exact). |
| `validation_rejects_bad_criteria_and_ports` | `CaptureCriteria` / `RpoDockingConfig` reject matrix: non-positive offsets/rates/hold times, an inverted closing-rate window, misalignment/roll limits outside (0, pi), and invalid chaser ports — each a validation error (exact reject). |
| `pseudoinverse_allocation_is_exact_on_orthogonal_set` / `duration_formula_is_bit_exact_against_frozen_expression` / `tick_decomposition_covers_exact_fractional_and_subtick_durations` | Planner closed forms (`--test rpo_rcs_burns_m10`): on the orthogonal 6-thruster set a +x delta-v yields the exact single-thruster throttle pattern with achieved force exactly `[10, 0, 0]` N; `duration_s` reproduces the frozen expression `mass_kg * 1e3 * dv_mag_km_s / norm3(f_ach_b_n)` bit-exactly (`to_bits`, a 50.0 s case); whole-tick decomposition is exact — a whole-tick duration gives `final_tick_scale` exactly `1.0`, a fractional duration adds one duty-scaled tick, a sub-tick duration gives `tick_count = 1`, and a duration above `max_burn_ticks` is rejected. |
| `planar_force_span_rejected_and_one_sided_set_rejects_opposite_direction` | Span/cone guards: a planar force set fails construction on the normalized-gramian guard (`det <= 1e-9`); a one-sided set builds but rejects a commanded direction outside its positive force cone (all throttles clamp to zero) — each a validation error naming the failure (exact reject). |
| `realized_dv_matches_commanded_through_true_dynamics` | MILESTONE KEY TEST (`--test rpo_rcs_burns_m10`): executing a planned burn's throttle schedule through the TRUE coupled rigid-body dynamics (RCS force + mass flow), the realized delta-v magnitude matches the commanded within `1e-3` relative (the documented mass-depletion over-delivery order) and the realized direction matches the commanded inertial direction within `1e-6` rad. |
| `attitude_error_rotates_realized_dv_by_the_same_angle` | MILESTONE KEY TEST (`--test rpo_rcs_burns_m10`): planning through the identity attitude but flying a 5° offset attitude rotates the realized delta-v direction by 5° within 0.05° (and it matches the analytically rotated direction within `1e-6` rad); the magnitude stays within `1e-3` relative — attitude error maps to burn-direction dispersion exactly as modeled. |
| `ledger_counts_commanded_dv_and_stamps_durations` | `BurnExecutor::record_finite`: the ledger entry carries `BurnKind::RcsFinite`, the exact commanded LVLH/inertial delta-v, `duration_s` exactly the planned duration (25.0 s), and the COMMANDED magnitude bit-exactly (`to_bits`) in both the record and the running total; impulsive records keep `duration_s` exactly `0.0`; non-finite delta-v, null magnitudes (below `1e-15` km/s), and non-positive durations are rejected with nothing recorded (exact). |
| `same_master_seed_is_bit_identical_over_200_ticks` / `different_master_seed_changes_first_estimate` | Noisy-nav determinism (`--test rpo_noisy_nav_m10`): two same-seed navs agree bit-for-bit (`to_bits`, tolerance 0) on every translational estimate field over 200 scripted ticks; a different master seed changes the first estimate. |
| `ensemble_statistics_match_configured_sigmas_and_biases` | MILESTONE KEY TEST (`--test rpo_noisy_nav_m10`): over an N = 4000 ensemble of independent seeds, the range and range-rate error means recover their configured biases within `4σ/√N`, the debiased error standard deviations match `sigma_range_km` and `sigma_range_rate_km_s` within 5 percent, and the bearing angular RMS matches `√2 · sigma_bearing_rad` (two independent transverse gaussians) within 5 percent. |
| `above_max_range_is_truth_passthrough_with_zero_draws` | The frozen max-range handover: above `max_range_km` the estimate equals the truth BITWISE in every field, and consumes ZERO draws — the next below-range estimate is bit-identical to a fresh same-seed nav's first below-range estimate (exact). |
| `zero_sigma_zero_bias_recovers_truth_and_still_draws` / `relative_attitude_is_truth_passthrough_in_every_case` / `degenerate_los_uses_conventional_radial_axis` | Model edges: zero sigmas/biases recover the truth while still consuming the frozen four draws; `q_rel` / `omega_rel_b_rad_s` are truth passthrough bitwise in every case (v1 scope); a degenerate LOS uses the conventional `[1, 0, 0]` radial axis (exact). |
| `validation_rejects_bad_configs` / `builder_produces_noisy_range_bearing_nav_id` / `truth_navigation_ignores_master_seed_and_echoes_truth` | Config/builder matrix: negative/non-finite sigmas, a bearing sigma at or above 0.5 rad, non-finite biases, and non-positive max ranges rejected; `build_relative_navigation` yields the frozen ids `noisy_range_bearing` / `truth`; the truth nav ignores the master seed and echoes `RelativeState::compute` bitwise (exact accept/reject). |
| `koz_terminate_refines_the_violation_epoch` | MILESTONE KEY TEST (`--test rpo_simulation_m10`): a Terminate-policy KOZ on a closing approach ends the run `KozViolation { condition_id: "koz[0]" }` with `t_violation_s` bit-equal to `t_final_s`; the truth range at the refined epoch satisfies `abs(range − radius)` below `1e-5` km (the in-segment armed-event refinement — the crossing epoch is NOT snapped to a tick boundary); the `safety_condition_ids` / sample-major `safety_margins_flat` channels are present with exactly one column. |
| `abort_policy_koz_violation_retreats_and_exits_the_zone` | MILESTONE KEY TEST (`--test rpo_simulation_m10`): an Abort-policy KOZ transitions into the declared `retreat` phase with `ExitReason::SafetyViolation` naming `koz[0]`; the run continues past the abort tick; the FINAL truth KOZ margin is strictly positive (the retreat exits the zone, the latched condition does not re-fire on the way out) and the minimum recorded margin stays above `−0.05` km (bounded penetration). |
| `passive_abort_screen_prevents_the_koz_entry` | Passive-abort screening: the `passive_abort_margin` channel is recorded every tick and goes nonpositive strictly BEFORE any truth margin would; the triggered abort keeps EVERY per-sample truth KOZ margin strictly positive (the CW screen preempts the truth violation). |
| `capture_completes_after_the_hold_time` | End-to-end capture (`--test rpo_simulation_m10`): the run ends `Captured` with the summary's `t_capture_s` bit-equal to the outcome's; the capture time trails the first port-channel sample satisfying the criteria by at least `hold_time_s − control_dt_s`; all five port channels have full `times_s` length. |
| `unachievable_relative_rate_prevents_capture` | Each-criterion system twin: an unachievable `max_relative_rate_rad_s` (`1e-12`) prevents capture (`SpanComplete`/`SequenceComplete`, `captured` false) and the summary names `relative_rate` as the blocker (exact). |
| `attitude_error_corrupts_rcs_finite_burns` | MILESTONE KEY TEST (`--test rpo_simulation_m10`): a tumbling chaser (`omega0 = [0, 0, 0.02]` rad/s) disperses the RcsFinite end-state relative position by MORE than `5e-5` km vs the quiescent run, while each run individually replays bit-identically (`to_bits` on the full final flat state); every finite ledger entry carries a positive `duration_s`; the SAME tumble under the `Impulsive` model produces a STRICTLY smaller dispersion — the corruption is burn-realization physics, not initial-state divergence. |
| `finite_burn_budget_aborts_with_the_m9_outcome` | FROZEN-DECISION guard: exhausting the delta-v budget with RcsFinite burns ends the run with the M9-frozen `Aborted`-with-reason outcome (the plan-sketch `BudgetExhausted` name was NOT adopted), the reason naming the breached budget; the ledger holds the commanded burns. |
| `noisy_nav_closed_loop_reaches_the_hold_box` | Closed-loop noisy navigation: the M9 v-bar approach under `NoisyRangeBearing` nav still ends `SequenceComplete` in the hold box; the recorded rel-position channel is the NAV ESTIMATE (it differs from the truth-derived relative position by more than `1e-4` km at some sample); two same-seed runs agree bitwise (`to_bits`, tolerance 0) on the outcome, `t_final_s`, the full final flat state, and every `rel_position_lvlh_km` sample. |
| `m9_defaults_leave_every_m10_surface_empty` | M9 default-compatibility guard: a request with default M10 fields (`safety` empty, `docking` `None`, `burn_model` `Impulsive`, `navigation` `Truth`) runs `SpanComplete` with EVERY M10 channel empty — the five port channels, `passive_abort_margin`, `safety_condition_ids`, `safety_margins_flat`, `safety_events`, and `capture` `None` (exact). |
| `m10_validation_gates` | M10 request gates: an Abort-policy safety condition without `abort.abort_phase_index` is rejected naming `koz[0]`; `docking` without `target.port` is rejected naming the missing port; `RcsFinite` without an RCS suite is rejected naming the suite — each a validation error (exact reject). |
| `every_implemented_op_example_validates` (roundtrip auto-cover) | `cargo test -p leibniz-config --test roundtrip_examples`: the EXTENDED `simulate-rpo` example (now carrying a `safety` block) stays auto-covered — it deserializes into an `OperationEnvelope`, matches its operation name, declares `schema_version` `"1"`, and passes `registry::validate` (exact); M10 adds no new operation, so no new registry entry is needed. |

## Payload Assessment and Achieved Access (M11) Cases

These cases are (a) in-module `cargo test -p native-core` unit tests
(`#[cfg(test)]` modules inside
`native/core/src/analysis/adcs/achieved_access.rs`,
`native/core/src/analysis/adcs/requirements.rs`, and
`native/core/src/analysis/adcs/service.rs` — attitude-source span/rejection
matrices, `shrink_fov` accept/reject cases, `BodyFovConstraint`
construction and fail-safe `g` cases, requirement verdict matrices, and the
request validation gates — the two closed-form rows below are tabulated,
the rest listed for humans), (b) public-API integration tests in two files,
run via `cargo test -p native-core --test payload_achieved_access_m11
--test payload_assessment_m11`, (c) `leibniz-config` transport tests
(`native/config/tests/assess_payload_op.rs`, run via
`cargo test -p leibniz-config --test assess_payload_op`, plus the
`native/config/tests/roundtrip_examples.rs` auto-cover of the new
`assess-payload` registry entry), and (d) Python-level tests
(`python/tests/api/test_payload_assessment.py`, run via
`.venv/bin/maturin develop` followed by
`.venv/bin/python -m pytest python/tests/api/test_payload_assessment.py`).
None are part of the `cargo test -p native-core --test validation` target
above. These are Test Function / Acceptance Criteria rows, not manifest yml
cases: M11 adds no `validation/cases/*.yml` case ids and no baseline files,
so the documentation-guard scan
(`python/tests/validation/test_validation_documentation.py`) needs no new
ids and is unaffected. The verification commands are
`cargo test -p native-core` and `cargo test -p leibniz-config` for the
native/transport rows, plus the Python surface command pair
`.venv/bin/maturin develop` and
`.venv/bin/python -m pytest python/tests/api/test_payload_assessment.py`.
External attitude baselines arrive in M12.

| Test Function | Acceptance Criteria |
| --- | --- |
| `identical_channels_make_achieved_equal_geometric_and_match_the_oracle` | MILESTONE KEY TEST (`--test payload_achieved_access_m11`): with identical true/commanded nadir attitude channels over a circular 7000 km equatorial orbit and a fixed target, exactly one access window opens in each tier; every window edge agrees between the geometric and achieved tiers within `1e-9` s (root-finder noise only); the geometric edges match the closed-form quadratic window-edge oracle (`p² c² − 2Rp(1−K)c + R²(1−K) − Kp² = 0`, `K = cos² γ`) within `1e-3` s; the lost-interval list is empty with lost duration exactly `0.0`; efficiency is `1.0` within `1e-12`; no pointing requirement declared means no within-budget tier (exact `None`). |
| `five_degree_off_pointing_shrinks_the_achieved_window_per_the_oracle` | MILESTONE KEY TEST (`--test payload_achieved_access_m11`): a constant 5° out-of-plane boresight tilt `β` leaves the geometric edges on the `γ` oracle within `1e-3` s while the achieved edges match the shrunk-cone closed form with `γ` replaced by `δ = acos(cos γ / cos β)` within `1e-3` s; achieved total duration is strictly below geometric; efficiency equals the achieved/geometric ratio within `1e-12` and matches the closed-form half-width ratio `t*(δ)/t*(γ)` within `1e-4` relative; lost duration matches `2·(t*(γ) − t*(δ))` within `2e-3` s; the declared pointing budget `α` produces a within-budget tier whose edges match the doubly-shrunk closed form `δ_budget = acos(cos(γ − α) / cos β)` within `1e-3` s. |
| `midpoint_interpolation_between_90_degree_samples_gives_45_degrees` | Geodesic attitude interpolation (in-module `achieved_access.rs`): the temporal midpoint of two knots 90° apart about a fixed axis is the 45° rotation within `1e-12` per canonicalized quaternion component. |
| `interval_difference_exact_cases` | Interval set-difference closed cases (in-module `achieved_access.rs`): disjoint, fully covered, left-overlap, right-overlap, and nested-split configurations reproduce the hand-computed interval lists exactly (`assert_eq` on the `(start, end)` tuples). |
| `end_to_end_assessment_off_the_real_closed_loop` | Real-closed-loop report shape (`--test payload_assessment_m11`): feeding `AocsSimulationResponse.telemetry` (the frozen FSW-to-analysis seam — the response field IS the SoA view, no adapter) straight into `PayloadAssessmentService::assess` yields ordered pointing statistics (`0 <= mean <= rms <= max`, finite p95), exactly one slew record with the commanded 0.1 rad retarget angle within `1e-9` rad, one budget report per declared wheel (3) with finite peaks, a `pointing_accuracy` verdict whose achieved value equals the assessed `max_rad` and whose margin equals `required − max_rad` within `1e-15`, and no access section without an access spec (exact `None`). |
| `repeated_runs_are_deterministic` | Same-seed determinism (`--test payload_assessment_m11`): two independent closed-loop simulations plus assessments agree structurally (derived `PartialEq`) on the pointing/agility/budgets/requirements sections and bit-identically via `f64::to_bits` (tolerance 0) on the headline pointing statistics (`mean_rad`, `rms_rad`, `max_rad`, `p95_rad`). |
| `access_tier_plumbing_over_exact_nadir_telemetry` | Service access-tier plumbing (`--test payload_assessment_m11`): exact-nadir synthetic telemetry over one orbit drives the access spec through the service — at least one geometric window, equal geometric/achieved window counts, efficiency `1.0` within `1e-12`, lost duration exactly `0.0`; perfect tracking keeps the assessed `max_rad` below `1e-9` rad and the `pointing_accuracy` verdict passes (exact). |
| `example_dispatches_end_to_end` | `cargo test -p leibniz-config --test assess_payload_op`: the canonical `assess-payload` example dispatches through `registry::dispatch` on the analytic backend — `ok` true, payload name echoed, pointing object with finite `mean_rad <= max_rad`, `per_wheel` array parallel to the 3 declared wheels, access object with geometric/achieved arrays and null-or-number efficiency, and a `pointing_accuracy` verdict present (exact shape). |
| `double_dispatch_is_bit_exact` | Two in-process dispatches of the identical example spec produce byte-identical serialized JSON bodies AND rows (exact string equality — fixed-seed determinism through the whole operation). |
| `validate_rejects_bad_specs_with_json_pointers` | JSON-pointer reject matrix: an unknown top-level key is rejected naming the offense (`deny_unknown_fields`); a pointing metric without a payload `boresight_b` and an access metric without a payload `fov` are rejected at `/spec/metrics`; a payload `reference_b` without `boresight_b` and a negative `accuracy_rad` are rejected at `/spec/payload` (exact reject with paths). |
| `registry_lists_and_covers_the_operation` | Catalog entry: `assess-payload` is listed with domain `adcs`, `needs_spice` false (fully analytic), and `implemented` true (exact). |
| `budgets_limits_come_from_declared_hardware` | Hardware-derived budget limits: every `per_wheel` entry in the example dispatch reports a numeric `peak_momentum_fraction` — the momentum/torque capacities derive from the declared reaction-wheel specs, not hand-entered limits (exact presence). |
| `every_implemented_op_example_validates` (roundtrip auto-cover) | `cargo test -p leibniz-config --test roundtrip_examples`: the new `assess-payload` registry entry is exercised like every implemented op — its example deserializes into an `OperationEnvelope`, matches its operation name, declares `schema_version` `"1"`, and passes `registry::validate` (exact). |

## High-Fidelity Field and External-Comparison Baselines (M12)

M12 ships (a) the full IGRF-14 spherical-harmonic magnetic-field model
(`native/core/src/environment/magnetics/igrf.rs`, vendored official
NOAA/IAGA coefficient table, sha256
`8f8d88403028fc4ee92c4f38d97b46e0a87e2cfc496045b43c9e26c1d6b0903c`), plumbed
through every `MagneticFieldConfig` consumer, and (b) frozen Leibniz-side
baseline artifacts for the four external-comparison scenarios of the master
plan (detumble, GG capture, LVLH relative state, and payload FOV access
windows — the FOV artifact completes the plan's "Orekit two-spacecraft LVLH
+ FieldOfViewDetector baselines" deliverable). The external tools (Basilisk,
NASA-42, Orekit) were NOT run in this environment; the external half of each
comparison is pending an external execution environment (see the Pending
External Comparison table below).

To keep the frozen artifacts from being purely self-referential until the
external halves run, three of the four are additionally gated by INDEPENDENT
in-repo oracles that share no code with the production implementation:
the LVLH artifact against an analytic universal-variable Kepler f-and-g
reconstruction (`lvlh_baseline_matches_independent_kepler_fg_oracle`), the
GG-capture pitch column against a from-scratch RK4 integration of the
nonlinear gravity-gradient pendulum equation
(`gg_baseline_pitch_matches_independent_pendulum_oracle`), and the FOV
window edges against the closed-form cone-crossing quadratic
(`fov_baseline_edges_match_closed_form_oracle`). The closed-loop detumble
artifact has no closed-form oracle; it carries stored-artifact physics
gates (energy decay, unit quaternions, end-state bound —
`detumble_baseline_artifact_satisfies_energy_decay_physics`) and remains
the scenario most dependent on the pending external comparison.

These are Test Function / Acceptance Criteria rows, not manifest yml cases:
M12 adds no `validation/cases/*.yml` case ids and no
trajectory/event-manifest ids (`validation/baselines/trajectory_cases.json`
/ `event_cases.json` are untouched), so the Python documentation-guard scan
(`python/tests/validation/test_validation_documentation.py`) needs no new
ids and is unaffected. The baseline CSV artifacts under
`validation/baselines/leibniz_adcs/`, `validation/baselines/leibniz_rpo/`
and `validation/baselines/leibniz_fov/` regenerate in place via
`LEIBNIZ_WRITE_BASELINES=1 cargo test -p native-core --test
validation_baselines_adcs_m12 --test validation_baselines_rpo_m12 --test
validation_baselines_fov_m12` (byte-identically when the physics is
unchanged: every artifact header carries a FROZEN generation stamp, never
the system clock); without the environment variable the same tests act as
regression gates against the stored artifacts. None of these rows are part
of the `cargo test -p native-core --test validation` target above.
Verification commands: `cargo test -p native-core --test igrf_field_m12
--test validation_baselines_adcs_m12 --test validation_baselines_rpo_m12
--test validation_baselines_fov_m12`, `cargo test -p leibniz-config` for
the DTO rows, and `.venv/bin/maturin develop` followed by
`.venv/bin/python -m pytest python/tests/api/test_adcs.py` for the Python
end-to-end row.

### Native Cases

| Test Function | Acceptance Criteria |
| --- | --- |
| `igrf_matches_iaga_reference_values_within_0p1_nt` | MILESTONE KEY TEST (`--test igrf_field_m12`): IGRF-14 field values against IAGA reference fixtures (multiple epochs, altitudes, latitudes/longitudes) agree within `0.1 nT = 1e-10 T` per cartesian ECEF component, plus a `0.001 nT` margin gate per component now that the fixture is evaluated at EXACT decimal-year epochs (the two SV-branch rows at 2027.5 and 2026.0 were regenerated from an independent 60-digit mpmath Schmidt-recursion evaluation of the vendored coefficient file; the original ppigrf generation converted decimal years through a calendar datetime, biasing the 2027.5 row by 0.065 nT — 65 percent of the milestone gate). |
| `igrf_degree1_matches_dipole_model` | Truncating IGRF-14 at degree 1 (`n_max = 1`) reproduces the hardcoded `DipoleFieldModel` on both the ECEF and inertial paths within relative `1e-12` per component. |
| `igrf_knot_interpolation_is_exact` | Gauss-coefficient epoch handling: exact table values at the five-year knots (2020) and the linear midpoint average at 2022.5, recovered from degree-1 field evaluations within relative `1e-12`. |
| `igrf_sv_extrapolation_is_linear` | Beyond the 2025 knot the coefficients extrapolate linearly with the secular-variation rates (2030 column equals `2025 + 5·SV`) within relative `1e-12`. |
| `igrf_fail_soft_and_validation` | Fail-soft: non-finite positions/times, radii below 1 km, AND finite positions whose squared norm overflows f64 (component magnitudes above ~1.3e154 km — previously a NaN leak through `sqrt(x^2+y^2)/r = inf/inf`) return exactly `[0.0; 3]` on both the ECEF and inertial paths, matching `DipoleFieldModel` on the same inputs; `MagneticFieldConfig::Igrf` validation rejects epochs outside `[1900, 2030]`, non-finite `gmst0_rad`, and `n_max` outside `1..=13` (exact rejects). |
| `igrf_from_file_matches_embedded` | `IgrfFieldModel::from_file` on the vendored coefficient file reproduces the embedded-table model bit-identically (`f64::to_bits` equality on ECEF and inertial evaluations). |
| `igrf_loader_rejects_malformed_files` | The file loader rejects missing files, malformed rows (bad kind/degree/order, wrong value counts, unparsable floats, duplicates), and incomplete tables (exact rejects with source/line diagnostics). |
| `igrf_build_magnetic_field_constructs_igrf` | The `build_magnetic_field` registry entry point constructs the Igrf variant with `model_id "igrf14"` (exact). |
| `igrf_is_bit_identical_across_rebuilds` | Repeated model construction and evaluation is deterministic to the bit (`f64::to_bits` equality — no hidden state). |
| `detumble_bdot_baseline_matches_stored_artifact` | MILESTONE KEY TEST (`--test validation_baselines_adcs_m12`): the closed-loop B-dot detumble run (frozen config in `validation/baselines/leibniz_adcs/README.md`, seed 42) matches the stored `detumble_bdot.csv` within `1e-9` absolute per time/quaternion/omega column (regression gate); native sanity gates: min `|omega|` over the final 400 ticks at most `2.0e-3` rad/s, and successive 200-tick window maxima of `|omega|` never exceed `1.05x` the previous window (non-divergence). |
| `gg_capture_libration_baseline_matches_stored_artifact` | MILESTONE KEY TEST (`--test validation_baselines_adcs_m12`): the open-loop gravity-gradient capture run matches the stored `gg_capture_libration.csv` within `1e-9` absolute per column (regression gate); physics oracle: measured pitch-libration frequency matches the analytic `n·sqrt(3(Ix−Iz)/Iy) = n·sqrt(1.2)` within relative `1e-3`; max `|pitch|` at most 0.040 rad and at least 0.030 rad in every complete libration-period window (undamped); roll/yaw components stay below `1e-3` rad. |
| `gg_baseline_pitch_matches_independent_pendulum_oracle` | INDEPENDENT ORACLE (`--test validation_baselines_adcs_m12`): the STORED `gg_capture_libration.csv` pitch column matches a from-scratch fixed-step RK4 integration of the nonlinear planar gravity-gradient pendulum equation `theta'' = -3 (mu_t / R^3) ((Ix - Iz) / Iy) sin(theta) cos(theta)` (torque mu 398600.4418; the catalog orbit mu never enters the relative dynamics) within `1e-9` rad at every sample — a systematic attitude-EOM/torque/frame error frozen into the artifact fails here even though the self-regression gate cannot see it. |
| `detumble_baseline_artifact_satisfies_energy_decay_physics` | STORED-ARTIFACT PHYSICS GATES (`--test validation_baselines_adcs_m12`): the frozen `detumble_bdot.csv` itself (not just the fresh run) satisfies unit quaternion norm within `1e-9` per row, at least 99.9 percent rotational kinetic-energy dissipation from the first to the last row, 20-row window maxima of the energy never exceeding `1.05x` the previous window, and final `omega` magnitude at most `2.0e-3` rad/s. |
| `baseline_artifacts_are_well_formed` | Both stored ADCS artifacts parse with the documented column counts (8 detumble / 9 libration), at least 300 data rows, strictly increasing times, and all-finite values (exact structural checks). |
| `lvlh_relative_state_baseline_matches_stored_artifact` | MILESTONE KEY TEST (`--test validation_baselines_rpo_m12`): the two-spacecraft LVLH relative-state run (frozen config in `validation/baselines/leibniz_rpo/README.md`) matches the stored `lvlh_relative_state.csv` per row within `1e-9` s time, `1e-9` km per LVLH position component and range, and `1e-12` km/s per velocity component and range rate (regression gate). |
| `lvlh_baseline_is_consistent_with_cw_model` | Physics sanity: the t0 LVLH offsets equal the frozen Cartesian offsets within `1e-12` km (axis-aligned RSW basis by construction), and the full-nonlinear relative position at the 600 s grid point agrees with the closed-form Clohessy-Wiltshire prediction within `0.005` km per component (conventions/frame-ordering guard, not a precision check). |
| `lvlh_baseline_artifact_is_well_formed` | The stored RPO artifact parses with exactly 195 data rows, strictly increasing times, and all-finite values (exact structural checks). |
| `lvlh_baseline_matches_independent_kepler_fg_oracle` | INDEPENDENT ORACLE (`--test validation_baselines_rpo_m12`): the STORED `lvlh_relative_state.csv` matches an analytic reconstruction of the whole scenario — both spacecraft propagated in closed form via the universal-variable Kepler solution with Lagrange f-and-g coefficients (Newton on the universal anomaly, Stumpff functions, `f gdot - fdot g = 1` self-check) and the relative state rebuilt with an independent RSW basis and exact transport rate `h/r^2` — within `1e-7` km per LVLH position component and range and `1e-10` km/s per velocity component and range rate at every grid point (observed agreement is about `5e-10` km); shares NO code with `PropagationService` or `RelativeState`. |
| `lvlh_baseline_run_is_deterministic` | Two independent in-process baseline runs produce `f64::to_bits`-identical relative-state series (tolerance 0 — no RNG in the path). |
| `artifact_header_is_frozen_and_byte_stable` | Frozen generation stamp (`--test validation_baselines_rpo_m12`): the artifact header is a pure function of the frozen scenario constants — the `generated:` line equals the frozen `GENERATED` constant (never the system clock, matching the sibling ADCS suite) and the stored artifact's header block is byte-identical to a fresh regeneration's header block, so a no-op `LEIBNIZ_WRITE_BASELINES=1` rerun on unchanged physics rewrites the CSV byte-identically. |
| `fov_access_baseline_matches_stored_artifact` | MILESTONE KEY TEST (`--test validation_baselines_fov_m12`): the payload FOV access-window run (frozen config in `validation/baselines/leibniz_fov/README.md`: circular equatorial 7000 km orbit, fixed inertial target, body-x boresight with 0.35 rad circular FOV, exact-nadir commanded channel, 5 deg out-of-plane-tilted true channel, span two orbital periods) matches the stored `fov_access_windows.csv` per window within `1e-6` s per edge (the Brent tolerance) with exact tier/index alignment (4 windows per tier: two overhead passes, two antipodal no-occultation cone crossings). |
| `fov_baseline_edges_match_closed_form_oracle` | INDEPENDENT ORACLE (`--test validation_baselines_fov_m12`): every STORED window edge matches the closed-form cone-crossing quadratic `p^2 c^2 - 2 R p (1-K) c + R^2 (1-K) - K p^2 = 0`, `K = cos^2 gamma_eff` — root near `+1` for the overhead windows, root near `-1` for the antipodal windows — within `1e-3` s, with the geometric tier on the declared `gamma` and the achieved tier on the tilt-shrunk `delta = acos(cos gamma / cos beta)`. |
| `fov_baseline_artifact_is_well_formed` | The stored FOV artifact parses with exactly 8 data rows (2 tiers x 4 windows), finite values, positive window lengths, `duration = end - start` within `1e-9` s, ordered disjoint windows per tier, and every achieved window strictly inside its geometric counterpart (exact structural checks). |
| `fov_baseline_run_is_deterministic` | Two independent in-process FOV baseline runs produce `f64::to_bits`-identical window edges (tolerance 0 — no RNG in the path). |
| `igrf_field_dto_deserializes_and_lowers_to_the_core_variant`, `igrf_field_dto_defaults_n_max_to_the_full_degree_13`, `igrf_field_dto_rejects_unknown_keys`, `igrf_truth_field_spec_passes_registry_validation`, `igrf_truth_field_with_n_max_zero_fails_naming_n_max`, `igrf_truth_field_epoch_outside_the_sanctioned_window_is_rejected` | `cargo test -p leibniz-config` (in-module tests in `native/config/src/dto/adcs.rs`): the tagged `igrf` DTO variant deserializes and lowers to `MagneticFieldConfig::Igrf`; `n_max` defaults to 13; unknown keys are rejected (`deny_unknown_fields`); a full `simulate-adcs` spec with an igrf truth field passes `registry::validate`; `n_max = 0` and out-of-window epochs are rejected naming the offending field (exact rejects). |
| `test_igrf_bdot_detumble_runs_end_to_end` (plus the `truth_magnetic_field` keyword tests in `python/tests/api/test_adcs.py`) | Python end-to-end: an igrf-field B-dot detumble simulation runs through `leibniz.api.adcs.AdcsSimulation` (`truth_magnetic_field(..., model="igrf")`), returns full-span telemetry, and the achieved MTQ torque is consistent with `m_cmd x B_igrf`; the facade emits the exact `{"type": "igrf", ...}` dict with `n_max` forwarded, and core rejects out-of-window epochs and bad `n_max` through the binding (exact). |

### Pending External Comparison

External tools were NOT run in this environment; these rows are awaiting an
external execution environment. Each Leibniz-side artifact is frozen with
its exact reproduction config so the external half can be executed
independently and compared against the stored CSV.

| Case | What It Validates | Reproduction Config | Baseline Artifact | Pending Acceptance Target |
| --- | --- | --- | --- | --- |
| `basilisk_nasa42_detumble_bdot` | Closed-loop B-dot magnetic detumble (MTQ actuation against the tilted-dipole field) with a gravity-gradient truth environment, against Basilisk / NASA-42. | `validation/baselines/leibniz_adcs/README.md` (Scenario A) + `native/core/tests/validation_baselines_adcs_m12.rs` | `validation/baselines/leibniz_adcs/detumble_bdot.csv` | Attitude divergence below 0.5 deg per orbit between Leibniz and the external tool under the identical frozen config. |
| `basilisk_nasa42_gg_capture_libration` | Open-loop gravity-gradient capture/libration of a GG-stable spacecraft, against Basilisk / NASA-42. | `validation/baselines/leibniz_adcs/README.md` (Scenario B) + `native/core/tests/validation_baselines_adcs_m12.rs` | `validation/baselines/leibniz_adcs/gg_capture_libration.csv` | Attitude divergence below 0.5 deg per orbit between Leibniz and the external tool under the identical frozen config. |
| `orekit_two_spacecraft_lvlh_relative_state` | Two-spacecraft LVLH/RSW relative state (independent nonlinear two-body propagations, exact transport-theorem frame rate), against Orekit. | `validation/baselines/leibniz_rpo/README.md` + `native/core/tests/validation_baselines_rpo_m12.rs` | `validation/baselines/leibniz_rpo/lvlh_relative_state.csv` | Relative position RSS below `1e-5` km and relative velocity RSS below `1e-8` km/s at every grid point. |
| `orekit_fov_detector_access_windows` | Payload FOV access windows through the M11 geometric-plus-achieved access chain (`compute_achieved_access`: nadir and tilted attitude channels, circular body-frame FOV, fixed inertial target, no occultation), against Orekit `FieldOfViewDetector` with a nadir-pointing (plus constant body tilt) attitude provider and a static inertial target. | `validation/baselines/leibniz_fov/README.md` + `native/core/tests/validation_baselines_fov_m12.rs` | `validation/baselines/leibniz_fov/fov_access_windows.csv` | Every window entry/exit epoch agrees within `0.01` s under the identical frozen config. |

## Documentation Guard

| Test Function | Acceptance Criteria |
| --- | --- |
| `validation_documentation_lists_every_registered_case` | Every registered validation case id appears in this document. |
| `test_every_implemented_operation_is_documented` | Every `implemented: true` operation in the `native/config/src/registry.rs` catalog is mentioned in a component page under `.agents/architecture/components/current/` (`python/tests/validation/test_component_docs.py`). |
| `test_m12_component_pages_have_required_sections` | `environment.md`, `attitude.md`, `adcs.md`, `rpo.md`, and `adcs-analysis.md` exist and carry the Overview / Native Core / Validation Rules / Cross-References section skeleton. |
| `test_new_modules_are_documented` | Every new ADCS/RPO program module (magnetics/eclipse, attitude dynamics, adcs FSW, rpo, adcs analysis, quaternion/rng homes, M12 baseline directories) is mentioned in the component pages. |

## Current Gaps

The suite has meaningful Orekit-backed coverage for two-body propagation,
zonal gravity, EGM2008 8x8 gravity, lunar third-body perturbation, cannonball
SRP, exponential drag, and event detection. Remaining high-value additions are:

| Gap | Suggested Next Validation Source |
| --- | --- |
| Higher EGM degree/order and longer arcs | Orekit Holmes-Featherstone with larger EGM2008 truncations. |
| Solar third-body and combined Sun/Moon perturbations | Orekit `ThirdBodyAttraction` with SPICE Sun and Moon ephemerides. |
| More realistic atmosphere and density references | NRLMSIS 2.1 reference outputs. |
| SGP4/TLE propagation | Vallado/CelesTrak SGP4 reference cases. |
| Finite burns and maneuver targeting | GMAT VNV-style maneuver and targeting cases. |
| Ground access and sensor geometry against external truth | GMAT/Orekit access analyses or independently generated geometry cases. |
