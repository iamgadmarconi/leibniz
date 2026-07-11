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
| `orekit_egm2008_8x8_leo_short_arc` | EGM2008 8x8 gravity with SPICE IAU_EARTH rotation over a LEO arc. | `time_abs_s <= 1e-9`, `position_rss_km <= 2e-3`, `velocity_rss_km_s <= 2e-6`. (Pending-external-data on this machine: the EGM2008 coefficient file is gitignored and absent, so the canonical pytest command deselects `test_trajectory_baseline_case[orekit_egm2008_8x8_leo_short_arc]`; the stored acceptance record — `time_abs_s <= 1e-9`, `position_rss_km <= 2e-3`, `velocity_rss_km_s <= 2e-6`, last recorded result PASS — stands unmodified.) |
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
| `two_identical_runs_are_bit_identical` | MILESTONE KEY TEST: two requests built independently from the same fixture produce bit-identical telemetry via `f64::to_bits` (tolerance 0) on every channel — `times_s`, `q_true_bi`, `q_ref_bi`, `omega_true_b_rad_s`, `omega_ref_b_rad_s`, `torque_cmd_b_nm`, `torque_achieved_b_nm`, `wheel_momentum_nms`, `wheel_torque_nm` — and on `final_attitude_flat` (K6: the attitude-only `[q, omega, h_wheels, delta_gimbals]` terminal convenience block, the renamed former `final_state_flat` whose translational prefix was deleted; M4 draws nothing from the seeded sensor substream, and the seed plumbing must not perturb anything either). |
| `mode_timeline_switch_emits_one_transition` | A two-entry timeline (inertial hold from 0 s, LVLH hold from 150 s) over 300 ticks emits EXACTLY one `ModeTransitionRecord`: `time_s == 150.0`, `from_mode == "inertial_hold"`, `to_mode == "lvlh_hold"` (exact equality). |
| `lvlh_generic_state_matches_rsw_oracle` | Representative unit case (`adcs/guidance/modes.rs`): for a generic (non-axis-aligned) orbit state the LVLH reference `C_BI` reconstructed from `q_ri` matches the transpose of the independent `rsw_basis_from_rv` oracle entrywise within `1e-12` (quaternion unit within `1e-12`); the reference rate matches the hand-computed `(r × v)/(r · r)` mapped into reference axes within `1e-15` per component. |
| `pd_matches_hand_computed_law_bit_for_bit` | Representative unit case (`adcs/control/pd.rs`): the PD output reproduces the frozen law `tau_i = -kp_i e_i - kd_i (ω - ω_ref)_i` recomputed with the identical quaternion helpers (`quat_error`, `quat_rotation_vector`, `sub3`) bit for bit via `f64::to_bits` (tolerance 0). |
| `four_wheel_pyramid_matches_nalgebra_pinv_oracle` | Representative unit case (`adcs/allocation/mod.rs`): the four-wheel pyramid allocation `u = -A_pinv tau` matches the nalgebra Moore–Penrose `pseudo_inverse` oracle within `1e-12` per wheel; the achieved torque equals the request within `1e-13` per axis; the singularity measure equals `sqrt(2)` within `1e-15`. |
| `null_space_unload_adds_zero_torque_and_bleeds_momentum` | Representative unit case (`adcs/allocation/mod.rs`): a pure null-space unload command (`tau = 0`, `k = 0.05`) realizes a net body torque residual at most `1e-13` per axis while commanding nonzero wheel torques with `h · u <= 0` (unloading never grows the stored momentum); `k = 0` produces EXACTLY zero commands (no rounding residue from the projector product). |

## Comms Foundations (C0) Native Cases

These cases validate the comms C0 foundations in `native/core/src/comms/`
(dB units home `comms/link/units.rs`, gain patterns `comms/link/pattern.rs`,
ground terminal `comms/network/terminal.rs`), the public topocentric
az/el/range + rates single home
`native/core/src/environment/frames/topocentric.rs` (with
`analysis/coverage/station.rs` delegating), and the spacecraft RF hardware
spec home `native/core/src/mission/comms.rs`. They run as in-module
`cargo test -p native-core` unit tests (`#[cfg(test)]` modules inside the
files above) plus the public-API integration file
`native/core/tests/comms_foundations_c0.rs`
(`cargo test -p native-core --test comms_foundations_c0`), not part of the
`cargo test -p native-core --test validation` target above. C0 adds no
`validation/cases/*.yml` case ids and no baselines, so the
documentation-guard scan (`python/tests/validation/test_validation_documentation.py`)
is unaffected. External link-budget baselines arrive in C10.

| Case | What It Validates |
| --- | --- |
| `db_undb_round_trip` | MILESTONE KEY TEST: `undb(db(x))` round-trips within `1e-14` relative across a 60-decade sweep (`10^-30` to `10^30` plus off-decade values), and `db(undb(y))` within `1e-12` absolute for `y` in `[-300, 300]` dB. |
| `boltzmann_constant_is_db_of_k` | The frozen link-chain constant `BOLTZMANN_DBW_PER_K_HZ` equals `db(1.380649e-23)` within `1e-12` (the exact SI Boltzmann constant expressed in dBW/(K·Hz)). |
| `gaussian_minus_3db_at_half_hpbw_exact` | MILESTONE KEY TEST: the Gaussian pattern is EXACTLY `peak − 3.0` dBi at half the half-power beamwidth (tolerance 0, exact IEEE arithmetic: `12.0 · 0.25 = 3.0` exact), checked at two peak/HPBW combinations. |
| `parabolic_peak_gain_closed_form` | MILESTONE KEY TEST: the parabolic boresight gain equals the closed form `10·log10(η·(πD/λ)²)` recomputed in-test within `1e-12` for a 70 m X-band and a 1 m S-band case (λ from the frozen `SPEED_OF_LIGHT_M_S`). |
| `tabulated_endpoints_exact` | MILESTONE KEY TEST: tabulated patterns return the stored gain BIT-EXACTLY at every knot angle (tolerance 0 at knots, no interpolation arithmetic), linear interpolation between knots within `1e-12`, and clamp beyond π to the last knot exactly. |
| `vallado_razel_worked_example_round_trip` | MILESTONE KEY TEST: anchored on the Vallado Ex 4-1 site and razel values, an independently implemented inverse mapping (Vallado Alg 28: razel → ENU → ECEF) feeds `azelrange_with_rates` (Alg 27 family) forward and recovers all six of range/azimuth/elevation and their rates within `1e-12` — a genuine algebraic inverse round-trip. |
| `rates_match_central_finite_differences` | MILESTONE KEY TEST: analytic azimuth/elevation/range rates from `azelrange_with_rates` match central finite differences of the `azelrange` series along a synthetic circular ECEF track within `1e-6` absolute at ~8000 interior samples (azimuth unwrapped across 2π jumps). |
| `topocentric_matches_coverage_delegation` | MILESTONE KEY TEST (integration, `comms_foundations_c0.rs`): for the Ex 4-1 station and 20 satellite ECEF points on a synthetic arc, `compute_elevation_series` from `analysis::coverage` equals the elevation from `environment::frames::topocentric` `azelrange` within `1e-14` — proving `station.rs` delegates to the single home and no duplicate ENU math survives. |
| `subsystem_cross_validation` | RF-chain composition rules (`mission/comms.rs`): a valid antenna + transmitter + receiver chain builds with working name lookups; a transmitter referencing a missing antenna, duplicate antenna names, and duplicate transmitter names are each rejected as validation errors; an empty subsystem validates Ok (exact accept/reject). |

## Static Link Budget (C1) Native Cases

These cases validate the comms C1 static link budget: the frozen chain in
`native/core/src/comms/link/budget.rs`, the polarization-mismatch home
`native/core/src/comms/link/polarization.rs`, and the pass-evaluation
service `native/core/src/comms/link/service.rs`. They run as in-module
`cargo test -p native-core` unit tests (`#[cfg(test)]` modules inside the
three files above), plus the transport-layer tests in
`native/config/src/operations/comms.rs` run via
`cargo test -p leibniz-config`, plus the public-API integration file
`native/core/tests/comms_link_budget_c1.rs`
(`cargo test -p native-core --test comms_link_budget_c1`), not part of the
`cargo test -p native-core --test validation` target above. C1 adds no
`validation/cases/*.yml` case ids and no baselines, so the
documentation-guard scan (`python/tests/validation/test_validation_documentation.py`)
is unaffected. External link-budget baselines arrive in C10.

| Case | What It Validates |
| --- | --- |
| `golden_case_a_xband_leo_to_dss_34m` | MILESTONE KEY TEST (integration, `comms_link_budget_c1.rs`): golden budget A — X-band LEO (8.425 GHz, 20 W, 1.5 dB line loss, 27 dBi Gaussian on boresight) at 2000 km into a 34 m / 0.7-efficiency DSS-like aperture with a 21 K temperature-path receiver, both ends RHCP, 1 Mbit/s, required Eb/N0 4.4 dB. EVERY breakdown term asserted to 0.01 dB against the hand derivation documented in the test comments (`tx_power_dbw` 13.0103, `eirp_dbw` 38.5103, `fspl_db` 176.9798, `rx_gain_dbi` 67.9985, `g_over_t_db_k` 54.5764, `cn0_dbhz` 144.7060, `ebn0_db` 84.7060, `margin_db` 80.3060); `atmospheric_db` and `polarization_db` exactly 0.0 (tolerance 0); echoed inputs exact. |
| `golden_case_b_sband_uplink_composite_g_over_t` | MILESTONE KEY TEST (integration, `comms_link_budget_c1.rs`): golden budget B — S-band uplink (2.2 GHz, 100 W = exactly 20 dBW, 1 dB line loss, 15 dBi Gaussian) at 1500 km into an isotropic linear spacecraft antenna with composite `GOverT` −13 dB/K, 9600 bit/s, required 9.6 dB. `eirp_dbw` = 34.0 within 1e-9 (every term exact); `polarization_db` EXACTLY the exported `CIRCULAR_LINEAR_MISMATCH_LOSS_DB` = 3.0 (tolerance 0); `g_over_t_db_k` exactly −13.0, with the companion assertion that C/N0 with 0.7 dB rx line loss is IDENTICAL to 0.0 dB (the composite figure ignores rx line loss); `fspl_db` 162.8181, `cn0_dbhz` 83.7811, `ebn0_db` 43.9584, `margin_db` 34.3584, each to 0.01 dB (derivations documented). |
| `fspl_closed_form_matches_formula` | MILESTONE KEY TEST (`comms/link/budget.rs`): `fspl_db` matches an independently recomputed closed form `20·log10(4π·d_m·f/c)` built from raw f64 ops (not the `units.rs` helpers) within 1e-9 dB absolute across four range/frequency cases (1–36000 km, S/X band), plus the identity-form hand value 170.93 dB for 1000 km at 8.4 GHz within 0.01 dB. |
| `chain_sum_equals_linear_product` | MILESTONE KEY TEST (`comms/link/budget.rs`): the dB sum equals the linear product — C/N0 and Eb/N0 recomputed entirely in the linear domain (powers, `undb` of each loss, division by the SI Boltzmann constant and bit rate) match `undb` of the chain's dB outputs within 1e-12 relative on a non-round chain with all loss terms nonzero. |
| `polarization_mismatch_matrix_exact` | `comms/link/polarization.rs`: all NINE ordered polarization combinations asserted with EXACT equality (tolerance 0): same sense 0.0 dB, opposite circular senses 30.0 dB (= `CROSS_POLARIZATION_LOSS_DB`, both orders), circular↔linear 3.0 dB (= `CIRCULAR_LINEAR_MISMATCH_LOSS_DB`, all four combos). |
| `g_over_t_paths_equivalent` | `comms/link/budget.rs`: a `SystemNoiseTemperature` receiver and a `GOverT` receiver whose composite figure is recomputed in-test from the temperature path's terms produce the same C/N0 within 1e-12; in `GOverT` mode changing the rx line loss leaves C/N0 bit-identical (the figure is used DIRECTLY; the loss is echoed as informational). |
| `margin_sign_frozen` | `comms/link/budget.rs`: `margin_db` equals `ebn0_db − required_ebn0_db` bit-exactly (`f64::to_bits`, tolerance 0) at both positive and negative margins, and raising the requirement by 2.5 dB lowers the margin by exactly 2.5 dB within 1e-12 (the FROZEN `achieved − required` sign). |
| `pointing_seam_uses_explicit_angles` | `comms/link/budget.rs`: two samples differing only in the tx off-boresight angle prove the C9 injection seam at unit level — at HPBW/2 the Gaussian tx gain drops by EXACTLY 3.0 dB (tolerance 0, frozen C0 Gaussian oracle) and the margin follows within 1e-12. |
| `fspl_fail_safe_on_degenerate_inputs` | `comms/link/budget.rs`: zero/negative/NaN/infinite range and zero/negative/NaN frequency each return `fspl_db` = +inf exactly, and a degenerate sample flows through `evaluate` without panicking to `margin_db` = −inf (the link can never close). |
| `construction_rejections` | `comms/link/budget.rs`: `LinkBudget::new`/`from_ends` reject non-positive/NaN frequency, power, and bit rate, negative line losses, NaN required Eb/N0, and invalid patterns, each with a message naming the offending field; a valid `from_ends` equals the equivalent `new` chain exactly. |
| `geometry_matches_hand_oracle` | MILESTONE KEY TEST (`comms/link/service.rs`): under an identity body-fixed rotation a spacecraft pinned 1000 km above a (0, 0) station yields, at all 11 samples, elevation = π/2 within 1e-12, azimuth exactly 0.0 (zenith convention), range 1000 km within 1e-9, `fspl_db` BIT-EXACTLY equal to `fspl_db(1000.0, f)` (`f64::to_bits`), and margin matching a hand-recomputed dB chain within 1e-12. |
| `direction_selects_ends` | `comms/link/service.rs`: uplink transmits from the GROUND chain and downlink from the SPACECRAFT chain — EIRP (within 1e-12) and carrier frequency (exact) follow the direction-selected transmitter (frozen direction convention). |
| `request_validation_rejections` | `comms/link/service.rs`: exact reject set — a transmitter named on the wrong end for the direction, an unknown receiver, NaN bit rate, zero sample step, inverted time span, a span exceeding the trajectory bounds (silent-clamp guard), and a span/step pair overflowing `MAX_LINK_BUDGET_SAMPLES`, each with a message naming the field. |
| `sample_grid_edges` | `comms/link/service.rs`: a step larger than the span yields exactly 1 sample at start; a span that is an exact multiple of the step includes the end instant (grid `t_i = start + i·step`, end included only when exactly on the grid). |
| `spice_failure_propagates_error` | `comms/link/service.rs`: a failing SPICE backend propagates as `Err` from `LinkAnalysisService::compute` — services fail loudly, never silently (the +inf fail-safe is for constraints only). |
| `two_identical_runs_bit_identical` | MILESTONE KEY TEST (`comms/link/service.rs`, determinism invariant): two identical requests produce bit-identical series via `f64::to_bits` (tolerance 0) on every f64 field of every sample — time, azimuth, elevation, range, and all 19 breakdown fields. |
| `breakdown_terms_sum_identity` | Integration (`comms_link_budget_c1.rs`): from golden case A's PUBLIC breakdown fields alone, C/N0 recomputed as `eirp − fspl − atmospheric − polarization + g_over_t − k_dB` matches `cn0_dbhz` within 1e-12; likewise `ebn0 = cn0 − db(bit_rate)` and `margin = ebn0 − required` within 1e-12 (chain self-consistency through the pub surface). |
| `ideal_pointing_seam` | Integration (`comms_link_budget_c1.rs`): the same golden-A budget evaluated with `tx_off_boresight_rad` = HPBW/2 loses EXACTLY 3.0 dB of tx gain (tolerance 0) and the margin drops by 3.0 dB within 1e-12 — the frozen Gaussian oracle proves the C9 injection seam is live through the public API. |
| `service_public_surface_smoke` | Integration (`comms_link_budget_c1.rs`): `native_core::comms::LinkAnalysisService::compute` via the PUBLIC re-export with a local identity-`sxform` `SpiceBackend` mock and a two-knot pinned trajectory: 11 samples for step 60 s over [0, 600] s, range 1000 km within 1e-9, elevation π/2 within 1e-12, margin matching a hand chain recomputed from the public helpers (`db`, `fspl_db`, `GainPattern::gain_dbi`) within 1e-9. |
| `comms_link_budget_example_validates` | Transport (`native/config/src/operations/comms.rs`, `cargo test -p leibniz-config`): the canonical `comms-link-budget` example envelope's spec passes `validate`. |
| `validate_rejects_wrong_end_transmitter` / `validate_rejects_bad_numbers` / `validate_rejects_bad_pattern_and_chain` | Transport: DTO-boundary rejections carry `ErrorKind::Validation` and the exact JSON-pointer path (`/spec/link/transmitter`, `/spec/link/bit_rate_bps`, `/spec/sample_step_s`, `/spec/time_span_et_s`, `/spec/spacecraft_comms/...`, `/spec/ground_terminal/...`) with messages naming the element and direction — core validation surfaced through the lowering. |
| `lowering_converts_degrees_to_radians` | Transport: degrees at the JSON boundary lower to radians in core specs — a 4° Gaussian beamwidth within 1e-15 of `4.0_f64.to_radians()`, and a tabulated point at 180° lowers to exactly π (satisfying the core coverage-to-π rule). |
| `analytic_backend_is_rejected` / `unknown_comms_operation_is_unsupported` | Transport: the analytic (no-SPICE) backend is rejected with `ErrorKind::Config` at `/spec` (module-local `require_full_backend`); unknown `comms-*` operations return `ErrorKind::Unsupported` from `run`/`validate` and `None` from `example`. |
| `roundtrip_examples.rs` auto-coverage | Transport (`native/config/tests/roundtrip_examples.rs`): the catalog-driven test picks up `comms-link-budget` automatically — the op is `implemented: true`, so its example envelope must exist, carry `schema_version "1"` and the matching operation name, and its spec must pass `registry::validate`. |

## RF-Feasible Contact Windows (C2) Native Cases

These cases validate the comms C2 contact search: the RF link-closure
switching function in `native/core/src/comms/constraints/link_closure.rs`,
the modem-home first-order Doppler placeholder
`native/core/src/comms/modem/doppler.rs`, and the contact application
service `native/core/src/comms/contacts.rs`. They run as in-module
`cargo test -p native-core` unit tests (`#[cfg(test)]` modules inside the
three files above), plus the transport-layer additions in
`native/config/src/operations/analysis.rs` (the C2 constraint-DTO gap
closure: `line_of_sight` / `occlusion` lowering) and
`native/config/src/operations/comms.rs` (the `comms-contacts` operation),
both run via `cargo test -p leibniz-config`, plus the public-API
integration file `native/core/tests/comms_contacts_c2.rs`
(`cargo test -p native-core --test comms_contacts_c2`), not part of the
`cargo test -p native-core --test validation` target above. C2 adds no
`validation/cases/*.yml` case ids and no baselines, so the
documentation-guard scan (`python/tests/validation/test_validation_documentation.py`)
is unaffected. The pre-existing C1 transport tests
`analytic_backend_is_rejected` and the `roundtrip_examples.rs`
auto-coverage were extended in place and now also cover `comms-contacts`.
External link-budget baselines arrive in C10.

| Case | What It Validates |
| --- | --- |
| `margin_crossing_epochs_match_analytic_two_body` | MILESTONE KEY TEST (integration, `comms_contacts_c2.rs`): with an all-isotropic budget (pure range dependence) and the threshold identity `T = M0 − fspl_db(2000, f)` (closure exactly at range ≤ 2000 km by construction), `compute_access` + `LinkClosureConstraint` over a `CircularOrbitProvider` (exact two-body circular states, μ = 398600.4418, a = 7000 km) versus a fixed point at `[6378.137, 0, 0]`, span `(P/2, P/2 + 2P)`, step 60 s, `brent_tol_s` 1e-8: EXACTLY 2 windows whose start and end epochs land within `1e-6` s of the closed forms `k·P ∓ θ*/n`, `θ* = acos((a² + R² − r*²)/(2aR))`, for k = 1 and k = 2. A `NullSpice` stub (every method unreachable) proves the search never touches SPICE. |
| `composite_and_only_shrinks` | MILESTONE KEY TEST (integration, `comms_contacts_c2.rs`, public API): ANDing `LinkClosureConstraint` with the existing `RangeConstraint` through `compute_access`. Case A (range binds, 1500 km inside the 2000 km closure range): AND windows equal the range-only windows within `1e-6` s. Case B (link binds, 2000 km inside the 3000 km range limit): AND windows equal the link-only windows within `1e-6` s. Five-threshold sweep (closure ranges 1200–2800 km vs a fixed 2000 km range constraint): the AND window set is always contained in EACH single-constraint window set (containment within `1e-6` s) and the AND total duration never exceeds the minimum single-constraint total (`1e-6` s slack); every sweep point non-empty (non-vacuous). |
| `contact_service_public_api_end_to_end` | Integration (`comms_contacts_c2.rs`): `native_core::comms::ContactService::compute` via the PUBLIC re-export with an identity-`sxform` `SpiceBackend` mock, a 30° mask ground terminal + spacecraft chain, and a linear flyby trajectory, with the closure threshold tuned so the link binds at 1500 km inside the 2000 km elevation edge: at least one window; 21 series samples on the 60 s grid; every series sample inside a window has `margin_db >= closure_threshold_db` AND elevation at least the mask (strict inequalities hold; asserted non-vacuous); every window carries `target_id` = the station id and a populated `max_elevation_rad`. |
| `doppler_column_sign_and_value` | Integration (`comms_contacts_c2.rs`): on the flyby series, the FROZEN Doppler sign — `doppler_hz` strictly positive while `range_rate_km_s` is negative (approaching) and strictly negative while positive (receding), both regimes asserted present — and every sample within `1e-12` relative of the raw f64 form `−(f · range_rate_km_s · 1000.0 / 299792458.0)` (exactly `0.0` at zero range rate). |
| `bit_identical_replay` | Integration (`comms_contacts_c2.rs`, determinism invariant): two identical `ContactService` runs produce `to_bits`-identical results (tolerance 0) on all seven f64 columns of every series sample and on every window field (start/end/duration/tca epoch/tca range/max elevation) plus identical observer/target ids. |
| `occlusion_constraint_composes_with_link` | Integration (`comms_contacts_c2.rs`, gap-closure cross-check at core level): `compute_access` with `[LinkClosureConstraint, OcclusionConstraint::new([earth]).with_source_frame(earth J2000)]` on the circular-orbit-versus-fixed-point geometry (target raised 200 km above the registry limb — a point exactly ON the occluding sphere pins the occlusion `g` at exactly 0.0, and access requires strictly `g < 0`): AND windows are contained in the link-only windows (`1e-6` s), land on the grazing closed form `k·P ∓ θ_h/n` with `θ_h = acos(R/a) + acos(R/r_t)` within `1e-6` s, and total STRICTLY smaller duration (Earth blocks ~74 s per pass shoulder). |
| `threshold_algebra_bit_exact` | `comms/constraints/link_closure.rs`: `g` equals `closure_threshold_db − margin_db` BIT-EXACTLY (`f64::to_bits`, tolerance 0) across 3 thresholds × 3 ranges, with the margin recomputed from the same budget/`LinkSample::ideal_free_space` chain. |
| `analytic_closure_range` | MILESTONE KEY TEST (range form, `comms/constraints/link_closure.rs`): inverting FSPL with raw f64 ops (not the `units.rs` helpers) puts the switching-function zero at the closure range — `abs(g(r*)) <= 1e-9` dB — with strict sign flips at `r*·(1 ∓ 1e-6)` (negative inside, positive outside), for thresholds 0.0 / +3.0 / −2.5 dB. |
| `monotone_in_range` | `comms/constraints/link_closure.rs`: `g` strictly increases with range across 100 strictly increasing ranges spanning LEO to cislunar (Brent-refinable monotone crossing). |
| `fail_safe_never_nan` | `comms/constraints/link_closure.rs`: exact `+inf` (tolerance 0) for NaN/±inf in ANY of the six position components of either state and for coincident observer/target (range 0 → `fspl_db` +inf → margin −inf → g +inf); an adversarial 9×9 value grid never yields NaN. |
| `composite_and_with_existing` | `comms/constraints/link_closure.rs`: `CompositeConstraint::and([RangeConstraint, LinkClosureConstraint])` equals `max(g_range, g_link)` BIT-EXACTLY (`f64::to_bits`) across three binding regimes (range-violated, link-violated, both satisfied). |
| `new_rejects_bad_threshold` | `comms/constraints/link_closure.rs`: NaN/±inf `closure_threshold_db` rejected with the field named; finite (including negative) thresholds build with echoing getters and `name()` = `"link_closure"` (exact accept/reject). |
| `doppler_sign_convention_frozen` | `comms/modem/doppler.rs`: positive range rate (opening) gives a strictly negative shift, negative gives strictly positive, and zero range rate gives BIT-EXACT `+0.0` (`to_bits`, not IEEE `−0.0`). |
| `doppler_closed_form` | `comms/modem/doppler.rs`: `doppler_shift_hz(8.425e9, 7.5)` matches the raw-f64 closed form `−(8.425e9 · 7500 / 299792458)` within `1e-12` relative. |
| `doppler_fail_soft` | `comms/modem/doppler.rs`: NaN/±inf/zero/negative frequency and NaN/±inf range rate each return BIT-EXACT `0.0` (`to_bits`, the fail-soft neutral — environment convention). |
| `equivalence_when_margin_huge` | MILESTONE KEY TEST (`comms/contacts.rs`): with a hugely negative closure threshold (−1e6 dB) the link gate is never binding, so the contact windows equal the elevation-only `compute_access` windows BIT-FOR-BIT (`to_bits` on start/end/duration/tca epoch — the composite AND `g` is identically `g_elev`, so Brent takes the identical path). |
| `link_constraint_only_shrinks` | MILESTONE KEY TEST (property sweep, `comms/contacts.rs`): across thresholds −1e6/−50/−10/0/+5/+10 dB, contact windows are always contained in the elevation-only windows (containment within `1e-6` s), total duration is non-increasing in the threshold (`1e-9` s slack), window count never exceeds the elevation-only count; the sweep is non-vacuous (a strictly shrunk window AND a fully emptied pass both asserted). |
| `margin_crossing_epochs_analytic` | `comms/contacts.rs` (in-crate crossing oracle): with the threshold tuned so the closure range is exactly 1500 km, the Brent-refined window edges (`brent_tol_s` 1e-8) land on the flyby closed forms `t = (3000 ∓ sqrt(r*² − 10⁶))/5` within `1e-6` s. |
| `series_oracle_pinned` | `comms/contacts.rs`: pinned zenith fixture — sample times bit-exact on the 60 s grid, azimuth exactly `0.0` (zenith convention), elevation π/2 within `1e-12`, range 1000 km within `1e-9`, range rate exactly `0.0` (tangential velocity), Doppler BIT-EXACT `+0.0`, margin BIT-EXACT (`to_bits`) versus the budget re-evaluated at the sample range. |
| `series_oracle_moving` | `comms/contacts.rs`: flyby closed forms at the knot times — range rate `y·vy/range` within `1e-9`, Doppler within `1e-12` relative of the raw first-order formula, and the FROZEN sign (positive approaching, negative receding) at every sample. |
| `windows_enriched` | `comms/contacts.rs`: `max_elevation_rad` equals the max in-window series elevation BIT-EXACTLY (`to_bits`), `target_id` = the station id, `observer_id` stays `None`; the flyby peak elevation is π/2 within `1e-12` (zenith anchor). |
| `validation_rejections` (`comms/contacts.rs`) | Exact reject set with the offending field named: NaN `closure_threshold_db`; zero/non-finite `brent_tol_s` and `tca_tol_s`; zero `brent_max_iter` and `tca_max_iter`; inverted `time_span` (bubbled C1 message); wrong-end transmitter (bubbled C1 not-found message naming element and end). |
| `two_identical_runs_bit_identical` (`comms/contacts.rs`) | MILESTONE KEY TEST (determinism invariant): two identical `ContactService::compute` runs are bit-identical via `f64::to_bits` (tolerance 0) on every f64 field of every series sample and every window (start/end/duration/tca epoch/tca range/max elevation). |
| `spice_failure_propagates_error` (`comms/contacts.rs`) | A failing SPICE backend propagates as `Err` from `ContactService::compute` — services fail loudly, never silently (the +inf fail-safe is for constraints only). |
| `occlusion_dto_roundtrip` | MILESTONE KEY TEST (transport, `native/config/src/operations/analysis.rs`, `cargo test -p leibniz-config`): the `occlusion` constraint round-trips the JSON surface — an access spec with `{"type": "occlusion", "bodies": ["earth", "moon"]}` passes `validate` and lowers to the core constraint (`name()` = `"occlusion"`); exact reject cases: a stray field inside the constraint object → `ErrorKind::Parse` (`deny_unknown_fields`), an unknown registry body → `ErrorKind::Validation` at `/spec/constraints/0/bodies` naming the body, an EMPTY occluder list (the trivially-true core/bindings form) → `ErrorKind::Validation` at the same path. |
| `line_of_sight_dto_lowers` | Transport (`operations/analysis.rs`): a bare `{"type": "line_of_sight"}` lowers via the serde defaults (earth / 6378.137 km / 0 km skim, `name()` = `"line_of_sight"`); zero/negative `body_radius_km` and negative `skimming_altitude_km` rejected naming the field; the central-body source-frame rule lowers structurally for both `Some("moon")` and `None`. |
| `validate_surfaces_constraint_errors` | Transport (`operations/analysis.rs`): `validate()` lowers constraints (not just `run`) — an occlusion constraint naming an unknown body fails at validate time with `ErrorKind::Validation` at `/spec/constraints/0/bodies`. |
| `comms_contacts_example_validates` | MILESTONE KEY TEST (transport, `native/config/src/operations/comms.rs`, `cargo test -p leibniz-config`): the canonical `comms-contacts` example envelope's spec — including the `occlusion` extra constraint, i.e. the C2 constraint-DTO gap closure exercised end-to-end — passes the full `validate` chain. |
| `validate_rejects_empty_terminals` | Transport (`operations/comms.rs`): an empty `ground_terminals` list is rejected with `ErrorKind::Validation` at `/spec/ground_terminals`. |
| `validate_rejects_wrong_end_per_terminal` | Transport (`operations/comms.rs`): per-terminal link-end resolution — with two terminals where only the second lacks the named receiver, the error is anchored at `/spec/ground_terminals/1` and the message names the element, the terminal's station id, and the direction. |
| `validate_rejects_bad_threshold` | Transport (`operations/comms.rs`): NaN/±inf `closure_threshold_db` rejected with `ErrorKind::Validation` at `/spec/closure_threshold_db` naming the field (the guard is exercised directly — JSON cannot encode a NaN literal); finite thresholds including 0.0 (the serde default) and −2.5 accepted. |
| `validate_rejects_bad_extra_constraint` | Transport (`operations/comms.rs`): extra-constraint lowering errors surface at validate time with paths under `/spec/extra_constraints/0` — an empty occluder list (rejected at the JSON surface) and an unknown registry body (message names it), both `ErrorKind::Validation`. |
| `contacts_output_orders_and_counts_rows` | Transport (`operations/comms.rs`): output shaping from synthetic per-terminal results — row order is per-terminal (contact rows in window order, then sample rows in time order) discriminated by `kind` and tagged with `station_id`; the top-level json carries only `ok`/counts/per-station summary (no duplicated row vectors, `total_contact_duration_s` sums window durations); a populated `max_elevation_rad` serializes and an absent one omits the key entirely (exact JSON field equality). |

## Atmospheric RF Propagation (C3) Native Cases

These cases validate the comms C3 atmospheric RF propagation: the new
single home `native/core/src/environment/rf/` (`mod.rs` — trait, config
enum, factory, elevation validity floor; `free_space.rs` — the null
atmosphere; `itu.rs` — the analytic gaseous + rain composite;
`gaseous.rs` — ITU-R P.676-style gaseous math; `rain.rs` — ITU-R
P.838/P.618-style rain math) and its injection into the C1/C2 chain
through the `LinkSample` seam (`comms/link/service.rs`,
`comms/contacts.rs`, `comms/constraints/link_closure.rs`). They run as
in-module `cargo test -p native-core` unit tests (`#[cfg(test)]` modules
inside `environment/rf/{mod,free_space,itu,gaseous,rain}.rs`,
`comms/link/service.rs`, `comms/contacts.rs`, and
`comms/constraints/link_closure.rs`), plus the transport-layer additions
(the optional `rf_propagation` block: `RfPropagationDto` in
`native/config/src/dto/comms.rs`, lowering and tests in
`native/config/src/operations/comms.rs`) run via
`cargo test -p leibniz-config`, plus the public-API integration file
`native/core/tests/comms_rf_atmosphere_c3.rs`
(`cargo test -p native-core --test comms_rf_atmosphere_c3`), not part of
the `cargo test -p native-core --test validation` target above. C3 adds
no `validation/cases/*.yml` case ids and no baselines, so the
documentation-guard scan
(`python/tests/validation/test_validation_documentation.py`) is
unaffected. External ITU baselines beyond the embedded published anchors
(the DSN 810-005 gaseous zenith classes and the 12 GHz / 42 mm/h rain
worked value asserted below) arrive with C10.

| Case | What It Validates |
| --- | --- |
| `gaseous_published_anchors_public_api` | MILESTONE KEY TEST (integration, `comms_rf_atmosphere_c3.rs`; 0.1 dB class brackets documented): through the PUBLIC `build_rf_propagation` factory (gaseous-only `ItuAnalytic`, rain rate 0.0), zenith (elevation π/2) attenuation at water-vapor density 7.5 g/m³ brackets published references — 2.295 GHz in `[0.025, 0.050]` dB and 8.420 GHz in `[0.035, 0.065]` dB (DSN 810-005 module 105 zenith classes), 22.235 GHz in `[0.40, 0.70]` dB (the ITU-R P.676 water-vapor resonance line; Ippolito ch. 8 class); each model zenith value also BIT-EQUALS the pub `gaseous::gaseous_zenith_attenuation_db` single home (`to_bits`, tolerance 0 — slant at π/2 divides by exactly 1.0 and the zero rain term adds exactly +0.0). |
| `cosecant_scaling_via_model` | MILESTONE KEY TEST (integration, `comms_rf_atmosphere_c3.rs`): gaseous-only factory model — `attenuation(el)·sin(el)` recovers the zenith value within `1e-12` relative for el ∈ {10°, 30°, 60°} and BIT-EQUALS it at 90° (sin(π/2) = 1.0 exactly, tolerance 0); attenuation at el = 0 and at el = −0.2 rad BIT-EQUALS attenuation at exactly `ELEVATION_VALIDITY_FLOOR_RAD` (the flat sub-floor clamp, tolerance 0). |
| `rain_k_r_alpha_public_api` | MILESTONE KEY TEST (integration, `comms_rf_atmosphere_c3.rs`): via the pub module fns `environment::rf::rain::{rain_coefficients, rain_specific_attenuation_db_km}`, the specific attenuation equals the raw in-test recompute `k·R^α` within `1e-12` relative at {8.425, 12.0, 20.0} GHz × R ∈ {12.5, 42.0} mm/h × all three polarizations; the 12 GHz / horizontal / 42 mm/h value lands in `[1.6, 2.4]` dB/km (published ~2 dB/km worked value, ITU-R P.618 / Ippolito; 0.1 dB class agreement documented). |
| `free_space_only_c1_golden_regression` | MILESTONE KEY TEST (integration, `comms_rf_atmosphere_c3.rs`; plan tolerance `1e-12`, achieved BIT-EXACT): `LinkAnalysisService` with `rf_propagation = FreeSpaceOnly` over the overhead fixture AND the range-sweeping flyby — every sample's `breakdown.atmospheric_db` bit-equals 0.0 and every `margin_db` bit-equals the in-test recompute `budget.evaluate(LinkSample::ideal_free_space(range)).margin_db` (`to_bits`, tolerance 0): the C1 golden free-space budget path is unchanged. |
| `atmosphere_contacts_subset_property` | MILESTONE KEY TEST (integration, `comms_rf_atmosphere_c3.rs`): `ContactService` on the tuned-binding flyby fixture, `FreeSpaceOnly` vs `ItuAnalytic` (water 7.5 g/m³, rain 25.0 mm/h, exceedance 0.01 %, rain height 4.0 km, circular), thresholds {−1e6, 0.0 tuned-binding (the free-space link closes exactly at range ≤ 1500 km), +3.0 dB}: every atmosphere window is contained in some free-space window within `1e-6` s; the total atmosphere duration never exceeds the free-space total (`1e-9` s slack); at least one threshold strictly shrinks the total by more than `0.5` s (non-vacuous, asserted via flag). |
| `margin_drop_equals_pattern_attenuation` | Integration (`comms_rf_atmosphere_c3.rs`): two `LinkAnalysisService` runs differing ONLY in `rf_propagation` (`FreeSpaceOnly` vs `ItuAnalytic`) at identical instants — geometry columns bit-identical; the per-sample margin difference equals the `ItuAnalytic` sample's reported `atmospheric_db` within `1e-12` absolute; the reported value BIT-EQUALS the public factory model recompute at (budget frequency, sample elevation) (`to_bits`, tolerance 0); also round-trips the pub `LinkClosureConstraint::with_rf_propagation` builder and `rf_propagation()` getter. |
| `determinism_bit_identical_replay` | Integration (`comms_rf_atmosphere_c3.rs`, determinism invariant): two identical `ItuAnalytic` `ContactService` runs are `to_bits`-identical (tolerance 0) across all EIGHT f64 series columns — including the new `atmospheric_db` column — and every window field (start/end/duration/tca epoch/tca range/max elevation) plus identical observer/target ids (no RNG anywhere in the C3 chain). |
| `published_reference_anchors` | MILESTONE KEY TEST (`environment/rf/gaseous.rs`; 0.1 dB class): zenith gaseous totals at ρ = 7.5 g/m³ bracket the published classes — 2.295 GHz in `[0.025, 0.050]` dB, 8.420 GHz in `[0.035, 0.065]` dB (DSN 810-005), 22.235 GHz in `[0.40, 0.70]` dB (P.676 water line). |
| `secant_scaling_exact_vs_zenith` | MILESTONE KEY TEST (`environment/rf/gaseous.rs`): `slant·sin(el)` recovers the zenith value within `1e-12` relative at 10/30/60°; slant at π/2 BIT-EQUALS zenith (tolerance 0); every sub-floor elevation (0, −20°, 1°, floor − 1e-12) BIT-EQUALS the value at exactly the floor; continuity across the floor within `1e-6` dB (what the Brent access refinement requires). |
| `closed_form_recompute` | `environment/rf/gaseous.rs`: `γ_o`/`γ_w` equal independent raw-f64 recomputes of the ITU-R P.676-3 Annex 2 fits (literal coefficients, not the implementation helpers) within `1e-12` relative over 7 frequencies × 3 water-vapor densities. |
| `frequency_clamp_flat` / `rho_monotone` / `water_line_peak` | `environment/rf/gaseous.rs`: below/above the [1, 57] GHz validity window every function BIT-EQUALS its edge value (flat clamp, tolerance 0); zenith attenuation strictly increases in ρ; `γ_w` peaks at the 22.2 GHz line versus 15 and 28 GHz. |
| `fail_soft_never_nan` (`environment/rf/gaseous.rs`) | Adversarial grid over frequency/elevation/density (0, ±1, ±1e±300, NaN, ±inf): every output finite and ≥ 0.0; every degenerate case in the fail-soft contract returns EXACTLY +0.0 (bit-exact). |
| `k_r_alpha_closed_form` | MILESTONE KEY TEST (`environment/rf/rain.rs`): `rain_specific_attenuation_db_km` equals the raw in-test `k·R^α` recompute within `1e-12` relative over the 13 P.838-3 spot frequencies plus 6 interpolated points × 4 rain rates × both linear polarizations. |
| `published_anchor_12ghz` | `environment/rf/rain.rs`: the classic worked value — 12 GHz, horizontal, R = 42 mm/h — lands in `[1.6, 2.4]` dB/km (~2 dB/km, Ippolito / ITU-R P.618 examples; 0.1 dB class agreement documented). |
| `table_knots_bit_exact` / `interpolation_between_neighbors` | `environment/rf/rain.rs`: at every one of the 13 embedded ITU-R P.838-3 spot frequencies the stored (k, α) row returns BIT-EXACTLY (tolerance 0, no interpolation arithmetic at knots); interpolated k/α lie strictly between the neighboring rows; k strictly increases over a 0.5 GHz grid spanning [4, 40] GHz; outside [1, 40] GHz the values BIT-EQUAL the edge rows (flat clamp). |
| `circular_combination_closed_form` / `exceedance_scaling` / `path_geometry` / `zero_rain_exact_zero` | `environment/rf/rain.rs`: circular (k, α) equals the raw τ = 45° P.838 combination of the interpolated H/V values within `1e-12` relative; the P.618 exceedance scale equals its closed form within `1e-12`, is ≈1 at the 0.01 % reference (within `3e-3`), strictly decreases in p, and BIT-EQUALS the edge outside [0.001, 5] % (flat clamp); zenith effective path within `1e-12` and full zenith slant attenuation within `1e-9` of raw recomputes, sub-floor elevations BIT-EQUAL the floor value, attenuation strictly decreasing in elevation; R = 0 returns EXACTLY 0.0 (bit-exact) from both the specific and slant functions. |
| `fail_soft_never_nan` (`environment/rf/rain.rs`) | Adversarial 5-argument grid (0, −1, 1e300, NaN, ±inf per argument) × all polarizations: output always finite and ≥ 0.0; every degenerate contract case returns EXACTLY 0.0 (bit-exact); `rain_coefficients` stays finite for every adversarial frequency. |
| `config_validate_accepts_and_rejects` / `factory_dispatch` | `environment/rf/mod.rs`: each `ItuAnalytic` window (water vapor [0, 50] g/m³, rain rate [0, 500] mm/h, exceedance [0.001, 5] %, rain height [0, 20] km) accepts BOTH inclusive endpoints and an interior value and rejects `next_down`/`next_up` of each endpoint plus NaN/±inf with a validation error naming the field; `build_rf_propagation` dispatches to `model_id` `"free_space_only"` / `"itu_analytic"` and returns the validation error (never a model) for an invalid config. |
| `free_space_always_exactly_zero` | `environment/rf/free_space.rs`: `FreeSpaceOnlyModel::attenuation_db` returns EXACTLY +0.0 (bit-exact, tolerance 0) for every input — including NaN, ±inf, and negative frequencies/elevations (the C1 bit-identical reproduction guarantee). |
| `itu_composition_identity` / `itu_fail_soft_and_invariant` / `itu_new_revalidates` | `environment/rf/itu.rs`: the composite model output BIT-EQUALS the direct sum of the pub gaseous + rain slant terms at identical arguments (tolerance 0); over an adversarial frequency × elevation grid the output is always finite and ≥ 0.0 with degenerate inputs returning exactly +0.0; `ItuAnalyticModel::new` rejects each out-of-window field with the same message substrings as config validate (single validation source). |
| `free_space_only_bit_identical_to_c1` | MILESTONE KEY TEST (`comms/link/service.rs`; plan tolerance `1e-12`, achieved bit-exact): a series computed with `rf_propagation = FreeSpaceOnly` has every `breakdown.atmospheric_db` bit-equal to 0.0 and every `margin_db` bit-equal to the in-test C1 recompute `budget.evaluate(LinkSample::ideal_free_space(range)).margin_db` (`to_bits`, tolerance 0). |
| `itu_margin_drop_equals_attenuation` | `comms/link/service.rs`: FreeSpaceOnly vs ItuAnalytic runs on identical requests — geometry columns bit-identical; margin drop equals the reported `atmospheric_db` within `1e-12` absolute; the reported term BIT-EQUALS the public factory model at (budget frequency, sample elevation); attenuation strictly positive at every above-horizon sample and strictly larger at the lowest elevation than at the highest (non-vacuous elevation dependence). |
| `validate_rejects_bad_rf_config` (`comms/link/service.rs`) | An out-of-window `ItuAnalytic` field on `LinkBudgetRequest.rf_propagation` is rejected at the request boundary with the core `environment/rf` message naming the field (single validation source; validation step 4.5). |
| `free_space_path_bit_identical` | `comms/constraints/link_closure.rs`: `with_rf_propagation(FreeSpaceOnly)` gives `g` BIT-EQUAL to the legacy `new()` constraint on the fixture grid (`to_bits`, tolerance 0) — the explicit free-space model IS the legacy C2 path. |
| `atmosphere_g_algebra` | `comms/constraints/link_closure.rs`: for a ground-anchored target and observers built at known elevations, `g` BIT-EQUALS threshold − the in-test margin recompute carrying the factory-model attenuation at the same derived elevation (tolerance 0), and the constraint's derived elevation matches the construction elevation within `1e-12` rad. |
| `degenerate_target_fail_safe` | `comms/constraints/link_closure.rs`: on the atmospheric path a target-position norm below `1e-6` km returns EXACTLY `f64::INFINITY` (no local-up direction — fail-safe, no access), while the FreeSpaceOnly path keeps the legacy behavior (finite `g` for an origin target at nonzero range; only range 0 flows to +inf via `fspl_db`). |
| `g_continuous_across_floor` | `comms/constraints/link_closure.rs`: `g` values from observers straddling the 5° elevation validity floor by `1e-7` rad differ by less than `1e-6` (the flat clamp is continuous, which the Brent access refinement requires). |
| `atmosphere_contacts_subset_of_free_space` | MILESTONE KEY TEST (`comms/contacts.rs`, property sweep): across thresholds −1e6/−10/0/+3 dB on the tuned flyby, every `ItuAnalytic` window is contained in some `FreeSpaceOnly` window (`1e-6` s), the atmosphere total duration never exceeds the free-space total (`1e-9` s slack); non-vacuous — at least one threshold strictly shrinks by more than `0.5` s AND at least one threshold yields identical window counts. |
| `series_column_and_window_consistency` | `comms/contacts.rs`: the series `atmospheric_db` BIT-EQUALS the in-test factory recompute at (budget frequency, sample elevation) and the series `margin_db` BIT-EQUALS the in-test `budget.evaluate` with that sample (`to_bits`, tolerance 0); every sample strictly inside an atmosphere window has `margin_db >= closure_threshold_db − 1e-9` (asserted non-vacuous). |
| `bit_identical_replay_with_atmosphere` | MILESTONE KEY TEST (`comms/contacts.rs`, determinism invariant): two identical `ItuAnalytic` `ContactService` runs produce `to_bits`-identical series (all 8 f64 columns) and windows (tolerance 0). |
| `examples_validate_with_rf_propagation` | MILESTONE KEY TEST (transport, `native/config/src/operations/comms.rs`, `cargo test -p leibniz-config`): both canonical examples carry an `rf_propagation` block (`itu_analytic` on `comms-link-budget`, `free_space_only` on `comms-contacts` — both surfaces exercised) and pass the full `validate` chain; auto-covered by `roundtrip_examples.rs`. |
| `rf_propagation_defaults_apply` / `omitted_block_lowers_to_free_space` | Transport (`operations/comms.rs`): a partial `itu_analytic` block picks up the serde defaults (water 7.5 g/m³, exceedance 0.01 %, height 4.0 km, circular); an OMITTED `rf_propagation` key still validates and lowers to exactly `FreeSpaceOnly` (the C1/C2 behavior), as does an explicit `free_space_only` block (exact `PartialEq` on the lowered core config). |
| `validate_rejects_bad_rf_config` (`operations/comms.rs`) | Transport: out-of-window `itu_analytic` numbers are rejected at validate time with `ErrorKind::Validation` at `/spec/rf_propagation` and the core message naming the field. |
| `unknown_field_rejected` / `contacts_row_carries_atmospheric_db` | Transport (`operations/comms.rs`): `deny_unknown_fields` holds at the new enum — an unknown `rf_propagation` key fails deserialization naming it (`ErrorKind::Parse` through the spec surface); the streamed contact sample rows carry the per-instant `atmospheric_db` column verbatim (exact JSON field equality). |

## Modem Layer (C4) Native Cases

These cases validate the comms C4 modem layer: the embedded MODCOD table
(`native/core/src/comms/modem/modcod.rs`), the BER/FER curves
(`native/core/src/comms/modem/ber.rs`), the ACM switching policies
(`native/core/src/comms/modem/acm.rs`), the Doppler rate / range
acceleration / rotation-vector extraction and receiver tracking limits
(`native/core/src/comms/modem/doppler.rs`), the request-boundary
`ModemConfig` (`native/core/src/comms/modem/config.rs`), the
`DopplerTrackableConstraint` access switching function
(`native/core/src/comms/constraints/doppler.rs`), and the new
Doppler/modem series columns in the two application services
(`native/core/src/comms/link/service.rs`,
`native/core/src/comms/contacts.rs`). They run as in-module
`cargo test -p native-core` unit tests (`#[cfg(test)]` modules inside the
eight files above), plus the transport-layer additions (the optional
`modem` / `central_mu_km3_s2` / `tracking_limits` blocks, the new row
columns, and the central-mu resolution precedence in
`native/config/src/operations/comms.rs`, with the mirror DTOs in
`native/config/src/dto/comms.rs`) run via `cargo test -p leibniz-config`,
plus the public-API integration file
`native/core/tests/comms_modem_c4.rs`
(`cargo test -p native-core --test comms_modem_c4`), not part of the
`cargo test -p native-core --test validation` target above. C4 adds no
`validation/cases/*.yml` case ids and no baselines, so the
documentation-guard scan
(`python/tests/validation/test_validation_documentation.py`) is
unaffected. The pre-existing `roundtrip_examples.rs` auto-coverage now
also covers the extended canonical examples (the modem block on
`comms-link-budget`, the tracking-limits block on `comms-contacts`).
External BER-curve baselines beyond the embedded published anchors arrive
with C10.

| Case | What It Validates |
| --- | --- |
| `milestone_key_hysteresis_sinusoidal_fade_switches_exactly_twenty_times` | MILESTONE KEY TEST (`comms/modem/acm.rs`, exact switch counts): threshold-hysteresis ACM (up 3.0 / down 0.0 dB) driven by the synthetic sinusoidal fade `1.5 + 6.0·sin(2πk/40)` over k ∈ 0..400 (exactly 10 full periods, each strictly up-crossing 3.0 once and strictly down-crossing 0.0 once) switches EXACTLY 20 times — 10 up and 10 down, strictly alternating, one rung per tick (no chatter); the policy is held as `Box<dyn AcmPolicy>` (object safety). |
| `every_knot_evaluates_to_its_embedded_literal_bit_exactly` | MILESTONE KEY TEST (`comms/modem/ber.rs`, `to_bits` tolerance 0): for EVERY coding scheme and EVERY knot of its embedded reference curve (Dvbs2Ldpc via `required_ebn0_db + delta` through a real registry entry), `ber_for_modcod` at the knot abscissa returns the embedded literal BIT-EXACTLY (the exact-knot short circuit — the log-domain round trip is not bit-exact). |
| `midpoints_are_strictly_bracketed_and_log_linear` | MILESTONE KEY TEST (`comms/modem/ber.rs`, `1e-12` relative): between every adjacent knot pair, the midpoint BER is strictly between the two knot BERs and matches an INDEPENDENT log-linear `(Eb/N0 dB, log10 BER)` recompute within `1e-12` relative — the BER interpolation versus published curve points check of the plan. |
| `circular_two_body_over_inertial_station_closed_form` | MILESTONE KEY TEST (`comms/modem/doppler.rs`, plan tolerance `1e-12` relative): circular two-body orbit over a fixed inertial station — the production shift (`doppler_shift_hz` of the projected range rate) and rate (`doppler_rate_hz_s` of `range_acceleration_km_s2`) match the INDEPENDENT trig closed forms `rho_dot = R0·Rs·n·sin(θ)/rho`, `rho_ddot = (R0·Rs·n²·cos(θ) − rho_dot²)/rho` within `1e-12` relative each; the shift at θ = 0 (purely tangential) is BIT-EXACT `+0.0`. |
| `doppler_rate_sign_convention_frozen` | MILESTONE KEY TEST (`comms/modem/doppler.rs`, sign convention): the rate is the exact time derivative of the frozen C2 shift — positive `rho_ddot` (increasingly opening) gives a strictly negative rate, negative gives strictly positive, exactly zero gives BIT-EXACT `+0.0`; exercised both on raw accelerations and through the production `range_acceleration_km_s2` projection (transverse flyby at closest approach and purely inward acceleration). |
| `embedded_literal_spot_checks_are_bit_exact` / `registry_has_exactly_19_entries_with_unique_ids` | `comms/modem/modcod.rs`: the embedded table has exactly 19 unique-id entries (10 CCSDS + 9 DVB-S2) and spot-checked `required_ebn0_db` / `spectral_efficiency_bits_hz` literals are BIT-EXACT (`to_bits`, tolerance 0). |
| `registry_covers_every_plan_mandated_coding_family` | `comms/modem/modcod.rs`: the registry contains at least one entry per plan-mandated C4 family — uncoded, convolutional, standalone Reed-Solomon, concatenated, CCSDS turbo (rates 1/2 and 1/6), the three AR4JA LDPC rates, and DVB-S2 — so a missing family (the original C4 shipped without turbo/RS) fails loudly. |
| `all_nine_dvbs2_entries_use_dvbs2_ldpc_and_kbch_information_frame_bits` | `comms/modem/modcod.rs`: every DVB-S2 row's `frame_bits` is the BCH INFORMATION block K_bch of its code rate (EN 302 307-1 Table 5a: 32208/38688/43040/48408), strictly below the coded 64800-bit FECFRAME — the same decoded-information frame unit as the CCSDS rows, keeping cross-family FER comparable. |
| `required_cn0_rel_db_orders_robustness_across_families` | `comms/modem/modcod.rs`: `required_cn0_rel_db` recomputes as `required_ebn0_db + 10·log10(efficiency)` (1e-12 absolute) and exposes the cross-family robustness inversion efficiency ordering hides (uncoded BPSK needs over 7 dB more C/N0 than dvbs2-qpsk-3/5 despite lower efficiency). |
| `dvbs2_fer_at_required_ebn0_is_qef` | `comms/modem/ber.rs`: every DVB-S2 entry's FRAME error rate at its required Eb/N0 (margin exactly zero, the frozen closure boundary) is the ETSI QEF FER of ~1e-7 (within [1e-8, 1.5e-7]) — the waterfall anchors QEF in the FER the throughput model consumes, not BER 1e-5 (which put FER near 0.5 at margin zero and halved `achieved_info_rate_bps` at the closure boundary). |
| `rejects_non_increasing_efficiency_naming_both_ids` and the `comms/modem/config.rs` reject set | `ModemConfig::validate` exact accept/reject: non-finite/non-positive symbol rate, empty ladder, unknown id (named), duplicate id (named), non-increasing spectral efficiency (both offending ids and efficiencies named), ACM threshold errors bubbled, and fixed/initial MODCOD ids absent from the LADDER caught by the `build_acm_policy` dry run. |
| `rejects_robustness_inverted_mixed_family_ladder_naming_both_ids` | `comms/modem/config.rs`: a ladder with strictly increasing efficiency but DECREASING required C/N0 (`[ccsds-uncoded-bpsk, dvbs2-qpsk-3/5]` — index 0 is the LEAST robust rung) is rejected naming both ids and the required-C/N0 ordering; the frozen most-robust-first convention is enforced on the robustness axis, not just efficiency. |
| `rejects_hold_band_narrower_than_ladder_margin_delta` (`comms/modem/config.rs`) / `build_rejects_hold_band_narrower_than_adjacent_rung_delta` (`comms/modem/acm.rs`) | The ladder-dependent no-chatter guarantee: a threshold-hysteresis hold band `up − down` narrower than ANY adjacent-rung `required_cn0_rel_db` delta is rejected at build/validation naming the offending rung pair, the delta, and the band (on the 4-rung DVB-S2 ladder the largest delta is ~3.875 dB, so the 3.0 dB and 2.0 dB bands of the original C4 fixtures sit in the chatter regime); the 4.0 dB band (3.0, −1.0) builds. |
| `constant_cn0_settles_without_chatter_on_a_validated_band` (`comms/modem/acm.rs`) / `modem_series_state_settles_at_constant_cn0_without_chatter` (`comms/link/service.rs`) | Closed-loop no-chatter oracle at RUNG-DEPENDENT margins (the caller recomputes the margin against the CURRENT rung each tick): for fine constant-C/N0 sweeps across every rung transition of the validated 4-rung ladder — driven both directly through the policy and through the exact `ModemSeriesState::step` caller math — the selected rung settles within ladder-length ticks and never changes afterwards. |
| `validation_rejects_chatter_regime_modem_band` | `comms/link/service.rs`: link-budget requests carrying the old chatter-regime bands (up 3.0 with down 0.0 or 1.0) on the 4-rung DVB-S2 ladder are rejected at the request boundary with the hold-band message. |
| `margins_exactly_on_either_threshold_hold_the_rung` / `nan_margin_holds_the_rung` / ladder-walk tests | `comms/modem/acm.rs`: STRICT threshold inequalities (equality with either threshold HOLDS the rung), NaN margin holds fail-soft, one rung per tick saturating at the ladder ends (walk up 0→3 in exactly 3 ticks and hold; walk down 3→0 and hold), `FixedModCod` returns its resolved index for every margin including NaN. |
| `shift_limit_sign_cases` / `both_limits_g_is_max_of_terms` | `comms/constraints/doppler.rs` (`1e-12` relative): `g` equals `abs(shift) − limit` on hand-built states for both range-rate signs (negative = trackable = access, positive = violated), and with both limits configured `g` is the MAX of the two limit excesses (AND semantics) on states where the terms differ in sign. |
| `uniform_rotation_target_acceleration_matches_trig` | `comms/constraints/doppler.rs` (`1e-9` relative): with the rotating-`sxform` stub and an inertially pinned observer (μ = 0), the rate term recovered from `g` matches the trig closed form `rho_ddot = (R0·Re·ω²·cos(θ) − rho_dot²)/rho` — the ground-side uniform-rotation (`ω × v_tgt`) contribution survives end to end. |
| `nan_state_component_is_fail_safe_infinity` / `frame_failure_is_fail_safe_infinity` / `coincident_states_never_panic_or_nan` | `comms/constraints/doppler.rs`: exact `f64::INFINITY` (tolerance 0) for NaN state components and for frame-transform failures under a configured station body; coincident/zero states never panic and never yield NaN (the two-body 0/0 guard at the frame center). |
| `milestone_circular_two_body_doppler_matches_trig_closed_forms` | MILESTONE KEY TEST (`comms/link/service.rs`, `1e-9` relative): the plan Doppler oracle through the SERVICE — knotted exact circular orbit (knots on the 60 s grid), μ wired into `central_mu_km3_s2`, IdentitySpice: the `doppler_hz` / `doppler_rate_hz_s` series columns match the independent trig closed forms within `1e-9` relative (shift BIT-EXACT `+0.0` at θ = 0). |
| `legacy_columns_frozen_with_modem_enabled` | MILESTONE KEY TEST (`comms/link/service.rs`, `to_bits` tolerance 0): the SAME request with `modem = None` versus `modem = Some` yields bit-identical t/azimuth/elevation/range/Doppler/mask/breakdown columns at every sample — the modem layer only READS `breakdown.cn0_dbhz`. |
| `modem_columns_match_public_recompute_and_replay` | `comms/link/service.rs` (`to_bits` tolerance 0): every `achieved_info_rate_bps` bit-equals the in-test recompute through the PUBLIC `ber_for_modcod` + `frame_error_rate` at the selected MODCOD's Eb/N0; every selected id comes from the configured ladder; two runs replay all new columns bit-identically. |
| `flyby_range_rate_and_doppler_closed_forms` / `force_free_doppler_rate_closed_form` / `rotating_transport_term_doppler_rate` | `comms/link/service.rs`: flyby `range_rate_km_s`/`doppler_hz` columns match raw closed forms within `1e-12` relative; the force-free rate column matches `−(f·km_to_m(vy²h²/rho³)/c)` within `1e-9`; under the rotating stub an inertially pinned spacecraft gives the pure transport-term rate within `1e-9` (nonzero at every sample — dropping the `ω × v_st` term or the ω extraction zeroes it). |
| `validation_rejects_bad_central_mu_and_modem` | `comms/link/service.rs`: NaN and negative `central_mu_km3_s2` rejected naming the field (steps 4.6); a modem block with an unknown MODCOD id bubbles the `comms/modem/config.rs` message naming the id (step 4.7). |
| `force_free_doppler_rate_closed_form` / `range_rate_frame_invariance_under_rotation` / `modem_enabled_windows_bit_identical_and_replay` (`comms/contacts.rs`) | The contact series `doppler_rate_hz_s` column matches the force-free closed form within `1e-9` relative; rho/rho_dot are frame-invariant scalars (topocentric versus inertial relative vectors agree under rotation); modem-enabled windows are BIT-IDENTICAL to the modem-None run (`to_bits`, tolerance 0 — the link gate and `compute_access` path are untouched) and two modem runs replay all new columns bit-identically. |
| `milestone_tracking_limit_clips_contact_window` | MILESTONE KEY TEST (integration, `comms_modem_c4.rs`; window edges `1e-6` s): a `DopplerTrackableConstraint` with `max_abs_doppler_hz` set EXACTLY to `f·km_to_m(3.0)/SPEED_OF_LIGHT_M_S` passed as an extra constraint to `ContactService` over the tuned flyby (h 1000 km, vy 5 km/s) with a hugely negative closure threshold yields EXACTLY one window with edges 450.0 s and 750.0 s within `1e-6` s (derivation: abs rho_dot at most 3.0 km/s iff abs y at most 750 km, strictly inside the 30° elevation window). |
| `rate_cap_splits_window_at_tca` | Integration (`comms_modem_c4.rs`; window edges `1e-6` s): force-free (μ = 0) with `max_abs_doppler_rate_hz_s` set EXACTLY to `f·km_to_m(0.0128)/c` (the `rho_ddot = 25e6/rho³` cap hit at rho = 1250 km, abs y = 750 km) — the rate bound is violated NEAR TCA, so exactly TWO windows: inner edges 450.0 and 750.0 s within `1e-6` s, outer edges equal to the elevation-only closed forms `(3000 ∓ 1000·√3)/5` s within `1e-6` s. |
| `huge_limits_equivalent_to_no_constraint` | Integration (`comms_modem_c4.rs`, `to_bits` tolerance 0): tracking limits of 1e12 give a switching term that can never be the composite max, so the tuned-flyby windows are BIT-IDENTICAL (every f64 window field plus observer/target ids) to the run WITHOUT the constraint. |
| `circular_orbit_doppler_columns_match_trig_closed_forms` | Integration (`comms_modem_c4.rs`, `1e-9` relative): end-to-end circular-orbit Doppler columns — a knotted exact circular orbit on the 60 s sample grid, μ wired through `LinkBudgetRequest.central_mu_km3_s2`, IdentitySpice: the public `LinkAnalysisService` `doppler_hz` / `doppler_rate_hz_s` columns match the independent trig closed forms within `1e-9` relative (shift BIT-EXACT `+0.0` at θ = 0). |
| `acm_ladder_walks_up_and_matches_public_recompute` | Integration (`comms_modem_c4.rs`, `to_bits` tolerance 0): ACM ladder walk over the tuned pass with the 4-rung DVB-S2 ladder under hysteresis up 3.0 / down 1.0 dB (symbol rate tuned so rung 0's TCA margin is 12 dB — every decision clears its threshold by at least 0.2 dB): the selected ladder index at the TCA sample is STRICTLY GREATER than at the first above-mask sample; every `achieved_info_rate_bps` BIT-EQUALS the public-API recompute (`ber_for_modcod` + `frame_error_rate` at the selected MODCOD's Eb/N0 derived from an in-test `budget.evaluate`); every selected id belongs to the ladder. |
| `milestone_modem_tracking_runs_bit_identical` | MILESTONE KEY TEST (integration, `comms_modem_c4.rs`, determinism, `to_bits` tolerance 0): two identical modem-plus-tracking `ContactService` runs are bit-identical across ALL f64 series columns — including the new `doppler_rate_hz_s` and `achieved_info_rate_bps` — with identical `selected_modcod` sequences and identical window epochs (no RNG anywhere in C4). |
| `examples_validate_with_modem_and_tracking` | MILESTONE KEY TEST (transport, `native/config/src/operations/comms.rs`, `cargo test -p leibniz-config`): both extended canonical examples carry their C4 blocks — the 2 Msym/s 4-rung DVB-S2 modem ladder under threshold-hysteresis ACM (up 3.0 / down 1.0 dB) on `comms-link-budget`, the 250 kHz `tracking_limits` bound on `comms-contacts` — and pass the full `validate` chain (auto-covered by `roundtrip_examples.rs`). |
| `validate_rejects_unknown_modcod_id` / `validate_rejects_equal_acm_thresholds` / `validate_rejects_empty_tracking_limits` | Transport (`operations/comms.rs`): a modem ladder naming an unknown MODCOD id is rejected with `ErrorKind::Validation` at `/spec/modem` naming the id (both operations); `threshold_hysteresis` with `up_threshold_db` equal to `down_threshold_db` rejected at `/spec/modem` naming both fields (the frozen strict-inequality band); a `tracking_limits` block with no bound set rejected at `/spec/tracking_limits` naming both bound fields. |
| `validate_rejects_bad_central_mu` / `central_mu_resolution_precedence` | Transport (`operations/comms.rs`): negative explicit `central_mu_km3_s2` rejected through the JSON surface on BOTH operations and NaN/±inf through the guard directly, all `ErrorKind::Validation` at `/spec/central_mu_km3_s2`; the FROZEN resolution precedence holds exactly — explicit value wins, else the scenario central body's `global_body_registry()` `mu_km3_s2`, else 0.0 (force-free), including the unknown-body fallback. |
| `omitted_c4_blocks_validate_and_lower_to_none` | Transport (`operations/comms.rs`): specs without `modem` / `central_mu_km3_s2` / `tracking_limits` still validate and every block deserializes and lowers to `None` — bit-compatible with the C3 behavior. |
| `rows_serialize_modem_columns_as_explicit_nulls_or_values` | Transport (`operations/comms.rs`): with the modem absent, `selected_modcod` and `achieved_info_rate_bps` serialize as EXPLICIT nulls (keys present — the deliberate contrast with `max_elevation_rad`, which omits its key) on BOTH row surfaces; with the modem present the values and the new `range_rate_km_s`/`doppler_hz`/`doppler_rate_hz_s` columns round-trip verbatim (exact JSON field equality). |

## Inter-Satellite Links and Bent-Pipe Relay (C5) Native Cases

These cases validate the comms C5 inter-satellite links and bent-pipe
relay paths: the end-agnostic link model
(`native/core/src/comms/network/link.rs`), the bent-pipe relay path
(`native/core/src/comms/network/relay.rs`), the transparent
`TransponderSpec` and the `CommsSubsystem` transponder list
(`native/core/src/mission/comms.rs`), the transparent-transponder C/N0
combination single home `combined_cn0_dbhz`
(`native/core/src/comms/link/units.rs`), the ISL contact service
(`native/core/src/comms/crosslink.rs`), the access-window interval
intersection single home (`native/core/src/comms/intervals.rs`), and the
relay contact service (`native/core/src/comms/relay.rs`). They run as
in-module `cargo test -p native-core` unit tests (`#[cfg(test)]` modules
inside the seven files above), plus the transport-layer additions (the
mutually exclusive relay mode of `comms-contacts` — `RelayDto` /
`RelayLegDto` / `RelayEndDto` / `TransponderDto` mirror DTOs in
`native/config/src/dto/comms.rs`, the relay runner / validate mirror /
relay row DTOs in `native/config/src/operations/comms.rs`) run via
`cargo test -p leibniz-config`, plus the public-API integration file
`native/core/tests/comms_isl_relay_c5.rs`
(`cargo test -p native-core --test comms_isl_relay_c5`), not part of the
`cargo test -p native-core --test validation` target above. C5 adds no
`validation/cases/*.yml` case ids and no baselines, so the
documentation-guard scan
(`python/tests/validation/test_validation_documentation.py`) is
unaffected. The `comms-contacts` catalog entry, canonical example, and
station-mode output are UNCHANGED (the pre-existing
`roundtrip_examples.rs` auto-coverage keeps validating the station-mode
envelope; `station_mode_canonical_example_unchanged` pins the
regression). External cross-validation baselines arrive with C10.

| Case | What It Validates |
| --- | --- |
| `isl_windows_equal_access_windows_when_rf_unconstrained` | MILESTONE KEY TEST (`comms/crosslink.rs`, `to_bits` tolerance 0): with a hugely negative closure threshold (-1e6 dB) the link gate can never be the composite max, so the ISL windows of the occluded circular pair equal a direct `compute_access` run with one identically-configured `OcclusionConstraint` BIT-FOR-BIT (start/end/duration/tca epoch/tca range) — the plan "ISL windows ≡ existing inter-satellite access when RF unconstrained" oracle; non-vacuous (at least one window AND one blocked gap inside the span). |
| `earth_limb_blockage_epochs_analytic` | MILESTONE KEY TEST (`comms/crosslink.rs`, window edges `1e-3` s, `brent_tol_s` 1e-6): Earth-limb blockage epochs against the closed form — two satellites at radius R separated by central angle `s(t)` are blocked exactly for `s` in `(s_crit, 2π − s_crit)` with `s_crit = 2·acos(Re/R)`, so the expected windows are `[0, t1]` and `[t2, 6000]` with each Brent-refined edge within `1e-3` s of the closed form; the `occluded` flag is true exactly at sample epochs strictly inside `(t1, t2)`. |
| `series_closed_forms_at_knot_epochs` | `comms/crosslink.rs` (`1e-9` relative; margin `to_bits` 0): at knot epochs of the circular pair the series columns match trig closed forms — `range = 2R·sin(s/2)`, `range_rate = R·k·cos(s/2)` (FROZEN sign: positive = opening), first-order Doppler, and the FORCE-FREE Doppler-rate oracle `−(f·1000/c)·(‖v_rel‖² − ρ̇²)/ρ` (μ = 0 models ZERO acceleration — the documented v1 model); `margin_db` bit-equals the direct budget evaluation at the sample range. |
| `no_spice_end_to_end_with_pure_link_gate_windows` | `comms/crosslink.rs` (`to_bits` tolerance 0): with EMPTY occluders and a panicking `NullSpice` stub the whole crosslink compute runs end to end (never touches topocentric or body-fixed machinery), the windows bit-equal a pure link-gate `compute_access` oracle with the threshold tuned to a 5000 km closure range, and every `occluded` flag is false. |
| `modem_columns_recompute_and_pre_modem_bit_identical` | `comms/crosslink.rs` (`to_bits` tolerance 0): modem-None and modem-Some runs have bit-identical windows and pre-modem columns (the modem layer only READS the evaluated C/N0); every `achieved_info_rate_bps` bit-equals the public `ber_for_modcod` + `frame_error_rate` recompute at the selected rung; the ACM state evolves over ALL samples including occluded ones (documented C4 v1 simplification). |
| `validation_rejections` (`comms/crosslink.rs`) | `CrosslinkContactRequest` exact accept/reject: non-crosslink direction (naming the actual direction), NaN threshold, bad `AccessConfig` tuning, unknown occluder body (named), negative skimming altitude, NaN μ, span outside EITHER trajectory's bounds (tx checked first, rx checked too), zero step, sample-count cap, the FROZEN v1 earth-centered frame rule for non-empty occluders (accepted again with empty occluders) — every rejection names the field. |
| `spice_failure_is_fail_safe_no_access` | `comms/crosslink.rs`: under a failing SPICE backend the occlusion constraint maps frame failures to exactly `f64::INFINITY` (the `AccessConstraint` fail-safe contract) — the run completes with NO windows and every `occluded` flag raised; only the service's own state queries error loudly. |
| `two_identical_computes_bit_identical` (`comms/crosslink.rs`) | MILESTONE KEY TEST (determinism, `to_bits` tolerance 0): two identical crosslink computes (occluders + modem enabled) are bit-identical across every f64 series column, the `selected_modcod` sequence, the `occluded` sequence, and the window epochs. |
| `two_equal_legs_lose_exactly_3_010_db` | MILESTONE KEY TEST (`comms/link/units.rs`, `1e-9` absolute): `combined_cn0_dbhz([x, x]) = x − 3.010299956639812` dB exactly (the plan chained-C/N0 closed form at the HELPER level), across four decades of C/N0. |
| `n_equal_legs_lose_ten_log10_n` / `unequal_legs_match_linear_oracle` / `single_leg_round_trips` / `combined_strictly_below_minimum_leg` | `comms/link/units.rs`: n equal legs lose `10·log10(n)` dB (`1e-9` absolute); unequal legs match an independent raw-`powf`/`log10` linear-domain oracle within `1e-12` relative; a single leg round-trips within `1e-12` absolute; any two-leg combination is STRICTLY below the minimum leg. |
| `combined_cn0_edge_semantics` | `comms/link/units.rs` (exact): empty slice and any `NEG_INFINITY` leg give `NEG_INFINITY` (a dead leg kills the chain); an `INFINITY` leg is transparent (`to_bits`-identical to dropping it); all-`INFINITY` gives `INFINITY`; NaN propagates. |
| `transponder_happy_path` / `transponder_rejections_name_the_field` / `transponder_accepts_signed_translation_and_single_dish` | `mission/comms.rs`: `TransponderSpec` getters echo construction; empty name/antenna refs and non-finite translation/gain rejected naming the field; SIGNED translation (down/up/zero) and single-dish (receive antenna = transmit antenna) accepted. |
| `subsystem_transponder_cross_validation` / `spacecraft_with_transponder_bearing_comms_validates` / `chains_without_transponders_still_validate` | `mission/comms.rs`: `CommsSubsystem::with_transponders` rejects duplicate transponder names and unresolvable antenna references (both sides); a transponder-bearing subsystem validates through `Spacecraft::with_comms`; pre-C5 chains (no transponders) keep validating unchanged. |
| `direction_all_end_combinations` | `comms/network/link.rs` (FROZEN direction derivation): ground-to-space = `Uplink`, space-to-ground = `Downlink`, space-to-space = `Crosslink`, ground-to-ground rejected naming both ends. |
| `resolve_matches_c1_resolver_both_directions` | `comms/network/link.rs`: the end-agnostic `LinkSpec::resolve` returns the SAME named elements as the C1 `resolve_link_ends` on the equivalent request in both ground-ended directions, and the resulting `LinkBudget`s are equal (the single numeric source of truth is preserved). |
| `validate_happy_paths` / `validate_rejections` (`comms/network/link.rs`) | `LinkSpec::validate` accept/reject: all three directions validate on the happy path (crosslink under the FROZEN v1 `FreeSpaceOnly` rule; ground-ended links may carry `ItuAnalytic` and a modem); unknown transmitter/receiver names name their end and direction phrase; crosslink + `ItuAnalytic` rejected naming `rf_propagation`; zero bit rate and bad modem ladders bubble the core messages. |
| `to_link_budget_request_copies_fields_and_rejects_crosslink` / `resolve_link_ends_rejects_crosslink_direction` | `comms/network/link.rs` (`to_bits` on copied f64 fields): the C5→C1 bridge copies every field onto the direction-appropriate request slots for both ground-ended directions and the bridged request passes the full C1 validation; the crosslink direction is rejected by BOTH the bridge and the C1 resolver (crosslinks are `CrosslinkContactRequest` territory). |
| `happy_path_two_leg_bent_pipe_with_getters` | `comms/network/relay.rs`: the two-leg ground-relay-ground bent pipe builds, getters echo legs/transponders in signal order, and the stored path revalidates cleanly. |
| `rejects_single_leg` / `rejects_transponder_count_mismatch` / `rejects_invalid_leg_naming_its_index` / `rejects_ground_to_ground_leg` / `rejects_ground_junction` / `rejects_differing_junction_subsystems` / `rejects_unknown_transponder_name` / `rejects_receive_antenna_mismatch` / `rejects_transmit_antenna_mismatch` / `rejects_unequal_bit_rate` / `rejects_unequal_required_ebn0` | `comms/network/relay.rs`, one test per `RelayPath` validation rule: at least 2 legs; one transponder per junction (too few AND too many); invalid legs named by index; ground-to-ground legs excluded; ground junctions rejected; junction ends must carry EQUAL `CommsSubsystem` values; unknown transponder names; receive/transmit antenna wiring mismatches naming both antennas; and the FROZEN v1 bit-equal end-to-end `bit_rate_bps` / `required_ebn0_db` rules. |
| `carrier_translation_tolerance` | `comms/network/relay.rs` (rel `1e-9` of the outgoing carrier): a junction translation off by 100 Hz at X-band (rel tol ≈ 8.4 Hz) is rejected showing expected-vs-got Hz; off by 1 Hz is accepted. |
| `hand_oracle_intersection` / `touching_endpoints_produce_no_window` / `output_inherits_a_side_tca_and_clears_labels` / `intersect_all_edge_cases` | `comms/intervals.rs` (exact epochs): hand-built oracle covering partial overlap, containment, disjoint pairs, and multi-overlap; touching endpoints produce zero-length overlaps and are DROPPED; outputs inherit a-side tca bit-exactly (documented as NOT meaningful) and clear `max_elevation_rad`/ids; `intersect_all` of no legs is empty and of one leg is that leg cloned and sorted. |
| `seeded_property_suite` | MILESTONE KEY TEST (`comms/intervals.rs`, interval property suite over 100 seeded deterministic cases, substream `comms.tests.intervals`): commutativity (bit-equal epochs), subset containment (every output inside exactly one window of each side, tolerance 0), idempotence (bit-exact), empty absorption, total-duration bound, strictly-sorted disjoint strictly-positive output, and associativity of `intersect_all` versus nested pairwise intersection (bit-equal epochs). |
| `symmetric_bent_pipe_loses_exactly_3_010_db` | MILESTONE KEY TEST (`comms/relay.rs`, plan chained-C/N0 closed form, `1e-9` absolute): the symmetric two-leg bent pipe (bit-identical leg budgets, mirrored chains, translation 0) loses exactly `10·log10(2) = 3.010299956639812` dB end to end at every all-legs-feasible sample (C/N0 AND margin, at the SERVICE level), and the end-to-end windows bit-equal the identical per-leg windows (intersection idempotence, `to_bits` 0). |
| `end_to_end_cn0_matches_raw_linear_oracle` | `comms/relay.rs` (`1e-9` absolute): with ASYMMETRIC legs, the composed series C/N0 matches an independent oracle recomputing each leg's C/N0 via `LinkSpec::budget` at the closed-form flyby range and hand-combining with raw `powf`/`log10` f64 ops. |
| `asymmetric_legs_intersect_to_downlink_closed_form` | MILESTONE KEY TEST (`comms/relay.rs`, window edges `1e-6` s, `brent_tol_s` 1e-8): transmit powers tuned so the uplink closes at 1800 km and the downlink at 1500 km — the end-to-end window edges land on the DOWNLINK closed-form crossing epochs `(3000 ∓ √(r*² − 10⁶))/5` s within `1e-6` s, strictly inside the uplink window (which matches ITS closed form within `1e-6` s). |
| `crosslink_leg_windows_and_occlusion_shrink` | `comms/relay.rs` (`to_bits` tolerance 0): the ground-plus-crosslink relay's end-to-end windows bit-equal `intersect_windows(leg0, leg1)`; adding the earth occluder strictly shrinks the intersection while staying non-empty (non-vacuous: the crosslink leg sees both blocked and clear samples). |
| `ground_leg_embeds_direct_contact_service_run` | `comms/relay.rs` (`to_bits` tolerance 0): the embedded ground-leg result is bit-identical — windows including the C2 enrichment fields and every series column — to a direct `ContactService::compute` of the equivalently constructed `ContactRequest` (the per-leg engines are embedded unchanged). |
| `all_legs_feasible_mirrors_leg_flags` / `closed_flag_equals_margin_at_least_threshold` | `comms/relay.rs` (exact flags): `all_legs_feasible` equals the AND of the per-leg flags (below-mask ground shoulders and occluded crosslink samples both flip it, exercised non-vacuously); `closed` equals `margin_db >= closure_threshold_db` at every sample with both states exercised — the authoritative end-to-end closure signal under the FROZEN v1 window-intersection semantics. |
| `two_identical_computes_bit_identical` (`comms/relay.rs`) | MILESTONE KEY TEST (determinism, `to_bits` tolerance 0): two identical relay computes (ground + occluded crosslink legs) are bit-identical across every end-to-end series column, both flags, the end-to-end window epochs, and every per-leg window. |
| `request_validation_rejections` / `leg_level_span_containment_surfaces_from_compute` | `comms/relay.rs`: `RelayContactRequest` rejections name their field (threshold, all four `AccessConfig` tunings, skimming, μ, span, step); the DELEGATED leg-level span-containment rule surfaces from `compute` BEFORE any window is computed, naming the offending leg. |
| `relay_mode_spec_validates` | MILESTONE KEY TEST (transport, `native/config/src/operations/comms.rs`, `cargo test -p leibniz-config`): the complete relay-mode `comms-contacts` spec — a two-leg ground-to-relay-to-ground bent pipe with the junction transponder wired `up-ant`→`down-ant` and a carrier translation exactly consistent with the two carriers — passes the full `validate` chain. |
| `validate_rejects_both_and_neither_mode` | Transport (`operations/comms.rs`): mode exclusivity — both `link` and `relay` present rejected with `ErrorKind::Validation` at `/spec/link`; neither present rejected at `/spec`. |
| `validate_rejects_station_only_blocks_in_relay_mode` | Transport (`operations/comms.rs`): `modem` (at `/spec/modem`), `tracking_limits` (at `/spec/tracking_limits`), and non-empty `extra_constraints` (at `/spec/extra_constraints`) each rejected as "not supported in relay mode (v1)". |
| `validate_rejects_unknown_relay_station_id` / `validate_rejects_user_end_without_user_blocks` | Transport (`operations/comms.rs`): a `Ground` leg end whose station id matches no lowered terminal rejected at `/spec/relay/legs/1/rx` naming the id; a `user` leg end without the user blocks rejected at `/spec/relay/user_propagation`. |
| `validate_rejects_relay_structure_errors` / `validate_rejects_ground_to_ground_relay_leg` / `validate_rejects_bad_relay_occluder` | Transport (`operations/comms.rs`): transponder-count mismatch at `/spec/relay/transponders`; a single leg at `/spec/relay/legs`; a ground-to-ground leg at `/spec/relay/legs/1`; an empty-string occluder (failing `BodyId::new` at validate time — unknown REGISTRY bodies surface later at run) at `/spec/relay/occluders/0`. |
| `station_mode_canonical_example_unchanged` | Transport regression (`operations/comms.rs`): the canonical `comms-contacts` example is untouched by C5 — no `relay` key, deserializes with `link` present / `relay` absent / an empty transponder list, and still passes `validate` (its row/summary shaping stays on the `contact`/`sample` kinds; `roundtrip_examples.rs` auto-coverage keeps validating it on both feature builds). |
| `relay_leg_sample_rows_serialize_explicit_nulls_per_leg_kind` | Transport (`operations/comms.rs`): `leg_sample` rows carry the FIXED self-describing column set (the C4 explicit-null precedent) — ground legs serialize `occluded` as an EXPLICIT null, crosslink legs serialize `azimuth_rad`/`elevation_rad`/`above_min_elevation`/`atmospheric_db` as EXPLICIT nulls, and NO modem columns exist on relay leg rows (frozen v1). |
| `relay_output_orders_rows_and_shapes_summary` | Transport (`operations/comms.rs`): relay row order is per-leg `leg_contact` then `leg_sample` (path order), then `path_contact`, then `path_sample`; compact end descriptors `ground:<id>`/`relay`/`user`; `path_contact` rows carry NO tca keys (intersection tca is meaningless); `max_elevation_rad` omits its key when absent; the top-level json carries `mode: "relay"`, the per-leg kind/direction summary, and counts only. |
| `c5_reexports_reachable_at_comms_root` | Integration (`comms_isl_relay_c5.rs`): every new C5 pub type/fn is reachable at BOTH its module path and the curated `comms::` root re-export, with identity coercions proving the paths name the SAME items; `LinkDirection::Crosslink.as_str()` is `"crosslink"`. |
| `isl_windows_bit_equal_access_windows_when_rf_unconstrained` | MILESTONE KEY TEST (integration, `comms_isl_relay_c5.rs`, `to_bits` tolerance 0): the ISL-equivalence oracle through PUBLIC paths only — crosslink windows of the occluded circular pair bit-equal a direct `compute_access` run with one identically-configured `OcclusionConstraint`; non-vacuous (a window AND a blocked gap exist). |
| `symmetric_bent_pipe_loses_exactly_3_010_db_via_public_api` | MILESTONE KEY TEST (integration, `comms_isl_relay_c5.rs`, `1e-9` absolute): the plan chained-C/N0 closed form at the INTEGRATION level — the symmetric bent pipe's end-to-end margin sits exactly `3.010299956639812` dB below the (bit-identical) leg margins at every feasible sample, and the end-to-end windows bit-equal the per-leg windows (`to_bits` 0). |
| `combined_cn0_two_equal_legs_closed_form_and_edges` | Integration (`comms_isl_relay_c5.rs`, `1e-9` absolute): the public `combined_cn0_dbhz` two-equal-leg closed form across five decades plus the exact empty/`NEG_INFINITY`/`INFINITY` edge semantics. |
| `intersect_windows_hand_oracle_and_properties` | Integration (`comms_isl_relay_c5.rs`, exact epochs): the hand-built intersection oracle plus commutativity (bit-equal epochs), subset containment, idempotence, empty absorption, touching-endpoint dropping, and `intersect_all` fold consistency — all through the public API. |
| `crosslink_direction_wiring_and_ground_to_ground_rejection` | Integration (`comms_isl_relay_c5.rs`): a space-to-space `LinkSpec` derives `Crosslink` (stable name `"crosslink"`) and validates under the FROZEN v1 free-space rule; ground-to-ground is rejected by both `direction()` and `validate()`. |
| `crosslink_and_relay_computes_replay_bit_identical` | MILESTONE KEY TEST (integration, `comms_isl_relay_c5.rs`, determinism, `to_bits` tolerance 0): a crosslink compute and a relay compute each replay bit-identically across every f64 series column, every flag sequence, and every window epoch (no RNG anywhere in C5). |

## Data Volume, Recorder, and Data-Flow Simulation (C6) Native Cases

These cases validate the comms C6 data-volume layer: the onboard
recorder spec (`RecorderSpec` in the C6 section of
`native/core/src/mission/comms.rs`), the deterministic data-generation
profiles (`native/core/src/comms/simulation/profile.rs`), the recorder
fill/drain march core (`native/core/src/comms/simulation/flow.rs`), the
comms data-flow application service
(`native/core/src/comms/simulation/service.rs`), and the analysis-layer
telemetry contract and metrics
(`native/core/src/analysis/comms/telemetry.rs`,
`native/core/src/analysis/comms/metrics.rs`). They run as in-module
`cargo test -p native-core` unit tests (`#[cfg(test)]` modules inside
the six files above), plus historical transport-layer coverage for the
retired `simulate-comms` data-flow surface (`SimulateCommsDto` /
`DataGenerationDto` / `PiecewiseRateStepDto` / `RecorderDto` mirror
DTOs, runner / validate mirror, and `pass`-and-`step` row DTOs). That
operation is no longer in the live comms registry; current user-facing
config operations are `comms-link-budget`, `comms-contacts`, and
`comms-schedule`. The C6 transport rows below are retained as legacy
regression documentation only. They run via
`cargo test -p leibniz-config`, plus the public-API integration file
`native/core/tests/comms_dataflow_c6.rs`
(`cargo test -p native-core --test comms_dataflow_c6`), not part of the
`cargo test -p native-core --test validation` target above. C6 adds no
`validation/cases/*.yml` case ids and no baselines, so the
documentation-guard scan
(`python/tests/validation/test_validation_documentation.py`) is
unaffected. External cross-validation baselines arrive with C10.

| Case | What It Validates |
| --- | --- |
| `recorder_spec_happy_path_and_getters` | `mission/comms.rs` (exact f64 equality): `RecorderSpec` getters echo construction; an empty recorder (fill 0.0) and a FULL recorder (fill == capacity, equality allowed) both build; `Copy` semantics usable (pass by value twice). |
| `recorder_spec_rejections_name_the_field` | `mission/comms.rs`: zero/negative/NaN/infinite `capacity_bits`, negative/NaN `initial_fill_bits`, and fill above capacity each rejected with a message naming the field and the violated bound. |
| `profile_rate_closed_forms_and_boundaries` | `comms/simulation/profile.rs` (exact f64 equality): `ConstantRate` at t = 0 and t = 1e9; `DutyCycled` FROZEN boundary semantics — ON at t = 0 and at a period boundary (remainder 0), OFF exactly at `duty·period` (STRICT comparison), `duty_fraction = 1.0` always ON; `PiecewiseTimeline` zero-order hold — 0.0 strictly before the first knot, the new rate exactly AT a knot, the last rate held forever (t = 1e12); non-finite t fail-soft 0.0 for all three variants. |
| `profile_validation_rejections` | `comms/simulation/profile.rs`: accept/reject sweeps for all three variants — rate 0.0/1e9 accepted, negative/NaN/inf rates rejected; zero/negative/inf period; duty fraction 0.0 / above 1 / NaN; empty timeline, repeated and decreasing knot times, NaN knot time, negative/NaN rates — every rejection names the variant and field. |
| `conservation_generated_equals_downlinked_plus_stored_plus_dropped` | MILESTONE KEY TEST (`comms/simulation/flow.rs`, plan oracle, 1e-12 RELATIVE): over a 4000-sample duty-cycled run exercising BOTH overflow between contact windows AND starvation inside one, the identity `cum_generated − cum_downlinked − cum_dropped − (fill − fill₀)` holds within `1e-12·max(1, cum_generated)` at EVERY sample; all six output channels carry exactly n entries. |
| `constant_rate_fill_drain_matches_closed_form_exactly` | MILESTONE KEY TEST (`comms/simulation/flow.rs`, exact — strict f64 equality with dyadic rates/step): constant-rate fill against a single rectangular contact window matches the piecewise-linear closed-form fill trajectory (linear fill, min-clamped linear drain, linear refill) sample by sample with `assert_eq!` on f64. |
| `overflow_onset_epoch_matches_closed_form` | MILESTONE KEY TEST (`comms/simulation/flow.rs`, exact): with no drain, fill reaches capacity exactly at the closed-form onset `t* = (capacity − fill₀)/rate` for two initial fills; `cumulative_dropped_bits` equals the closed form `(t − t*)·rate` exactly at every sample; the first dropping step starts exactly at t*. |
| `two_identical_runs_bit_identical` | MILESTONE KEY TEST (`comms/simulation/flow.rs`, determinism, `to_bits` tolerance 0): two marches on identical inputs (piecewise profile, two windows, overflow AND starvation exercised) replay bit-identically across all six channels. |
| `drain_never_makes_fill_negative_and_supports_pass_through` | `comms/simulation/flow.rs` (exact): the starving step downlinks exactly `(fill + generated)/step`; fill bottoms out at exactly 0.0 and stays there; afterwards the achieved rate equals the generation rate exactly (pass-through of bits generated within the step — the documented v1 choice under the min-clamp). |
| `drop_new_holds_fill_at_capacity` | `comms/simulation/flow.rs` (exact): a start-full recorder holds fill at capacity bit-exactly and drops exactly the generated bits each no-drain step; drain-before-drop order observable — dropping stops in the SAME step a drain window opens (the window-opening step drains, not drops). |
| `single_sample_input_produces_state_only` | `comms/simulation/flow.rs` (exact): a single-sample input records state only — fill/rates/cumulatives echo the initial state, `downlink_rate_bps = [0.0]` (no step follows the final sample). |
| `validation_rejections` (`comms/simulation/flow.rs`) | `DataFlowSim::run` input rules, every rejection naming the field: zero/negative/NaN `step_s`; empty series; `link_closed` length mismatch; NaN and negative `drain_rate_bps` entries naming the sample index; n above `MAX_DATA_FLOW_SAMPLES`; a bubbled profile violation (the recorder re-validation is defense in depth with no reachable public path). |
| `request_validation_rejections` (`comms/simulation/service.rs`) | `CommsDataFlowRequest::validate` rejections naming the field: NaN/zero/negative `sim_step_s`; an oversize derived sim sample count (naming `MAX_DATA_FLOW_SAMPLES`); an invalid generation profile; invalid embedded GROUND and RELAY source requests each bubbling their own core message. |
| `default_grid_reuses_contact_grid_bit_exactly` | `comms/simulation/service.rs` (FROZEN default grid, `to_bits` tolerance 0): `sim_step_s = None` gives `times_s` bit-equal to the contact series `t_et_s` column and `margin_db` bit-equal to the series margin column, with equal lengths. |
| `drain_only_inside_windows` | `comms/simulation/service.rs` (exact): `link_closed` equals response-window membership (BOTH endpoints inclusive — the FROZEN closure gate) at every sample; `downlink_rate_bps` is exactly 0.0 outside all windows and bit-equals the scheduled rate inside (power-of-two step makes the per-step integral round-trip); non-vacuous inside/outside counts. |
| `modem_absent_falls_back_to_bit_rate_and_modem_present_uses_achieved` | `comms/simulation/service.rs` (FROZEN scheduled-rate rules, `to_bits` tolerance 0): without a modem the in-window drain bit-equals `link.bit_rate_bps` (the raw-information-rate fallback, FER 0.0); with the C4 modem block it bit-equals the series `achieved_info_rate_bps` column at the index-identical lookup; non-vacuous sample counts. |
| `explicit_sim_step_zoh_indexing` | `comms/simulation/service.rs` (`to_bits` tolerance 0): an explicit `sim_step_s` at half the contact step yields the single-home `sample_count` grid size, exact product grid times, and margin/drain entries equal to the source values at the ZOH floor index `i / 2`. |
| `relay_source_uses_end_to_end_windows_and_composed_margin` | `comms/simulation/service.rs` (`to_bits` tolerance 0): a relay source's response windows bit-equal the C5 `end_to_end_windows`, the margin channel bit-equals the composed end-to-end series, and the in-window drain rate equals the path bit rate exactly (no modem on relay paths in v1 — the C5 freeze). |
| `summary_consistent_with_channels` | `comms/simulation/service.rs` (`to_bits` tolerance 0): summary totals bit-equal the LAST cumulative entries, the peak equals the max fold over fill, the final fill equals the last fill entry, `pass_count` equals the window count, `sample_count` equals the times length; non-vacuous (data moved). |
| `telemetry_validates_and_service_is_deterministic` | `comms/simulation/service.rs` (determinism at the SERVICE level, `to_bits` tolerance 0): the assembled telemetry passes `CommsTelemetry::validate`, and two identical simulate calls replay bit-identically across every f64 channel, the gate flags, the window epochs, `capacity_bits`, and every summary field. |
| `validate_happy_path` | `analysis/comms/telemetry.rs`: a fully consistent 5-sample view (dyadic values) validates; `len`/`is_empty` agree; the all-empty `Default` view is empty with length 0. |
| `validate_rejections_name_the_channel` | `analysis/comms/telemetry.rs`: every shape rule rejects with the `CommsTelemetry:` prefix naming the channel and index — empty/NaN/repeated `times_s`; zero/NaN `capacity_bits`; EVERY one of the eight per-sample channels truncated (`link_closed` included — no optional channels in v1); fill outside `[0, capacity]` and NaN; negative rates; NaN and infinite margins; negative and decreasing cumulative channels. |
| `default_view_rejects` | `analysis/comms/telemetry.rs`: guards the `Default` derive against silent misuse — an all-empty default view fails validation (`times_s` non-empty). |
| `backlog_stats_closed_form` | `analysis/comms/metrics.rs` (exact, dyadic): symmetric-triangle fill gives the trapezoidal time-weighted mean 256.0 exactly, peak/min/final fill and `peak_capacity_fraction = 0.5` exactly; a plateau attaining the peak twice reports the FIRST attainment (frozen tie-break); a single-sample view degenerates to that sample's fill as the mean. |
| `latency_constant_fill_no_drain` | `analysis/comms/metrics.rs` (exact): generation from empty with no drain — the empty first sample has zero age; wherever fill is positive the age equals exactly the elapsed time since t₀ (the oldest bit was accepted at t₀). |
| `latency_steady_state_closed_form` | MILESTONE KEY TEST (`analysis/comms/metrics.rs`, exact — dyadic values): equal generation and drain with initial fill 512 bits at 128 bit/s — while elapsed is below `fill₀/rate = 4.0` s the oldest stored bit is initial stock (age = elapsed, exact); from 4.0 s on the age is the constant steady-state latency `fill₀/rate = 4.0` s exactly. |
| `latency_empty_recorder_is_zero_and_flat_segments_leftmost` | `analysis/comms/metrics.rs` (exact): an exactly-empty recorder has zero age at every drained sample; the frozen LEFTMOST-flat-crossing choice — the oldest bit of a second burst whose coordinate sits on a flat stretch of the accepted curve resolves to the leftmost time attaining it (t = 1.0, the conservative oldest age), not the physical re-acceptance time (t = 4.0). |
| `per_pass_volume_interpolated_closed_form` | `analysis/comms/metrics.rs` (exact, dyadic): mid-step piecewise-linear interpolation at both window ends (`D(6.5) − D(3.5) = 768` exactly); a window entirely outside the sampled span attributes 0.0 bits; an overhanging window clamps to `t_last`; outputs preserve INPUT order and echo the window epochs UNCLAMPED. |
| `overflow_events_exact` | `analysis/comms/metrics.rs` (exact): two separated drop runs group into two maximal events with exact start/end times and dropped-bit totals — a run ending at the final sample closes at the last time; events chronologically sorted; an all-zero dropped channel yields an empty `Vec`. |
| `every_metric_rejects_invalid_view` | `analysis/comms/metrics.rs`: all four metric entry points (`backlog_stats`, `data_latency_series`, `per_pass_volume`, `overflow_events`) propagate the `CommsTelemetry:`-prefixed validation error on a length-mismatched view. |
| `simulate_comms_example_validates` | RETIRED transport regression (legacy `simulate-comms`, no live registry operation): the historical data-flow envelope — constant-rate generation into an 8 Gbit recorder drained by the C2 X-band downlink under a 3 dB closure threshold — validated when the surface existed. |
| `simulate_comms_rejects_uplink` | RETIRED transport regression (legacy `simulate-comms`): the historical downlink-only v1 scope gate rejected direction `uplink` with `ErrorKind::Validation` at `/spec/link/direction`, message stating the downlink-only rule, before any lowering. |
| `simulate_comms_rejects_bad_generation` | RETIRED transport regression (legacy `simulate-comms`): a zero `duty_fraction` and non-increasing piecewise knots each rejected at `/spec/generation` with the core profile message bubbled (naming the variant and field). |
| `simulate_comms_rejects_bad_recorder` | RETIRED transport regression (legacy `simulate-comms`): initial fill above capacity and a zero capacity each rejected at `/spec/recorder` with the core message naming the violated bound. |
| `simulate_comms_rejects_bad_sampling_and_sim_step` | RETIRED transport regression (legacy `simulate-comms`): a zero `sample_step_s` rejected at `/spec/sample_step_s` (the shared sampling path); a zero `sim_step_s` rejected through the JSON surface and NaN/±inf through the guard directly (JSON cannot encode non-finite literals), all at `/spec/sim_step_s`; absent and positive-finite values accepted. |
| `simulate_comms_rejects_unknown_fields_and_wrong_types` | RETIRED transport regression (legacy `simulate-comms`): `deny_unknown_fields` held on the historical surface; a stray `relay` key (the plausible C5 confusion) failed deserialization with `ErrorKind::Parse` at `/spec`, naming the unknown field. |
| `simulate_comms_row_shaping` | RETIRED transport regression (legacy `simulate-comms`, exact): from a hand-built response, row order was every `pass` row (window order) then every `step` row (time order); the pass row carried exact epochs/duration, the C2 `max_elevation_rad` enrichment (key OMITTED when absent), and exactly the `per_pass_volume` attribution (`D(4) − D(2) = 256`); step rows carried the fixed self-describing 10-key column set with `link_closed` a JSON bool, spot-checked verbatim; the top-level json carried exactly 9 keys with no duplicated row vector. |
| `simulate_comms_run_requires_full_backend` | RETIRED transport regression (legacy `simulate-comms`): dispatching the historical surface on the analytic backend failed with `ErrorKind::Config` at `/spec` mentioning `--cspice` and naming the operation, before any deserialization or lowering. |
| `conservation_over_multi_pass_scenario` | MILESTONE KEY TEST (integration, `comms_dataflow_c6.rs`, plan oracle, 1e-12 RELATIVE): over a three-pass circular-LEO scenario with duty-cycled generation sized to overflow between passes and drain during them, the conservation identity holds within `1e-12·max(1, cum_generated)` at EVERY sample AND on the summary totals; non-vacuous (at least 3 windows, dropped > 0, downlinked > 0). |
| `fill_trajectory_matches_independent_window_quantized_oracle` | MILESTONE KEY TEST (integration, `comms_dataflow_c6.rs`, `to_bits` tolerance 0): every telemetry channel is recomputed IN THE TEST from ONLY the response windows, the frozen per-step rule (gate at the step-start sample, min-clamp drain, drop-new after the drain), and the request scalars — an independent reimplementation, not a call into the flow — and asserted bit-equal sample by sample. |
| `overflow_between_passes_has_closed_form_onset` | Integration (`comms_dataflow_c6.rs`, exact): pass 1 starves the recorder to exactly 0.0; with dyadic rate/capacity the closed-form overflow onset `(capacity − 0)/rate` lands on the grid, `analysis::comms::overflow_events` reports the first event starting bit-exactly there (`to_bits` on the epoch), and fill holds at capacity bit-exactly until the first in-window sample of pass 2. |
| `metrics_compose_with_simulation_output` | Integration (`comms_dataflow_c6.rs`): all four `analysis/comms` metrics succeed on the response telemetry — `backlog_stats` peak/final fill bit-equal the summary; `data_latency_series` has one sample per telemetry sample; `overflow_events` is non-empty; the `per_pass_volume` sum (over the response windows) differs from the total downlinked by at most the documented edge-quantization bound `windows.len()·max_drain_rate·dt`, and every pass moved data. |
| `simulation_replays_bit_identically_via_public_api` | MILESTONE KEY TEST (integration, `comms_dataflow_c6.rs`, determinism, `to_bits` tolerance 0): two full simulate calls through PUBLIC paths only are bit-identical across every f64 channel, the gate flags, every window field (epochs, duration, tca, max elevation, ids), and every summary field (no RNG anywhere in C6). |
| `c6_reexports_reachable_at_module_roots` | Integration (`comms_dataflow_c6.rs`): every new C6 pub item is reachable BOTH at its module path and via the curated `comms::` / `analysis::comms::` root re-exports, with identity coercions proving the paths name the SAME items; `MAX_DATA_FLOW_SAMPLES` equal at both paths; `RecorderSpec` builds and echoes its getters from `mission::comms`. |

## Power Subsystem and Transmit Gating (C7) Native Cases

These cases validate the comms C7 power subsystem and transmit gating:
the spacecraft power hardware spec single home (`SolarArrayPointing` /
`SolarArraySpec` / `BatterySpec` / `LoadSpec` / `PowerSubsystem` in
`native/core/src/mission/power.rs`, plus the `Spacecraft.power` /
`with_power` seam), the power evaluation home for the data-flow march
(`native/core/src/power/energy.rs`: `SOLAR_CONSTANT_W_M2` /
`solar_irradiance_w_m2` / `SECONDS_PER_HOUR`, solar input through the
inverse-square irradiance at the spacecraft-to-sun range and the frozen
`environment/eclipse` cylindrical shadow, the battery integration and
its exact clamp, the transmit gate rule — this math moved there from
`comms/simulation/power.rs` in milestone P0 with the in-module
`#[cfg(test)]` unit tests moving with it; the legacy path
`native/core/src/comms/simulation/power.rs` remained a pure re-export
shim until milestone P7 DELETED it as scheduled, along with the
comms-root re-exports — `power/energy.rs` is now the only public
home), the power-gated march extension
(`native/core/src/comms/simulation/flow.rs`), the power-aware
simulation service (`native/core/src/comms/simulation/service.rs`), and
the telemetry power group (`TransmitGateEvent` plus the five optional
power fields in `native/core/src/analysis/comms/telemetry.rs`). They
run as in-module `cargo test -p native-core` unit tests (`#[cfg(test)]`
modules inside the five files above), plus historical transport-layer
coverage for the optional `power` block on the retired `simulate-comms`
data-flow surface (`PowerDto` / `SolarArrayDto` /
`SolarArrayPointingDto` / `BatteryDto` / `LoadsDto`
/ `TransmitLoadDto` mirror DTOs in `native/config/src/dto/comms.rs`,
the power lowering / validate mirror / power step-row columns / summary
keys and their `#[cfg(test)]` module in
`native/config/src/operations/comms.rs`) run via
`cargo test -p leibniz-config`, plus the public-API integration file
`native/core/tests/comms_power_c7.rs`
(`cargo test -p native-core --test comms_power_c7`), not part of the
`cargo test -p native-core --test validation` target above. C7 adds no
`validation/cases/*.yml` case ids and no baselines, so the
documentation-guard scan
(`python/tests/validation/test_validation_documentation.py`) is
unaffected. The historical data-flow transport envelope carried NO
`power` key and stayed byte-locked to the C6 shape
(`simulate_comms_example_locks_c6_shape_without_power` pins that
legacy regression). External cross-validation baselines arrive with
C10.

| Case | What It Validates |
| --- | --- |
| `energy_balance_piecewise_linear_breakpoints` | MILESTONE KEY TEST (integration, `comms_power_c7.rs`, plan oracle: energy balance closed form over a synthetic orbit, 1e-6 RELATIVE — the lit level `S` carries the inverse-square irradiance at the per-sample spacecraft-to-sun range, which drifts by < 1e-7 relative across the span against the one representative lit level of the closed form): a full `CommsDataFlowService` run over the eclipse-crossing flyby (rectangular lit/dark/lit solar profile with closed-form shadow-cylinder crossing epochs `t = (8000 ∓ R)/20` s, R the REGISTRY earth radius, never hardcoded) — the `battery_wh` channel is piecewise linear with the FROZEN closed-form slopes (`(S − base)·charge_eff/3600` Wh/s lit and charging, `−base/discharge_eff/3600` Wh/s dark), every sample AND every breakpoint (eclipse entry/exit grid indices, floor-clamp onset, capacity-clamp onset) asserted to 1e-6 relative, plus per-segment consecutive-difference slope checks and the base-load-only `load_w` channel. |
| `eclipse_fractions_match_reference` | MILESTONE KEY TEST (integration, `comms_power_c7.rs`, plan oracle: eclipse fractions vs the `environment/eclipse` reference — bit-identical recompute (`to_bits` tolerance 0) plus the closed-form crossing within ONE grid step): every telemetry `solar_input_w` sample bit-equals a test-side recomputation through the PUBLIC `cylindrical_shadow_fraction`, the PUBLIC `solar_irradiance_w_m2` (the inverse-square irradiance at the spacecraft-to-sun range, through the same `sub3`/`norm3` ops), and the spec getters (the frozen factor order, sun-tracking incidence exactly 1.0) on the same sampled state and fabricated sun; the dark-sample count matches the closed-form dark dwell `2R/(vy·dt)` within one grid step; non-vacuous (at least 2 lit and 2 dark samples). |
| `explicit_sim_step_solar_series_marches_the_sim_grid` | REGRESSION (integration, `comms_power_c7.rs`, `to_bits` tolerance 0 plus exact dyadic battery closed form): a POWERED run at `sim_step_s = 32` (half the 64 s contact step) over the crossing fixture, whose shadow-cylinder edges both fall strictly inside the FIRST half of a source interval — the solar series must be evaluated EXACTLY on the sim grid `t_i = i·dt` (every sample bit-equals the sim-grid recomputation; the refined odd samples at 96 s / 736 s flip against their ZOH floor-index source neighbors at 64 s / 704 s) and the battery march consumes the refined series (first dark step lands `battery_wh[4]` at exactly 28 Wh); a solar channel ZOH-held on the coarser source grid would pass the length validation and every other test but fails here. |
| `gated_vs_ungated_volume_delta_analytic` | MILESTONE KEY TEST (integration, `comms_power_c7.rs`, plan oracle: gated-vs-ungated downlink volume delta analytic — exact dyadic `to_bits`, 1e-12 relative fallback): under-powered total-eclipse scenario (solar exactly 0.0 everywhere) with dyadic battery numbers (capacity 128 Wh, DoD 0.25 → floor 96 Wh, headroom 32 Wh, unit efficiencies, 225 W transmit load over 64 s steps = 4 Wh each) giving exactly k = 8 allowed transmit steps — the `total_downlinked_bits` delta between the power-None and power-Some runs equals `(m − k) · rate · dt`; the gated samples are exactly the in-window steps after the k-th and collapse into ONE `TransmitGateEvent` matching the closed-form interval; every gated sample drains exactly 0.0; the battery lands on the floor bit-exactly at the k-th transmit step; the RF chain (margin, link flags) is untouched by the gate. |
| `battery_bounds_property` | MILESTONE KEY TEST (integration, `comms_power_c7.rs`, plan oracle: battery bounds, EXACT by construction of the min/max clamp): a seeded deterministic sweep (`SeededRng::substream`, test-side, 64 scenarios of 256+ samples) through the PUBLIC `DataFlowSim` + `PowerFlowInput` surface — `floor_wh <= battery_wh <= capacity_wh` holds EXACTLY at every sample (including non-dyadic bounds), the battery starts FULL bit-exactly, and a gated sample implies the link was closed with an achieved drain of exactly 0.0; the sweep must trip the gate (non-vacuous). |
| `power_absent_is_c6_regression` | Integration (`comms_power_c7.rs`, C6 REGRESSION LOCK, `to_bits` tolerance 0): the gated fixture with its power block stripped yields EMPTY power channels/events, passes the telemetry validation, and bit-identically reproduces every C6 channel, window, and summary field of a request that never mentions power — run under the plain C6 environment (no sun ephemeris, EMPTY body registry), proving the power seam never touches the ungated path. |
| `determinism_bit_identical_replay` | Integration (`comms_power_c7.rs`, determinism, `to_bits` tolerance 0): two identical powered simulate calls through PUBLIC paths only replay bit-identically across every f64 channel (the five power channels included), the gate flags, the gate-event epochs, every window field (epochs, duration, tca, max elevation, ids), and every summary field (no RNG anywhere in C7); non-vacuous (the gate trips). |
| `c7_reexports_reachable` | Integration (`comms_power_c7.rs`, amended at the P7 shim deletion): every C7 pub item is reachable at its documented public path(s) with identity coercions proving dual paths name the SAME item — the `mission::power` spec home (all five types construct; `floor_wh` is the DoD-floor single home), `Spacecraft::with_power`/`power()`, `PowerFlowInput` at BOTH the `power::` root and the `power::energy::` home (the legacy `comms::simulation::power::` / `comms::` shim paths were DELETED in P7 as scheduled), `SOLAR_CONSTANT_W_M2` (= 1361.0) and `SECONDS_PER_HOUR` (= 3600.0) bit-equal at both `power` paths, `TransmitGateEvent` (+ `from_flags`) at `analysis::comms`, and the four power-evaluation helpers (`solar_input_w`, `battery_delta_wh`, `battery_step_wh`, `transmit_gate_allows` — strict-floor semantics spot-checked) at the `power::energy::` home. |
| `solar_array_happy_path_getters_echo_inputs` | `mission/power.rs` (exact f64 equality): `SolarArraySpec` getters echo construction for both pointing variants (the `BodyFixedLvlh` normal echoed verbatim); the boundary cell efficiency exactly 1.0 is accepted. |
| `battery_happy_path_getters_echo_inputs` | `mission/power.rs` (exact): the four `BatterySpec` getters (`capacity_wh`, `depth_of_discharge_limit`, `charge_efficiency`, `discharge_efficiency`) echo construction. |
| `battery_floor_wh_oracle` | `mission/power.rs` (1e-12 relative): the DoD-floor SINGLE HOME `floor_wh = capacity_wh · (1 − depth_of_discharge_limit)` — 100 Wh at DoD 0.8 gives 20 Wh; a limit of exactly 1.0 means the whole capacity is usable (floor exactly 0.0). |
| `load_spec_happy_path_getters_echo_inputs` | `mission/power.rs` (exact): `LoadSpec` getters echo the base load and the named transmit loads (a zero transmit load is valid); a zero base load with an empty transmit list is valid. |
| `power_subsystem_happy_path_getters_return_components` | `mission/power.rs`: the three `PowerSubsystem` component getters return the constructed array/battery/loads. |
| `solar_array_rejections_name_field_and_bound` | `mission/power.rs` accept/reject sweep, every rejection naming the field and bound: zero/negative/NaN/infinite `area_m2`; `cell_efficiency` 0 / negative / above 1 / NaN / inf (exactly 1.0 accepted); a non-unit / zero / NaN `BodyFixedLvlh` `normal_lvlh` (an off-axis unit normal accepted within the 1e-9 tolerance). |
| `battery_rejections_name_field_and_bound` | `mission/power.rs`: `capacity_wh` zero/negative/NaN/inf; the DoD limit and both efficiencies each rejected at 0, above 1, and non-finite, naming the field; the all-1.0 boundary (DoD and both efficiencies) accepted. |
| `load_spec_rejections_name_field_and_bound` | `mission/power.rs`: negative/NaN/inf `base_load_w`; an empty transmitter name; negative/NaN transmit loads naming the offending transmitter; duplicate transmitter names naming the duplicate; a zero transmit load accepted (non-negative window). |
| `transmit_load_lookup_present_and_absent` | `mission/power.rs`: the `LoadSpec::transmit_load_w` by-name lookup returns the configured load for present names and `None` for an unknown transmitter — the key the service resolves against the ground link's transmitter. |
| `power_subsystem_cascades_component_validation` | `mission/power.rs`: `PowerSubsystem::new` rejects an invalid component (a struct-literal-built invalid battery, bypassing `new()` via test-module privilege) bubbling the component's message — the cascade itself is exercised. |
| `spacecraft_with_power_validates_and_exposes_subsystem` | `mission/power.rs`: `Spacecraft::with_power` attaches the subsystem, the whole aggregate validates, and the `power()` accessor exposes it. |
| `spacecraft_with_power_revalidates_the_aggregate` | `mission/power.rs`: `with_power` re-runs the whole-aggregate validation (the `with_comms` pattern) — a struct-literal-built invalid subsystem is rejected naming the offending field. |
| `spacecraft_without_power_still_validates` | `mission/power.rs` (C6 regression): power stays optional — a spacecraft without a power subsystem has `power()` `None` and validates unchanged. |
| `power_subsystem_clone_partial_eq_round_trip` | `mission/power.rs`: a cloned subsystem compares equal; a subsystem differing in one component compares unequal. |
| `battery_delta_wh_matches_closed_forms_exactly` | `power/energy.rs` (exact — dyadic values): the FROZEN battery integration closed forms — charging 100 W for 3600 s at charge efficiency 0.5 stores exactly 50 Wh; discharging 100 W costs exactly 200 Wh at discharge efficiency 0.5; zero net power takes the charging branch and is exactly 0.0. |
| `battery_step_wh_clamps_at_fractional_bounds_exactly` | `power/energy.rs` (`to_bits` tolerance 0, REGRESSION on the clamp form): the min/max-ASSIGNMENT clamp lands bit-exactly on a FRACTIONAL (non-dyadic) capacity and floor after overflowing steps in both directions (the subtraction form can land an ulp outside — the C6 drop-new-clamp lesson); a non-clamping step applies the unclamped delta verbatim. |
| `transmit_gate_truth_table` | `power/energy.rs` (exact — dyadic): the FROZEN gate rule — OFF at exactly the floor even with abundant solar (strict condition 1); OFF when the projected with-transmit state breaches the floor; ON when it stays above; ON when it lands EXACTLY on the floor (the at-least boundary of condition 2); ON with charging net power above the floor. |
| `transmit_gate_matches_power_form_inequality` | `power/energy.rs`: over a battery/state/solar/load/step grid the gate bit-equals the projected-form oracle at EVERY point (same float code path), and — on the discharging branch, away from float knife edges (1e-9 guard band) — the hand-derived power-form inequality (solar plus deliverable headroom power covers the total load); over 100 power-form points exercised (non-vacuous). |
| `solar_input_sun_tracking_fully_lit_exact` | `power/energy.rs` (`to_bits` tolerance 0): a fully lit sun-tracking sample at a power-of-two range (sun direction and range exact by construction) bit-equals `solar_irradiance_w_m2(d) · area · cell_efficiency` — incidence and shadow both exactly 1.0. |
| `solar_input_scales_inverse_square_with_sun_range` | REGRESSION (`power/energy.rs`, `to_bits` tolerance 0): the inverse-square falloff — `solar_irradiance_w_m2(AU_KM)` bit-equals the 1-au solar constant, and doubling a power-of-two sun range quarters the collected `solar_input_w` bit-exactly (omitting the `(AU_KM / d)²` factor would make near and far collections equal). |
| `solar_input_lvlh_incidence_oracles` | `power/energy.rs` (`to_bits` 0 / 1e-15 relative): `BodyFixedLvlh` incidence oracles through the frozen M4 RSW triad — a radial normal with a radial sun bit-equals the full product (incidence exactly 1.0); an anti-radial normal clamps to exactly 0.0; 45-degree in-plane geometry gives incidence √2/2 within 1e-15 relative. |
| `solar_input_lvlh_rotation_direction_non_identity_triad` | REGRESSION (`power/energy.rs`, `to_bits` tolerance 0, LVLH frame-rotation DIRECTION): a rotated orbit geometry whose RSW triad differs from the identity (spacecraft on +y, velocity along −x → r̂ = +y, ŝ = −x, ŵ = +z, all exact) — the radial / along-track / orbit-normal LVLH array normals each collect the full product exactly when the sun sits along THEIR rotated inertial direction, and the radial normal collects exactly 0.0 from a +x (identity-radial) sun; a transposed (inertial-into-LVLH) rotation or swapped along-track/orbit-normal rows fails these oracles while passing every identity-triad fixture. |
| `solar_input_in_shadow_cylinder_is_zero` | `power/energy.rs` (exact): inside the anti-sun shadow cylinder (perpendicular distance below the body radius) the input is exactly 0.0 W even for a sun-tracking array — darkness enters ONLY through the frozen cylindrical shadow factor. |
| `solar_input_nan_inputs_fail_soft_to_zero` | `power/energy.rs` (fail-soft hot-path contract): a NaN in ANY component of any input vector, or a NaN radius, returns exactly 0.0 W for BOTH pointing variants — never panics, never returns NaN. |
| `solar_input_degenerate_geometry_is_zero` | `power/energy.rs` (fail-soft, guard-first): a degenerate spacecraft-to-sun range, the spacecraft at the occulting-body center, and zero velocity (degenerate angular momentum for the LVLH triad) each return exactly 0.0 W — guarded BEFORE `rsw_basis_from_rv` could silently fabricate an identity triad (the `adcs/guidance/modes.rs` idiom). |
| `solar_input_zero_incidence_with_overflowing_area_is_zero_not_nan` | `power/energy.rs` (REGRESSION on the P4 delegation, `to_bits` 0 vs +0.0): a VALIDATED spec with an absurd-but-finite area (1e306 m², provably overflowing `irradiance · area` to infinity in the fixture) returns exactly +0.0 W — never NaN — on BOTH zero-incidence routes: the relocated degenerate-geometry path (spacecraft at the body center, where pre-P4 code early-returned the literal 0.0) and the clamped anti-sun path; locks the step-(e) `f64::max(0.0, …)` never-NaN product clamp. |
| `power_math_is_bit_deterministic` | `power/energy.rs` (determinism, `to_bits` tolerance 0): replaying `battery_delta_wh`, `battery_step_wh`, and `solar_input_w` on identical inputs is bit-identical — no RNG anywhere in power evaluation. |
| `energy_balance_matches_rectangular_eclipse_closed_form` | MILESTONE KEY TEST (`comms/simulation/flow.rs`, plan oracle: energy balance closed form, 1e-9 RELATIVE per sample): constant solar with a contiguous zeroed eclipse block, constant base load, link never closed — the battery channel is piecewise linear with the FROZEN slopes and EXACT breakpoint sample indices (eclipse entry 20, floor-clamp onset 44 = 96 Wh headroom / 4 Wh per dark step, eclipse exit 60, capacity-clamp onset 156; dyadic parameters make every f64 op exact, far inside the tolerance); the load channel is the base load at every sample and the gate never trips. |
| `battery_bounds_hold_over_seeded_scenario_sweep` | MILESTONE KEY TEST (`comms/simulation/flow.rs`, plan oracle: battery bounds, EXACT by construction): a seeded deterministic sweep (`SeededRng::substream(42, "comms.power.test.bounds")`, 64 scenarios of 256+ samples with randomized batteries, loads, steps, eclipse gaps, and link flags) — `floor_wh <= battery_wh[i] <= capacity_wh` exactly at every sample, the battery starts full bit-exactly, a gated sample implies the link was closed with an achieved drain of exactly 0.0, and the three power channels carry exactly `n` entries; the sweep must trip the gate (non-vacuous). |
| `gate_suppression_stops_drain_after_exact_headroom_steps` | `comms/simulation/flow.rs` (exact — dyadic): zero solar, zero base load, 50 Wh per transmit step against 250 Wh of headroom — exactly k = 5 transmit steps fit; draining stops at the k-th in-window step, the gate flips true there and stays true (the final sample is ungated by convention — no step follows it), the load records the transmit load only while actually transmitting, and the battery holds the floor bit-exactly afterwards. |
| `power_none_is_bit_identical_c6_with_empty_power_channels` | `comms/simulation/flow.rs` (C6 REGRESSION LOCK, `to_bits` tolerance 0): `power: None` leaves the three power channels EMPTY and every C6 channel bit-identical across two identical ungated runs; a power input whose gate NEVER trips (huge battery, abundant solar) is also bit-identical to the ungated run on every C6 channel. |
| `two_identical_power_runs_bit_identical` | MILESTONE KEY TEST (`comms/simulation/flow.rs`, determinism, `to_bits` tolerance 0): two identical powered marches (duty-cycled generation, two passes, an eclipse block, the gate exercised) replay bit-identically across ALL channels including the three power channels. |
| `power_validation_rejections` (`comms/simulation/flow.rs`) | The `DataFlowSim::run` power input rules, every rejection naming the field: a solar-series length mismatch naming BOTH lengths; negative and non-finite solar entries naming the sample index; negative and non-finite `base_load_w` / `transmit_load_w`. |
| `battery_update_overflow_rejected` | `comms/simulation/flow.rs`: a battery update whose unclamped intermediate `b + delta` overflows f64 (a huge-but-valid battery driven by huge solar over a huge step) rejects loudly naming the sample (`battery update`, `overflows`, `sample 0`) instead of poisoning the channels — the C6 per-step overflow-guard convention. |
| `power_request_validation_rejections` | `comms/simulation/service.rs`: the request-boundary power rules reject naming the rule — (f2) a relay source with a power block ("ground downlink sources only"); (f3) an uplink ground source (the RF chain re-pointed so the embedded contact request itself validates and the rejection is attributable to (f3) alone); (f4) a loads spec missing the ground link's transmitter, naming the transmitter and the `LoadSpec` home; the (f1) component message asserted at the spec boundary (an invalid subsystem is unconstructible through its public API). |
| `solar_series_matches_eclipse_recomputation_bit_exactly` | MILESTONE KEY TEST (`comms/simulation/service.rs`, plan oracle: eclipse fractions vs the `environment/eclipse` reference — `to_bits` tolerance 0 plus one grid step): a shadow-cylinder-crossing flyby with a fabricated sun and a never-interfering huge battery — every telemetry `solar_input_w` sample bit-equals the test-side recomputation through the public `cylindrical_shadow_fraction` and the frozen factor order on the same sampled state; the dark-sample count matches the closed-form crossing epoch `t* = (8000 − R)/10` s (R the registry earth radius) within one grid step; non-vacuous. |
| `gated_vs_ungated_downlink_volume_delta_analytic` | MILESTONE KEY TEST (`comms/simulation/service.rs`, plan oracle: gated-vs-ungated volume delta analytic, `to_bits` tolerance 0): total-eclipse sun placement (solar exactly 0.0 everywhere), zero base load, dyadic battery (128 Wh, DoD 0.25 → floor 96 Wh, unit efficiencies, 4 Wh per 64 s transmit step, k = 8) — the `total_downlinked_bits` delta between the power-None and power-Some runs bit-equals `(m − k) · rate · dt`; the gated samples collapse into ONE `TransmitGateEvent` with the closed-form epochs; every gated sample drains exactly 0.0; the RF chain (margin, link flags) is bit-identical between the runs. |
| `power_none_keeps_c6_response_shape` | `comms/simulation/service.rs` (C6 REGRESSION, `to_bits` tolerance 0): a power-None run under the sun-capable environment leaves all five telemetry power fields EMPTY and is bit-identical (shared channels, windows, summary) to the same request under the plain C6 stub with an EMPTY body registry — the ungated path never queries the sun or the body registry. |
| `powered_runs_replay_bit_identically` | `comms/simulation/service.rs` (determinism at the SERVICE level, `to_bits` tolerance 0): two identical powered simulate calls (the gate exercised) replay bit-identically across every f64 channel INCLUDING the power channels, the gate flags, and the gate-event epochs. |
| `battery_telemetry_starts_full_and_stays_within_bounds` | `comms/simulation/service.rs` (exact): the telemetry `battery_wh` channel is parallel to `times_s`, starts at capacity bit-exactly (the start-full convention), stays within `[floor, capacity]` at every sample, and reaches the floor (non-vacuous discharge). |
| `from_flags_oracles` | `analysis/comms/telemetry.rs` (exact epochs): `TransmitGateEvent::from_flags` oracles — no true flags (and fully empty inputs) give no events; runs at the start, middle, and end map to exact sample-time intervals; a single-sample run has `start_et_s == end_et_s`; runs separated by exactly one false sample stay disjoint; all-true flags collapse into one whole-span event; mismatched slice lengths truncate to the shorter without panicking. |
| `power_group_happy_path_and_absent_group_regression` | `analysis/comms/telemetry.rs`: a fully populated power group validates; a pure C6 view with all five power fields empty keeps validating (the empty-group regression — power is the ONE optional group of the otherwise all-required C6 contract). |
| `power_group_rejections_name_the_channel` | `analysis/comms/telemetry.rs`: every power-group shape rule rejects naming the channel (and index where applicable) — each of the four per-sample power channels truncated by one entry; negative and non-finite `battery_wh` / `solar_input_w` / `load_w` entries; non-finite, inverted (start above end), out-of-span, out-of-order, and overlapping/touching (strictness) `transmit_gate_events`; gate events ALONE flip the group to present, so the empty per-sample channels then reject. |
| `simulate_comms_example_locks_c6_shape_without_power` | RETIRED transport regression (legacy `simulate-comms`): the historical data-flow envelope carried NO `power` key and still validated, locking the C6 envelope shape. |
| `simulate_comms_accepts_well_formed_power_block` | RETIRED transport regression (legacy `simulate-comms`): the historical data-flow spec plus a well-formed `power` block validated under BOTH pointing variants (`sun_tracking` and `body_fixed_lvlh` with a unit normal). |
| `simulate_comms_rejects_bad_power_blocks` | RETIRED transport regression (legacy `simulate-comms`): component-level power rejections anchored at the offending sub-block with the core message bubbled — a cell efficiency above 1.0 and a non-unit LVLH normal at `/spec/power/solar_array`; a zero battery capacity at `/spec/power/battery`; a negative base load and duplicate transmit-load transmitter names at `/spec/power/loads`. |
| `simulate_comms_rejects_power_block_missing_link_transmitter` | RETIRED transport regression (legacy `simulate-comms`): the Context-free mirror of core rule (f4) rejected a power block whose loads omitted the link transmitter (a wrong name AND an empty transmit-load list) with `ErrorKind::Validation` at `/spec/power/loads` naming the transmitter. |
| `simulate_comms_rejects_unknown_field_inside_power` | RETIRED transport regression (legacy `simulate-comms`): `deny_unknown_fields` held inside the power block; a stray key failed deserialization with `ErrorKind::Parse` at `/spec` naming the unknown field. |
| `simulate_comms_row_shaping_with_power` | RETIRED transport regression (legacy `simulate-comms`, exact): output shaping from a hand-built POWERED response (5-sample telemetry with the full power group, 1 window, 1 gate event) kept every `step` row's four power keys (`battery_wh`, `solar_input_w`, `load_w`, `transmit_gated`) with the exact channel values (14 keys total), left `pass` rows unchanged (no power keys), and carried `transmit_gate_event_count` plus `transmit_gate_events` at top level. |

## Power Domain Extraction (P0) Native Cases

These cases guard milestone P0 of the power master plan: the extraction
of the C7 power-evaluation math out of `comms/simulation/power.rs` into
the new standalone power domain module (`native/core/src/power/`, the
single home now `native/core/src/power/energy.rs`) with ZERO behavior
change, a pure re-export shim left at the legacy path
`native/core/src/comms/simulation/power.rs` (DELETED in P7 as
scheduled, along with the comms-root re-exports — the guards below
were amended at that deletion to assert the `power::` paths are the
ONLY public homes), and the P0 layering freeze (`power/` never imports `comms/` — its
`crate::` imports are limited to the frozen convention-7 allow-list
`power` / `mission` / `environment` / `math` / `analysis`, so
`dynamics` is out too (the shared `AU_KM` sun-flux constant is
re-homed at `environment::AU_KM`, re-exported by the SRP module); no
serde/PyO3 in the domain). They run as the public-API integration file
`native/core/tests/power_domain_p0.rs` via
`cargo test -p native-core --test power_domain_p0`. The PRIMARY P0
oracle is that the three bit-identity lock files —
`native/core/tests/comms_power_c7.rs`,
`native/core/tests/comms_golden_c10.rs`, and
`native/core/tests/comms_network_power_n4.rs` — pass byte-UNCHANGED
(their goldens enforce the bit-frozen `EnergyBalance` tier forever). P0
adds no `validation/cases/*.yml` case ids and no baselines, so the
python documentation guard
(`python/tests/validation/test_validation_documentation.py`) is
unaffected.

| Case | What It Validates |
| --- | --- |
| `p0_power_reexports_identity` | (Amended at the P7 shim deletion.) Identity fn-pointer coercions prove the `power::` root and the `power::energy::` home name the SAME `PowerFlowInput` type (not copies) — the legacy `comms::simulation::power::` shim paths were DELETED in P7 as scheduled, so the two `power` paths are the only public homes — plus behavioral equality (`to_bits` tolerance 0) of all five math functions (`solar_irradiance_w_m2`, `solar_input_w`, `battery_delta_wh`, `battery_step_wh`, `transmit_gate_allows`) called through both paths on identical fixtures. |
| `p0_power_constants_bit_frozen` | (Amended at the P7 shim deletion.) `SOLAR_CONSTANT_W_M2` bit-equals `1361.0` and `SECONDS_PER_HOUR` bit-equals `3600.0` (`to_bits` tolerance 0) across both remaining public paths (`power::` and `power::energy::` — the legacy `comms::simulation::` / `comms::simulation::power::` paths were deleted in P7). |
| `p0_energy_math_reachable_at_new_home` | Through the `power::` paths ONLY: the strict-floor/at-least transmit-gate truth table (OFF at exactly the floor, ON when the projected state lands exactly on the floor); the dyadic-exact battery-delta closed forms (charge stores exactly `50.0` Wh, discharge costs exactly `-200.0` Wh); the bit-exact min/max ASSIGNMENT clamp at the non-dyadic `123.456` Wh capacity / DoD-`0.7` floor bounds; and the sun-tracking fully-lit solar oracle bit-exact at a power-of-two sun range. |
| `p0_power_layering_source_audit` | A recursive source scan of `native/core/src/power/` on comment- AND string-stripped text (a small Rust-lexer state machine handles `//` line comments, nested `/* */` block comments, and string/char literals — a `//` inside a string literal can neither truncate real code after it nor can block-comment prose false-positive) rejects (a) the identifiers `comms`, `serde`, and `pyo3` in code (identifier-boundary matches; the compile-visible layering freeze: `power/` never imports `comms/`, no transport code in the domain) and (b) any `crate::` path root — including through grouped `use crate::{...}` imports — outside the frozen convention-7 allow-list (`power`, `mission`, `environment`, `math`, `analysis`; in particular `crate::dynamics` is rejected — the `AU_KM` re-home lesson). The audit self-checks against bypass / false-positive / allow-list / grouped-use fixtures before scanning; at least 2 files must be scanned and a missing directory fails loudly (the audit can never pass vacuously). |
| `p0_power_single_home_doc_pointers` | Documentation single-home pointer audit (the post-P0-review stale-pointer lesson): every VALIDATION_MATRIX case row of the twelve relocated in-module unit tests (`battery_delta_wh_matches_closed_forms_exactly` … `power_math_is_bit_deterministic`) cites `power/energy.rs` and never `comms/simulation/power.rs`; `comms.md` never anchors a `::item` or `:line` pointer into the shim path (plain move-history prose stays legal) and names the new home; and the in-tree REUSE comments (`mission/power.rs`, `comms/network/mod.rs`, `comms/network/netflow.rs`) never cite the shim path, while `comms/network/power.rs` must cite the new home. The byte-locked N4 golden `comms_network_power_n4.rs` was deliberately excluded until P7; that correction LANDED in P7 — the shim deletion pointed its header at `power/energy.rs` as scheduled, and no in-tree code cites the deleted shim path anymore. |

## Electrical Component Models (P1) Native Cases

These cases validate milestone P1 of the power master plan: the pure
component math of the `Electrical` fidelity tier in the three source
files `native/core/src/power/electrical/array.rs` (datasheet-fit
solar-cell IV model, deterministic golden-section MPP, series ×
parallel array circuit scaling), `native/core/src/power/electrical/thermal.rs`
(parametric flat-plate array temperature — radiative equilibrium,
exact-factorization first-order lag evaluated at the step-start
temperature, exponential ZOH step, independently cross-checked against
an RK4 integration of the quartic ODE), and
`native/core/src/power/electrical/battery.rs` (Voc(SoC) table,
internal-resistance equivalent circuit, quadratic
terminal-power-to-current solve, coulomb counting, uniform-pack
scaling). They run as the three separate-crate public-API integration
files `native/core/tests/power_electrical_array_p1.rs`,
`native/core/tests/power_electrical_battery_p1.rs`, and
`native/core/tests/power_electrical_thermal_p1.rs`, reproduced via
`cargo test -p native-core --test power_electrical_array_p1`,
`cargo test -p native-core --test power_electrical_battery_p1`, and
`cargo test -p native-core --test power_electrical_thermal_p1`, plus
the in-module `#[cfg(test)]` unit tests of the c2 shape-parameter fit
inside `power/electrical/array.rs` (plain `cargo test -p native-core`).
P1 made the `mission/power.rs` (0, 1] fraction-validation single home
`validate_fraction_in_unit_interval` `pub(crate)` (previously
module-private) for reuse by `power/electrical` — thermal absorptivity
and battery coulombic efficiency validate through it, so the rejection
rows below exercise the same messages as the C7 spec rows above. P1
adds no `validation/cases/*.yml` case ids and no baselines, so the
python documentation guard
(`python/tests/validation/test_validation_documentation.py`) is
unaffected. The `EnergyBalance` tier is untouched: the three P0
bit-identity lock files stay byte-unchanged.

| Case | What It Validates |
| --- | --- |
| `iv_passes_through_datasheet_points_to_1e_minus_9` | MILESTONE KEY TEST (integration, `power_electrical_array_p1.rs`, plan oracle: the IV curve passes exactly through (0, Isc), (Voc, 0), (Vmp, Imp) to 1e-9): the exact three-point fit at reference conditions — `current_a` reproduces all three datasheet points within 1e-9 relative to Isc; the short-circuit point is additionally BIT-exact (`expm1(0) = 0` makes it exact, not merely close). |
| `mpp_located_within_1e_minus_6_v_of_brute_force_scan` | MILESTONE KEY TEST (integration, `power_electrical_array_p1.rs`, plan oracle: MPP at reference at least `Vmp·Imp` minus tolerance AND located within 1e-6 V of a brute-force scan): the golden-section MPP voltage agrees with an independent coarse (10001-point) + fine (1e-8 V step) power scan to 1e-6 V, and the MPP power is at least the datasheet `Vmp·Imp` up to 1e-9 relative. |
| `temperature_coefficient_linearity_exact` | MILESTONE KEY TEST (integration, `power_electrical_array_p1.rs`, plan oracle: temperature-coefficient linearity exact — `to_bits` tolerance 0): `voc_v_at` and `isc_a_at` reproduce the FROZEN linear-shift op orders (`voc + beta·(t − t_ref)`; `max(0, isc + alpha·(t − t_ref)) · (g/g_ref)` — the inner clamp is a bit-exact no-op for healthy positive shifted Isc) bit-exactly at 250 / 301.15 / 350 K. |
| `irradiance_scaling_is_proportional` | `power/electrical/array.rs` (`to_bits` tolerance 0): `Isc ∝ G/G_ref` — half the reference irradiance (a dyadic factor) halves `isc_a_at` bit-exactly; zero irradiance gives exactly zero current at reference and off-reference temperatures. |
| `dead_and_degenerate_inputs_fail_soft_to_zero` | `power/electrical/array.rs` (fail-soft hot-path contract, exact): NaN voltage, zero / negative / NaN irradiance, NaN temperature, and a dead-cold cell (the temperature shift driving Isc below the zero clamp) each give exactly 0.0 A from `current_a` and an all-zero `MppPoint` from `mpp` — never a panic, never NaN. |
| `isc_never_positive_from_negative_shift_times_negative_irradiance` | `power/electrical/array.rs` (exact): the INNER zero clamp on the temperature-shifted Isc engages BEFORE the irradiance ratio, so a dead-cold negative shifted Isc times a negative (upstream-buggy) irradiance is exactly 0.0 A — never a phantom positive current — on the cell AND through the unguarded `SolarArrayModel::isc_a_at` forwarding path; NaN temperature fails soft to exactly 0.0. |
| `array_circuit_scaling_matches_cell_mpp` | `power/electrical/array.rs` (`to_bits` tolerance 0): the frozen series × parallel scaling — the array MPP is bit-reproducible from the cell MPP (`v · cells_per_string`, `i · strings`, `p` the product of the scaled terms, 20 × 4 fixture), array `current_a` bit-equals `strings ·` the per-cell current at the split voltage, and array Voc / Isc scale by the series / parallel counts bit-exactly (`cell_count` = 80 exact). |
| `datasheet_validation_rejects_bad_fields` | `power/electrical/array.rs`: every datasheet rejection is a `Validation` error naming the offending field — `vmp_v` at/above `voc_v`, `imp_a` at/above `isc_a`, zero/negative `g_ref_w_m2` and `t_ref_k`, NaN `alpha_isc_a_per_k`, and a fill-factor violation (`vmp/voc + imp/isc <= 1`) rejected as inconsistent with the simplified explicit IV model; zero-count `ArrayCircuit` wirings rejected. |
| `mpp_is_bit_deterministic` | `power/electrical/array.rs` (determinism, `to_bits` tolerance 0): two identically constructed cell models carry bit-identical fitted `c1`/`c2` and produce bit-identical MPP triples at four operating conditions — no RNG anywhere in P1 (the amsterdam c2 solve and the golden-section search are both deterministic with fixed iteration caps). |
| `c2_fit_residual_changes_sign_across_the_solve_bracket` | In-module unit test (`power/electrical/array.rs`): the c2 fit residual is finite and brackets the root on the documented solve bracket `[C2_SOLVE_BRACKET_LO, C2_SOLVE_BRACKET_HI]` for the reference datasheet — negative at the low end (`r(c2) → 0` as `c2 → 0+`) and positive at the high end (`r(c2) → vmp/voc` from below as `c2` grows). |
| `overflow_safe_fit_ratio_matches_naive_expm1_ratio_where_it_is_finite` | In-module unit test (`power/electrical/array.rs`, 1e-12 relative): the overflow-safe fit-ratio form `exp(a − b)·(−expm1(−a))/(−expm1(−b))` matches the naive `expm1(a)/expm1(b)` ratio wherever the naive form is finite (six c2 decades), and stays finite where the naive form overflows to `inf/inf = NaN` (tiny c2). |
| `fitted_constants_satisfy_the_open_circuit_constraint` | In-module unit test (`power/electrical/array.rs`, one ulp): the fitted constants satisfy the exact open-circuit constraint — `c1 · expm1(1/c2) = 1` within `f64::EPSILON` (c1 is computed as the reciprocal of the same `expm1` expression). |
| `quadratic_solve_sign_tests_both_directions` | MILESTONE KEY TEST (integration, `power_electrical_battery_p1.rs`, plan oracle: quadratic-solve sign tests both directions — 1e-12 relative reconstruction): charging power gives positive current with a terminal voltage above Voc, discharging power gives negative current below Voc, zero power gives exactly 0.0 A BIT-exactly (the stable rationalized root has numerator `2·P` over a strictly positive denominator), and the reconstruction identity `(voc + r·I)·I = P` holds to 1e-12 relative for BOTH signs. |
| `constant_power_discharge_matches_closed_form_1e_minus_12` | MILESTONE KEY TEST (integration, `power_electrical_battery_p1.rs`, plan oracle: battery constant-power discharge vs closed form at constant Voc and R — 1e-12 relative): with a flat (constant-voltage) Voc table the quadratic solve returns the same current every step, so the 100-step coulomb-counted SoC march matches the closed form `soc0 + I*·(N·dt)/(capacity·3600)` with `I*` the independently computed physical quadratic root in the frozen cancellation-stable rationalized form `2P/(voc + sqrt(disc))`, within 1e-12 relative. |
| `zero_resistance_coulomb_round_trip_lossless_1e_minus_12` | MILESTONE KEY TEST (integration, `power_electrical_battery_p1.rs`, plan oracle: zero-R coulomb round trip lossless — 1e-12 absolute): with `r_int_ohm = 0` (legal) the solve is exactly `I = P/voc` and the default efficiency is 1, so 50 charge steps at +75 W followed by 50 discharge steps at −75 W return the initial SoC within 1e-12 absolute (non-vacuous: the charge phase demonstrably raises SoC). |
| `coulombic_efficiency_taxes_charge_only` | `power/electrical/battery.rs` (`to_bits` tolerance 0): the FROZEN charge-only efficiency rule — a charge step's `delta_soc` bit-equals the frozen formula with `i_eff = 0.95·i`, the efficiency-1 cell bit-equals the untaxed formula, and a DISCHARGE step is bit-identical under both efficiencies (discharge is never taxed). |
| `quadratic_solve_is_cancellation_stable_for_small_power_and_resistance` | `power/electrical/battery.rs` (1e-12 relative): the frozen rationalized root `2P/(voc + sqrt(disc))` keeps the reconstruction identity `(voc + r·I)·I = P` within 1e-12 relative for tiny taper powers (±0.1 / ±0.01 / ±1e-4 W at r 0.05 Ω) and micro-ohm pack resistances (1e-4 / 1e-6 Ω at bus-scale powers) — regimes where the textbook `(−voc + sqrt(disc))/(2r)` root catastrophically cancels (2.4e-11 at 10 mW, 7.8e-11 at 1e-6 Ω); below the ~1e-17 Ω round-off threshold the solve still returns the `r → 0` limit `P/voc` (negative for a −100 W discharge), never a spurious 0.0 A. |
| `step_soc_holds_state_on_non_finite_inputs` | `power/electrical/battery.rs` (`to_bits` tolerance 0): a NaN / ±inf current or dt sample into `step_soc` returns the SoC unchanged bit-exactly (cell AND pack) — the guard prevents the NaN-eating `max(0.0)` clamp from silently slamming SoC to 0.0 (an instant phantom full discharge) or an infinite delta from pinning it at 1.0. |
| `infeasible_discharge_saturates_at_max_power_current` | `power/electrical/battery.rs` (`to_bits` tolerance 0): a discharge request beyond the maximum deliverable terminal power `voc²/(4R)` saturates DETERMINISTICALLY at the maximum-power current `−voc/(2R)` bit-exactly — no error (the P2 EPS shed logic owns deficit handling). |
| `voc_table_interpolation_and_validation` | `power/electrical/battery.rs`: `VocSocTable` — exact node hits return stored values BIT-exactly, a segment midpoint matches the hand-computed linear form within 1e-15 absolute, out-of-range queries clamp to the endpoint values; every rejection names the field (fewer than 2 points, non-increasing SoC, first node not exactly 0.0, last not exactly 1.0, a strictly decreasing Voc pair, non-finite and non-positive Voc); a flat (tied) Voc segment is ACCEPTED — the constant-voltage idealization the closed-form oracles use. |
| `pack_scaling_matches_equivalent_cell` | `power/electrical/battery.rs` (`to_bits` tolerance 0 on Voc/capacity, 1e-15 on resistance, 1e-12 relative on the march): the uniform-pack scaling — pack Voc `= series ·` cell Voc and pack capacity `= parallel ·` cell capacity bit-exactly, pack resistance `= r·series/parallel` within 1e-15; a 50-step constant-power discharge march through the 4s3p pack tracks an equivalent PRE-scaled single cell within 1e-12 relative SoC at every step (clamp never engaged — non-degenerate). |
| `step_soc_clamps_to_physical_bounds` | `power/electrical/battery.rs` (exact): the frozen `min(max(sum, 0.0), 1.0)` ASSIGNMENT clamp pins an overcharge march at exactly 1.0 and an overdischarge march at exactly 0.0 (cell AND pack — the physical [0, 1] bounds, NOT the DoD floor, which stays single-homed in `BatterySpec::floor_wh` for P2); constructor rejections for negative `r_int_ohm`, zero `capacity_ah`, out-of-domain coulombic efficiency (0.0 and 1.5), and zero pack counts. |
| `battery_math_is_bit_deterministic` | `power/electrical/battery.rs` (determinism, `to_bits` tolerance 0): replaying the 100-step constant-power discharge march gives a bit-identical SoC trajectory — no RNG anywhere in the battery math. |
| `thermal_exponential_step_matches_closed_form_1e_minus_12` | MILESTONE KEY TEST (integration, `power_electrical_thermal_p1.rs`, plan oracle: thermal exponential step vs closed form — 1e-12 relative): one EXACT exponential ZOH step from 250 K over 60 s matches the independently recomputed closed form `T_eq + (T0 − T_eq)·exp(−dt/tau)` within 1e-12 relative, with `T_eq` and `tau` ALSO recomputed test-side from the documented frozen formulas (`tau` from the exact quartic factorization at the step-START temperature) using the public `STEFAN_BOLTZMANN_W_M2_K4` constant; the step PHYSICS is pinned independently by the RK4 rows below. |
| `eclipse_cooling_march_tracks_quartic_rk4_reference` | INDEPENDENT PHYSICS ORACLE (`power_electrical_thermal_p1.rs`, 1e-2 relative per step): a 35-step 60 s eclipse-cooling march (zero flux, 3 K sink) from the sunlit equilibrium tracks a 200-substep-per-step classical RK4 integration of the quartic ODE — which shares NO expression with the implementation — at every step, and cools by more than 100 K overall (a target-equilibrium tau linearization cools 0.0009 K in 35 min, five orders of magnitude wrong). |
| `single_step_matches_quartic_rk4_within_linearization_error` | `power_electrical_thermal_p1.rs` (5e-3 relative): one 60 s ZOH step from 100 / 250 / 400 K and the sunlit equilibrium, under full sun AND in eclipse, stays within 5e-3 relative of the 2000-substep RK4 quartic reference (the tau-frozen-within-step error bound; a target-equilibrium tau is off by 2.5e-2 or more on the eclipse cases); heating from 0 K works and lands within 5e-2. |
| `equilibrium_is_a_fixed_point` | `power_electrical_thermal_p1.rs` (`to_bits` tolerance 0): stepping from the model's own equilibrium returns it BIT-exactly for dt 0 / 1 / 60 / 3600 / 86400 s — the difference term is exactly 0.0, so equilibrium is a true fixed point of the exact update. |
| `march_converges_monotonically_to_equilibrium` | `power_electrical_thermal_p1.rs`: from T0 below AND above `T_eq` the march approaches equilibrium monotonically — the sign of `(T − T_eq)` never flips, its magnitude strictly decreases every step (until the floating-point fixed point), and the march lands within 1e-9 K of `T_eq`. |
| `zero_flux_equilibrium_is_sink_temperature` | `power_electrical_thermal_p1.rs` (1e-12 relative / exact): zero flux gives the sink temperature back through the quartic-root round trip within 1e-12 relative; the fully degenerate deep-space case (sink 0.0, flux 0.0) gives equilibrium exactly 0.0, an INFINITE time constant ONLY at the true no-relaxation point (plate already at 0 K, held bit-exactly), while a HOT 250 K plate over the deep-space sink COOLS with a finite positive tau and tracks the RK4 quartic reference within 2e-3 relative (the eclipse-cooling infinite-hold regression pin). |
| `fail_soft_inputs` | `power_electrical_thermal_p1.rs` (fail-soft hot-path contract, `to_bits` tolerance 0): negative / NaN / ±inf flux each fail-soft to the sink-only equilibrium bit-exactly; a NaN temperature passes through the step guard unchanged; and no method returns NaN for any finite non-negative input over a flux × temperature × dt sweep. |
| `time_constant_matches_hand_formula` | `power_electrical_thermal_p1.rs` (1e-12 relative): the exact-factorization time constant `C / (eps_eff·sigma·(t + T_eq)·(t² + T_eq²))` is positive and finite, reduces at `t == T_eq` to the classical equilibrium linearization `C / (4·eps_eff·sigma·T_eq³)` within 1e-12 relative, and matches the hand-computed factorized form away from equilibrium (250 K) within 1e-12 relative. |
| `validation_rejections` | `power_electrical_thermal_p1.rs`: every constructor rejection names the field — absorptivity 0.0 / 1.5 / NaN (the shared (0, 1] fraction rule through the now-`pub(crate)` `mission/power.rs` helper), `emissivity_effective` 0.0 / 2.5 (the two-sided (0, 2] window), a negative sink temperature, a zero heat capacity; the boundary values absorptivity 1.0, emissivity 2.0, sink 0.0 all construct and echo through the getters. |
| `thermal_step_is_bit_deterministic` | `power_electrical_thermal_p1.rs` (determinism, `to_bits` tolerance 0): replaying the 100-step thermal march gives a bit-identical temperature trajectory — no RNG anywhere in the thermal model. |

## EPS Topology and Bus Solve (P2) Native Cases

These cases validate milestone P2 of the power master plan: the EPS
topology dispatch and per-step bus solve of the `Electrical` fidelity
tier in the three source files `native/core/src/power/eps/taper.rs`
(linear charge taper, step charge headroom, charge/shunt split),
`native/core/src/power/eps/det.rs` (the frozen DirectEnergyTransfer
bus operating-point solve — exact battery quadratic seed, the
step-(g2) array-Voc overshoot node solve, and ONE array
re-evaluation at the final bus voltage), and
`native/core/src/power/eps/solve.rs` (the closed `EpsTopology` enum,
the validated `EpsModel`, the FROZEN step order including the
step-6b discharge-feasibility brownout guard, and `EpsStepResult`
with the convention-3 balance identity). They run as
the three separate-crate public-API integration files
`native/core/tests/power_eps_taper_p2.rs`,
`native/core/tests/power_eps_det_p2.rs`, and
`native/core/tests/power_eps_solve_p2.rs`, reproduced via
`cargo test -p native-core --test power_eps_taper_p2`,
`cargo test -p native-core --test power_eps_det_p2`, and
`cargo test -p native-core --test power_eps_solve_p2`. P2 adds no
`validation/cases/*.yml` case ids and no baselines, so the python
documentation guard
(`python/tests/validation/test_validation_documentation.py`) is
unaffected. The `EnergyBalance` tier is untouched: the three P0
bit-identity lock files stay byte-unchanged.

| Case | What It Validates |
| --- | --- |
| `taper_charge_power_monotonically_decreasing_in_band` | MILESTONE KEY TEST (integration, `power_eps_taper_p2.rs`, plan oracle: charge power monotonically decreasing in the taper band — property test over a seeded-free deterministic sweep): fixed 100 W net into a huge-capacity zero-resistance flat pack (the headroom cap never binds) at 64 evenly spaced SoC values strictly inside (0.8, 1.0) — the `apply_charge` battery power is STRICTLY decreasing along the sweep, the shunt power strictly increasing, and the split bit-conserves the 100 W net at every point (`to_bits` tolerance 0). |
| `taper_never_overshoots_soc_one_property` | MILESTONE KEY TEST (integration, `power_eps_taper_p2.rs`, plan oracle: taper — SoC never exceeds 1, property test over a seeded-free deterministic sweep): a deterministic grid sweep (NO RNG) over SoC × step size × net power × internal resistance × coulombic efficiency — for every combination, stepping the pack by the current that delivers the split battery power never carries SoC above `1.0 + 1e-12`, and the split bit-conserves the net (`to_bits` tolerance 0). |
| `taper_factor_boundaries_are_exact` | `power/eps/taper.rs` (`to_bits` tolerance 0): the taper-band boundaries are bit-exact — exactly `1.0` strictly below and exactly AT `soc_taper_start`, exactly `0.0` at SoC `1.0` and above (including +inf); a NaN SoC clamps fail-soft to `0.0` (the frozen assignment clamp, never propagated) and returns exactly `1.0`. |
| `taper_factor_matches_linear_closed_form_in_band` | `power/eps/taper.rs` (`to_bits` tolerance 0): the in-band factor bit-equals the frozen linear closed form `(1 − s) / (1 − soc_taper_start)` recomputed test-side at four in-band SoC values — the same frozen expression. |
| `charge_headroom_closed_form_zero_resistance` | `power/eps/taper.rs` (1e-12 relative; 1e-12 absolute on SoC): flat 32 V table, r = 0, 4 Ah, unit efficiency — the headroom power at SoC 0.75 over 450 s equals the closed form `32 · 0.25 · 4 · 3600 / 450` (1e-12 relative); the quadratic-solve current for that power recovers the headroom current (1e-12 relative); and one coulomb-counting step at that current lands SoC at exactly 1.0 within 1e-12 absolute. |
| `apply_charge_fail_soft_on_nonfinite_or_negative_net` | `power/eps/taper.rs` (fail-soft hot-path contract, `to_bits` tolerance 0): NaN, negative, and negative-infinity net power each give exactly `0.0` battery power and exactly `0.0` shunt power — never a panic, never NaN in the outputs. |
| `headroom_is_infinite_for_nonpositive_dt` | `power/eps/taper.rs` (exact): `dt_s` of 0.0, −1.0, and NaN each give a +infinite headroom current AND power (the cap is disabled), and `apply_charge` then returns exactly the taper power as the battery power (`to_bits` tolerance 0 — the `min` picks the taper branch). |
| `taper_math_is_bit_deterministic` | `power/eps/taper.rs` (determinism, `to_bits` tolerance 0): two identical 100-point `apply_charge` sweeps produce bit-identical `ChargeSplit` sequences — no RNG anywhere in the taper math. |
| `det_operating_point_lies_on_iv_curve` | MILESTONE KEY TEST (integration, `power_eps_det_p2.rs`, plan oracle: DET operating point lies on the IV curve — 1e-9): over a deterministic irradiance × temperature × load × SoC sweep, the oracle is INDEPENDENT of the production code path — the expected bus voltage is rebuilt test-side from the frozen seed chain plus the step-(g) closed form (the grid provably stays out of the overshoot branch, asserted as a setup precondition), the returned `bus_v` must match it within 1e-12 relative, the returned `array_i_a` must match `current_a` at the TEST-SIDE voltage within 1e-9 A, and `array_p_w` equals the `bus_v · array_i_a` product within 1e-12 relative. A garbage `bus_v` from the solve fails this test (it is NOT a replay of the production call against itself). |
| `det_seed_overshoot_recovers_node_intersection` | `power/eps/det.rs` step-(g2) overshoot guard (1e-9 relative vs an INDEPENDENT 200-halving test-side bisection of the node KCL residual, plus `to_bits` replay): a strong 12s × 100p array against a stiff flat 28 V / 0.2 Ω pack in full sun drives the frozen seed chain past the array Voc (asserted as a setup precondition — the unguarded candidate is ~35 V vs the ~32.3 V array Voc); the returned bus voltage lies strictly inside `(pack Voc, array Voc)`, matches the bisection root within 1e-9 relative, closes the node KCL within 1e-6 A, keeps the array conducting with a charging surplus (never a spurious full-sun zero-array/discharge point), stays on the IV curve within 1e-9 A, and replays bit-identically through the overshoot branch. |
| `det_bus_voltage_matches_half_sum_closed_form` | `power/eps/det.rs` (1e-12 relative): the bus voltage matches the documented step-(g) closed form `(voc + sqrt(voc² + 4·r·p_bat0)) / 2` with the seed chain recomputed test-side, for a charging case (full sun, light load — bus strictly above the pack Voc) and a discharging case (eclipse, heavy load — bus sags strictly below the pack Voc). |
| `det_zero_irradiance_discharge_sags_below_voc` | `power/eps/det.rs` (exact / 1e-12 relative): zero irradiance gives exactly 0 A and 0 W from the array (fail-soft); with a positive load the bus sags strictly below the pack Voc and matches the closed form within 1e-12 relative; with zero load too, the zero-current seed is exact and the bus voltage bit-equals the pack Voc. |
| `det_one_iteration_close_to_converged_fixed_point` | DOCUMENTED APPROXIMATION BOUND (`power_eps_det_p2.rs`, 1e-4 relative asserted, ~9.4e-6 measured — the plan DET risk note "deterministic, bounded in tests"): the frozen ONE-iteration solve stays within 1e-4 relative of a fully converged test-side fixed point (50 iterations from the same Voc seed) in BOTH bus voltage and array power, on the reference configuration at full sun with a 30 W load; the bound was TIGHTENED from the plan's 2% ceiling after measurement (the error is second-order — array-current slope times pack resistance). |
| `det_saturated_discharge_is_deterministic` | `power/eps/det.rs` (1e-12 relative + `to_bits` tolerance 0): a load driving the provisional battery power below the maximum deliverable `−voc²/(4r)` makes the exact quadratic saturate at the maximum-power current, so the bus voltage equals `voc / 2` within 1e-12 relative; every output stays finite; and the call-to-call replay is bit-identical. |
| `det_fail_soft_nonfinite_inputs` | `power/eps/det.rs` (fail-soft hot-path contract, `to_bits` tolerance 0): NaN irradiance, NaN temperature, NaN and negative load, and NaN SoC never panic and never leak NaN into any output field; a NaN load is bit-identical to the explicit-zero-load call, and a NaN SoC is bit-identical to the explicit SoC-0 call (the frozen assignment clamp). |
| `det_is_bit_deterministic` | `power/eps/det.rs` (determinism, `to_bits` tolerance 0): two identical sweeps over the IV-curve-case grid produce bit-identical `DetOperatingPoint` sequences — the frozen no-RNG replay invariant. |
| `eps_step_balance_identity_property` | MILESTONE KEY TEST (integration, `power_eps_solve_p2.rs`, plan oracle: power-balance identity every step — 1e-12 relative): over a seeded-free deterministic nested-loop sweep (NO RNG) of both topologies × harness efficiency × irradiance × load × SoC (including the floor exactly and floor + 1e-6) × step size, EVERY step result satisfies the frozen convention-3 identity `array_p_w = load_p_w + battery_p_w + shunt_p_w + loss_p_w` within 1e-12 relative (discharge as negative charge), shunt and loss are non-negative, and the shed flag equals the AT-OR-BELOW-floor step-START rule exactly (every sweep load is below the pack's deliverable power, so the step-6b brownout guard — covered by `infeasible_discharge_sheds_load_and_keeps_telemetry_consistent` — never fires here). |
| `ppt_output_equals_mpp_times_efficiency_exactly` | MILESTONE KEY TEST (integration, `power_eps_solve_p2.rs`, plan oracle: PPT output = MPP·η exactly — `to_bits` tolerance 0): across irradiance × temperature conditions the step's `array_p_w` bit-equals `array.mpp(g, t).p_w · mppt_efficiency` — the step-5 source solve is one SINGLE multiplication of the MPP power. |
| `shed_onset_epoch_matches_closed_form` | MILESTONE KEY TEST (integration, `power_eps_solve_p2.rs`, plan oracle: constructed under-power case — shed onset epoch closed form): an all-dyadic under-power march (flat 32 V, 0 Ω, 4 Ah pack; PPT at zero irradiance; 32 W load; 450 s steps from SoC 1.0) — battery power exactly −32 W, current exactly −1 A, per-step SoC drop exactly the dyadic 0.03125 (`to_bits`-exact); with floor 0.5 shed first fires at step index 16 (SoC exactly AT the floor — locks the at-or-below rule) so the onset epoch is exactly `t0 + 16 · 450`; the non-integral variant with floor 0.49 clamps the crossing step's `soc_next` bit-exactly to the floor and first sheds at index 17 = ceil((1 − 0.49) / 0.03125); after onset with zero irradiance the march is stationary (loads zeroed, battery power exactly 0, SoC pinned). |
| `det_step_operating_point_on_curve` | `power/eps/solve.rs` (1e-9 + the 1e-12 relative balance identity): DET through the step surface — for a sunlit-charge and an eclipse-discharge case the reported `array_p_w` matches `bus_v · current_a(bus_v, g, t)` within 1e-9 and the balance identity holds. |
| `shed_zeroes_loads_but_allows_charging` | `power/eps/solve.rs` (`to_bits` tolerance 0 + the 1e-12 relative balance identity): at SoC exactly the floor under full sun with a 50 W demand — shed is true (at-or-below), the served load and the harness loss are exactly `0.0`, the battery power is strictly positive (recovery keeps charging while shed), and the next SoC is strictly above the floor. |
| `soc_next_clamps_to_floor_and_one` | `power/eps/solve.rs` (`to_bits` tolerance 0 / 1e-12): a floor-crossing discharge returns `soc_next` bit-equal to the floor (the EPS-level `[soc_floor, 1]` assignment clamp mirroring `battery_step_wh`); a large charge step near full SoC is bound bit-exactly by the coulomb-headroom cap (the cap demonstrably binds below the taper power) and lands `soc_next` at most 1.0 and within 1e-12 of 1.0; the balance identity (1e-12 relative) holds. |
| `taper_band_charge_power_monotonic_through_step_surface` | `power/eps/solve.rs` (the 1e-12 relative balance identity at every step): marching SoC upward through (0.8, 1.0) under constant sunlit conditions for 200 steps — the per-step battery charge power is non-increasing, the shunt power non-decreasing, and SoC never exceeds 1.0. |
| `eps_model_validation_rejects_out_of_domain` | `power/eps/solve.rs`: every `EpsModel` rejection is a `Validation` error naming the field — harness efficiency 0.0/1.5/NaN and MPPT efficiency 0.0/2.0/NaN (both through the shared (0, 1] fraction single home `validate_fraction_in_unit_interval`), `soc_taper_start` and `soc_floor` 1.0/negative/NaN (each must be finite, in [0, 1), strictly below 1); the closed boundary values (efficiencies exactly 1.0, taper start and floor exactly 0.0) all construct and echo through the getters. |
| `eps_step_fail_soft_nonfinite_inputs` | `power/eps/solve.rs` (fail-soft hot-path contract, `to_bits` tolerance 0): a NaN load, NaN SoC, NaN dt, or negative dt through BOTH topologies never panics and never leaks NaN into any result field; a NaN or negative dt keeps `soc_next` bit-equal to the (clamped) start SoC (the step-9 guard — never a silent NaN discharge). |
| `eps_step_is_bit_deterministic` | `power/eps/solve.rs` (determinism, `to_bits` tolerance 0): replaying a 200-step eclipse-cycle square-wave march (irradiance alternating 0 and 1361 W/m² every 25 steps) twice yields bit-identical results in every f64 field and identical shed flags — the frozen no-RNG replay invariant. |
| `infeasible_discharge_sheds_load_and_keeps_telemetry_consistent` | `power/eps/solve.rs` step-6b brownout guard (`to_bits` tolerance 0 on the shed bookkeeping, 1e-9 relative on the feasible-control triple, plus the 1e-12 relative balance identity): a discharge demand past the pack's maximum deliverable terminal power `voc²/(4r)` must SHED (never book fictitious load service) — covered for both topologies in eclipse on the reference 7s2p pack (max ~3765 W vs a 4000 W demand, telemetry pinned at exactly zero power/current with `bus_v` bit-equal to the pack Voc and SoC pinned) and on a stiff flat 28 V / 0.2 Ω pack (max 980 W vs 1200 W); a sunlit DET brownout re-solves the source with zero bus load and books the unloaded array as CHARGE (SoC recovers); the control case — a heavy but feasible 3000 W eclipse discharge — is served in full with `bus_v · battery_i_a` reconstructing the booked battery power within 1e-9 relative. |
| `det_step_seed_overshoot_charges_in_full_sun` | `power/eps/solve.rs` through-the-step lock of the det.rs step-(g2) overshoot guard (sign/ordering assertions plus the 1e-12 relative balance identity): the strong-array/stiff-pack full-sun configuration must produce a served load, a strictly positive array power exceeding the load, a CHARGING battery (positive power and current), a rising SoC, and a bus voltage strictly between the pack Voc and the array Voc — never the zero-array/battery-discharge/SoC-drain lock-in of the unguarded one-iteration solve. |
| `eps_p2_reexports_reachable` | `power/eps/mod.rs` re-export lock (the `c7_reexports_reachable` idiom): identity fn-pointer coercions prove the `power::` root, the `power::eps::` module, and the deep `power::eps::solve` / `power::eps::taper` / `power::eps::det` homes all name the SAME types (`EpsTopology`, `EpsModel`, `EpsStepInput`, `EpsStepResult`, `ChargeSplit`, `DetOperatingPoint`), and the P2 free functions are callable at the `power::` root. |

## Spec Surface and Tier Plumbing (P3) Native Cases

These cases validate milestone P3 of the power master plan, which froze
the mission-layer validated spec surface and the fidelity-tier
plumbing: the spec home promoted to the directory module
`native/core/src/mission/power/` (`mod.rs` byte-verbatim from the old
`mission/power.rs`, plus the new submodules `solar.rs`, `battery.rs`,
`eps.rs`, all re-exported at the `mission::power` root); the new
component specs `SolarCellSpec` / `ArrayCircuitSpec` /
`ArrayThermalSpec` / `BatteryCellSpec` / `BatteryPackSpec` / `EpsSpec`
and the `ElectricalPowerSpec` aggregate; the closed
`PowerModelFidelity { EnergyBalance, Electrical }` tier enum (frozen
convention 5) with the extended `PowerSubsystem`
(`fidelity`/`electrical`/`initial_soc` + the re-validating
`with_fidelity`/`with_electrical`/`with_initial_soc` builders); the
P1/P2 validation-message single-homing into the mission submodules; the
`EpsTopology` relocation to `mission/power/eps.rs` (with the
`power/eps/solve.rs` re-export keeping every pre-P3 path); the
spec-to-model lowerings (`SolarCellModel::from_spec`,
`ArrayCircuit::from_spec`, `SolarArrayModel::from_specs`,
`FlatPlateThermalModel::from_spec`, `BatteryCellModel::from_spec`,
`BatteryPackModel::from_spec`, `EpsModel::from_spec` — the single
SoC-floor derivation from the new `BatterySpec::soc_floor`); and the
comms consumption seam (validation rule (a3):
`mission::power::resolve_power_subsystem` precedence — the explicit
request field wins, the `Spacecraft.power` fallback is adopted ONLY
for gate-eligible ground-downlink requests — plus the
`PowerSubsystem::initial_battery_wh` →
`PowerFlowInput.initial_battery_wh` initial-SoC plumbing, closing the
start-full deferral). The five suites run as the separate-crate
public-API integration files reproduced via
`cargo test -p native-core --test power_specs_solar_p3 --test power_specs_battery_p3 --test power_specs_eps_p3 --test power_subsystem_p3 --test power_precedence_p3`.
The PRIMARY P3
regression oracle is the three bit-frozen goldens —
`native/core/tests/comms_power_c7.rs`,
`native/core/tests/comms_network_power_n4.rs`, and
`native/core/tests/comms_golden_c10.rs` — passing UNCHANGED (the
legacy defaults `fidelity = EnergyBalance`, `electrical = None`,
`initial_soc = 1.0` map bit-identically onto the frozen C7 math). P3
adds no `validation/cases/*.yml` case ids and no baselines, so the
python documentation guard
(`python/tests/validation/test_validation_documentation.py`) is
unaffected.

| Case | What It Validates |
| --- | --- |
| `solar_cell_spec_getters_echo_reference_inputs_exactly` | `power_specs_solar_p3.rs` (exact equality): the eight `SolarCellSpec` getters echo the reference triple-junction datasheet constructor arguments exactly (V, A, W/m², K, A/K, V/K). |
| `array_circuit_spec_getters_echo_inputs_exactly` | `power_specs_solar_p3.rs` (exact): `ArrayCircuitSpec` getters echo the 20 × 8 counts. |
| `array_thermal_spec_getters_echo_inputs_exactly` | `power_specs_solar_p3.rs` (exact): the four `ArrayThermalSpec` getters echo the constructor arguments. |
| `solar_cell_spec_rejects_nonpositive_and_nan_reference_parameters` | `power_specs_solar_p3.rs` (message-substring rejection): each of the six finite-strictly-positive reference parameters (`voc_v`, `isc_a`, `vmp_v`, `imp_a`, `g_ref_w_m2`, `t_ref_k`) is rejected at 0.0 AND at NaN with a `Validation` error naming the field — at the SPEC boundary, through the `mission/power/solar.rs` single home shared with the P1 model. |
| `solar_cell_spec_rejects_vmp_equal_to_voc` | `power_specs_solar_p3.rs` (message-substring rejection): `vmp_v == voc_v` violates the strictly-less rule and rejects naming `vmp_v`. |
| `solar_cell_spec_rejects_imp_equal_to_isc` | `power_specs_solar_p3.rs` (message-substring rejection): `imp_a == isc_a` violates the strictly-less rule and rejects naming `imp_a`. |
| `solar_cell_spec_rejects_non_finite_temperature_coefficients` | `power_specs_solar_p3.rs` (message-substring rejection): NaN / +inf / −inf `alpha_isc_a_per_k` and `beta_voc_v_per_k` each reject naming the coefficient. |
| `solar_cell_spec_rejects_fill_factor_violation` | `power_specs_solar_p3.rs` (message-substring rejection): a datasheet with `vmp/voc + imp/isc <= 1` is rejected AT THE SPEC LEVEL as inconsistent with the simplified explicit IV model ("model fill-factor condition") — the shared single home carries the model-consistency check, not just the P1 model constructor. |
| `solar_cell_spec_accepts_negative_temperature_coefficients` | `power_specs_solar_p3.rs` (boundary accept, exact echo): negative alpha AND beta are physical and accepted — any finite sign passes. |
| `array_circuit_spec_rejects_zero_counts_and_accepts_one_by_one` | `power_specs_solar_p3.rs` (message-substring rejection + boundary accept): `cells_per_string = 0` and `strings = 0` each reject naming the field; the minimal 1 × 1 circuit is accepted. |
| `array_thermal_spec_rule_sweep` | `power_specs_solar_p3.rs` (message-substring rejection + boundary accepts): absorptivity 0.0/1.5 rejected (the (0, 1] fraction home); `emissivity_effective` 0.0/2.5 rejected with the two-sided boundary 2.0 ACCEPTED; negative `sink_temperature_k` rejected with the deep-space boundary 0.0 ACCEPTED; zero `areal_heat_capacity_j_per_m2_k` rejected. |
| `solar_cell_from_spec_is_bit_identical_to_direct_datasheet_build` | `power_specs_solar_p3.rs` (`to_bits` tolerance 0): `SolarCellModel::from_spec` carries bit-identical fitted `c1`/`c2` and a bit-identical reference-condition MPP triple versus `SolarCellModel::new` on the directly built datasheet. |
| `solar_array_from_specs_current_is_bit_identical_to_direct_build` | `power_specs_solar_p3.rs` (`to_bits` tolerance 0): `SolarArrayModel::from_specs` (composing the two lowerings) produces bit-identical array current to the directly built 20 × 8 array at short-circuit, mid-curve, and near-Voc terminal voltages. |
| `flat_plate_thermal_from_spec_step_is_bit_identical_to_direct_build` | `power_specs_solar_p3.rs` (`to_bits` tolerance 0): `FlatPlateThermalModel::from_spec` steps temperature bit-identically to the directly built model. |
| `repeated_from_spec_builds_are_bit_identical` | `power_specs_solar_p3.rs` (determinism, `to_bits` tolerance 0): two lowerings of the same cell/thermal specs carry bit-identical fit constants, MPP triples, and thermal steps — no RNG anywhere in the lowering. |
| `p3_cell_spec_happy_path_getters_echo_exactly` | `power_specs_battery_p3.rs` (`to_bits` tolerance 0): the four `BatteryCellSpec` getters echo the reference voc curve, `r_int_ohm`, `capacity_ah`, and coulombic efficiency bit-exactly. |
| `p3_cell_spec_none_efficiency_defaults_to_exactly_one` | `power_specs_battery_p3.rs` (`to_bits` tolerance 0): a `None` coulombic efficiency resolves to exactly `1.0` before storage (the ideal default). |
| `p3_cell_spec_voc_curve_rule_sweep` | `power_specs_battery_p3.rs` (message-substring rejection + boundary accept): the single-homed voc-curve rules at the SPEC boundary — fewer than 2 points, NaN soc, voc 0.0 and negative, first soc not exactly 0.0, last soc not exactly 1.0, a duplicate (non-strictly-increasing) soc node, and a strictly decreasing voc pair each reject naming the rule; a flat tied-voc table is ACCEPTED (the constant-voltage idealization). |
| `p3_cell_spec_scalar_windows` | `power_specs_battery_p3.rs` (message-substring rejection + boundary accepts): negative `r_int_ohm` rejected with 0.0 ACCEPTED (the lossless round-trip oracle needs it); zero and NaN `capacity_ah` rejected; coulombic efficiency 0.0 and 1.5 rejected with exactly 1.0 ACCEPTED. |
| `p3_pack_spec_count_windows_and_getters` | `power_specs_battery_p3.rs` (message-substring rejection + boundary accept): `series = 0` and `parallel = 0` each reject naming the field; 1s1p and 8s2p packs construct and echo. |
| `p3_cell_from_spec_bit_identical_to_direct_model` | `power_specs_battery_p3.rs` (`to_bits` tolerance 0): `BatteryCellModel::from_spec` is bit-identical to the direct `VocSocTable` + `BatteryCellModel::new` build — `voc_v_at` over a node/interior/clamped SoC sweep, `terminal_voltage_v`, and `delta_soc`. |
| `p3_pack_from_spec_bit_identical_to_direct_pack` | `power_specs_battery_p3.rs` (`to_bits` tolerance 0): `BatteryPackModel::from_spec` on a 4s2p pack is bit-identical to the direct build — counts, `capacity_ah`, `r_int_ohm`, and `voc_v_at`. |
| `p3_from_spec_lowering_is_deterministic` | `power_specs_battery_p3.rs` (determinism, `to_bits` tolerance 0): repeated cell and pack lowerings of the same specs are bit-identical across the SoC sweep, `delta_soc`, and the pack scalars — no RNG anywhere. |
| `eps_spec_happy_path_getters_echo` | `power_specs_eps_p3.rs` (`to_bits` tolerance 0 + boundary accepts): `EpsSpec` getters echo for BOTH topologies; the closed boundaries `harness_efficiency` exactly 1.0 and `soc_taper_start` exactly 0.0 construct. |
| `eps_spec_rejections_name_the_field` | `power_specs_eps_p3.rs` (message-substring rejection): `harness_efficiency` 0.0/1.5/NaN, `mppt_efficiency` 0.0/1.5 (through the `PeakPowerTracking` variant), and `soc_taper_start` −0.1/exactly 1.0/NaN each reject naming the field (the taper window is at least 0 and STRICTLY below 1). |
| `eps_model_from_spec_derives_soc_floor_from_battery` | `power_specs_eps_p3.rs` (`to_bits` tolerance 0): `EpsModel::from_spec` echoes the spec's topology/harness/taper and derives the SoC floor bit-equal to BOTH the recomputed `1.0 − depth_of_discharge_limit` and `battery.soc_floor()` — the single derivation point (frozen convention 2). |
| `eps_model_from_spec_full_dod_gives_zero_floor` | `power_specs_eps_p3.rs` (`to_bits` tolerance 0): a DoD limit of exactly 1.0 lowers to a floor of exactly 0.0 (1.0 − 1.0 is exact) through both `EpsModel::from_spec` and `BatterySpec::soc_floor`. |
| `eps_spec_and_model_share_one_validation_home` | `power_specs_eps_p3.rs` (byte-identical message equality): an invalid harness efficiency, taper start, or MPPT efficiency fails with the SAME message text through `EpsSpec::new` and `EpsModel::new` — proving both constructors call the single-homed helpers in `mission/power/eps.rs` (the P1/P2 message single-homing refactor is observable, not just asserted). |
| `eps_topology_paths_are_one_type` | `power_specs_eps_p3.rs` (compile-time identity fn-pointer coercions, the `power_domain_p0.rs` idiom): the relocated `EpsTopology` is ONE type at `mission::power::EpsTopology` and at every pre-P3 path — `power::EpsTopology`, `power::eps::EpsTopology`, `power::eps::solve::EpsTopology` (the `pub use` re-export in `power/eps/solve.rs`). |
| `soc_floor_is_one_minus_dod_limit` | `power_specs_eps_p3.rs` (`to_bits` tolerance 0): `BatterySpec::soc_floor` bit-equals `1.0 − depth_of_discharge_limit` — the SoC twin of `floor_wh`, single-homed on `BatterySpec` (frozen convention 2). |
| `legacy_constructor_maps_onto_bit_frozen_legacy_math` | `power_subsystem_p3.rs` (`to_bits` tolerance 0): the legacy `PowerSubsystem::new` defaults map onto the bit-frozen C7 tier — `fidelity = EnergyBalance`, `electrical = None`, `initial_soc` bit-equal to 1.0, and `initial_battery_wh()` bit-equal to `capacity_wh()` (the frozen start-full state). |
| `with_initial_soc_converts_to_wh_through_the_single_home` | `power_subsystem_p3.rs` (`to_bits` tolerance 0): `with_initial_soc(0.5)` on a 128 Wh battery gives `initial_battery_wh()` bit-equal to 64.0 — the soc-to-Wh conversion single home `initial_soc · capacity_wh` on a dyadic-exact product. |
| `initial_soc_boundaries_accept_floor_and_one_exactly` | `power_subsystem_p3.rs` (boundary accepts, exact): `initial_soc` at the DoD floor (0.2 for DoD 0.8, and exactly the `soc_floor()` getter value) and at exactly 1.0 are ACCEPTED — both window boundaries close. |
| `initial_soc_below_floor_rejected_naming_field_value_and_floor` | `power_subsystem_p3.rs` (message-substring rejection): an `initial_soc` below the battery's SoC floor rejects naming the field, the offending value, and the floor bound. |
| `initial_soc_above_one_and_nan_rejected` | `power_subsystem_p3.rs` (message-substring rejection): `initial_soc` 1.5 and NaN each reject naming the field. |
| `electrical_fidelity_without_electrical_spec_rejected_naming_both_fields` | `power_subsystem_p3.rs` (message-substring rejection): `with_fidelity(Electrical)` on a subsystem with no `ElectricalPowerSpec` rejects naming both `fidelity` and `electrical` — the tier requires the block. |
| `with_electrical_selects_the_electrical_tier` | `power_subsystem_p3.rs` (exact): `with_electrical` attaches the spec AND switches the tier to `Electrical` (the plan's Electrical-is-default-for-new-specs rule), and the aggregate re-validates Ok. |
| `energy_balance_with_electrical_retained_is_legal` | `power_subsystem_p3.rs` (accept, exact): the documented legal combination — an explicit `with_fidelity(EnergyBalance)` downgrade with the `electrical` block RETAINED validates (the data is carried, the tier ignores it). |
| `electrical_fixture_getter_chain_echoes_inputs` | `power_subsystem_p3.rs` (exact): the full `ElectricalPowerSpec` getter chain (`solar_cell`/`array_circuit`/`array_thermal`/`battery_cell`/`battery_pack`/`eps`) echoes every constructor input through the subsystem. |
| `electrical_spec_without_array_thermal_accepted` | `power_subsystem_p3.rs` (accept): an ABSENT `array_thermal` is legal (`ElectricalPowerSpec` with `None` builds and attaches) — the P6 march holds the array at the cell reference temperature `t_ref_k`. |
| `resolve_power_subsystem_precedence_truth_table` | `power_subsystem_p3.rs` (exact truth table): the `mission/power/mod.rs::resolve_power_subsystem` single home — explicit Some wins over spacecraft Some (pinned by WHICH battery capacity comes back), explicit None adopts the spacecraft subsystem, both None gives None, and a spacecraft WITHOUT power gives None. |
| `soc_floor_oracle_and_floor_wh_consistency` | `power_subsystem_p3.rs` (1e-12 relative): DoD 0.8 gives `soc_floor` 0.2 within 1e-12 relative; DoD exactly 1.0 gives exactly 0.0; and `capacity_wh · soc_floor` equals `floor_wh` within 1e-12 relative (the two single homes use different op orders, so bitwise equality is deliberately NOT required). |
| `clone_partial_eq_round_trip_includes_p3_fields` | `power_subsystem_p3.rs` (exact `PartialEq`): clone equality round-trips through the P3 fields, and subsystems differing ONLY in fidelity, ONLY in `initial_soc`, or ONLY in the `electrical` block compare unequal. |
| `explicit_power_wins_over_spacecraft_fallback` | PRECEDENCE KEY TEST (`power_precedence_p3.rs`, `to_bits` tolerance 0): a downlink request carrying explicit subsystem B (128 Wh) while its `spacecraft` owns subsystem A (200 Wh) produces a power telemetry group bit-identical to the same request with B alone — `battery_wh[0]` bit-equals 128 (B ran, not A), the gate demonstrably trips, and the fallback is never consulted. |
| `spacecraft_fallback_matches_explicit_power` | FALLBACK KEY TEST (`power_precedence_p3.rs`, `to_bits` tolerance 0): `power: None` plus a spacecraft owning subsystem A is bit-identical — every channel, window, and summary field — to the same request with EXPLICIT power A: the rule-(a3) adoption feeds the exact same subsystem through the unchanged (f) rules and march. |
| `both_none_is_c6_bit_identical` | `power_precedence_p3.rs` (`to_bits` tolerance 0): `power: None` + `spacecraft: None` (the pre-P3 shape) runs UNGATED with an empty power group, bit-identical to the plain C6 environment (no sun ephemeris, empty body registry); a spacecraft that owns NO power subsystem is equally inert. |
| `uplink_spacecraft_fallback_not_adopted` | `power_precedence_p3.rs` (exact): an UPLINK ground request whose spacecraft owns a power subsystem validates Ok and runs with an EMPTY power group — the eligibility asymmetry: the fallback is intentionally NOT adopted for non-gateable directions (the request runs the exact ungated N1 path, non-vacuously transferring data). |
| `relay_spacecraft_fallback_not_adopted` | `power_precedence_p3.rs` (exact): a RELAY request whose spacecraft owns a power subsystem validates Ok and runs with an EMPTY power group (relay-fed power gating stays a documented deferral). |
| `relay_explicit_power_still_rejects_f2` | `power_precedence_p3.rs` (message-substring rejection): an EXPLICIT power block on a relay request still rejects with the rule-(f2) message — the P3 precedence rule must not soften the loud v1 scope rejections. |
| `uplink_explicit_power_still_rejects_f3` | `power_precedence_p3.rs` (message-substring rejection): an EXPLICIT power block on an uplink request still rejects with the rule-(f3) message, and the `spacecraft` field does not change that. |
| `fallback_subsystem_hits_f4_transmitter_rule` | `power_precedence_p3.rs` (message-substring rejection): a spacecraft-owned subsystem whose `LoadSpec` lacks the ground link's transmitter entry rejects the downlink request with the rule-(f4) message NAMING the transmitter — the (a3) adoption runs BEFORE the (f) rules, which police the RESOLVED subsystem exactly like an explicit one. |
| `initial_soc_starts_the_march` | INITIAL-SoC KEY TEST (`power_precedence_p3.rs`, `to_bits` tolerance 0): a 128 Wh subsystem with `with_initial_soc(0.5)` starts the service march at `battery_wh[0]` bit-equal to 64 (the exact dyadic product), the first 3 steps follow the hand-applied `battery_step_wh` recurrence bit-exactly over the telemetry's own solar/load channels (non-trivial −2 Wh dyadic drains in the total-eclipse fixture), and the DEFAULT subsystem starts bit-exactly at capacity — the frozen pre-P3 behavior. |
| `flow_level_initial_battery_guards` | `power_precedence_p3.rs` (message-substring rejection + `to_bits` boundary accepts): `DataFlowSim::run` rejects a non-finite, below-`floor_wh`, or above-`capacity_wh` `PowerFlowInput::initial_battery_wh` LOUDLY naming the field, the value, and both bounds; exactly-floor and exactly-capacity are ACCEPTED — and the exactly-floor start leaves the first open-window step GATED (the strictly-above-floor gate rule, no special case) while the full start transmits. |
| `determinism_bit_identical_replay` | `power_precedence_p3.rs` (determinism, `to_bits` tolerance 0): two identical powered runs through the SPACECRAFT-FALLBACK path replay bit-identically across every f64 channel, gate flag, gate-event epoch, window field, and summary field — no RNG anywhere in the P3 seam. |
| `explicit_electrical_tier_accepted_p7` | `power_precedence_p3.rs` (RENAMED at P7 from `explicit_electrical_tier_rejected_until_p7`, with the INVERTED meaning; frozen convention 2, `to_bits` tolerance 0): an EXPLICIT `Electrical`-tier subsystem on a ground-downlink request is now ACCEPTED — rule (f1') admits BOTH tiers of the closed enum and the service selects the transmit power model per fidelity tier (frozen convention 5: exhaustive match, never ignored) — and the run populates the P7 electrical channels: the power group is present, `soc` / `bus_v` carry exactly `n` samples, `battery_wh[i] = soc[i] · capacity_wh` bit-exactly at every sample, and `battery_wh[0]` equals the mission single home `initial_battery_wh()` bit-exactly. |
| `adopted_spacecraft_electrical_tier_accepted_p7` | `power_precedence_p3.rs` (RENAMED at P7 from `adopted_spacecraft_electrical_tier_rejected_until_p7`, with the INVERTED meaning): the rule-(a3)-ADOPTED `Spacecraft.power` fallback flows through the same P7 per-tier selection as an explicit block — a spacecraft owning an `Electrical`-tier subsystem makes a `power: None` ground-downlink request run the ELECTRICAL model (populated `soc` / `bus_v`, the adopted subsystem's capacity driving the march start) — never a silent legacy-math run on the wrong tier. |
| `energy_balance_downgrade_with_carried_electrical_validates` | `power_precedence_p3.rs` (accept): an explicit `with_fidelity(EnergyBalance)` downgrade CARRYING the electrical block validates through the comms seam — the TIER, not the block's presence, drives rule (f1'). |
| `node_electrical_tier_rejected_documented_deferral` | `comms_network_service_n4.rs` (RENAMED at P7 from `node_electrical_tier_rejected_until_p7`; message-substring rejection): a per-node `Electrical`-tier subsystem on the network request rejects with the rule-(i1') message naming `nodes[0].power` — the network march runs the bit-frozen `EnergyBalance` tier only; electrical-tier network power is a DOCUMENTED P7 deferral (a planner decision, not a pending upgrade — see the P7 section), and the message tells the caller to downgrade explicitly via `with_fidelity`. |
| `node_initial_soc_lowers_to_march_start_state` | `comms_network_service_n4.rs` (RENAMED at P7 from `node_non_default_initial_soc_rejected_until_p7`, with the INVERTED meaning; `to_bits` tolerance 0): a per-node subsystem with `initial_soc` 0.75 is now ACCEPTED and lowers to the march start state through the mission single home `PowerSubsystem::initial_battery_wh()` — the P7 per-node initial-SoC upgrade; the default (exactly 1.0) stays bit-identical to the frozen pre-P7 start-FULL behavior (see the P7 section row). |
| `node_energy_balance_downgrade_with_carried_electrical_validates` | `comms_network_service_n4.rs` (accept): an `EnergyBalance`-tier node subsystem carrying the electrical block with the default `initial_soc` 1.0 validates at the network boundary — rule (i1') polices the tier and the start state, not the block's presence. |
| `sub_ulp_dod_limit_rejected_soc_floor_stays_below_one` | `mission/power/mod.rs` (message-substring rejection + strict bound): a positive `depth_of_discharge_limit` below half an ulp of 1.0 (1e-17, 5e-17, `f64::MIN_POSITIVE`) rejects at `BatterySpec::validate` naming the field and the exactly-1.0 `soc_floor` rounding; the smallest accepted limit (1e-16) yields a `soc_floor` STRICTLY below 1.0 — every validated battery lowers cleanly through `EpsModel::from_spec` (`validate_soc_window` requires strictly below 1.0). |
| `near_degenerate_fill_factor_validates_but_fails_lowering` | `power_specs_solar_p3.rs` (documented model-consistency deferral, message-substring rejection): a datasheet with fill-factor margin 1e-8 (positive, below the fit ratio's ~8e-8 shortfall at the frozen upper bracket 1e6) passes `SolarCellSpec::new` yet `SolarCellModel::from_spec` rejects LOUDLY with the c2 bracket-sign-change validation error — the gap is documented in `validate_solar_cell_values` and the power.md P3 deferrals list. |
| `power_electrical_array_p1` / `power_electrical_battery_p1` / `power_electrical_thermal_p1` / `power_eps_taper_p2` / `power_eps_det_p2` / `power_eps_solve_p2` (suites, unchanged) | REFACTOR-NEUTRALITY GUARD: the P3 single-homing of the P1/P2 validation rules into the `mission/power/` submodules (`validate_solar_cell_values`, `validate_array_circuit_counts`, `validate_flat_plate_thermal_values`, `validate_voc_soc_points`, `validate_battery_pack_counts`, `validate_eps_topology`, `validate_soc_window`) kept every model-boundary rejection message byte-identical — the P1/P2 suites, which assert on those exact message strings, pass UNCHANGED. |
| `comms_power_c7` / `comms_network_power_n4` / `comms_golden_c10` (goldens, unchanged) | SEAM-NEUTRALITY GUARD (the primary P3 oracle): the consumption-seam rewiring (rule (a3), the `spacecraft` request field, `PowerFlowInput.initial_battery_wh`) leaves the bit-frozen `EnergyBalance` tier untouched — the legacy defaults reproduce the start-full march bit-identically and all three golden lock files pass unchanged. |

## Power Geometry: Panels, Attitude Incidence, Conical Eclipse (P4) Native Cases

These cases validate milestone P4 of the power master plan: the pure
per-sample geometry layer `native/core/src/power/geometry/` — the panel
spec home `panel.rs` (`PanelSpec { name, normal_b, area_m2 }` with the
unit-validated body-frame normal, plus the duplicate-name-rejecting
multi-panel `PanelArraySpec`); the incidence single home `incidence.rs`
(`attitude_incidence`, the frozen-convention-9 formula
`max(0, dot(R(q_bi) · normal_b, sun_dir_inertial))`, and
`lvlh_incidence`, the verbatim bit-identical relocation of the C7
`BodyFixedLvlh` branch that `power/energy.rs::solar_input_w` now
delegates its LVLH incidence sub-step to — `solar_input_w` itself stays
in `power/energy.rs`); the CLOSED attitude-first pointing enum
`pointing.rs` (`PointingSource::{TrueAttitude, AnalyticSunTracking,
AnalyticBodyFixedLvlh}` over the shared `analysis/adcs`
`AttitudeSource` seam, with the frozen no-silent-fallback error
semantics); and the per-sample evaluator `illumination.rs`
(`evaluate_array_illumination` → `ArrayIllumination` with
`sun_range_km`, per-panel incidence, `effective_area_m2`, and the
shadow fraction obtained ONLY through the
`environment/eclipse::shadow_fraction` selector — cylindrical frozen
regression default, conical opt-in via the
`environment/eclipse::conical_shadow_fraction` single home,
central-body occultation only). The three suites run as the
separate-crate public-API integration files
`native/core/tests/power_geometry_panels_p4.rs` /
`power_geometry_incidence_p4.rs` / `power_geometry_eclipse_p4.rs` via
`cargo test -p native-core --test power_geometry_panels_p4`,
`cargo test -p native-core --test power_geometry_incidence_p4`, and
`cargo test -p native-core --test power_geometry_eclipse_p4`. The
delegation-neutrality oracle is the three bit-frozen goldens —
`native/core/tests/comms_power_c7.rs`,
`native/core/tests/comms_network_power_n4.rs`, and
`native/core/tests/comms_golden_c10.rs` — passing UNCHANGED (the
`lvlh_incidence` relocation preserves the float operation order
bit-for-bit). P4 adds no `validation/cases/*.yml` case ids and no
baselines, so the python documentation guard
(`python/tests/validation/test_validation_documentation.py`) is
unaffected.

| Case | What It Validates |
| --- | --- |
| `p4_panel_spec_getters_echo_inputs` | `power_geometry_panels_p4.rs` (exact f64 / `to_bits` echo): the three `PanelSpec` getters echo the constructor inputs bit-exactly; an exactly-unit off-axis normal (`[0.36, 0.48, 0.8]`) and a tiny strictly positive boundary area (1e-6 m²) are accepted. |
| `p4_panel_spec_rejections_name_field_and_bound` | `power_geometry_panels_p4.rs` (message-substring rejection): empty name; zero / negative / NaN / infinite `area_m2`; and non-unit / zero / NaN `normal_b` each reject with a `Validation` error naming the offending field and bound — through the shared `mission::attitude` validator single homes (1e-9 unit tolerance). |
| `p4_panel_array_rejects_empty_and_duplicate_names` | `power_geometry_panels_p4.rs` (message-substring rejection + accept): an empty panel list rejects ("at least one panel"); duplicate panel names reject naming the duplicate (the `LoadSpec` duplicate-transmitter mirror); the member cascade surfaces the member's own field message; a distinct-name multi-panel array builds. |
| `p4_panel_array_total_area_sum_exact` | `power_geometry_panels_p4.rs` (`to_bits` tolerance 0): `total_area_m2` is the plain left-to-right sum, exact on dyadic areas (2.0 + 4.5 + 0.25 = 6.75 bit-exactly); a single-panel array totals that panel's area bit-exactly. |
| `p4_panel_reexports_reachable` | `power_geometry_panels_p4.rs` (compile-time identity fn-pointer coercions, the `p0_power_reexports_identity` idiom): `PanelSpec` and `PanelArraySpec` are ONE type across the deep (`power::geometry::panel::`), geometry-root (`power::geometry::`), and power-root (`power::`) public paths, and both build through the power-root re-export. |
| `p4_sun_tracking_telemetry_incidence_unity` | MILESTONE KEY TEST (`power_geometry_incidence_p4.rs`, 1e-12 absolute): synthetic sun-tracking quaternion telemetry (body +z mapped onto the sun line, plus a per-node inertial spin ABOUT the sun line) drives `PointingSource::TrueAttitude` incidence to identically 1.0 within 1e-12 — at the bit-exact node epochs AND at strictly interior (slerped) epochs, where the geodesic stays inside the spin coset. |
| `p4_off_point_telemetry_incidence_cos30` | MILESTONE KEY TEST (`power_geometry_incidence_p4.rs`, 1e-15 node / 1e-12 midpoint): constant 30°-off-point telemetry gives incidence = cos 30° within 1e-15 absolute at a node epoch (the frozen bit-exact stored-quaternion node-hit contract) and within 1e-12 at the slerped midpoint (slerp of identical unit quaternions renormalizes). |
| `p4_analytic_fallback_bit_identical_to_c7` | MILESTONE KEY TEST (`power_geometry_incidence_p4.rs`, `to_bits` tolerance 0): over a 13-geometry sweep (mixing lit and cylindrically eclipsed positions, identity-adjacent and non-identity RSW triads, axis and off-axis LVLH normals), recomputing the FROZEN factor order `irradiance · area · efficiency · incidence · nu` strictly left-to-right from the relocated `lvlh_incidence` (with the exact `energy.rs` step-(b) sun-direction op order) reproduces the legacy C7 `solar_input_w` bit-identically; every swept incidence is ALSO checked against an INDEPENDENT test-local RSW-triad reconstruction within 1e-12 absolute (the actual relocation oracle — swapped RSW rows, a transposed rotation, or a dropped clamp fail it; the sweep non-vacuously exercises the clamp with at least one strictly negative unclamped dot), complementing the `power/energy.rs` closed-form oracles (`solar_input_lvlh_incidence_oracles`, `solar_input_lvlh_rotation_direction_non_identity_triad`); the `PointingSource` analytic variants are bit-identical to the bare functions (`AnalyticSunTracking` exactly 1.0); the relocated degenerate paths (spacecraft at body center, zero velocity) still return exactly 0.0 W. |
| `p4_attitude_error_propagates_no_silent_fallback` | `power_geometry_incidence_p4.rs` (error propagation): a mock `AttitudeSource` erroring strictly INSIDE its declared time bounds propagates its OWN error through `PointingSource::incidence` (never a silent analytic fallback), and a real `TelemetryAttitudeSource` queried 1.0 s beyond its last node — far outside the 1e-6 s containment tolerance — is ALSO a propagated `Err`. |
| `p4_attitude_first_selection` | `power_geometry_incidence_p4.rs` (exhaustive match, no wildcard arms): the FROZEN attitude-first rule — `Some(source)` selects `TrueAttitude` regardless of the analytic model; `None` lowers both `SolarArrayPointing` variants through `from_analytic` (`SunTracking` → `AnalyticSunTracking`; `BodyFixedLvlh` → `AnalyticBodyFixedLvlh` carrying the normal through exactly). |
| `p4_incidence_fail_soft_non_finite` | `power_geometry_incidence_p4.rs` (exact 0.0): `attitude_incidence` returns exactly 0.0 for a NaN in ANY of the four quaternion components or any `normal_b` / `sun_dir_i` component, and `lvlh_incidence` for a NaN in any component of any of its four vectors — never a panic, never NaN (the `solar_input_w` fail-soft mirror). |
| `p4_conical_matches_cylindrical_in_umbra_and_full_sun` | MILESTONE KEY TEST (`power_geometry_eclipse_p4.rs`, exact 0.0 / 1.0): through `evaluate_array_illumination`, BOTH eclipse models return exactly 1.0 at the full-sun fixture point and exactly 0.0 at the deep-umbra point, and the effective areas agree between models (the eclipse selector never touches incidence). |
| `p4_penumbra_strictly_between` | MILESTONE KEY TEST (`power_geometry_eclipse_p4.rs`, strict betweenness): at both constructed penumbra-annulus points the CONICAL fraction is strictly inside (0, 1) while the cylindrical answers are exactly 0.0 (inner, inside the cylinder) and exactly 1.0 (outer); the conical fraction is monotone across the annulus (outer > inner); every sampled conical value is at most 1.0. |
| `p4_eclipse_selector_reuses_environment_home` | `power_geometry_eclipse_p4.rs` (`to_bits` tolerance 0): for all four fixture points and both models, the evaluator's `shadow_fraction` bit-equals the DIRECT `environment/eclipse` `cylindrical_shadow_fraction` / `conical_shadow_fraction` call on the same arguments — the selector dispatches to the single shadow-math home with zero re-derived geometry. |
| `p4_translational_only_run_works_via_fallback` | MILESTONE KEY TEST (`power_geometry_eclipse_p4.rs`, `to_bits` tolerance 0): the no-attitude 3DOF path — `PointingSource::attitude_first(None, BodyFixedLvlh)` marched over a 24-sample synthetic circular orbit (non-vacuously mixing lit and eclipsed samples) reproduces the legacy C7 `solar_input_w` bit-identically on EVERY sample when the frozen factor order is recomputed strictly left-to-right from the evaluator's outputs; the per-panel body normal is IGNORED on the analytic path (a different normal yields bit-identical incidence — SINGLE-panel arrays only; the multi-panel-plus-analytic combination is rejected, see `p4_multi_panel_analytic_pointing_rejected`). |
| `p4_multi_panel_effective_area_closed_form` | `power_geometry_eclipse_p4.rs` (1e-12 relative area, 1e-15 per-panel): identity-attitude telemetry with the sun exactly along +x from a power-of-two range (2²⁷ km, bit-exact `sun_range_km`) gives the closed-form per-panel incidences [1, 0, 0, √2/2] within 1e-15 each and `effective_area_m2` = 2 + √2 within 1e-12 relative. |
| `p4_degenerate_geometry_zeroed_illumination` | `power_geometry_eclipse_p4.rs` (exact zeroed contract): a sun coincident with the spacecraft (degenerate range) and a NaN position component each return `Ok` — for BOTH eclipse models, on a multi-panel TrueAttitude array — with the ZEROED illumination: `sun_range_km = f64::INFINITY`, zero shadow fraction, all-zero per-panel incidence, zero effective area; and `solar_irradiance_w_m2(INFINITY)` is exactly 0.0 W/m² downstream (zero power, no NaN). |
| `p4_multi_panel_analytic_pointing_rejected` | `power_geometry_eclipse_p4.rs` (message-substring rejection + accept): a multi-panel array (two OPPOSED wings) combined with EITHER analytic pointing fallback is a loud validation `Err` naming the multi-panel-needs-attitude rule — the shared single-effective-normal incidence would over-collect power by up to the panel count (a rigid body cannot illuminate opposed faces simultaneously); single-panel analytic stays `Ok` (the legacy C7 fallback contract), and multi-panel TrueAttitude stays `Ok` with per-panel normals honored (identity attitude, sun on +x: both y-facing wings collect exactly 0.0). |
| `p4_attitude_resolved_once_per_sample` | `power_geometry_eclipse_p4.rs` (exact call count): the evaluator queries a counting `TrueAttitude` source exactly ONCE for a three-panel sample (`PointingSource::resolve_at` — one attitude interpolation per sample, not per panel; the P6 march hot path must not multiply the per-sample attitude cost by the panel count), and the zeroed-sample path (degenerate translational geometry) never queries the source at all. |
| `p4_attitude_error_fails_sample_loudly` | `power_geometry_eclipse_p4.rs` (error propagation): an attitude source erroring strictly inside its bounds makes `evaluate_array_illumination` return `Err` carrying the source's own message — the frozen no-silent-fallback rule holds through the whole evaluator, not just the pointing enum. |
| `p4_evaluator_determinism_bit_identical` | `power_geometry_eclipse_p4.rs` (determinism, `to_bits` tolerance 0): two identical evaluator calls on a non-trivial fixture (true attitude at a slerped interior epoch, conical penumbra geometry, multiple distinct panels — penumbra fraction strictly in (0, 1), all incidences nonzero) replay bit-identically on every f64 field including each per-panel incidence entry — no RNG anywhere in P4. |

## Power Load Timeline Composition (P5) Native Cases

These cases validate milestone P5 of the power master plan: the
load-composition layer `native/core/src/power/loads/` — the
grid/interval single home `interval.rs` (`MarchGrid` with the frozen
product-rule times, half-open `TimeInterval`,
`validate_disjoint_sorted`, the frozen ceil-of-snapped-relative-offset
`quantize_interval` / `interval_flags` quantization, and the
out-of-span-aware `zoh_resample_index`); the composition core
`timeline.rs` (the CLOSED `LoadSource` enum with the FROZEN channel
names `base` / `modes` / `comms:{transmitter}` / `adcs_actuators` /
`payload:{name}`, `LoadTimeline::compose` with the left-to-right
declaration-order total, and `LoadTimeline::validate`); the sources
`modes.rs` (`ModeScheduleSpec` — overlapping schedules rejected),
`comms_transmit.rs` (`CommsTransmitSource` +
`transmit_intervals_from_telemetry` — `LoadSpec.transmit_loads_w`
single home, one-full-step energy run-end rule), `payload.rs`
(`PayloadDutySource::from_payload` params-present rule), and `adcs.rs`
(`AdcsActuatorSource` — momentum-derived wheel speed, regen-braking
`abs()` clamp, `MtqDipoleSeries` closed form); plus the P5 optional
electrical params on `ReactionWheelSpec` / `MagnetorquerSpec` /
`PayloadSpec` (`mission/attitude.rs` / `mission/spacecraft.rs`,
back-compat `None` defaults) and the grid-trio relocation to
`math/numerics/grid.rs` (comms re-imports through
`comms/link/service.rs`; the three bit-frozen goldens `comms_power_c7`
/ `comms_network_power_n4` / `comms_golden_c10` passing UNCHANGED are
the relocation-neutrality oracle). The six suites run as the
separate-crate public-API integration files
`native/core/tests/power_loads_intervals_p5.rs` /
`power_specs_actuators_p5.rs` / `power_loads_timeline_p5.rs` /
`power_loads_comms_payload_p5.rs` / `power_loads_adcs_p5.rs` /
`power_loads_integration_p5.rs` via
`cargo test -p native-core --test <file stem>`. P5 adds no
`validation/cases/*.yml` case ids and no baselines, so the python
documentation guard
(`python/tests/validation/test_validation_documentation.py`) is
unaffected — keeping this section in sync with the six test files is a
MANUAL maintenance-rule obligation (same as P4).

| Case | What It Validates |
| --- | --- |
| `a_march_grid_rejects_non_finite_start_naming_field` | `power_loads_intervals_p5.rs` (message-substring rejection): NaN / ±infinity `MarchGrid` start each reject naming `start_et_s`. |
| `a_march_grid_rejects_bad_step_naming_field` | `power_loads_intervals_p5.rs` (message-substring rejection): zero / negative / NaN / infinite step each reject naming `step_s`. |
| `a_march_grid_rejects_zero_sample_count_naming_field` | `power_loads_intervals_p5.rs` (message-substring rejection): a zero `sample_count` rejects naming the field. |
| `a_march_grid_product_rule_exact_on_integer_second_grid` | `power_loads_intervals_p5.rs` (exact f64 `assert_eq`): the frozen product rule — `time_at(i)` equals `start + i as f64 * step` exactly on an integer-second grid at et scale 8e8 s, and `times()` echoes `time_at` entry for entry. |
| `b_time_interval_rejects_start_equal_to_end` | `power_loads_intervals_p5.rs` (message-substring rejection): an empty interval (`start == end`) rejects naming `start_et_s` — half-open intervals cannot be empty. |
| `b_time_interval_rejects_start_above_end` | `power_loads_intervals_p5.rs` (message-substring rejection): a reversed interval rejects stating the strictly-below bound. |
| `b_time_interval_rejects_non_finite` | `power_loads_intervals_p5.rs` (message-substring rejection): NaN / ±infinity endpoints each reject naming the offending endpoint field. |
| `c_disjoint_sorted_accepts_touching_intervals` | `power_loads_intervals_p5.rs` (accept): TOUCHING intervals (prev end == next start — ends exclusive) and the empty list pass `validate_disjoint_sorted`. |
| `c_disjoint_sorted_rejects_overlap_naming_argument` | `power_loads_intervals_p5.rs` (message-substring rejection): an overlap rejects naming the caller-supplied argument name and the offending index pair. |
| `c_disjoint_sorted_rejects_unsorted_order_naming_argument` | `power_loads_intervals_p5.rs` (message-substring rejection): unsorted starts reject naming the argument and the strictly-increasing-starts rule. |
| `d_window_narrower_than_step_containing_one_node` | PLAN KEY TEST (`power_loads_intervals_p5.rs`, exact index assertion): a sub-step window containing exactly one grid node ([18, 25) on a 10 s grid) quantizes to exactly that sample — `Some((2, 3))`. |
| `d_window_narrower_than_step_between_nodes_is_none` | PLAN KEY TEST (`power_loads_intervals_p5.rs`, exact index assertion): a sub-step window strictly BETWEEN two nodes ([12, 18)) quantizes to NOTHING (`None`) — the documented narrower-than-step edge contract. |
| `d_window_straddling_several_nodes_covers_exactly_those` | `power_loads_intervals_p5.rs` (exact index assertion): a window straddling grid nodes ([15, 47)) covers exactly the contained nodes — `Some((2, 5))`. |
| `d_start_exactly_on_node_is_included` | `power_loads_intervals_p5.rs` (exact index assertion): a start exactly on a node INCLUDES that node (start-inclusive — ceil of the snapped integer ratio). |
| `d_end_exactly_on_node_is_excluded` | `power_loads_intervals_p5.rs` (exact index assertion): an end exactly on a node EXCLUDES that node (end-exclusive). |
| `d_edge_within_snap_tolerance_behaves_as_on_node` | `power_loads_intervals_p5.rs` (exact index assertion): edges 1e-10 relative off a node (inside the single-home `SAMPLE_GRID_SNAP_REL_TOL` = 1e-9) snap and behave as exactly-on-node, on both the start and end edges and from both sides. |
| `d_sub_tolerance_window_straddling_a_node_covers_it` | `power_loads_intervals_p5.rs` (exact index assertion): a sub-snap-tolerance window whose BOTH edges snap to the SAME node still covers that node when the raw half-open window contains it (`Some((k, k+1))`, also via `interval_flags`), while sub-tolerance windows entirely on one side of the node (or ending exactly on it) quantize to `None`. |
| `d_sub_tolerance_window_straddling_the_first_node_covers_it` | `power_loads_intervals_p5.rs` (exact index assertion): the node-straddle rescue clamps to the grid — straddling node 0 with a pre-grid start yields `Some((0, 1))`; straddling phantom nodes before the grid or past its end yields `None`. |
| `d_edge_far_outside_snap_tolerance_does_not_snap` | `power_loads_intervals_p5.rs` (exact index assertion): edges 1e-6 relative off a node (far outside the snap) do NOT snap — the start skips the node, the end covers it. |
| `d_snap_case_at_realistic_et_scale` | `power_loads_intervals_p5.rs` (exact index assertion): at epoch magnitude 8e8 s the RELATIVE-offset formulation keeps node coincidence exact (an absolute-time formulation would round at the epoch's ~1.2e-7 s ulp and misplace edges). |
| `d_interval_entirely_off_grid_is_none` | `power_loads_intervals_p5.rs` (exact index assertion): intervals entirely before or after the grid quantize to `None`. |
| `d_interval_covering_whole_grid_yields_full_range` | `power_loads_intervals_p5.rs` (exact index assertion): an interval covering the whole grid clamps to the full range `(0, sample_count)`. |
| `e_interval_flags_equal_union_of_per_interval_quantizations` | `power_loads_intervals_p5.rs` (exact boolean-vector equality): `interval_flags` equals the independently recomputed union of the per-interval `quantize_interval` ranges on a hand-built 3-interval fixture (including a `None` member), and is input-order independent. |
| `f_shared_start_reproduces_plain_floor` | `power_loads_intervals_p5.rs` (exact index assertion): with shared start epochs `zoh_resample_index` equals plain `floor(i·dt / source_step)` while in span, maps the last covered instant to `source_len − 1`, and returns `None` at/beyond the end of the last covered source step. |
| `f_offset_start_matches_hand_computed_indices` | `power_loads_intervals_p5.rs` (exact index assertion): a grid starting 4 s after the source start maps to the hand-computed source indices, with `None` from the end of the last covered step onward (the out-of-span 0 W rule's index-level home). |
| `f_grid_sample_before_source_start_is_none` | `power_loads_intervals_p5.rs` (exact index assertion): grid samples strictly before the source start return `None`; the sample exactly at the source start maps to `Some(0)`. |
| `f_grid_time_within_snap_tolerance_of_source_start_maps_to_zero` | `power_loads_intervals_p5.rs` (exact index assertion): a grid sample 1e-10 s before the source start (ratio inside the snap) maps to `Some(0)`, not `None`; 0.5 s before stays `None`. |
| `f_degenerate_source_guards_return_none` | `power_loads_intervals_p5.rs` (exact): zero / negative / NaN / infinite source step and zero source length each return `None` — never a panic. |
| `f_et_scale_offset_subtraction_happens_once` | `power_loads_intervals_p5.rs` (exact index assertion): at et scale the epoch-magnitude subtraction happens exactly ONCE on the two start epochs — indices match the small-scale hand values exactly. |
| `g_quantization_is_bit_identical_across_calls` | `power_loads_intervals_p5.rs` (determinism, `to_bits` tolerance 0): repeated `quantize_interval` / `interval_flags` / `times()` calls on a non-integer-step et-scale fixture replay identically. |
| `h_uniform_grid_step_rejects_fewer_than_two_samples_naming_argument` | `power_loads_intervals_p5.rs` (message-substring rejection): the single-home `uniform_grid_step` rejects empty and single-sample grids naming the 2-sample minimum and the caller's argument. |
| `h_uniform_grid_step_rejects_non_positive_or_non_finite_first_step` | `power_loads_intervals_p5.rs` (message-substring rejection): zero, negative, and NaN first steps reject naming the strict-positivity rule. |
| `h_uniform_grid_step_rejects_genuinely_non_uniform_grid_naming_index` | `power_loads_intervals_p5.rs` (message-substring rejection): a genuinely non-uniform grid rejects naming the uniformity rule and the first offending index (both `times_s[2]` and `index 2` substrings). |
| `h_uniform_grid_step_accepts_product_rule_grid_at_fractional_et_epoch` | `power_loads_intervals_p5.rs` (span-averaged-ulp step reconstruction): genuinely uniform product-rule grids at fractional et epochs (positive AND pre-J2000, steps 0.1/0.3/0.7 s, epoch-ulp jitter beyond the bare relative tolerance — mutation-guarded) are ACCEPTED, and the returned canonical step is the span average, reconstructing the true step within a couple of epoch ulps over the span. |
| `h_uniform_grid_step_is_exact_on_exactly_representable_grids` | `power_loads_intervals_p5.rs` (exact f64 `assert_eq`): an exactly representable et-scale grid (8e8 + 10·i) derives the step 10.0 exactly. |
| `wheel_electrical_rejects_bad_motor_efficiency_naming_the_field` | `power_specs_actuators_p5.rs` (message-substring rejection): `motor_efficiency` of 0.0 / −0.5 / 1.5 / NaN / ±infinity each reject naming the field — the frozen half-open (0, 1] fraction convention via the `mission::power` validator single home. |
| `wheel_electrical_accepts_efficiency_exactly_one` | `power_specs_actuators_p5.rs` (exact f64): `motor_efficiency` exactly 1.0 is accepted (half-open (0, 1] boundary). |
| `wheel_electrical_rejects_bad_idle_power_naming_the_field` | `power_specs_actuators_p5.rs` (message-substring rejection): negative / NaN / infinite `idle_power_w` each reject naming the field. |
| `wheel_electrical_accepts_zero_idle_power` | `power_specs_actuators_p5.rs` (exact f64): `idle_power_w` exactly 0.0 is a valid non-negative draw. |
| `wheel_electrical_getters_echo_inputs_exactly` | `power_specs_actuators_p5.rs` (exact f64 `assert_eq`): both `WheelElectricalSpec` getters echo the constructor inputs. |
| `mtq_electrical_rejects_bad_moment_constant_naming_the_field` | `power_specs_actuators_p5.rs` (message-substring rejection): zero / negative / NaN / ±infinity `moment_constant_a_m2_per_a` each reject naming the field (finite strictly positive). |
| `mtq_electrical_rejects_bad_resistance_naming_the_field` | `power_specs_actuators_p5.rs` (message-substring rejection): zero / negative / NaN / ±infinity `resistance_ohm` each reject naming the field. |
| `mtq_electrical_getters_echo_inputs_exactly` | `power_specs_actuators_p5.rs` (exact f64 `assert_eq`): both `MtqElectricalSpec` getters echo the constructor inputs. |
| `reaction_wheel_five_arg_constructor_defaults_electrical_none` | `power_specs_actuators_p5.rs` (back-compat freeze): the frozen five-arg `ReactionWheelSpec::new` keeps working, validates, and defaults `electrical()` to `None`. |
| `magnetorquer_three_arg_constructor_defaults_electrical_none` | `power_specs_actuators_p5.rs` (back-compat freeze): the frozen three-arg `MagnetorquerSpec::new` keeps working, validates, and defaults `electrical()` to `None`. |
| `payload_one_arg_constructor_defaults_power_none` | `power_specs_actuators_p5.rs` (back-compat freeze): the frozen one-arg `PayloadSpec::new` keeps working, validates, and defaults `power_w()` to `None`. |
| `attitude_subsystem_built_like_existing_fixtures_still_validates` | `power_specs_actuators_p5.rs` (back-compat freeze): a pre-P5-shaped `AttitudeSubsystem` (three wheels + one magnetorquer, no electrical params anywhere) still validates, all optional groups `None`. |
| `wheel_with_electrical_attaches_and_getter_returns_params` | `power_specs_actuators_p5.rs` (exact f64): `ReactionWheelSpec::with_electrical` attaches the group, re-runs the aggregate validate, and `electrical()` returns the exact params. |
| `mtq_with_electrical_attaches_and_getter_returns_params` | `power_specs_actuators_p5.rs` (exact f64): `MagnetorquerSpec::with_electrical` attaches, revalidates, and echoes the params. |
| `invalid_electrical_params_fail_at_construction_before_attachment` | `power_specs_actuators_p5.rs` (message-substring rejection): an invalid `WheelElectricalSpec` / `MtqElectricalSpec` cannot exist — `new()` rejects BEFORE any `with_electrical` attachment (private fields, no hand-built invalid inner value). |
| `payload_with_power_rejects_bad_values_naming_the_field` | `power_specs_actuators_p5.rs` (message-substring rejection): negative / NaN / infinite `with_power_w` values each reject naming `payload power_w`. |
| `payload_with_power_accepts_zero_and_positive_watts` | `power_specs_actuators_p5.rs` (exact f64): `power_w` exactly 0.0 (a zero channel downstream, distinct from `None`) and positive watts are both accepted and echoed. |
| `payload_power_builder_is_order_independent_with_boresight` | `power_specs_actuators_p5.rs` (exact `PartialEq`): `with_power_w` and `with_boresight` compose in either order to the identical spec. |
| `electrical_spec_clone_partial_eq_round_trips` | `power_specs_actuators_p5.rs` (exact `PartialEq`): both electrical spec types clone-compare equal. |
| `wheel_with_params_clone_partial_eq_round_trips` | `power_specs_actuators_p5.rs` (exact `PartialEq`): a wheel with params clone-compares equal, and compares UNEQUAL to the same wheel without params (the optional group participates in `PartialEq`). |
| `p5_sum_identity_base_plus_three_mode_schedule` | PLAN KEY TEST (`power_loads_timeline_p5.rs`, 1e-12 sum identity): base + three-mode-schedule composition — at EVERY sample `total_w[i]` matches the channel re-sum within `1e-12 · max(1.0, total)`, non-vacuously (the mode channel contributes), and the composed timeline self-validates. |
| `p5_overlapping_schedule_rejected_touching_accepted` | PLAN KEY TEST (`power_loads_timeline_p5.rs`, message-substring rejection + accept): an overlapping mode schedule rejects naming the schedule; unsorted windows reject; TOUCHING windows (ends exclusive) are accepted. |
| `p5_mode_schedule_validation_errors` | `power_loads_timeline_p5.rs` (message-substring rejection): unknown scheduled mode (named), duplicate mode names (named), negative / NaN wattage (naming the mode), and an empty mode table each reject. |
| `p5_mode_window_quantization_end_exclusive` | `power_loads_timeline_p5.rs` (exact index assertion): a window from node t3 to node t7 sets exactly samples 3–6 to the mode wattage (end exclusive), all other samples exactly 0.0 W. |
| `p5_base_source_validation_and_constant_channel` | `power_loads_timeline_p5.rs` (message-substring rejection + exact f64): negative / NaN base `load_w` reject naming `base load_w`; a valid base source yields the exact constant channel and total. |
| `p5_duplicate_channel_names_rejected` | `power_loads_timeline_p5.rs` (message-substring rejection): two `Base` sources in one compose reject naming the duplicate channel (the `LoadSpec` duplicate-transmitter mirror). |
| `p5_empty_sources_zero_total` | `power_loads_timeline_p5.rs` (exact f64): an empty source list is legal — no channels, total exactly 0.0 everywhere, `validate()` passes. |
| `p5_channel_lookup_present_and_absent` | `power_loads_timeline_p5.rs` (exact): `channel()` returns `Some` for composed names and `None` for absent / empty names. |
| `p5_validate_passes_on_compose_outputs` | `power_loads_timeline_p5.rs` (accept): `LoadTimeline::validate()` passes on compose outputs and their clones (private fields make corrupted timelines unconstructible from outside). |
| `p5_compose_bit_identical_replay` | `power_loads_timeline_p5.rs` (determinism, `to_bits` tolerance 0): two identical compose calls replay bit-identically on every channel, the total, and the times. |
| `p5_times_match_grid_times_exactly` | `power_loads_timeline_p5.rs` (`to_bits` tolerance 0): `LoadTimeline::times_s()` bit-equals `MarchGrid::times()` entry for entry. |
| `p5_frozen_channel_names` | `power_loads_timeline_p5.rs` (exact string): the FROZEN `base` and `modes` channel names from the `channel_name()` single home. |
| `p5_mode_window_empty_name_rejected` | `power_loads_timeline_p5.rs` (message-substring rejection): empty / blank mode window names reject at `ModeWindow` construction. |
| `a_from_schedule_rejects_transmitter_missing_from_load_spec_naming_it` | `power_loads_comms_payload_p5.rs` (message-substring rejection): a transmitter with no `LoadSpec.transmit_loads_w` entry rejects naming the transmitter and the required entry (the comms power gate f4 mirror). |
| `a_from_schedule_picks_up_exactly_the_load_spec_wattage` | `power_loads_comms_payload_p5.rs` (exact f64 `assert_eq`): the source wattage equals `LoadSpec::transmit_load_w` exactly (the single home, never re-derived), the schedule is stored as given, and the FROZEN `comms:{transmitter}` channel name is produced. |
| `a_from_schedule_rejects_overlapping_schedule` | `power_loads_comms_payload_p5.rs` (message-substring rejection): an overlapping explicit transmit schedule rejects naming the disjointness rule. |
| `b_link_closed_runs_collapse_with_end_one_full_step_past_last_true_node` | PLAN KEY TEST (`power_loads_comms_payload_p5.rs`, exact f64 endpoints): maximal `link_closed` runs collapse into intervals ending ONE FULL ZOH step past the last true node — the energy-interval rule, deliberately different from `TransmitGateEvent::from_flags` which ends AT the last true node. |
| `b_all_false_pattern_yields_no_intervals` | `power_loads_comms_payload_p5.rs` (exact): an all-false `link_closed` pattern derives zero intervals. |
| `b_all_true_pattern_yields_one_interval_ending_at_the_final_node` | `power_loads_comms_payload_p5.rs` (exact f64 endpoints): an all-true pattern derives one interval ending AT the final telemetry node (half-open — frozen C7: no step follows the final sample, base-only load is recorded there), never one step past it. |
| `b_run_reaching_the_final_sample_carries_no_energy_at_the_final_node` | `power_loads_comms_payload_p5.rs` (exact f64 endpoints + exact f64 series): a run reaching the FINAL telemetry sample ends AT the final node ([10, 30) for F T T T), and on a co-extensive march grid the final node carries exactly 0 W — consistent with the C7 flow's base-only recorded load there. |
| `b_run_of_only_the_final_sample_yields_no_interval` | `power_loads_comms_payload_p5.rs` (exact): a run consisting of ONLY the final telemetry sample yields NO interval — no step follows it, so no transmit energy exists to book. |
| `c_gated_mid_run_sample_trims_the_interval` | `power_loads_comms_payload_p5.rs` (exact f64 endpoints): a `transmit_gated` sample inside a link-closed run (power vetoed the whole step's drain — frozen C7 semantics, not link closure) is excluded from the energy interval, trimming the run. |
| `c_gated_interior_sample_splits_the_run` | `power_loads_comms_payload_p5.rs` (exact f64 endpoints): a gated sample strictly interior to a longer run splits it into two energy intervals around the veto. |
| `c_empty_transmit_gated_power_group_absent_gates_nothing` | `power_loads_comms_payload_p5.rs` (exact f64 endpoints): all five power-group fields empty means the group is ABSENT and nothing is gated — identical intervals to the ungated derivation. |
| `d_non_uniform_times_rejected_naming_the_offending_index` | `power_loads_comms_payload_p5.rs` (message-substring rejection): a strictly-increasing but NON-uniform telemetry grid rejects naming the first offending index and the uniformity rule (`CommsTelemetry` only guarantees strictly increasing times). |
| `d_single_sample_telemetry_rejected` | `power_loads_comms_payload_p5.rs` (message-substring rejection): single-sample telemetry rejects — one sample cannot define a ZOH step width. |
| `d_uniform_product_rule_telemetry_at_fractional_et_epoch_is_accepted` | `power_loads_comms_payload_p5.rs` (exact starts + 1e-6 s ends): genuinely uniform product-rule telemetry (`fl(start + j·0.1)` at a fractional et epoch ~8.06e8 s, consecutive-difference jitter at the epoch ulp beyond a bare 1e-9-relative step tolerance — mutation-guarded) is ACCEPTED; run starts sit exactly on the recorded nodes and interior ends land within a hair of the next node. |
| `e_evaluate_from_telemetry_on_finer_grid_hand_checked_per_sample` | `power_loads_comms_payload_p5.rs` (exact f64 `assert_eq`): telemetry-derived intervals (25→10 s in the integration file; 10→5 s here) evaluated on a FINER march grid match the hand-checked per-sample wattage series (half-open node coverage). |
| `e_window_narrower_than_grid_step_containing_one_node_yields_one_sample` | PLAN KEY TEST (`power_loads_comms_payload_p5.rs`, exact f64): a 2 s schedule window on a 5 s grid containing one node activates exactly one sample. |
| `e_window_narrower_than_grid_step_between_nodes_yields_no_samples` | `power_loads_comms_payload_p5.rs` (exact f64): a sub-step window strictly between nodes activates NO sample (all-zero channel). |
| `e_window_straddling_grid_nodes_covers_start_inclusive_end_exclusive_set` | `power_loads_comms_payload_p5.rs` (exact f64): [10, 20) on a 5 s grid activates nodes 10 and 15 (start inclusive) and NOT node 20 (end exclusive). |
| `f_from_payload_without_power_w_returns_ok_none` | `power_loads_comms_payload_p5.rs` (exact): the PARAMS-PRESENT rule — a `PayloadSpec` without `power_w` yields `Ok(None)` from `from_payload` (no source, not a zero channel). |
| `f_from_payload_with_power_w_evaluates_wattage_inside_windows` | `power_loads_comms_payload_p5.rs` (exact f64 `assert_eq`): `with_power_w(25.0)` yields a source carrying the payload's name and wattage, the FROZEN `payload:{name}` channel name, and the exact windowed series (end-exclusive). |
| `f_negative_power_w_rejected_via_new` | `power_loads_comms_payload_p5.rs` (message-substring rejection): negative `power_w` rejects naming `payload power_w`. |
| `f_empty_name_rejected_via_new` | `power_loads_comms_payload_p5.rs` (message-substring rejection): a blank payload name rejects naming the non-empty rule. |
| `f_overlapping_windows_rejected_via_new` | `power_loads_comms_payload_p5.rs` (message-substring rejection): overlapping duty windows reject naming the disjointness rule. |
| `g_evaluate_is_bit_identical_across_calls` | `power_loads_comms_payload_p5.rs` (determinism, `to_bits` tolerance 0): repeated comms-transmit and payload evaluations replay bit-identically. |
| `a_wheel_spinup_constant_torque_power_is_linear` | PLAN KEY TEST (`power_loads_adcs_p5.rs`, 1e-12 relative wheel linearity): the wheel spin-up analytic case — constant torque from rest gives `P(t) = idle + τ²·t / (J·η)`, checked per sample against the closed form within 1e-12 relative AND exactly linear (constant consecutive differences within 1e-12 absolute); wheel speed DERIVED as `ω = h / J` (no wheel-speed telemetry channel exists). |
| `b_regen_braking_clamp_gives_bitwise_identical_power` | `power_loads_adcs_p5.rs` (`to_bits` tolerance 0): the regenerative-braking `abs()` clamp — the braking profile (τ negated) draws BITWISE the same power as spin-up (regen NOT credited, plan-frozen v1). |
| `c_wheel_without_electrical_params_contributes_nothing` | `power_loads_adcs_p5.rs` (1e-12 relative): the params-present rule — in a two-wheel source, the wheel WITHOUT `WheelElectricalSpec` contributes exactly nothing despite nonzero telemetry; the powered wheel's closed form alone survives. |
| `d_rejects_wheels_len_mismatch_vs_wheel_count` | `power_loads_adcs_p5.rs` (message-substring rejection): `wheels.len()` differing from telemetry `wheel_count` rejects naming `wheel_count`. |
| `d_rejects_wheels_with_absent_wheel_channels` | `power_loads_adcs_p5.rs` (message-substring rejection): wheels supplied while the telemetry `wheel_momentum_nms` channel is absent (empty) rejects naming the missing channel. |
| `d_rejects_source_with_no_contributing_path` | `power_loads_adcs_p5.rs` (message-substring rejection): a source with NO electrical params anywhere (no powered wheel, no MTQ series) rejects saying it has no electrical parameters and should be omitted. |
| `d_rejects_non_uniform_telemetry_times_naming_index` | `power_loads_adcs_p5.rs` (message-substring rejection): non-uniform ADCS telemetry times reject naming the uniformity rule and the offending index when wheels are supplied (the wheel path is the only consumer of the telemetry time grid; ZOH resampling needs a uniform step). |
| `d_wheel_path_accepts_uniform_product_rule_telemetry_at_fractional_et_epoch` | `power_loads_adcs_p5.rs` (1e-12 relative): genuinely uniform product-rule telemetry at a fractional et epoch (~8.06e8 s, epoch-ulp consecutive-difference jitter beyond a bare 1e-9-relative tolerance — mutation-guarded) builds a wheel source, and a co-extensive march grid reads the constant wheel power at every sample (the derived span-averaged step is clean enough for ZOH resampling). |
| `d_mtq_only_source_places_no_grid_requirements_on_telemetry_times` | `power_loads_adcs_p5.rs` (exact f64 `assert_eq`): an MTQ-only source (wheels empty) accepts single-sample AND non-uniform telemetry times — the MTQ path resamples the `MtqDipoleSeries`' own grid and never touches them — and evaluates the identical closed-form channel in both cases. |
| `d_rejects_single_sample_telemetry` | `power_loads_adcs_p5.rs` (message-substring rejection): single-sample ADCS telemetry rejects — at least 2 samples are needed to define the ZOH step. |
| `d_rejects_magnetorquers_without_dipole_series` | `power_loads_adcs_p5.rs` (message-substring rejection): magnetorquers supplied without an `MtqDipoleSeries` reject naming the missing series — telemetry carries no dipole channel (the scoped deferral), and silently-unused actuators are config bugs. |
| `d_rejects_series_coil_lacking_electrical_params_naming_coil` | `power_loads_adcs_p5.rs` (message-substring rejection): a series coil whose magnetorquer lacks `MtqElectricalSpec` rejects naming the magnetorquer and the coil index. |
| `d_rejects_series_coil_count_mismatch` | `power_loads_adcs_p5.rs` (message-substring rejection): `magnetorquers.len()` differing from the series `coil_count` rejects naming `coil_count`. |
| `e_mtq_closed_form_exact_on_dyadic_values` | PLAN KEY TEST (`power_loads_adcs_p5.rs`, exact f64 `assert_eq`): the MTQ closed form `P = (m / k)² · R` is EXACT on dyadic values (0.6 / 1.2 / 25 → 6.25 W); zero dipole draws exactly 0.0 W. |
| `e_two_coil_series_sums_the_closed_forms` | `power_loads_adcs_p5.rs` (1e-12 relative + exact zero): a two-coil series sums the per-coil closed forms per sample; an all-zero-dipole sample is exactly 0.0 W. |
| `f_zoh_resampling_reads_the_covering_telemetry_sample` | `power_loads_adcs_p5.rs` (1e-12 relative + exact zero): a torque-probe fixture proves each march sample reads the ZOH-covering telemetry sample (hand-checked mapping on offset grids), and samples past the final covered telemetry step are EXACTLY 0.0 W (the out-of-span rule — no data, not epsilon). |
| `f_grid_samples_before_telemetry_start_are_exactly_zero` | `power_loads_adcs_p5.rs` (exact zero + 1e-12 relative): march samples before the telemetry start are exactly 0.0 W; the sample at the telemetry start reads the first telemetry sample. |
| `g_series_rejects_bad_step_naming_field` | `power_loads_adcs_p5.rs` (message-substring rejection): zero / negative / NaN / infinite `MtqDipoleSeries` step each reject naming `step_s`. |
| `g_series_rejects_non_finite_start_naming_field` | `power_loads_adcs_p5.rs` (message-substring rejection): a non-finite series start rejects naming `start_et_s`. |
| `g_series_rejects_zero_coil_count_naming_field` | `power_loads_adcs_p5.rs` (message-substring rejection): a zero `coil_count` rejects naming the field. |
| `g_series_rejects_length_not_multiple_of_coil_count` | `power_loads_adcs_p5.rs` (message-substring rejection): a flat data length that is not an exact multiple of `coil_count` rejects naming `dipole_a_m2` and `coil_count`. |
| `g_series_rejects_non_finite_entry_naming_field` | `power_loads_adcs_p5.rs` (message-substring rejection): NaN / ±infinity dipole entries each reject naming the offending flat index. |
| `g_series_rejects_empty_data_naming_field` | `power_loads_adcs_p5.rs` (message-substring rejection): an empty dipole vector rejects naming `dipole_a_m2`. |
| `g_series_sample_count_and_getters` | `power_loads_adcs_p5.rs` (exact `assert_eq`): the series getters echo the inputs and `sample_count()` is the exact flat-length / coil-count quotient. |
| `h_evaluate_is_bit_identical_across_calls` | `power_loads_adcs_p5.rs` (determinism, `to_bits` tolerance 0): a combined wheel + MTQ source (both paths live, offset non-integer grid) replays bit-identically across evaluations. |
| `a_full_composition_sum_identity_at_every_sample` | PLAN KEY TEST (`power_loads_integration_p5.rs`, 1e-12 sum identity): ALL FIVE source kinds (Base, 2-mode schedule, telemetry-derived `CommsTransmit` on a 25 s grid vs the 10 s march, wheel-spin-up + 1-coil-MTQ `AdcsActuators`, `from_payload` `PayloadDuty`) composed on one 200-sample et-scale (8e8 s) grid — at EVERY sample the total matches the five-channel sum within `1e-12 · max(1.0, total)`, non-vacuously (every channel contributes a nonzero sample somewhere). |
| `b_frozen_channel_names_present_exactly_once_and_reachable` | `power_loads_integration_p5.rs` (exact): the five FROZEN channel names (`base`, `modes`, `comms:x-band`, `adcs_actuators`, `payload:cam`) each appear exactly once, `channel()` lookup succeeds for each, and declaration order is preserved (the frozen summation order). |
| `c_compose_replay_is_bit_identical` | `power_loads_integration_p5.rs` (determinism, `to_bits` tolerance 0): the full five-source composition replays bit-identically on every channel, the total, and the times. |
| `d_identical_windows_quantize_to_identical_sample_sets_across_sources` | `power_loads_integration_p5.rs` (exact index/mask assertion): cross-source quantization consistency — a payload window and a mode window with IDENTICAL `TimeInterval` endpoints activate the identical sample-index set (nonzero-mask equality; hand-checked to samples 33–46 for the [330, 470) relative window on the 10 s grid). |
| `e_gated_telemetry_step_produces_no_transmit_load_on_covered_march_samples` | `power_loads_integration_p5.rs` (exact f64): the gated comms telemetry sample (power veto, frozen C7 semantics) produces exactly 0.0 W transmit load on EVERY march sample whose ZOH step maps into the gated 25 s telemetry step (samples 25–27, non-vacuous), while the adjacent ungated closed steps carry the full wattage. |
| `f_validate_passes_on_the_composed_timeline` | `power_loads_integration_p5.rs` (accept): `LoadTimeline::validate()` passes on the composed all-sources result. |

## Standalone Power Service and Analysis Layer (P6) Native Cases

These cases validate milestone P6 of the power master plan: the
standalone power simulation — the two-tier ZOH march
`native/core/src/power/simulation/march.rs` (`energy_balance_march`,
the bit-frozen C7 `battery_step_wh` recurrence, and
`electrical_march`, the per-sample P2 EPS solve with the frozen
thermal initial condition); the service boundary
`native/core/src/power/simulation/service.rs`
(`PowerSimulationRequest` / `PowerSimulationService` with the FROZEN
simulate order, the `resolve_power_subsystem` precedence, attitude-first
pointing, P4 geometry + P5 load consumption, and the
`MAX_POWER_SIM_SAMPLES` cap); the analysis-layer contract
`native/core/src/analysis/power/telemetry.rs` (`PowerTelemetry` SoA
with the optional empty-Vec-means-absent electrical group,
`PowerLoadChannel`, `LoadShedEvent::from_flags`) and metrics
`native/core/src/analysis/power/metrics.rs` (`min_soc`, `dod_margin`,
`per_orbit_energy_balance`, `worst_eclipse`,
`per_source_energy_shares`, `battery_throughput_fec` over the frozen
final-sample-contributes-nothing ZOH energy rule); and the run bridge
`native/core/src/simulation/power.rs` (`SimulationRunPowerAdapter`,
`attitude_samples_to_source`, `SimulationRun::power_analysis()`). The
five suites run as the separate-crate public-API integration files via
`cargo test -p native-core --test power_analysis_telemetry_p6 --test
power_analysis_metrics_p6 --test power_simulation_march_p6 --test
power_simulation_service_p6 --test power_run_adapter_p6`. P6 adds no
`validation/cases/*.yml` case ids and no baselines, so the python
documentation guard
(`python/tests/validation/test_validation_documentation.py`) is
unaffected — keeping this section in sync with the five test files is
a MANUAL maintenance-rule obligation (same as P4/P5).

| Case | What It Validates |
| --- | --- |
| `telemetry_happy_path_validates` | `power_analysis_telemetry_p6.rs` (accept): a fully populated telemetry — required channels, the complete four-field electrical group, named load channels, shed flags plus disjoint ordered in-span `shed_events` — passes `PowerTelemetry::validate()`. |
| `telemetry_energy_tier_shape_validates` | `power_analysis_telemetry_p6.rs` (accept): the EnergyBalance-tier shape — all four electrical-group channels EMPTY (the empty-Vec-means-absent convention, the `CommsTelemetry` power-group mirror) with the required channels populated — validates. |
| `telemetry_rejects_partial_electrical_group` | `power_analysis_telemetry_p6.rs` (message-substring rejection): a PARTIAL electrical group (some of `battery_v` / `battery_i_a` / `bus_v` / `shunt_p_w` populated, others empty) rejects naming the short channel — the group is all-or-nothing. |
| `telemetry_rejects_non_monotonic_times` | `power_analysis_telemetry_p6.rs` (message-substring rejection): non-strictly-increasing (equal or decreasing) `times_s` entries reject naming the offending index pair. |
| `telemetry_rejects_length_mismatch_naming_channel` | `power_analysis_telemetry_p6.rs` (message-substring rejection): a channel whose length differs from `times_s` rejects NAMING that channel and both lengths. |
| `telemetry_rejects_out_of_range_values` | `power_analysis_telemetry_p6.rs` (message-substring rejection): out-of-range entries reject naming the channel, index, and bound — `soc` / `shadow_fraction` / `incidence` outside [0, 1], negative power channels, and non-finite values. |
| `telemetry_rejects_duplicate_load_channel_names` | `power_analysis_telemetry_p6.rs` (message-substring rejection): two `load_channels` sharing a name reject naming the duplicate (the P5 duplicate-channel mirror); empty channel names also reject. |
| `telemetry_rejects_bad_shed_events` | `power_analysis_telemetry_p6.rs` (message-substring rejection): malformed `shed_events` reject — non-finite epochs, `start_et_s` above `end_et_s`, events outside the sampled span, and overlapping / unordered event pairs (the mirrored `TransmitGateEvent` rule set). |
| `load_shed_event_from_flags_oracles` | `power_analysis_telemetry_p6.rs` (exact f64 endpoints): `LoadShedEvent::from_flags` collapses maximal `true` runs into grid-quantized events on hand-checked flag patterns — the all-false pattern yields no events; runs at the start, middle, and end map to exact sample-time intervals; a single-sample run has `start_et_s == end_et_s`; adjacent runs separated by exactly one false sample stay disjoint; mismatched slice lengths truncate to the shorter without panicking (the `TransmitGateEvent::from_flags` idiom mirrored verbatim). |
| `telemetry_empty_times_rejected` | `power_analysis_telemetry_p6.rs` (message-substring rejection): the all-empty `Default` view rejects naming `times_s` — guards the `Default` derive against silent misuse. |
| `analysis_power_layering_source_audit` | `power_analysis_telemetry_p6.rs` (comment/string-stripped source scan): the P6 layering freeze — `analysis/power` source imports NOTHING from the `power/` domain (the mirror of the comms-analysis rule; needed constants and names are mirrored locally, never imported). |
| `min_soc_closed_form_first_occurrence` | `power_analysis_metrics_p6.rs` (exact f64 `assert_eq`): `min_soc` returns the closed-form minimum with its epoch and sample index on constructed telemetry, and a TIED minimum resolves to the FIRST occurrence (strict `<` scan in index order). |
| `dod_margin_closed_form_and_rejections` | `power_analysis_metrics_p6.rs` (1e-12 absolute + message-substring rejection): `dod_margin = min_soc − soc_floor` closed form with the EXPLICIT `soc_floor` parameter (the caller derives it from the `BatterySpec::soc_floor` single home — never re-derived in analysis); non-finite, negative, and at-or-above-1 floors each reject naming the bound. |
| `per_orbit_energy_balance_two_orbit_closed_form` | `power_analysis_metrics_p6.rs` (1e-12 relative): two full orbit windows under an explicit period reproduce the closed-form `array_wh` / `load_wh` / `net_wh` per orbit — steps assigned by step-START time, nominal window bounds `t_0 + k · period`, the frozen ZOH energy rule. |
| `per_orbit_energy_balance_partial_trailing_orbit` | `power_analysis_metrics_p6.rs` (1e-12 relative): a span ending mid-orbit yields a trailing PARTIAL record carrying only its actual step coverage (its nominal end past the sampled span), with the full leading orbits unchanged. |
| `per_orbit_energy_balance_rejects_bad_period` | `power_analysis_metrics_p6.rs` (message-substring rejection): zero / negative / NaN / infinite `orbit_period_s` each reject naming the strictly-positive rule. |
| `worst_eclipse_closed_form` | `power_analysis_metrics_p6.rs` (exact f64 `assert_eq`): on constructed shadow telemetry (`shadow_fraction` = visible-sun fraction `nu`, eclipse iff strictly below 1.0) the worst run is the LONGEST — a longer penumbral run beats a shorter deep-umbra run — with ties resolving to the EARLIEST; `worst_depth = 1 − min nu` over the run; durations grid-quantized (a single-sample run has duration exactly 0.0); `count` totals every distinct run; an always-lit span returns `Ok(None)`. |
| `per_source_energy_shares_closed_form` | `power_analysis_metrics_p6.rs` (1e-12): per-channel Wh in declaration order and `fraction = energy / total` match the closed form on multi-channel telemetry; a ZERO total gives ZERO fractions (never NaN). |
| `battery_throughput_fec_sawtooth_exact` | `power_analysis_metrics_p6.rs` (exact f64 `assert_eq`): a sawtooth SoC profile of N full swings gives EXACTLY the closed-form `FEC = Σ|Δsoc| / 2` (dyadic swing amplitudes — the P9 FEC precursor oracle). |
| `final_sample_contributes_no_energy` | `power_analysis_metrics_p6.rs` (bit-identical, `to_bits` tolerance 0): the frozen ZOH energy rule — changing ONLY the final sample's power values leaves every energy metric (per-orbit balance, energy shares) bit-identical, because no step follows the final sample (the comms final-sample convention). |
| `metrics_reject_shape_mismatch` | `power_analysis_metrics_p6.rs` (message-substring rejection): every metric performs its OWN shape guards — an empty `times_s` and a channel length differing from `times_s` each reject naming the channel, without any call to `PowerTelemetry::validate`. |
| `energy_march_net_zero_soc_constant` | `power_simulation_march_p6.rs` (`to_bits` tolerance 0): `energy_balance_march` with `array_p_w == load_w` at every sample holds `battery_wh` and `soc` bit-equal to the initial state (`battery_step_wh` of a net 0.0 adds exactly 0.0). |
| `energy_march_rectangular_eclipse_piecewise_linear_breakpoints` | MILESTONE KEY TEST (`power_simulation_march_p6.rs`, 1e-9): the rectangular-eclipse cycle — sunlit charge / umbra discharge square wave — produces the PIECEWISE-LINEAR SoC profile with hand-computed breakpoint values and slopes (charge-efficiency-scaled up-ramps, discharge-efficiency-divided down-ramps) at every regime boundary. |
| `energy_march_replay_matches_manual_battery_step_wh_loop_bit_identical` | `power_simulation_march_p6.rs` (`to_bits` tolerance 0): the EnergyBalance tier IS the bit-frozen C7 math — the march output bit-equals a manual test-side loop over `power/energy.rs::battery_step_wh` on every sample. |
| `energy_march_clamps_at_capacity_and_floor` | `power_simulation_march_p6.rs` (exact f64): sustained overcharge pins `battery_wh` exactly at `capacity_wh` and sustained deficit exactly at `BatterySpec::floor_wh` (the frozen min/max ASSIGNMENT clamp, never clamp-by-subtraction). |
| `electrical_march_rectangular_eclipse_vs_hand_integrated` | MILESTONE KEY TEST (`power_simulation_march_p6.rs`, 1e-6 relative): the Electrical tier over a rectangular-eclipse cycle (ideal PPT, flat-voc lossless pack, no thermal) matches the hand-integrated closed form — per-step SoC slopes `(P_mpp − load) / V0 · step / (capacity_ah · 3600)` charging and `−load / V0 · step / (capacity_ah · 3600)` in eclipse — at every segment breakpoint, with the frozen sign convention checked (`battery_i_a` positive while charging, negative while discharging). |
| `electrical_march_balance_identity_per_step_and_summed` | MILESTONE KEY TEST (`power_simulation_march_p6.rs`, 1e-12 relative): the frozen convention-3 balance identity `P_array = P_loads + P_battery_charge + P_shunt + P_losses` (discharge as negative charge) holds at EVERY step AND summed over the whole run. |
| `electrical_march_thermal_series_exact` | `power_simulation_march_p6.rs` (`to_bits` tolerance 0): the array temperature series — `array_temp_k[0]` bit-equals the FROZEN initial condition (radiative equilibrium at the FIRST sample's flux, `equilibrium_temperature_k(g[0])`) and every subsequent sample bit-equals a test-local `step_temperature_k` exponential-ZOH replay; under constant flux the temperature converges monotonically toward the hot equilibrium without overshooting. |
| `electrical_march_shed_onset_epoch_closed_form` | `power_simulation_march_p6.rs` (exact index assertion): a constructed under-power case (zero sun, constant load, flat lossless pack) sheds at exactly the hand-computed onset sample `k` — the step-START AT-OR-BELOW-floor P2 rule: `shed[i]` false strictly below `k` and true from `k` on, SoC pinned EXACTLY at the floor from onset (assignment clamp), and shed samples serve zero load. |
| `electrical_march_final_sample_step_evaluated` | `power_simulation_march_p6.rs` (`to_bits` tolerance 0): the EPS step is evaluated at EVERY sample INCLUDING the final one — an n-sample and an (n+1)-sample run on the same prefix are bit-identical over the shared samples, and the shorter run's final sample carries a REAL step-START solve (nonzero array power under sun) whose `soc_next` is DISCARDED (no step follows it). |
| `march_determinism_bit_identical` | `power_simulation_march_p6.rs` (determinism, `to_bits` tolerance 0): two identical calls of EACH tier march (energy, and electrical with DET + thermal + taper + eclipse samples in one fixture) replay bit-identically on every output channel — no RNG anywhere in P6. |
| `march_rejects_bad_inputs` | `power_simulation_march_p6.rs` (message-substring rejection): series length mismatches, empty series, NaN entries, negative loads, zero / NaN `step_s`, and out-of-domain initial state (`initial_battery_wh` outside `[floor_wh, capacity_wh]`; `initial_soc` above 1) each reject naming the offending field. |
| `service_sunlit_constant_load_steady_state_closed_form` | MILESTONE KEY TEST (`power_simulation_service_p6.rs`): a permanently sunlit constant-load run settles to the closed-form steady state — array power, served load, and battery state match the hand-derived values (taper-limited full battery on the Electrical tier; capacity-clamped Wh on the energy tier). |
| `service_energy_tier_matches_direct_march_bit_identical` | `power_simulation_service_p6.rs` (`to_bits` tolerance 0): the service's EnergyBalance path bit-equals a DIRECT `energy_balance_march` call fed the recomposed C7 factor order `irradiance · area · cell_efficiency · incidence · nu` (analytic pointing + cylindrical eclipse) — the frozen bit-for-bit C7 reproduction through the whole service. |
| `service_eclipse_cycle_shadow_soc_and_metrics_wiring` | `power_simulation_service_p6.rs` (closed-form + wiring): an orbit with an eclipse arc produces the expected `shadow_fraction` channel, the SoC dip, and telemetry that feeds the `analysis/power` metrics (`worst_eclipse`, `min_soc`) with consistent results — the service-to-analysis seam exercised end to end. |
| `service_two_identical_runs_bit_identical` | MILESTONE KEY TEST (`power_simulation_service_p6.rs`, `to_bits` tolerance 0): two identical `PowerSimulationService::simulate` calls replay bit-identically on every telemetry channel and event — full-service determinism. |
| `service_precedence_explicit_power_wins_and_spacecraft_fallback` | `power_simulation_service_p6.rs` (exact + message-substring rejection): the `resolve_power_subsystem` precedence — an explicit `power` field WINS over a differing `Spacecraft::power`, the spacecraft subsystem is adopted when the field is `None`, and NEITHER present is a loud validation error. |
| `service_rejects_energy_tier_with_attitude_or_panels` | `power_simulation_service_p6.rs` (message-substring rejection): an EnergyBalance-tier request carrying `attitude` or `panels` rejects — the tier IS the frozen analytic C7 path and takes no P4 geometry. |
| `service_rejects_true_attitude_without_panels` | `power_simulation_service_p6.rs` (message-substring rejection): a true-attitude request without an explicit `PanelArraySpec` rejects — the default single panel carries a PLACEHOLDER normal that is barred from the true-attitude path (silently wrong geometry otherwise). |
| `service_rejects_multi_panel_analytic` | `power_simulation_service_p6.rs` (message-substring rejection): a multi-panel array with analytic pointing rejects through the service (the P4 single-effective-normal over-collection guard, surfaced at the request boundary). |
| `service_rejects_out_of_bounds_span` | `power_simulation_service_p6.rs` (message-substring rejection): a `time_span` not contained in the provider's `time_bounds()` rejects loudly — REQUIRED containment because the `Trajectory` `StateProvider` clamps out-of-span queries silently. |
| `service_rejects_missing_bodies` | `power_simulation_service_p6.rs` (message-substring rejection): a `central_body` or `sun` absent from `ctx.bodies()` is a loud error naming the missing body (the comms solar-precompute mirror). |
| `service_attitude_incidence_oracles` | `power_simulation_service_p6.rs` (1e-12): true-attitude runs reproduce the P4 incidence oracles through the whole service — sun-tracking telemetry gives incidence 1.0 and a constant off-pointed attitude gives the exact cosine, on the telemetry `incidence` channel. |
| `service_load_channels_and_default_base` | `power_simulation_service_p6.rs` (exact f64): explicit P5 sources surface as named `load_channels` with the frozen names and exact wattages; `loads: None` defaults to a SINGLE `base` channel at the resolved subsystem's `LoadSpec::base_load_w`. |
| `service_sample_cap_rejected` | `power_simulation_service_p6.rs` (message-substring rejection): a span/step pair whose grid exceeds `MAX_POWER_SIM_SAMPLES = 1_000_000` (the comms-cap mirror) rejects naming the cap. |
| `service_response_telemetry_validates` | `power_simulation_service_p6.rs` (accept): the defensive re-validate — every returned `PowerTelemetry` passes its own `validate()` (the frozen simulate order's final step). |
| `adapter_resolves_state_provider_and_central_body` | `power_run_adapter_p6.rs` (exact): `state_provider_arc` returns the canonical trajectory as an owned `Arc<dyn StateProvider>` handle and `central_body` resolves the trajectory frame's `FrameOrigin::CentralBody` name on a real run. |
| `adapter_missing_spacecraft_id_is_loud` | `power_run_adapter_p6.rs` (message-substring rejection): an unknown spacecraft id rejects naming the id (never a silent `None`). |
| `adapter_missing_trajectory_is_loud` | `power_run_adapter_p6.rs` (message-substring rejection): a spacecraft run without a trajectory component rejects telling the caller to attach one (the comms-adapter mirror). |
| `adapter_non_central_body_origin_is_loud` | `power_run_adapter_p6.rs` (message-substring rejection): a trajectory frame whose origin is not `FrameOrigin::CentralBody` rejects loudly (the `let`-`else` guard — the occulting body must sit at the frame origin). |
| `with_run_state_fills_request_fields` | `power_run_adapter_p6.rs` (exact): `with_run_state` fills `state_provider` and `central_body` on a `PowerSimulationRequest` from the run while leaving every other request field untouched. |
| `attitude_samples_all_none_returns_none` | `power_run_adapter_p6.rs` (exact): `attitude_samples_to_source` over all-`None` attitudes (a translational-only lane) returns `Ok(None)` — the analytic-pointing fallback applies downstream, never an error. |
| `attitude_samples_all_some_builds_source_bit_exact_at_nodes` | `power_run_adapter_p6.rs` (`to_bits` tolerance 0): all-`Some` attitudes build a `TelemetryAttitudeSource` whose `attitude_at` returns the stored quaternions BIT-EXACTLY at the node epochs (anchored on the EXPLICIT `epoch_et_s` caller parameter). |
| `attitude_samples_mixed_presence_rejected` | `power_run_adapter_p6.rs` (message-substring rejection): MIXED attitude presence (some samples carry attitude, some do not) rejects naming the offending sample — an inconsistent run must not silently drop attitude (the all-or-nothing rule). |
| `attitude_samples_length_mismatch_rejected` | `power_run_adapter_p6.rs` (message-substring rejection): `times_s` and `attitudes` of different lengths reject naming both lengths (the channels must be parallel). |
| `power_analysis_method_borrows` | `power_run_adapter_p6.rs` (compile/borrow contract): `SimulationRun::power_analysis()` returns the borrowing adapter (`SimulationRunPowerAdapter<'_>`) usable while the run stays alive — the `comms_analysis()` mirror. |

## Coupled Comms Transmit-Gate Upgrade (P7) Native Cases

These cases validate milestone P7 of the power master plan: the
per-step transmit power model seam
`native/core/src/power/simulation/transmit.rs` — the
`TransmitPowerModel` trait (`sample_count`; `step(index,
transmit_requested)` returning a `TransmitPowerStep` of
`transmit_allowed` plus the step-start `TransmitPowerSample`;
`final_sample` for the terminal grid point) with its two impls, the
bit-frozen `EnergyBalanceModel` (the EXACT C7 math from
`power/energy.rs`, verbatim `data-flow power` validation messages) and
the `ElectricalModel` (the P2 EPS solve with the frozen P7 gate rule:
step-start SoC STRICTLY above the floor AND the UNCLAMPED
coulomb-count projection `s0 + delta_soc(candidate current)` of the
end-of-step SoC at least the floor — never the P2 solve's
floor-clamped `soc_next`, which cannot express a projected breach —
AND no shed on the with-transmit projection solve);
the comms march consumption of the trait
(`native/core/src/comms/simulation/flow.rs`: `DataFlowSim::run` keeps
`PowerFlowInput` as the ergonomic energy-tier adapter, delegating
bit-identically; `DataFlowSim::run_with_model` is the electrical-tier
entry); the per-tier model selection of `CommsDataFlowService`
(`native/core/src/comms/simulation/service.rs`); the two new OPTIONAL
electrical telemetry channels `soc` / `bus_v`
(`native/core/src/analysis/comms/telemetry.rs`); the P0 shim deletion
(`comms/simulation/power.rs` and its comms-root re-exports are GONE —
`power/energy.rs` is the only public home of the energy math); and the
N4 per-node initial-SoC upgrade
(`native/core/src/comms/network/power.rs` /
`netflow.rs` / `service.rs`) with the DOCUMENTED deferral of
electrical-tier and trait-based network power (the N4 gate is per-node
and LOAD-VALUED with post-routing load booking — `netflow.rs`
`compute_gates` / `finish_step` — which the single-spacecraft
boolean-request trait cannot express). The suites run as the
separate-crate public-API integration files via `cargo test -p
native-core --test power_transmit_model_p7 --test
comms_electrical_gate_p7 --test comms_network_service_n4`, plus the
in-module `#[cfg(test)]` tests of `comms/simulation/flow.rs`,
`analysis/comms/telemetry.rs`, and `comms/network/power.rs` (plain
`cargo test -p native-core`). The PRIMARY P7 oracle is the three
bit-identity goldens — `comms_power_c7.rs`, `comms_golden_c10.rs`,
`comms_network_power_n4.rs` — passing UNCHANGED through the trait
relocation. P7 adds no `validation/cases/*.yml` case ids and no
baselines, so the python documentation guard
(`python/tests/validation/test_validation_documentation.py`) is
unaffected — keeping this section in sync with the test files is a
MANUAL maintenance-rule obligation (same as P4/P5/P6).

| Case | What It Validates |
| --- | --- |
| `p7_energy_model_replays_c7_math_bit_identically` | MILESTONE KEY TEST (`power_transmit_model_p7.rs`, `to_bits` tolerance 0): `EnergyBalanceModel` per-step channels replay an INDEPENDENT test-side sequence of direct `transmit_gate_allows` / `battery_step_wh` calls in the frozen C7 order (gate at step START, requested-AND-allowed load composition, PRE-update `battery_wh`, clamped battery step) bit-exactly on every f64 and every gate flag over a 200-sample mixed solar/eclipse grid; `soc` / `bus_v` stay `None` at every sample; the final sample follows the frozen C7 rule (base load only, final state, no state change). |
| `p7_energy_model_gate_truth_table_boundaries` | `power_transmit_model_p7.rs` (exact — dyadic, the `p0_energy_math_reachable_at_new_home` oracle values): the frozen gate boundaries through the trait — a state exactly AT the 50 Wh floor gates OFF even with huge solar (STRICT condition 1); a projected end-of-step landing EXACTLY on the floor stays ON (AT-LEAST condition 2); a projected breach gates OFF. |
| `p7_energy_model_validation_rejections` | `power_transmit_model_p7.rs` (message-substring rejection): the five checks moved from the pre-P7 `DataFlowSim::run` keep their frozen `data-flow power` message strings VERBATIM (initial state outside `[floor_wh, capacity_wh]`, negative base/transmit load, solar length mismatch naming both lengths, non-finite solar entry naming the index); the two new P7 construction checks (`step_s` finite strictly positive, `sample_count` at least 1) carry the `transmit power model` prefix. |
| `p7_electrical_model_matches_electrical_march_bit_identically` | MILESTONE KEY TEST (`power_transmit_model_p7.rs`, `to_bits` tolerance 0): `ElectricalModel` against the standalone P6 `electrical_march` — requested-false equals a march at constant base load (both WITHOUT and WITH a thermal spec, covering both temperature-series arms of march step (1)); requested-true with the gate never tripping equals a march fed base + transmit at every sample except the LAST at base only (the P6 final-sample convention); `battery_wh = soc · capacity_wh` bit-exactly at every sample (frozen convention 2). |
| `p7_electrical_model_gate_epochs_closed_form` | MILESTONE KEY TEST (`power_transmit_model_p7.rs`, `to_bits` tolerance 0 on fully dyadic fixtures): closed-form gate epochs for the frozen P7 electrical gate rule — PHASE A (zero-resistance floor walk, exact `delta_soc = −0.125` per transmit step): the gate flips OFF at exactly step `k = floor((initial_soc − soc_floor)/0.125) = 4`, the step projecting EXACTLY onto the floor stays ON (at-least rule), the step starting exactly AT the floor is OFF (strict rule), and the SoC holds the floor bit-exactly (the committed base-only solve sheds — the electrical analogue of the C7 clamp-at-floor artifact) while `load_w` drops to the base load (REQUESTED-load semantics); PHASE B (P2 step-6b brownout): a with-transmit demand above the pack's deliverable `voc²/(4r)` sets `candidate.shed`, gating transmit OFF from step 0 while the SoC is far ABOVE the floor, and the committed base-only solve drains at the exact dyadic base-only rate to the floor. |
| `p7_electrical_gate_denies_projected_floor_breach` | `power_transmit_model_p7.rs` (exact — dyadic, `to_bits` tolerance 0): the projected-end-of-step conjunct of the frozen P7 electrical gate evaluates the UNCLAMPED coulomb-count projection, NEVER the P2 solve's floor-clamped `soc_next` — on a zero-resistance walk (transmit `delta_soc = −0.15625`, base `−0.0625`, floor 0.5) whose steps do NOT land on the floor, step 3 starts strictly above the floor (0.53125) but projects to 0.375 BELOW it and gates OFF (a clamped-projection gate would read exactly 0.5 and wrongly transmit through the breach); the committed base-only step then clamps at the floor (the documented artifact), later steps are OFF by the strict rule, and `load_w` / `battery_wh` follow the requested-load and convention-2 identities bit-exactly. |
| `p7_transmit_models_deterministic_replay` | `power_transmit_model_p7.rs` (determinism, `to_bits` tolerance 0): two identical constructions of EACH model (energy and electrical), driven with the same request pattern, produce bit-identical gate flags and samples across ALL channels — no RNG anywhere in P7. |
| `trait_march_with_mock_model_gates_and_channels` | P7 KEY TEST (in-module, `comms/simulation/flow.rs`, `to_bits` tolerance 0): the trait march calls the model once per step IN ORDER with the correct `transmit_requested` flags, suppresses exactly the scripted gated steps (whole-step ZOH), records `transmit_gated` correctly, and forwards `battery_wh` / `load_w` / `soc` / `bus_v` verbatim bit-exactly, with the final sample coming from `final_sample()` and ungated by convention. |
| `run_with_model_rejects_double_power_source` | In-module (`comms/simulation/flow.rs`, message-substring rejection): `run_with_model` with `input.power: Some` is an ambiguous DOUBLE power source — rejected loudly naming both homes (`input.power` / `PowerFlowInput` / `TransmitPowerModel`) BEFORE any model interaction. |
| `run_with_model_rejects_sample_count_mismatch` | In-module (`comms/simulation/flow.rs`, message-substring rejection): a model whose `sample_count` disagrees with the march grid rejects naming BOTH counts, before any model step runs. |
| `electrical_channels_forwarded_from_model` | In-module (`comms/simulation/flow.rs`, exact): the OPTIONAL electrical output channels carry exactly `n` entries when the model supplies them, and stay EMPTY for the `PowerFlowInput` path (the energy tier) and for `power: None`. |
| `run_with_model_rejects_mixed_electrical_channels` | In-module (`comms/simulation/flow.rs`, message-substring rejection): the spec item 6 DEFENSIVE guard — a model that supplies an electrical channel at some samples but not others is rejected loudly at the first inconsistent sample, naming the channel and the sample index (`MIXED soc channel` at a Some-then-None flip, `MIXED bus_v channel` at a None-then-Some flip landing on the final sample) — all-or-nothing per channel, never a silently ragged series. |
| `p7_electrical_gate_epochs_match_standalone_replay` | MILESTONE KEY TEST (`comms_electrical_gate_p7.rs`, plan oracle, grid-quantized, `to_bits` equality on epochs): an under-powered Electrical subsystem in TOTAL eclipse trips the gate mid-pass — the comms `transmit_gate_events` epochs EQUAL the gate-off runs of a standalone `ElectricalModel` replay driven by an INDEPENDENT reconstruction of the `g_effective` series through the same public single homes, and the first gated step index equals the closed-form floor crossing of the dyadic construction (8 transmit steps of exactly 1/32 SoC from full start to the 0.75 floor). |
| `p7_electrical_channels_bit_identical_to_electrical_march` | MILESTONE KEY TEST (`comms_electrical_gate_p7.rs`, `to_bits` tolerance 0): with an oversized battery (the gate never trips) and the link closed at EVERY sample, the comms electrical channels are a pure re-expression of the standalone P6 `electrical_march` over the reconstructed `g_effective` series and the telemetry's own `load_w` channel — `soc` and `bus_v` bit-identical (the consistency test of the plan's P7 gate). |
| `p7_electrical_conservation_through_gating` | `comms_electrical_gate_p7.rs` (frozen convention 2 `to_bits` tolerance 0 + 1e-12 relative conservation): on the gating scenario, per sample — `battery_wh = soc · capacity_wh` bit-exactly; every gated sample has `link_closed` true and an achieved downlink rate of EXACTLY 0.0 (whole-step ZOH suppression); `load_w` is the REQUESTED composition (base + transmit exactly while transmitting, base otherwise); and the C6 data-conservation identity `generated = downlinked + dropped + fill delta` holds at 1e-12 relative at every sample. |
| `p7_energy_tier_leaves_electrical_channels_empty` | `comms_electrical_gate_p7.rs` (`to_bits` tolerance 0): an EnergyBalance-tier powered run populates the five legacy C7 channels and leaves the P7 electrical channels EMPTY (empty-Vec-means-absent); two identical runs are bit-identical on all five legacy channels. |
| `p7_power_none_unchanged_no_electrical_channels` | `comms_electrical_gate_p7.rs` (C6 REGRESSION): a power-less request leaves ALL SEVEN power-group channels empty (the five C7 channels plus `soc` / `bus_v`) under the C6 baseline environment (no sun ephemeris, empty registry) — the power seam is demonstrably never touched. |
| `p7_electrical_attitude_source_rejected` | `comms_electrical_gate_p7.rs` (message-substring rejection + scope accept): rule (f5) — a powered ELECTRICAL-tier downlink request carrying a C9 contact attitude source rejects LOUDLY at the request boundary (the comms power precompute evaluates the frozen default single panel, whose placeholder normal is meaningless under true attitude; silently falling back to analytic array pointing while the RF chain consumes the true attitude would violate the frozen attitude-first incidence convention), while the ENERGY tier keeps ACCEPTING the identical attitude source (the bit-frozen C7 solar math never consumed attitude — the rule is Electrical-only). |
| `p7_electrical_relay_uplink_still_rejected` | `comms_electrical_gate_p7.rs` (message-substring rejection): an Electrical-tier subsystem does NOT soften the loud v1 scope rules — a relay source with a power block still rejects with the rule-(f2) message, an uplink ground source with the rule-(f3) message (relay and uplink power gating stay P7 non-goals). |
| `p7_electrical_channels_accepted_with_power_group` | In-module (`analysis/comms/telemetry.rs`, accept): a present power group accepts the P7 electrical channels when they carry `n` in-bounds entries, when BOTH are empty, and when just ONE is filled — `soc` and `bus_v` are independently optional within a present group (the forward-compatible rule). |
| `p7_electrical_channel_rejections` | In-module (`analysis/comms/telemetry.rs`, message-substring rejection): every P7 electrical-channel shape rule rejects naming the channel — `soc` / `bus_v` wrong length naming both counts; `soc` out of `[0, 1]` and NaN naming the index; negative and non-finite `bus_v` entries naming the index. |
| `p7_electrical_channel_alone_marks_group_present` | In-module (`analysis/comms/telemetry.rs`, message-substring rejection): a non-empty P7 electrical channel ALONE flips the power group to present, so the four core per-sample channels then reject as missing — `soc` / `bus_v` joined the presence disjunction. |
| `initial_battery_wh_bounds_rejected` | In-module (`comms/network/power.rs`, message-substring rejection + boundary accepts): rule (c') — the P7 per-node march start state must be finite and within the CLOSED interval `[floor_wh, capacity_wh]` (single-home getters, never re-derived); below-floor, above-capacity, and non-finite values each reject naming `nodes[k].initial_battery_wh` and the bounds; both exact boundaries are ACCEPTED (mirroring the C6/C7 single-node rule). |
| `node_initial_soc_lowers_to_march_start_state` | `comms_network_service_n4.rs` (`to_bits` tolerance 0): the P7 per-node initial-SoC upgrade — a per-node `initial_soc` of 0.75 is ACCEPTED and lowers to the march start state (the node's battery series starts bit-exactly at the mission single home `PowerSubsystem::initial_battery_wh()`, `0.75 · 64 = 48` Wh dyadic-exact), and a default-SoC (exactly 1.0) run stays bit-identical to the frozen pre-P7 start-FULL behavior across the battery, load, and suppression channels. |
| `node_electrical_tier_rejected_documented_deferral` | `comms_network_service_n4.rs` (message-substring rejection): rule (i1') — a per-node `Electrical`-tier subsystem rejects loudly as a DOCUMENTED P7 deferral (the network march runs the bit-frozen `EnergyBalance` tier only; the N4 gate is per-node and LOAD-VALUED with post-routing load booking, `netflow.rs` `compute_gates` / `finish_step`, which the trait cannot express), and running the energy math would silently discard the node's `ElectricalPowerSpec`; the message tells the caller to downgrade explicitly via `with_fidelity`. |

## Power Transport and Python Surface (P8) Cases

These cases validate milestone P8 of the power master plan: the
`simulate-power` config operation (`native/config/src/dto/power.rs` +
`native/config/src/operations/power.rs` — registry entry with
`needs_spice: true`, `require_full_backend` first, run/validate
parity, one NDJSON row per march sample with the FROZEN column set
`t_et_s` / `soc` / `battery_v` / `battery_i_a` / `bus_v` /
`shunt_p_w` / `array_p_w` / `solar_incident_w` / `load_p_w` / `loads`
map / `shadow_fraction` / `incidence` / `shed`, explicit nulls on the
`EnergyBalance` tier, summary = the P6 `analysis/power/metrics`
single homes); the CLI `leibniz power` subcommand
(`native/cli/src/main.rs`); the python bindings family
(`native/bindings/src/types/power/` specs + results,
`modules/power/compute.rs` `compute_power_simulation`, the 15 FROZEN
python DTO names registered in `types/mod.rs`); the python facade
(`python/src/leibniz/api/power/` — `PowerAnalyzer.simulate`, spec
dataclasses with `to_native()`); example
`examples/python/20_power_budget.py` (the FROZEN golden case); and
the cross-surface golden/parity artifacts
(`validation/baselines/power_p8_python_golden.json` with its FROZEN
tolerances block — times 1e-9 s, soc 1e-12, powers 1e-9 W, volts
1e-9 V, amps 1e-9 A, fractions 1e-12, counts/indices/flags exact;
regenerate ONLY after an intended behavior change via
`LEIBNIZ_REGEN_GOLDEN=1 .venv/bin/pytest
python/tests/api/power/test_golden.py`). The suites run via `cargo
test -p leibniz-config --test power_transport_p8 --test
power_python_parity_p8`, `cargo test -p native-python` (in-module
bindings tests), and `.venv/bin/pytest python/tests/api/power`.
DOCUMENTED cross-surface residue: the python surface propagates
through the unified `SimulationKernel` while config analysis ops use
`PropagationService::propagate`; the two adaptive step sequences
differ at integrator roundoff (~1.2e-8 km on the golden fixture),
which the conical-penumbra flux samples amplify to ~2.2e-12 of SoC —
so the Rust parity test holds the SoC-derived comparisons at the
documented cross-surface bound 1e-11 (module docs of
`power_python_parity_p8.rs`) and every other channel at the artifact
tolerances verbatim. P8 adds no `validation/cases/*.yml` case ids, so
the python documentation guard is unaffected — keeping this section
in sync with the test files is a MANUAL maintenance-rule obligation
(same as P4–P7).

| Case | What It Validates |
| --- | --- |
| `simulate_power_is_registered_with_spice_gate` | `power_transport_p8.rs` (exact): the catalog advertises `simulate-power` (domain `power`, `needs_spice: true`, `implemented: true`) and the analytic backend is rejected up front with a message naming the SPICE requirement, anchored at `/spec`. |
| `simulate_power_example_validates` | `power_transport_p8.rs` (exact): the registry example envelope is present, carries `operation: simulate-power` and `schema_version: "1"`, and its spec passes `registry::validate` (belt-and-braces next to the `roundtrip_examples.rs` auto-test that covers every implemented op). |
| `validate_rejects_unknown_eclipse_model` | `power_transport_p8.rs` (message-substring + run/validate parity): an unknown `eclipse_model` string rejects at `/spec/eclipse_model` naming the offender and both supported ids (`cylindrical`, `conical` — the `environment/eclipse` single home); `run` rejects the same spec with the identical message and path, pre-propagation. |
| `validate_rejects_electrical_tier_without_electrical_block` | `power_transport_p8.rs` (message-substring + run/validate parity): `fidelity: "electrical"` without an `electrical` block rejects at `/spec/power/fidelity` through the core P3 tier rule (`Electrical` requires the component bundle). |
| `validate_rejects_overlapping_mode_schedule` | `power_transport_p8.rs` (message-substring + run/validate parity): overlapping mode-schedule windows reject at `/spec/loads/0` through the core P5 disjointness rule (`mode schedule windows`, `disjoint`). |
| `validate_rejects_bad_panel_normal` | `power_transport_p8.rs` (message-substring + run/validate parity): a non-unit panel `normal_b` rejects at `/spec/panels/0` through the core 1e-9 unit-vector rule. |
| `validate_rejects_unknown_transmitter_load` | `power_transport_p8.rs` (message-substring + run/validate parity): a `comms_transmit` load source naming a transmitter absent from `loads.transmit_loads_w` rejects at `/spec/loads/0` naming the ghost transmitter and the single home. |
| `validate_rejects_nonpositive_sample_step` | `power_transport_p8.rs` (message-substring + run/validate parity): `sample_step_s: 0.0` rejects at `/spec/sample_step_s` (`strictly positive`). |
| `energy_tier_rows_carry_null_electrical_columns` | `power_transport_p8.rs` (exact): an `EnergyBalance`-tier run reports `fidelity: "energy_balance"` and EVERY row serializes the four electrical columns (`battery_v`, `battery_i_a`, `bus_v`, `shunt_p_w`) as EXPLICIT nulls (fixed self-describing column set, no `skip_serializing_if`) while the required channels stay finite. |
| `rows_are_bit_identical_to_direct_service_run` | MILESTONE KEY TEST (`power_transport_p8.rs`, `to_bits` tolerance 0): the transport adds NO arithmetic — every f64 channel, the shed flag, and every entry of the FROZEN per-row `loads` map (channel names `base` / `comms:x-tx` / `payload:imager`) is bit-identical to a direct `PowerSimulationService` run of the same lowered electrical-tier request. |
| `summary_matches_analysis_metrics_exactly` | `power_transport_p8.rs` (`to_bits` tolerance 0): every summary number equals the `analysis/power/metrics` single-home outputs exactly — `min_soc` (soc/epoch/index), `dod_margin` (via the `BatterySpec::soc_floor` single home), `battery_throughput_fec`, the `worst_eclipse` block, `energy_shares`, grid-quantized `shed_events` + `shed_step_count`, and the `per_orbit` block present ONLY because the spec carries `orbit_period_s`. |
| `golden_simulate_power_pinned_constants` | MILESTONE KEY TEST (`power_transport_p8.rs`, abs tolerances: times 1e-9 s, soc 1e-12, powers 1e-9 W, volts 1e-9 V): the fixed electrical-tier LEO case against the mock fixed-sun backend reproduces the pinned `GOLDEN_*` constants (sample count exact, first/mid/last soc, mid battery_v, the mid-orbit umbra array power of exactly 0.0 W locking the eclipse geometry, min_soc); regenerate via the `--ignored regen_print_golden_constants` helper. |
| `ndjson_json_carries_ok_true_and_counts` | `power_transport_p8.rs` (exact): the top-level json carries `ok: true` (the NDJSON framing requirement), `operation: simulate-power`, a `sample_count` equal to the row count, and the echoed `time_span_et_s`. |
| `power_spec_constructors_delegate_validation_errors` | MILESTONE KEY TEST (in-module, `native/bindings/src/types/power/specs.rs`, message-substring): invalid spec inputs raise `ValueError` carrying the CORE field-naming message (validation delegated, never re-derived at the binding) — a zero charge efficiency (`battery charge_efficiency`), a non-monotone voc table (`voc table soc must be strictly increasing`), a non-unit panel normal (`panel normal_b`). |
| `pointing_fidelity_topology_eclipse_strings_parse_exhaustively` | MILESTONE KEY TEST (in-module, `types/power/specs.rs`, message-substring): every accepted pointing / fidelity / topology / eclipse-model string constructs and every unknown string rejects listing ALL accepted values; the pairing rules hold both ways (`body_fixed_lvlh` requires / `sun_tracking` rejects `normal_lvlh`; `peak_power_tracking` requires / `direct_energy_transfer` rejects `mppt_efficiency`). |
| `power_load_staticmethods_construct_and_reject` | MILESTONE KEY TEST (in-module, `types/power/specs.rs`, message-substring): all four `PowerLoad` staticmethods (`base` / `mode_schedule` / `comms_transmit` / `payload_duty`) construct; an overlapping mode schedule rejects through the core disjointness rule; plain `PowerLoad(...)` construction rejects directing to the staticmethods. |
| `result_from_core_maps_channels_and_none_electrical_group` | MILESTONE KEY TEST (in-module, `native/bindings/src/types/power/results.rs`, `to_bits` tolerance 0): an absent electrical telemetry group maps to `None` getters (never empty arrays), every required channel and named load channel round-trips bitwise as numpy, an unknown load-channel name raises `ValueError` naming it, and every cached metric scalar equals a direct `analysis/power` metric call bit-exactly. |
| `register_exports_power_dtos` | Scaffold lock (in-module, `native/bindings/src/types/mod.rs`, exact): `types::register` exports all 15 FROZEN P8 python names — `SolarArray`, `Battery`, `PowerLoads`, `SolarCell`, `ArrayCircuit`, `ArrayThermal`, `BatteryCell`, `BatteryPack`, `Eps`, `ElectricalPower`, `PowerSubsystem`, `Panel`, `PanelArray`, `PowerLoad`, `PowerSimulationResult`. |
| `test_energy_tier_leo_run_channels` | MILESTONE KEY TEST (`python/tests/api/power/test_simulation.py`, exact): an `EnergyBalance`-tier LEO march through `PowerAnalyzer.simulate` carries every required channel at the sample count with float64/bool dtypes, keeps SoC inside `[0,1]` with `soc[0]` exactly the configured `initial_soc`, and the cylindrical eclipse channel is BINARY (exact 0.0 umbra dips plus exact 1.0 sunlit samples). |
| `test_electrical_tier_leo_run_channels` | MILESTONE KEY TEST (`test_simulation.py`, exact sign checks): the electrical tier populates all four electrical channels (float64, positive battery voltage) and SoC marches with step-START ZOH semantics — non-increasing across full-shadow steps, non-decreasing across full-sun low-load steps. |
| `test_energy_tier_electrical_channels_are_none` | `test_simulation.py` (exact): the `EnergyBalance` tier carries `None` for `battery_v` / `battery_i_a` / `bus_v` / `shunt_p_w` (never empty arrays — the empty-Vec-means-absent group mapped to python). |
| `test_load_channels_sum_to_total` | MILESTONE KEY TEST (`test_simulation.py`, 1e-12 relative + exact): the FROZEN channel-name list is `base` / `modes` / `comms:x-tx` / `payload:imager`; the left-to-right channel sum equals an independently reconstructed requested total (half-open windows, ZOH) within 1e-12 relative and equals the served `load_p_w` EXACTLY (`np.array_equal`) on non-shed samples. |
| `test_back_to_back_runs_bitwise_identical` | MILESTONE KEY TEST (`test_simulation.py`, bitwise): two identical `simulate` calls replay `np.array_equal`-identical on every channel (required, electrical, per-source loads), the shed events, and every metric scalar — no RNG anywhere in the march. |
| `test_attitude_first_incidence` | MILESTONE KEY TEST (`test_simulation.py`, 1e-12 abs): the P4 oracle end-to-end — synthetic sun-tracking quaternion telemetry (`AttitudeTelemetry` + one-panel `PanelArray`) yields `incidence` exactly 1.0 within 1e-12 on every sunlit sample (`incidence = max(0, dot(R(q_bi) * normal_b, sun_dir_inertial))`). |
| `test_comms_analyzer_surface_unchanged` | `test_simulation.py` (exact): the live comms surface stays intact (`link_budget` / `contacts` / `schedule`) and the RETIRED data-flow simulate surface stays absent (`CommsAnalyzer.simulate`, `_native.simulate_comms`). |
| `test_specs_lower_to_native` | `python/tests/api/power/test_specs.py` (exact type checks): every power spec dataclass lowers via `to_native()` to its `_native` DTO on the canonical electrical numbers (both pointing modes, the full electrical bundle, subsystem with `initial_soc`, panels, all four load-source dataclasses), and `AttitudeTelemetry` IS the comms spec class (single python home, re-exported never redefined). |
| `test_spec_validation_errors_raise_value_error` | `test_specs.py` (message-substring): invalid inputs raise `ValueError` carrying the CORE message naming the offending field — a DoD limit outside (0, 1], a non-unit panel normal, overlapping mode-schedule windows. |
| `test_power_subsystem_tier_rules` | `test_specs.py` (exact): the P3 fidelity rules on the python surface — `fidelity="electrical"` without an electrical block rejects; the default tier is `energy_balance`; attaching the electrical block flips the `fidelity` getter to `electrical`; an explicit `energy_balance` downgrade sticks. |
| `test_golden_reproduces_committed_baseline` | MILESTONE KEY TEST (`python/tests/api/power/test_golden.py`, the FROZEN artifact tolerances: times 1e-9 s abs, soc 1e-12, powers 1e-9 W, volts 1e-9 V, amps 1e-9 A, fractions 1e-12, counts/indices/flags exact): a fresh run of the FROZEN example-20 case reproduces `validation/baselines/power_p8_python_golden.json` — the echoed `case` block exactly, the pinned channel samples (first/second/quarter/half/last indices, the comms `pinned_indices` idiom) per-channel, and the P6 summary scalars; `LEIBNIZ_REGEN_GOLDEN=1` rewrites the artifact instead. |
| `test_back_to_back_runs_are_bitwise_identical` | `test_golden.py` (bitwise): two back-to-back in-process runs of the golden case agree `np.array_equal`-identical on every channel, load channel, shed event, and metric scalar — the determinism invariant of the committed baseline. |
| `test_parity_python_vs_cli` | `test_golden.py` (env-gated on `LEIBNIZ_CLI` + `LEIBNIZ_CSPICE`, marked `external`; the artifact tolerances — times 1e-9 s, soc 1e-12, W/V/A 1e-9, fractions 1e-12, shed exact): the equivalent `simulate-power` envelope through the built `leibniz power` binary reproduces every per-sample NDJSON channel against the in-process python result; when the env vars are absent the test SKIPS and python-vs-CLI parity is recorded as a deferral (the in-process Rust fallback below covers the same fixture). |
| `config_op_matches_committed_python_baseline` | MILESTONE KEY TEST (`native/config/tests/power_python_parity_p8.rs`; artifact tolerances — times 1e-9 s, powers 1e-9 W, volts 1e-9 V, amps 1e-9 A, fractions 1e-12, counts/indices/shed exact — with the SoC-derived comparisons at the DOCUMENTED cross-surface bound 1e-11, see the module docs): the config-op transport lowering rebuilds the `simulate-power` envelope from the artifact's `case` block, runs it in-process against the real `NativeSpiceBackend` with the exact conftest kernel set, and reproduces the stored python-surface numbers — closing the systematic-lowering-divergence gap between the bindings path and the config path on the SAME fixture; skips with a printed note only when libcspice or the repo kernels are absent (tooling FALLBACK, not dependency). |

## Mission-Life Degradation (P9) Native Cases

These cases validate milestone P9 of the power master plan:
mission-life degradation — the spec surface
`native/core/src/mission/power/degradation.rs`
(`ArrayDegradationSpec` / `BatteryDegradationSpec` / `DegradationSpec`
with the half-open [0, 1) fade-rate window, the `mission_start_et_s`
begin-of-life epoch, and the `PowerSubsystem::with_degradation`
Electrical-tier-only rule); the factor math
`native/core/src/power/degradation/` (`SECONDS_PER_JULIAN_YEAR` =
31 557 600 s, `years_since` with the clamp-at-zero rule, the compound
`AnnualRate` / interpolated-and-held `BolEol` array factor applied on
the CURRENT axis as effective-irradiance scaling, the battery
calendar-compound × cycle-linear capacity factor floored at
`MIN_BATTERY_CAPACITY_FACTOR`, `fec_from_soc_series` — the documented
bit-exact mirror of `analysis::power::metrics::battery_throughput_fec`
— and `DegradationModels::snapshot_at`); the march coupling
`native/core/src/power/simulation/march.rs` (`DegradationMarchInput`,
step-START factor evaluation on product-rule grid times, capacity fade
folded via `BatteryPackModel::with_capacity_factor`, FEC accumulation
excluding the discarded final step, temperature from UNDEGRADED flux)
and the `PowerSimulationService` consumption plus the
`ElectricalModel::new` comms-coupled v1 guard
(`power/simulation/transmit.rs`); the optional three-channel telemetry
group (`analysis/power/telemetry.rs` rule 6); the `simulate-power`
degradation block (`native/config/src/dto/power.rs` +
`operations/power.rs` — pointer-anchored lowering, three appended row
columns with explicit nulls, the `degradation_modeled` flag); and the
python surface (`ArrayDegradation` / `BatteryDegradation` /
`PowerDegradation` DTOs + dataclasses, the `PowerSubsystem`
`degradation` argument, the three `PowerSimulationResult` getters).
The suites run via `cargo test -p native-core --test
power_specs_degradation_p9 --test power_degradation_models_p9 --test
power_degradation_march_p9 --test power_degradation_service_p9`,
`cargo test -p leibniz-config` (the in-module
`operations/power.rs` tests), and `.venv/bin/pytest
python/tests/api/power/test_degradation.py`. P9 adds no
`validation/cases/*.yml` case ids, so the python documentation guard
is unaffected — keeping this section in sync with the test files is a
MANUAL maintenance-rule obligation (same as P4–P8).

| Case | What It Validates |
| --- | --- |
| `array_degradation_spec_variants_accepted_through_degradation_spec` | `power_specs_degradation_p9.rs` (exact f64 getter echo): both `ArrayDegradationSpec` variants (`AnnualRate`, `BolEol`) validate through `DegradationSpec::new` and read back exactly, including a NEGATIVE `mission_start_et_s` (any finite TDB epoch is legal). |
| `battery_degradation_spec_getters_echo_inputs` | `power_specs_degradation_p9.rs` (`to_bits` tolerance 0): `BatteryDegradationSpec` getters echo `calendar_fade_per_year` / `cycle_fade_per_fec` / `initial_fec` bit-exactly. |
| `battery_degradation_initial_fec_none_resolves_to_exactly_zero` | `power_specs_degradation_p9.rs` (`to_bits` tolerance 0): an `initial_fec` of `None` resolves to EXACTLY `0.0` (a fresh battery — the `coulombic_efficiency` `Option` idiom). |
| `degradation_spec_both_components_none_is_legal` | `power_specs_degradation_p9.rs` (exact): BOTH components `None` is accepted (the harmless-empty convention — zero degradation) with both getters `None`. |
| `degradation_spec_getters_echo_inputs` | `power_specs_degradation_p9.rs` (exact): the full three-field spec reads back through `mission_start_et_s()` / `array()` / `battery()`. |
| `annual_rate_window_rejections_name_field_and_bound` | `power_specs_degradation_p9.rs` (message-substring rejection + boundary accept): `rate_per_year` outside the half-open [0, 1) window (negative / NaN / infinite / exactly `1.0`) rejects naming the field and the strictly-below-1 bound; exactly `0.0` is ACCEPTED (zero degradation). |
| `bol_eol_window_rejections_name_field_and_bound` | `power_specs_degradation_p9.rs` (message-substring rejection + boundary accepts): `bol_factor` / `eol_factor` outside (0, 1] and `eol_factor > bol_factor` each reject naming the field and bound (`bol_factor` exactly `1.0` and EQUAL factors accepted — monotone non-increasing life); non-positive / NaN `eol_years` rejects (finite strictly positive). |
| `battery_fade_window_rejections_name_field_and_bound` | `power_specs_degradation_p9.rs` (message-substring rejection + boundary accepts): both battery fade rates live in the half-open [0, 1) window (`0.0` accepted, `1.0` rejected naming the field); negative / NaN `initial_fec` rejects (finite non-negative). |
| `mission_start_et_s_rejections_name_field` | `power_specs_degradation_p9.rs` (message-substring rejection): NaN / ±infinite `mission_start_et_s` rejects naming the field (a finite absolute TDB epoch is required). |
| `degradation_spec_cascades_component_rejections` | `power_specs_degradation_p9.rs` (message-substring rejection): the aggregate `DegradationSpec::new` rejects an invalid component with the component's OWN message (the single validation home cascades). |
| `with_degradation_on_electrical_tier_validates_and_getter_returns_it` | `power_specs_degradation_p9.rs` (exact): `with_degradation` on an Electrical-tier subsystem validates and the `degradation()` getter returns the attached spec. |
| `with_degradation_on_energy_balance_tier_is_rejected_naming_the_tier` | `power_specs_degradation_p9.rs` (message-substring rejection): degradation on the default `EnergyBalance` tier (the bit-frozen C7 path) rejects naming BOTH tiers — the P9 Electrical-tier-only rule. |
| `subsystem_without_degradation_has_none_getter` | `power_specs_degradation_p9.rs` (exact): a subsystem never given a degradation spec returns `None` from the getter. |
| `power_subsystem_clone_partial_eq_round_trip_with_degradation` | `power_specs_degradation_p9.rs` (exact): the new field participates in `Clone` / `PartialEq` — a degraded subsystem clones equal and compares UNEQUAL to the same subsystem without degradation. |
| `annual_rate_closed_form_over_synthetic_years` | MILESTONE KEY TEST (`power_degradation_models_p9.rs`, 1e-12 relative): the compound `AnnualRate` factor equals the `(1 − rate)^years` closed form over the synthetic years sweep (0 to 25 years), and integer years also agree with the `powi` form within 1e-12 relative. |
| `annual_rate_zero_gives_exactly_one_at_every_years` | `power_degradation_models_p9.rs` (`to_bits` tolerance 0): a rate of exactly `0.0` gives a factor of EXACTLY `1.0` at every years value (`1.0.powf(x)` is exact in IEEE 754 — the zero-degradation closed form). |
| `battery_calendar_closed_form_over_synthetic_years` | `power_degradation_models_p9.rs` (1e-12 relative + `to_bits` 0): the battery calendar factor matches the compound `(1 − rate)^years` closed form over the sweep (integer years vs `powi` too); a zero calendar fade gives exactly `1.0` everywhere. |
| `annual_rate_fail_soft_non_finite_or_negative_years_gives_bol_factor` | `power_degradation_models_p9.rs` (`to_bits` tolerance 0): NaN / ±infinite / negative `years` fail-soft to the years-0 factor (exactly `1.0`) for both the array and battery calendar models — NaN never leaks into the hot path. |
| `bol_eol_anchors_bit_exact_midpoint_and_monotone` | `power_degradation_models_p9.rs` (`to_bits` 0 anchors + 1e-15 midpoint + monotone property): `BolEol` returns `bol_factor` bit-exactly at years 0 and `eol_factor` bit-exactly at and BEYOND `eol_years` (HOLD, no extrapolation); the midpoint equals the arithmetic mean within 1e-15; the factor is monotone non-increasing over a dense deterministic sweep. |
| `years_since_clamps_converts_and_fail_softs` | `power_degradation_models_p9.rs` (exact / `to_bits` 0): epochs BEFORE mission start clamp to `0.0` years; exactly one `SECONDS_PER_JULIAN_YEAR` elapsed gives exactly `1.0`; non-finite inputs fail-soft to `0.0`. |
| `fec_on_dyadic_triangle_wave_is_exact` | MILESTONE KEY TEST (`power_degradation_models_p9.rs`, exact — tolerance 0): N dyadic triangle-wave SoC cycles (1/8 steps — every delta, half-delta, and running sum exactly representable) count EXACTLY N through `fec_from_soc_series` for N in {1, 3, 10}. |
| `fec_on_sampled_sinusoid_matches_cycle_count` | `power_degradation_models_p9.rs` (1e-12 absolute): a sampled SoC sinusoid of N full cycles (64 samples per cycle) counts N FEC within 1e-12 — the plan's synthetic-sinusoid oracle. |
| `fec_edge_cases_empty_single_and_non_finite` | `power_degradation_models_p9.rs` (exact): empty and single-sample series give `0.0`; non-finite deltas are SKIPPED (fail-soft) while the finite legs still count exactly. |
| `cycle_factor_closed_form_and_clamp` | `power_degradation_models_p9.rs` (1e-15 absolute + exact clamps): the LINEAR cycle factor `1 − fade · fec` closed form; huge FEC counts clamp to exactly `0.0`; negative FEC clamps to the fec-0 factor and non-finite FEC fail-softs to exactly `1.0`. |
| `capacity_factor_composition_and_floor` | `power_degradation_models_p9.rs` (1e-15 absolute + `to_bits` 0 floor): the combined factor equals calendar × cycle over a years/FEC grid; constructed extreme rates land EXACTLY on the frozen `MIN_BATTERY_CAPACITY_FACTOR` floor and never drop below it. |
| `degraded_mpp_monotone_decreasing_and_current_axis_equivalence` | MILESTONE KEY TEST (`power_degradation_models_p9.rs`, property + 1e-12 / 2e-8 relative): the degraded-MPP property — MPP power monotone non-increasing over a 0-to-20-year sweep and STRICTLY decreasing between consecutive integer years — plus the CURRENT-AXIS equivalence against the P1 `SolarArrayModel`: at fixed voltages the g-scaled current equals factor × unscaled current within 1e-12 relative (the exact linearity), the searched MPP current within 2e-8 relative (golden-section wander documented in-test), and the MPP voltage unchanged within the 1e-6 V bracket tolerance. |
| `snapshot_at_matches_individual_model_calls_bit_exactly` | `power_degradation_models_p9.rs` (`to_bits` tolerance 0): `DegradationModels::snapshot_at(epoch, fec)` reproduces `years_since` and every individual model method (array factor, calendar, cycle, capacity) bit-exactly — the ONE composition home. |
| `snapshot_at_absent_components_contribute_exact_ones` | `power_degradation_models_p9.rs` (`to_bits` tolerance 0): an absent array model contributes an array factor of EXACTLY `1.0`; an absent battery model contributes all three battery factors EXACTLY `1.0`; both absent is all-ones with years still computed. |
| `identical_lowerings_produce_bit_identical_factors` | `power_degradation_models_p9.rs` (determinism, `to_bits` tolerance 0): two independent `DegradationModels::from_spec` lowerings compare equal and replay every snapshot field bit-identically over a 101-point epoch/FEC sweep — no RNG anywhere in P9. |
| `pack_capacity_factor_unit_block` | `power_degradation_march_p9.rs` (`to_bits` 0 + 1e-15 relative + 1e-12): the `BatteryPackModel::with_capacity_factor` unit block — the default factor of exactly `1.0` is BIT-INERT on `capacity_ah` / `delta_soc` / terminal voltage (hand-computed pre-P9 values); the validation window rejects `0.0` / negative / NaN / above-1 naming `capacity_factor` and accepts `1.0` and tiny positive values; a factor of `0.5` halves `capacity_ah` and doubles `delta_soc` within 1e-15 relative; charging at exactly the P2 headroom current still lands SoC at `1.0` within 1e-12 under fade (coulomb counting and the charge cap both read capacity through `capacity_ah()` — mutual consistency). |
| `march_zero_degradation_bit_identity` | MILESTONE KEY TEST (`power_degradation_march_p9.rs`, `to_bits` tolerance 0): the same synthetic eclipse-cycle input run three ways — degradation `None`, an all-zero-rate spec, and a both-components-absent spec — is bit-identical on ALL shared output channels; the baseline carries the three P9 channels EMPTY while both degraded runs carry exactly n entries of EXACTLY `1.0` factors with `battery_fec` starting (and, for the absent-component run, staying) exactly `0.0`. |
| `march_constant_rate_closed_forms_over_mission_years` | MILESTONE KEY TEST (`power_degradation_march_p9.rs`, 1e-12 / 1e-9 relative): over 10 synthetic Julian years (501 samples), `array_degradation_factor[i]` equals `(1 − 0.03)^years_i` within 1e-12 relative (years from the frozen product-rule `t_i`); `array_p_w[i]` equals factor × the undegraded run's power within 1e-9 relative (PPT + the current-axis linearity); with SoC pinned at exactly `1.0` (all net shunted) `battery_fec` stays exactly `0.0` and `battery_capacity_factor` matches the pure calendar closed form `(1 − 0.02)^years_i` within 1e-12 relative. |
| `march_fec_evolution_mirrors_soc_series` | `power_degradation_march_p9.rs` (`to_bits` 0 mirror + 1e-12 absolute): on a genuinely cycling fixture, `battery_fec[0]` equals `initial_fec` exactly (step-START semantics), every sample bit-equals an inline left-to-right mirror accumulation (the `battery_throughput_fec` op order), agrees with `initial_fec + fec_from_soc_series(soc[0..=i])` within 1e-12, is non-decreasing, and takes NO contribution from the final sample's discarded step. |
| `march_balance_identity_survives_degradation` | `power_degradation_march_p9.rs` (1e-12 relative): with BOTH degradations active on a non-trivial DET config (harness losses, taper, eclipse blocks, multi-year steps so the factors genuinely move), the frozen convention-3 balance identity `array_p_w = load_p_w + battery_p_w + shunt_p_w + loss_p_w` holds at every step. |
| `march_degradation_does_not_touch_absorbed_flux` | `power_degradation_march_p9.rs` (`to_bits` tolerance 0): with a thermal model attached, `array_temp_k` is BIT-IDENTICAL between the degraded and undegraded runs of the same `g` series while the electrical channels demonstrably differ — the frozen P9 decision that degradation reduces electrical conversion, never the absorbed flux. |
| `march_degraded_replay_bit_identical` | `power_degradation_march_p9.rs` (determinism, `to_bits` tolerance 0): two identical degraded runs (BolEol array + full battery fade) are bit-identical on every output channel including the three P9 channels — no RNG anywhere in the power march. |
| `march_rejects_non_finite_grid_start` | `power_degradation_march_p9.rs` (message-substring rejection): a degradation coupling with NaN / ±infinite `grid_start_et_s` rejects loudly naming the field (a finite absolute TDB epoch is required). |
| `service_zero_degradation_bit_identical_to_p6` | MILESTONE KEY TEST (`power_degradation_service_p9.rs`, `to_bits` tolerance 0): the plan's zero-degradation gate through the WHOLE service — degradation absent vs zero-rate spec vs both-components-absent on the zero-load eclipse fixture: every P6 channel bit-identical across all three runs; the absent run carries all three P9 channels EMPTY; both degraded runs carry unit factors and exactly-`0.0` FEC at every sample. |
| `service_zero_rate_degradation_with_load_bit_identical_p6_channels` | `power_degradation_service_p9.rs` (`to_bits` tolerance 0): the loaded companion — the eclipse swing genuinely discharges, so the zero-rate run's FEC accumulates (seeded at exactly `0.0`, non-decreasing) while every P6 channel STAYS bit-identical across all three runs (exactly-`1.0` factors are bit-inert), and the empty-components run's FEC stays exactly `0.0`. |
| `service_degraded_run_matches_closed_form_array_factor` | `power_degradation_service_p9.rs` (1e-12 absolute): an end-to-end degraded run (mission aged 5 Julian years before the span) reproduces `(1 − rate)^years_i` at every sample from the frozen product-rule grid times, sits strictly below (and in exact closed-form ratio to) the 5-years-earlier factor, and — with no battery component — carries exactly-`1.0` capacity factors and exactly-`0.0` FEC; the returned telemetry re-validates. |
| `service_degradation_does_not_touch_incident_channels` | `power_degradation_service_p9.rs` (`to_bits` tolerance 0): `solar_incident_w`, `shadow_fraction`, and `incidence` are bit-identical between the degraded and undegraded service runs (degradation reduces electrical conversion only) while the degraded sunlit `array_p_w` demonstrably drops. |
| `telemetry_degradation_group_validation_rules` | `power_degradation_service_p9.rs` (accept + message-substring rejection): the rule-6 group contract — absent group accepted; a PARTIAL group rejects naming the short channel (either direction); the full group accepted; factors outside [0, 1] reject naming channel and index; NaN `battery_fec` rejects naming the index. |
| `subsystem_degradation_requires_electrical_tier_and_precedence_resolves` | `power_degradation_service_p9.rs` (message-substring rejection + `to_bits` tolerance 0): `with_degradation` without `with_electrical` rejects naming the tier rule; the same subsystem after `with_electrical` is accepted; a degraded subsystem carried on `Spacecraft::with_power` resolves through the P3 precedence single home bit-identically to the explicit-field run, INCLUDING the degradation group. |
| `transmit_electrical_model_rejects_degradation_carrying_subsystem` | `power_degradation_service_p9.rs` (message-substring rejection): the comms-coupled v1 guard — `ElectricalModel::new` rejects a degradation-carrying subsystem naming degradation and pointing at the standalone `PowerSimulationService`; the same subsystem WITHOUT degradation still constructs (regression). |
| `service_degraded_replay_bit_identical` | `power_degradation_service_p9.rs` (determinism, `to_bits` tolerance 0): two identical degraded service runs replay bit-identically on every P6 channel AND the three P9 channels; the fixture is genuinely degraded (both factor channels strictly below `1.0`, FEC seeded at the configured `2.0` exactly). |
| `service_initial_fec_passes_through_to_first_sample` | `power_degradation_service_p9.rs` (`to_bits` tolerance 0): `battery_fec[0]` equals the configured `initial_fec` (3.5) EXACTLY, `battery_capacity_factor[0]` bit-equals the single-home composition `snapshot_at(span_start, initial_fec)`, and FEC is non-decreasing from the seeded count. |
| `validate_accepts_degradation_block` | MILESTONE KEY TEST (in-module, `native/config/src/operations/power.rs`, accept): a full `simulate-power` envelope spec with a degradation block passes the Context-free `validate` — for BOTH array model variants (`annual_rate` and `bol_eol`). |
| `validate_rejects_unknown_degradation_field` | In-module (`operations/power.rs`, exact kind/path + message-substring): an unknown field inside the degradation block rejects as a Parse error at `/spec` naming the field (`deny_unknown_fields`). |
| `validate_rejects_unit_array_fade_rate_at_array_pointer` | In-module (`operations/power.rs`, exact path + message-substring): an array fade rate of exactly `1.0` (the half-open [0, 1) window) rejects ANCHORED at `/spec/power/degradation/array` — the component pointer, not the aggregate — naming `rate_per_year`. |
| `validate_rejects_degradation_on_energy_balance_tier` | In-module (`operations/power.rs`, exact path + message-substring): a degradation block on an `energy_balance`-tier spec rejects at `/spec/power/degradation` with the core Electrical-tier-only message; `run` rejects identically pre-propagation (run/validate parity through the shared Context-free lowering). |
| `validate_rejects_negative_initial_fec_at_battery_pointer` | In-module (`operations/power.rs`, exact path + message-substring): a negative `initial_fec` rejects at `/spec/power/degradation/battery` with the core field-naming message. |
| `output_rows_carry_degradation_columns_by_group_presence` | In-module (`operations/power.rs`, exact): the three P9 row columns (`array_degradation_factor`, `battery_capacity_factor`, `battery_fec`) serialize as EXPLICIT nulls with `degradation_modeled: false` when the telemetry group is absent, and carry the per-sample values with `degradation_modeled: true` when present; the `ok: true` framing stays untouched. |
| `test_degradation_specs_lower_to_native` | `python/tests/api/power/test_degradation.py` (exact type checks): the three P9 dataclasses lower via `to_native()` for both array variants, battery with and without prior FEC history, and the components-absent zero-degradation block. |
| `test_array_degradation_parameter_groups_are_mutually_exclusive` | `test_degradation.py` (message-substring): NEITHER group, BOTH groups, and a partial BOL/EOL trio each raise `ValueError` naming the two legal `ArrayDegradation` parameter groups. |
| `test_degradation_validation_errors_name_the_field` | `test_degradation.py` (message-substring): invalid parameters (unit fade rate, negative `initial_fec`, negative `cycle_fade_per_fec`, NaN `mission_start_et_s`) raise `ValueError` carrying the CORE field-naming messages (validation delegated via `to_py_err`, never re-derived). |
| `test_power_subsystem_degradation_requires_electrical_tier` | `test_degradation.py` (message-substring + exact): a degradation block on a subsystem without an electrical block raises the core Electrical-tier message; with the block it lowers and the `fidelity` getter reads `electrical`. |
| `test_degraded_run_exposes_degradation_channels` | MILESTONE KEY TEST (`test_degradation.py`, exact): the degraded electrical LEO run exposes all three degradation getters as numpy float64 arrays parallel to `times_et_s`, factors in (0, 1] (strictly below 1 — the mission is 5 years old), a non-decreasing FEC count, and `battery_fec[0]` exactly the configured `initial_fec`. |
| `test_absent_degradation_is_none_and_bit_stable` | MILESTONE KEY TEST (`test_degradation.py`, bitwise `np.array_equal`): the run without degradation returns `None` from all three getters (never empty arrays), shares the degraded run's deterministic grid, and replays bit-identically on every shared channel through the P9-touched code path. |
| `test_zero_rate_degradation_is_bit_identical_to_absent` | MILESTONE KEY TEST (`test_degradation.py`, bitwise `np.array_equal` + exact): an all-zero-rate degradation block yields factors of EXACTLY `1.0` at every sample and every shared channel bit-identical to the absent-degradation run. |
| `test_annual_rate_closed_form_at_last_sample` | MILESTONE KEY TEST (`test_degradation.py`, 1e-12 absolute): the array factor at the LAST sample equals `(1 − r)^((t_last − mission_start) / 31 557 600)` within 1e-12 — the frozen Julian year and step-START evaluation surfacing end-to-end through the python facade. |

## Contact Scheduling and Station Contention (C8) Native Cases

These cases validate the comms C8 contact-scheduling layer: the
schedulable-opportunity type and its FROZEN total processing order
(`native/core/src/comms/scheduling/opportunity.rs`), the deterministic
greedy priority scheduler with per-station antenna capacity,
setup/teardown busy gaps, the strict-overlap/touching-allowed rule, no
preemption, and the trim rule with its `min_contact_s` floor
(`native/core/src/comms/scheduling/scheduler.rs`), the
conflict/utilization metrics arithmetic
(`native/core/src/comms/scheduling/metrics.rs`), the rayon
contact-opportunity batch with the frozen mean/peak achievable-rate
derivation (`native/core/src/comms/scheduling/batch.rs`), the
`GroundTerminalSpec` scheduling-capacity fields
(`native/core/src/comms/network/terminal.rs`), and the
scheduled-INTERSECT-link-closed drain gate on the data-flow simulation
(`native/core/src/comms/simulation/service.rs`). They run as in-module
`cargo test -p native-core` unit tests (`#[cfg(test)]` modules inside
the six files above), plus the transport-layer additions (the
`comms-schedule` operation — `CommsScheduleDto` /
`ScheduleSpacecraftDto` mirror DTOs and the `GroundTerminalDto`
capacity fields in `native/config/src/dto/comms.rs`, plus historical
coverage for the optional `schedule` block on the retired `simulate-comms`
data-flow surface, and the lowering / validate
mirrors / row shaping and their `#[cfg(test)]` module in
`native/config/src/operations/comms.rs`) run via
`cargo test -p leibniz-config`, plus the public-API integration file
`native/core/tests/comms_scheduling_c8.rs`
(`cargo test -p native-core --test comms_scheduling_c8`), not part of
the `cargo test -p native-core --test validation` target above. C8
adds no `validation/cases/*.yml` case ids and no baselines, so the
documentation-guard scan
(`python/tests/validation/test_validation_documentation.py`) is
unaffected. The historical data-flow transport envelope carried NO
`schedule` key and stayed byte-locked to the pre-C8 shape
(`simulate_comms_example_locks_no_schedule_key` pins that legacy
regression). C8 is fully
deterministic — no RNG anywhere in the production scheduling layer;
the seeded sweeps below use test-side `SeededRng` substreams only.
External cross-validation baselines arrive with C10.

| Case | What It Validates |
| --- | --- |
| `contention_two_sat_one_station_known_optimum` | MILESTONE KEY TEST (integration, `comms_scheduling_c8.rs`, plan oracle: constructed contention with the known greedy outcome — exact dyadic, `to_bits` tolerance 0): hand-built `ContactOpportunity` pairs on one `antenna_count = 1` station with 64 s setup/teardown, through PUBLIC paths (including the `&dyn ContactScheduler` trait object) — without trimming the priority-2 sat-a wins whole (busy exactly `[960, 1600]`, volume exactly `8e6·512`) and sat-b is rejected `NoFreeAntenna`; with a permissive 64 s floor sat-b trims to exactly `[1664, 1792]` (busy touching sat-a's busy end at 1600, volume exactly `4e6·128`); with a strict 256 s floor the 128 s candidate rejects `TrimBelowFloor`; emission order = the frozen processing order. |
| `no_overlap_per_antenna_invariant_property` | MILESTONE KEY TEST (integration, `comms_scheduling_c8.rs`, plan oracle: per-antenna no-overlap — EXACT by construction, dyadic epochs): seeded property sweep (`SeededRng::substream(0xC8C8, "comms.tests.scheduling.c8")`, 120 cases, 1–3 stations, `antenna_count` 1..=3, trimming alternating on/off with floor 32 s) — per-antenna busy intervals pairwise non-conflicting under the FROZEN strict-overlap rule (touching allowed); every opportunity exactly once across contacts XOR rejected (used-flag bipartite match); contact intervals contained in their opportunity windows (untrimmed bit-equal); busy fields bit-equal `start − setup` / `end + teardown`; trimmed durations at least the floor. |
| `deterministic_replay_and_permutation_stability` | MILESTONE KEY TEST (integration, `comms_scheduling_c8.rs`, determinism, `to_bits` tolerance 0): (i) 20 seeded cases scheduled twice give PartialEq-equal Schedules with `to_bits`-identical f64 fields, and each of 10 seeded permutations of the opportunity list yields the identical Schedule (the total-order sort restores the frozen processing order); (ii) the engine-backed contention pipeline (batch → per-pair windows → schedule → metrics) repeated twice is bit-identical end to end — windows, opportunities, schedule, and metrics. |
| `utilization_arithmetic_closed_form` (integration, `comms_scheduling_c8.rs`) | MILESTONE KEY TEST (plan oracle: conflict/utilization arithmetic — exact dyadic, `to_bits` tolerance 0): a hand-built dyadic schedule (station A: 2 antennas, busy `[0, 1024]` + `[512, 1536]` on different antennas; station B: busy `[8000, 8400]` clipped to the `(0, 8192)` horizon = exactly 192 s; one rejected opportunity) against `ScheduleMetrics::compute` — `satisfied_fraction` exactly 0.75, `conflict_count` 1, `busy_s` exactly 2048/192, `utilization` exactly 0.125 and 0.0234375, per-spacecraft volumes sorted ascending with the rejected-only spacecraft present at zero. |
| `end_to_end_batch_schedule_and_gated_simulation` | Integration (`comms_scheduling_c8.rs`, exact dyadic / `to_bits` tolerance 0): `ContactBatchService` over 2 time-offset flybys x 1 terminal (row-major item order) — every item Ok, opportunity epochs bit-equal per-pair `ContactService::compute` windows, mean/peak bit-equal a test-side recompute of the FROZEN derivation rule (inclusive membership, arithmetic mean, `f64::max` fold; the modem-free item lands exactly on the fallback rate); the greedy schedule places sat-a whole and rejects sat-b `NoFreeAntenna` (real contention); (a) feeding the winner's scheduled contact epochs (bit-equal the raw RF window) or the full span into `CommsDataFlowRequest.schedule` is bit-identical to `schedule: None` across every telemetry channel, window field, and summary field; (b) the dyadic sub-interval `(384, 640)` drains exactly `5 · rate · dt` over scheduled ∩ closed grid samples, RF-closed-but-unscheduled samples drain exactly 0.0, `margin_db` is bit-identical to the unscheduled run, and the response windows stay RAW. |
| `batch_isolation_and_order_public` | Integration (`comms_scheduling_c8.rs`, exact/discrete): a NaN-closure-threshold middle item is captured as `Err` naming `closure_threshold_db` while both neighbors succeed with non-empty opportunities; order preserved (results[i] matches item i); success/failure counts 2/1; an oversized batch (`MAX_CONTACT_BATCH_SIZE + 1`) rejects whole with "exceeds the supported limit". |
| `c8_reexports_reachable` | Integration (`comms_scheduling_c8.rs`, exact): every new C8 pub item importable at BOTH its deep path (`comms::scheduling::{opportunity,scheduler,metrics,batch}::...`) and the comms root re-export, with identity coercions proving the paths name the SAME items (the `ContactScheduler` trait via a `Box<dyn>` coercion; `ContactItemResponse` at its deep path); `opportunities_from_windows` nameable at all three paths and callable; `MAX_CONTACT_BATCH_SIZE` equals 1000 at every path; the stable `RejectionReason::as_str` ids; the `GroundTerminalSpec` capacity builders/getters (defaults 1 / 0.0 / 0.0; explicit values echo; `StationCapacity::from_terminal` reads them); `CommsDataFlowRequest.schedule` reachable and round-tripping. |
| `valid_opportunity_accepted` | `comms/scheduling/opportunity.rs` (`to_bits` tolerance 0): the baseline opportunity validates and `duration_s` is bit-exact. |
| `validation_rejects_empty_ids` | `comms/scheduling/opportunity.rs` (exact messages): empty `spacecraft_id` / `station_id` reject naming the field. |
| `validation_rejects_non_finite_times` | `comms/scheduling/opportunity.rs` (exact messages): NaN / ±inf `start_et_s` / `end_et_s` reject naming the field. |
| `validation_rejects_inverted_or_empty_window` | `comms/scheduling/opportunity.rs` (exact messages): inverted AND zero-duration windows reject ("strictly before"). |
| `validation_rejects_bad_rates` | `comms/scheduling/opportunity.rs` (exact messages): NaN/negative/infinite rates reject naming the field; peak below mean rejects naming the bound. |
| `validation_rejects_non_finite_priority` | `comms/scheduling/opportunity.rs` (exact messages): NaN / infinite priority rejects. |
| `validation_accepts_zero_rates_and_negative_priority` | `comms/scheduling/opportunity.rs`: zero rates and negative priorities are valid (priority is any finite sign). |
| `total_order_properties` | `comms/scheduling/opportunity.rs` (exact/discrete): the FROZEN comparator chain — priority DESCENDS first (beating "better" ids), then start, spacecraft id, station id, end, mean rate, peak rate each ascending; field-identical opportunities compare `Equal`. |
| `total_order_antisymmetry_and_transitivity` | `comms/scheduling/opportunity.rs` (exact/discrete): antisymmetry (`order(x, y) = order(y, x).reverse()`) over a hand triple plus a transitivity spot check. |
| `greedy_two_sat_one_station_known_optimum` | MILESTONE KEY TEST (`comms/scheduling/scheduler.rs`, plan oracle: constructed contention — exact dyadic, `to_bits` tolerance 0): the in-module twin of the integration key test — winner untrimmed with exact busy epochs/volume, loser `NoFreeAntenna` without trimming, trimmed to exact epochs `[1720, 1800]` with a 60 s floor, `TrimBelowFloor` with a 120 s floor. |
| `no_overlap_per_antenna_property` | MILESTONE KEY TEST (`comms/scheduling/scheduler.rs`, plan oracle: per-antenna no-overlap — EXACT by construction, dyadic): 120 seeded cases (`SeededRng::substream(0xC8C8, "comms.tests.scheduling.core")`, trimming alternating) asserting the full frozen invariant set — exactly-once accounting, busy-field bit-equality, containment, floors, and pairwise non-conflict under the strict-overlap rule. |
| `deterministic_and_permutation_stable` | MILESTONE KEY TEST (`comms/scheduling/scheduler.rs`, determinism, `to_bits` tolerance 0): 20 seeded cases — bit-identical replay of `schedule()` plus 10 seeded shuffles each yielding the identical Schedule. |
| `station_capacity_validation_rejections` | `comms/scheduling/scheduler.rs` (exact messages): empty station id, zero `antenna_count`, negative/infinite/NaN setup/teardown each reject naming the field. |
| `with_trimming_validation_rejections` | `comms/scheduling/scheduler.rs` (exact): floors 0.0 / negative / NaN / inf reject naming `min_contact_s`; `trim_min_contact_s()` echoes `Some(60.0)` / `None`; `strategy_id` is `"greedy-priority-v1"`. |
| `schedule_rejects_duplicate_and_unknown_station_ids` | `comms/scheduling/scheduler.rs` (exact messages): duplicate station ids reject naming the duplicate; an opportunity referencing a missing station rejects naming the id; invalid stations/opportunities propagate loudly. |
| `empty_opportunities_ok` | `comms/scheduling/scheduler.rs` (exact): an empty opportunity slice (with or without stations) yields an empty Ok `Schedule`. |
| `touching_busy_intervals_allowed` | `comms/scheduling/scheduler.rs` (exact dyadic, `to_bits` tolerance 0): a busy end exactly equal to the next busy start does NOT conflict — both contacts place untrimmed on the single antenna with bit-exact busy epochs (the frozen touching-allowed rule). |
| `from_terminal_copies_capacity_fields` | `comms/scheduling/scheduler.rs` (`to_bits` tolerance 0): `StationCapacity::from_terminal` copies the terminal's station id and the three C8 capacity fields bit-exactly, and the result validates. |
| `utilization_arithmetic_closed_form` (`comms/scheduling/metrics.rs`) | MILESTONE KEY TEST (plan oracle: conflict/utilization arithmetic — exact dyadic, `to_bits` tolerance 0): horizon clipping (`[4000, 4200]` against `(0, 4096)` = exactly 96 s), per-antenna normalization (`1024/(2·4096)` = exactly 0.125), `satisfied_fraction` exactly 0.75, `conflict_count`, and sorted per-spacecraft volumes with a rejected-only spacecraft at zero. |
| `zero_opportunities_gives_zero_fractions` | `comms/scheduling/metrics.rs` (`to_bits` tolerance 0): an empty schedule yields exactly-0.0 fractions and utilizations (never NaN) with one all-zero row per input station. |
| `rejections_name_the_offender` | `comms/scheduling/metrics.rs` (exact messages): inverted/NaN horizons name `horizon_et_s` and the values; duplicate station ids name the id; a contact referencing an unknown station names the missing id. |
| `opportunities_from_windows_oracle` | `comms/scheduling/batch.rs` (exact dyadic, `to_bits` tolerance 0): the FROZEN mean/peak derivation against hand-built windows/series — INCLUSIVE endpoint membership (samples exactly on both window edges counted; mean exactly `12e6/3`, peak exactly `6e6`), the modem-absent fallback for mean AND peak, the midpoint-nearest zero-sample rule with its exact-tie-to-EARLIER-sample resolution, the strictly-nearest non-tie case, and the defensive empty-series fallback (never a panic). |
| `batch_empty_returns_immediately` | `comms/scheduling/batch.rs` (exact): an empty batch returns Ok with no results and `wall_time_ms` exactly 0 (before `run_observed`). |
| `batch_rejects_oversized` | `comms/scheduling/batch.rs` (exact message): `MAX_CONTACT_BATCH_SIZE + 1` items reject whole with "exceeds the supported limit". |
| `batch_preserves_order_and_isolates_failures` | `comms/scheduling/batch.rs` (exact/discrete): a NaN-threshold middle item is captured as `Err` while its neighbors succeed; results preserve input order; success/failure counts 2/1. |
| `sequential_matches_parallel_bit_identically` | `comms/scheduling/batch.rs` (determinism, `to_bits` tolerance 0): `run_with_parallelism(Some(1))` and the global rayon pool produce bit-identical opportunities (ids, epochs, rates, priorities) — no cross-item float reduction. |
| `engine_item_produces_expected_opportunities` | `comms/scheduling/batch.rs` (`to_bits` tolerance 0): a modem-carrying engine item's opportunities bit-equal a direct `ContactService::compute` run — window epochs, and mean/peak recomputed test-side through the FROZEN membership/mean/peak rule. |
| `capacity_defaults` | `comms/network/terminal.rs` (exact): `GroundTerminalSpec::new` gives `antenna_count = 1`, `setup_s = 0.0`, `teardown_s = 0.0` and validates — the C0 geometry-only terminal is unchanged (pre-C8 regression). |
| `capacity_builders_roundtrip` | `comms/network/terminal.rs` (exact): `with_antenna_count` / `with_setup_teardown_s` echo through the getters alongside a full RF chain, which survives the capacity builders untouched. |
| `capacity_rejections` | `comms/network/terminal.rs` (exact messages): `antenna_count` 0 and negative/NaN/infinite `setup_s`/`teardown_s` each reject naming the field, value, and bound. |
| `schedule_full_span_bit_identical_to_none` | MILESTONE KEY TEST (`comms/simulation/service.rs`, C8 gate-seam regression lock, `to_bits` tolerance 0): the same request with `schedule: None` and with a whole-span schedule produces bit-identical telemetry channels (every f64, every bool), identical windows, and an identical summary — the gate seam is exact when the schedule excludes nothing; non-vacuous (data drains). |
| `scheduled_intersect_closed_analytic` | MILESTONE KEY TEST (`comms/simulation/service.rs`, plan oracle: scheduled ∩ closed — analytic dyadic, exact `to_bits`): a dyadic-grid schedule strictly inside the single RF window — `link_closed` true exactly at grid samples inside `[384, 640]` (both endpoints inclusive, exactly 5 draining steps), the downlinked total exactly `drain_rate · dt · steps`, RF-closed-but-unscheduled samples drain exactly 0.0, the response windows stay RAW, and `margin_db` is bit-identical to the unscheduled run (the schedule never touches the RF chain). |
| `empty_schedule_drains_nothing` | `comms/simulation/service.rs` (exact, `to_bits` tolerance 0): an EMPTY schedule is valid — all-false `link_closed`, downlinked exactly 0.0, the C6 conservation identity exact at the final sample, and the RAW windows still surface. |
| `unsorted_overlapping_schedule_coalesced` | `comms/simulation/service.rs` (`to_bits` tolerance 0): unsorted, overlapping schedule intervals coalesce through the single-home interval math — bit-identical to the equivalent sorted disjoint single-interval schedule; non-vacuous. |
| `schedule_validation_rejections` | `comms/simulation/service.rs` (exact messages): rule (g) — NaN/infinite endpoints and degenerate/inverted intervals reject naming `schedule[i]` and the values, from `request.validate()` alone (no `Context` built). |
| `schedule_gate_composes_with_power` | `comms/simulation/service.rs` (exact dyadic): a powered downlink run with a sub-interval schedule — `link_closed` carries scheduled AND RF-closed; draining requires scheduled AND closed AND power-ungated; the dyadic battery headroom admits exactly 8 transmitting steps with the 9th power-gated; the downlinked total exactly `8 · rate · dt`. |
| `comms_schedule_example_validates` | MILESTONE KEY TEST (transport, `operations/comms.rs`, `cargo test -p leibniz-config`): the canonical `comms-schedule` example — two spacecraft with distinct priorities contending for one capacity-limited terminal, trimming floor set — passes the full Context-free validate chain (auto-covered by `roundtrip_examples.rs` on both feature builds). |
| `simulate_comms_example_locks_no_schedule_key` | RETIRED transport regression (legacy `simulate-comms`): the historical data-flow envelope carried NO `schedule` key (absent = ungated by schedule, the exact C6/C7 behavior) and still validated, byte-locking the pre-C8 envelope shape. |
| `comms_schedule_rejects_bad_spacecraft_entries` | Transport (`operations/comms.rs`, exact paths/messages): empty spacecraft list at `/spec/spacecraft`; duplicate ids at `/spec/spacecraft/1/id` naming the duplicate; blank ids; NaN priority (JSON-unreachable, helper-tested) at `/spec/spacecraft/1/priority`; `deny_unknown_fields` inside an entry (`ErrorKind::Parse` at `/spec` naming the stray key). |
| `comms_schedule_rejects_bad_terminals` | Transport (`operations/comms.rs`, exact paths/messages): empty terminal list and duplicate station ids at `/spec/ground_terminals`; `antenna_count` 0 and negative `setup_s` bubble the core capacity message at `/spec/ground_terminals/0`. |
| `comms_schedule_rejects_bad_trim_floor` | Transport (`operations/comms.rs`, exact paths): 0.0 and negative floors reject at `/spec/trim_min_contact_s`; NaN (JSON-unreachable) via the helper; dropping the key disables trimming and validates. |
| `comms_schedule_rejects_unresolved_link_end_per_spacecraft` | Transport (`operations/comms.rs`, exact paths/messages): the shared link's transmitter unresolved on ONE spacecraft re-anchors at `/spec/spacecraft/1/comms` naming the spacecraft and element; an unresolved ground receiver keeps its per-terminal path naming the element and station. |
| `schedule_row_shaping_exact` | MILESTONE KEY TEST (transport, `operations/comms.rs`, exact): output shaping from a hand-built schedule and metrics — every `scheduled_contact` / `rejected_opportunity` row key and value exactly (whole-object equality, `reason` via the stable snake_case ids), contacts before rejected in schedule order, and the top-level json carries exactly 13 keys (counts, `satisfied_fraction`, `total_scheduled_volume_bits`, `time_span_et_s`, the utilization/volume summary arrays) with NO duplicated row vectors. |
| `capacity_lowering_roundtrip` | Transport (`operations/comms.rs`, exact): explicit `antenna_count`/`setup_s`/`teardown_s` DTO values echo through the core getters; the pre-C8 canonical terminals (no capacity keys) lower to exactly 1 / 0.0 / 0.0 (regression). |
| `simulate_comms_schedule_lowering` | RETIRED transport regression (legacy `simulate-comms`, exact paths): a well-formed `schedule` pair list validated Context-free; inverted/degenerate pairs rejected at `/spec/schedule/0`, a later bad pair at its own index; NaN pairs (JSON-unreachable) rejected via the helper. |
| `comms_schedule_run_requires_full_backend` | Transport (`operations/comms.rs`): dispatching `comms-schedule` on the analytic backend fails with `ErrorKind::Config` at `/spec` naming the operation, before any deserialization or lowering. |

## ADCS Attitude Coupling (C9) Native Cases

These cases validate the comms C9 ADCS attitude coupling: the
`quat_slerp` extension of the quaternion single home
(`native/core/src/math/numerics/quaternion.rs`), the post-hoc attitude
sampling seam — the `AttitudeSource` trait and the telemetry-backed
`TelemetryAttitudeSource`
(`native/core/src/analysis/adcs/attitude_source.rs`), the
attitude-driven pointing single home — `PointedEnd`, `AttitudePointing`,
`off_boresight_rad`, `pointing_loss_db`
(`native/core/src/comms/link/pointing.rs`), the attitude path of the
link-closure switching function
(`native/core/src/comms/constraints/link_closure.rs`), the
attitude-gated contact search with its two pointing columns
(`native/core/src/comms/contacts.rs`), the achieved-vs-geometric
contact report (`native/core/src/analysis/comms/achieved.rs`), and the
`AntennaAlign` guidance mode plus the closed-loop tracking modes
`GroundStationTrack` / `TargetTrack` (through the `GuidanceTargetQuery`
env extension of `GuidanceContext`) with their wildcard-free
registry/validate arms (`native/core/src/adcs/guidance/modes.rs`). They run as in-module
`cargo test -p native-core` unit tests (`#[cfg(test)]` modules inside
the seven files above), plus the transport-layer additions (the
optional `attitude` block — `AttitudeTelemetryDto` — on
`comms-contacts`, the achieved-vs-geometric double-run output, and
historical attitude-flag coverage for the retired `simulate-comms`
data-flow surface, with their `#[cfg(test)]` module in
`native/config/src/operations/comms.rs`) run via
`cargo test -p leibniz-config`, plus THREE public-API integration files:
`native/core/tests/comms_adcs_coupling_c9.rs`
(`cargo test -p native-core --test comms_adcs_coupling_c9`, the
post-hoc coupling ladder),
`native/core/tests/adcs_antenna_align_c9.rs`
(`cargo test -p native-core --test adcs_antenna_align_c9`, the
fixed-direction closed-loop guidance ladder), and
`native/core/tests/adcs_ground_station_track_c9.rs`
(`cargo test -p native-core --test adcs_ground_station_track_c9`, the
moving-station closed-loop tracking ladder — the plan's third C9
oracle). These cases are NOT part of the
`cargo test -p native-core --test validation` target above. C9 adds no
`validation/cases/*.yml` case ids and no trajectory/event baselines, so
the documentation-guard scan
(`python/tests/validation/test_validation_documentation.py`) is
unaffected. External cross-validation baselines arrive with C10.

| Case | What It Validates |
| --- | --- |
| `perfect_tracking_achieved_windows_equal_geometric` | MILESTONE KEY TEST (integration, `comms_adcs_coupling_c9.rs`, plan oracle: perfect tracking ⇒ achieved ≡ geometric): a telemetry attitude source that keeps the antenna boresight on the station at every sample yields achieved (attitude-gated) contact windows EQUAL to the geometric (ideal-pointing) windows — every window edge within `1e-3` s — and the achieved-vs-geometric report classifies every pair `Achieved` with `efficiency` within `1e-6` of `1.0`. |
| `constant_five_degree_offpoint_margin_drop_matches_pattern` | MILESTONE KEY TEST (integration, `comms_adcs_coupling_c9.rs`, plan oracle: fixed 5° off-point ⇒ margin drop = pattern(5°)): a constant 5-degree off-pointed attitude source drops every sample `margin_db` by EXACTLY the gain-pattern value at 5 degrees relative to the ideal-pointing run, within `1e-9` dB, and the series `off_boresight_rad` column matches the constructed 5-degree angle within `1e-12` rad. |
| `achieved_vs_geometric_report_on_degraded_pass` | MILESTONE KEY TEST (integration, `comms_adcs_coupling_c9.rs`): a pass degraded by a constructed mid-pass off-point — the shifted margin-closure epochs match the analytic construction within `1e-6` s, the geometric window's pair classifies `Degraded`, and the report `lost_intervals` match the analytic loss intervals within `1e-6` s. |
| `antenna_align_closed_loop_settles_on_target` | MILESTONE KEY TEST (integration, `adcs_antenna_align_c9.rs`, closed-loop ADCS component execution): a single-entry `AntennaAlign` timeline starting 10 degrees off-target settles the boresight-to-target angle below `0.01` degrees for ALL samples with `t >= 120` s (held through the run end), with EVERY recorded wheel torque within the `0.2` N·m per-wheel limit, and records NO mode transition (the FROZEN M4 first-activation semantics); the transition record INTO `antenna_align` (`from_mode` = `inertial_hold`, `time_s` = 150) is proved on an `InertialHold` → `AntennaAlign` switching timeline with the same settle bound re-asserted for all `t >= 270` s. |
| `slerp_endpoints_bit_exact` | `math/numerics/quaternion.rs` (`to_bits`, tolerance 0): `quat_slerp` at `u = 0` / `u = 1` returns the endpoints BIT-EXACTLY for positive-dot pairs, and the sign-adjusted endpoint bit-exactly for negative-dot (shortest-path-flipped) pairs — the frozen endpoint property the telemetry node-hit contract builds on. |
| `slerp_same_axis_matches_axis_angle` | `math/numerics/quaternion.rs`: slerp along a single axis matches the closed-form `quat_from_axis_angle` interpolant within `1e-12` rad error angle at interior `u`, and off-axis results stay unit within `1e-12`. |
| `slerp_shortest_path_sign_flip` | `math/numerics/quaternion.rs`: negative-dot endpoint pairs interpolate along the SHORT arc (rotation-space separation checks within `1e-15`), exercising the sign non-contract — callers rely on the rotation, never the sign. |
| `slerp_near_identical_nlerp_branch` | `math/numerics/quaternion.rs`: endpoints closer than the `1e-12` dot deficit take the normalized-linear (nlerp) fallback; the result stays unit within `1e-12` and interpolates the tiny arc correctly. |
| `slerp_rejects_degenerate_inputs` | `math/numerics/quaternion.rs` (exact): NaN/infinite components in either endpoint, and `u` outside `[0, 1]` (including NaN), each return `None` — never a panic, never NaN output. |
| `telemetry_source_node_hits_bit_exact` | MILESTONE KEY TEST (`analysis/adcs/attitude_source.rs`, `to_bits` tolerance 0): querying `attitude_at` at every stored sample epoch returns the stored quaternion BIT-EXACTLY (the FROZEN node-hit contract — no interpolation round-trip). |
| `telemetry_source_slerp_matches_constant_rate_closed_form` | `analysis/adcs/attitude_source.rs`: between nodes of a constant-rate rotation fixture the slerped attitude matches the closed-form axis-angle attitude within `1e-12` rad error angle. |
| `telemetry_source_epoch_offset_shifts_bounds` | `analysis/adcs/attitude_source.rs` (exact): `epoch_et_s` anchoring shifts `time_bounds` and query epochs onto the absolute `et` axis exactly; the same relative query against shifted anchors returns the same attitude. |
| `telemetry_source_rejects_out_of_bounds_and_bad_input` | `analysis/adcs/attitude_source.rs` (exact messages): epochs beyond the `1e-6` s containment tolerance (both sides) and NaN epochs reject naming the epoch and bounds; empty/mismatched channels, non-finite or non-increasing times (on either axis), non-finite `epoch_et_s`, and non-unit quaternions (beyond `1e-9`) each reject naming the field/index. |
| `telemetry_source_single_sample_bounds_collapse_to_one_instant` | `analysis/adcs/attitude_source.rs` (exact): a single-sample source is legal — bounds collapse to one instant, the node hit is bit-exact, and epochs beyond the tolerance reject. |
| `telemetry_source_from_view_matches_from_samples` | `analysis/adcs/attitude_source.rs` (`to_bits` tolerance 0): `TelemetryAttitudeSource::new` over a validated `AdcsTelemetryView` behaves identically to `from_samples` over the view's `times_s`/`q_true_bi` channels. |
| `off_boresight_closed_forms` | `comms/link/pointing.rs`: hand-oracle angles — aligned exactly 0 (within `1e-15`), quarter-turn `π/2` and opposite `π` within `1e-12`, rotated-frame cases within `1e-12` — through the FROZEN `atan2` form with `quat_rotate` from the quaternion single home. |
| `off_boresight_fail_soft_degenerate` | `comms/link/pointing.rs` (exact): non-finite quaternion/boresight/line-of-sight components, a line of sight below the `1e-12` norm floor, and a zero (rotated-degenerate) boresight each return EXACTLY `π`; huge-component overflow never yields NaN. |
| `pointing_loss_matches_pattern_rolloff` | `comms/link/pointing.rs` (exact/closed form): `pointing_loss_db` equals boresight gain minus off-axis gain through the `GainPattern` surface — the Gaussian HPBW/2 case gives exactly `3.0` dB (the frozen C0 oracle). |
| `pointing_loss_never_nan_fails_safe_to_infinity` | `comms/link/pointing.rs` (exact): when BOTH gain terms hit the `gain_dbi` fail-safe negative infinity (a `Parabolic` pattern with a non-finite or non-positive frequency) the loss fails safe to EXACTLY `+inf` instead of the raw NaN subtraction; an adversarial pattern/angle/frequency grid never yields NaN. |
| `attitude_pointing_rejects_non_unit_boresight` | `comms/link/pointing.rs` (exact messages): `AttitudePointing::new` rejects non-unit / non-finite / zero `boresight_b` (beyond the `1e-9` antenna-frame tolerance) naming the field. |
| `attitude_margin_drop_equals_pattern_rolloff` | MILESTONE KEY TEST (`comms/constraints/link_closure.rs`, constraint-level margin-drop algebra): with a constructed off-boresight attitude, `g` rises above the no-attitude twin by EXACTLY the pattern roll-off at that angle within `1e-12` dB (half-HPBW → 3.0 dB, full-HPBW → 12.0 dB). |
| `attitude_end_routing_tx_vs_rx` | `comms/constraints/link_closure.rs` (within `1e-12`): the off-boresight angle lands on the POINTED end only — `PointedEnd::Receive` shifts `g` by the rx-pattern roll-off, `PointedEnd::Transmit` by the tx-pattern roll-off, the other end stays exactly ideal; composite-`GOverT` receivers still apply the rx roll-off through the informational rx gain path. |
| `attitude_fail_safe_infinity_on_source_error` | `comms/constraints/link_closure.rs` (exact): an erroring attitude source makes `g` EXACTLY `f64::INFINITY` (fail-safe no access — never a panic, never NaN), including for otherwise-healthy geometry; non-finite states keep the pre-C9 `+inf` guards. |
| `attitude_none_bit_identical_regression` | MILESTONE KEY TEST (`comms/constraints/link_closure.rs`, C9 seam regression lock, `to_bits` tolerance 0): with `attitude: None` the switching function `g` is BIT-IDENTICAL to the pre-C9 evaluation at every probed epoch/geometry — the ideal-pointing path executes the literal `0.0` angles. |
| `atmosphere_and_attitude_combined_g_algebra` | `comms/constraints/link_closure.rs` (combined C3 + C9 path, `to_bits` on the full recompute): a constraint carrying BOTH `ItuAnalytic` atmosphere AND attitude pointing evaluates `g` as threshold minus the margin of ONE `LinkSample` carrying both terms (bit-exact in-test recompute); twin-difference oracles pin term independence — the attitude delta over the atmosphere-only twin equals the pattern roll-off within `1e-9` dB and the atmospheric delta is identical with and without attitude within `1e-9` dB. |
| `attitude_none_series_bit_identical` | `comms/contacts.rs` (C9 seam regression lock, `to_bits` tolerance 0): with `attitude: None` every pre-C9 window epoch and series column is BIT-IDENTICAL to the pre-C9 evaluation and both pointing columns (`off_boresight_rad`, `pointing_loss_db`) are `None` on every sample. |
| `attitude_series_columns_populated` | `comms/contacts.rs`: with an attitude source the series `off_boresight_rad`/`pointing_loss_db` columns match the pointing single home evaluated at the sample geometry within `1e-12`. |
| `attitude_request_rejects_uncovered_span` | `comms/contacts.rs` (exact message): the containment rule (d) rejects an attitude source whose `time_bounds` fall short of the search span, naming the bounds. |
| `attitude_request_containment_is_exact` | `comms/contacts.rs` (exact): the containment rule (d) is EXACTLY as strict as the `AttitudeSource` trait contract — a span poking a sub-microsecond sliver past the bounds (either edge) is rejected at validation (no slack: a strictly conforming source would error at run time on the admitted edge sample), while bounds exactly equal to the span validate. |
| `attitude_uplink_points_spacecraft_receive_antenna` | `comms/contacts.rs` (service-level uplink arm): on an UPLINK the pointed end is the spacecraft RECEIVE antenna — per-sample `off_boresight_rad` matches the spacecraft rx boresight recompute within `1e-12`, `pointing_loss_db` matches the rx-pattern roll-off within `1e-12`, and `margin_db` bit-equals the chain with theta on the RECEIVE slot; the fixture's rx boresight and pattern deliberately differ from the ground antenna's so a flipped arm (ground boresight or `PointedEnd::Transmit`) fails. |
| `report_hand_oracle_pairs_and_statuses` | `analysis/comms/achieved.rs` (EXACT, dyadic hand-built windows): pairing and per-pair `Achieved`/`Degraded`/`Lost` classification under the `edge_tol_s` rule, plus `unmatched_achieved` collection. |
| `report_lost_intervals_exact` | `analysis/comms/achieved.rs` (EXACT, dyadic hand-built windows): lost-interval subtraction (geometric MINUS achieved) reproduces the hand-built loss intervals exactly. |
| `report_lost_intervals_respect_edge_tolerance` | `analysis/comms/achieved.rs` (EXACT): sub-tolerance shoulder fragments (Brent-refinement jitter on a perfectly tracking pass) are EXCLUDED from `lost_intervals` — an `Achieved` pair emits no lost rows — while fragments strictly longer than `edge_tol_s` are reported and `lost_duration_s` keeps the exact set-difference sum; zero tolerance keeps the strictly-positive semantics. |
| `report_efficiency_arithmetic` | `analysis/comms/achieved.rs` (EXACT): clipped achieved totals (achieved time outside geometric windows never counts) and the FROZEN degenerate efficiency rule — `0/0` gives exactly `1.0`, a positive achieved total over a zero geometric total gives `+inf`. |
| `report_defensive_coalescing_and_empty_inputs` | `analysis/comms/achieved.rs` (EXACT): unordered/overlapping windows within one input list are defensively coalesced and count once; all-empty inputs give an empty report with efficiency exactly `1.0`; empty achieved over real geometric windows classifies `Lost` with efficiency exactly `0.0`; negative/non-finite `edge_tol_s` clamps to `0.0` — never a panic. |
| `antenna_align_boresight_hits_target_closed_form` | `adcs/guidance/modes.rs`: the `AntennaAlign` reference rotates the boresight onto the target for generic, parallel, and rotated-frame cases within `1e-12` rad; `omega_ref_b_rad_s` and `alpha_ref_b_rad_s2` exactly zero; the result is canonicalized (`qw >= 0`). |
| `antenna_align_antiparallel_deterministic` | `adcs/guidance/modes.rs` (`to_bits` tolerance 0): the antiparallel case picks the FROZEN deterministic perpendicular axis (standard basis vector along the smallest-magnitude component of the boresight, ties to the lowest index) and returns a BIT-IDENTICAL π rotation across repeated calls — no arbitrary axis. |
| `antenna_align_rejections` | `adcs/guidance/modes.rs` (exact messages): non-unit / non-finite / zero `boresight_b` and `target_dir_i` reject naming the field, through BOTH `AntennaAlign::new` and the `GuidanceModeConfig::AntennaAlign` validate arm (construct-and-discard, single validation source). |
| `registry_builds_antenna_align` | `adcs/guidance/modes.rs` (exact): `GuidanceModeRegistry::build` boxes the `AntennaAlign` config variant (wildcard-free match) with `mode_id` = `"antenna_align"`, and the built mode's reference equals a directly constructed one. |
| `antenna_align_closed_loop_replay_bit_identical` | Integration (`adcs_antenna_align_c9.rs`, determinism, `to_bits` tolerance 0): two identical `AntennaAlign` closed-loop requests produce bit-identical telemetry — every f64 channel, quaternion, wheel column, and the final state. |
| `ground_station_track_closed_loop_tracks_station_within_settle_bounds` | MILESTONE KEY TEST (integration, `adcs_ground_station_track_c9.rs`, plan oracle: closed-loop pass tracks station within controller settle bounds): a `GroundStationTrack` timeline over a rotating-Earth equatorial station (closed-form `GuidanceTargetQuery` facet) starting 10 degrees off holds the boresight error against the MOVING closed-form station direction below `0.01` degrees for ALL samples with `t >= 120` s through the 600 s pass — non-vacuous because the line of sight itself sweeps `> 0.03` rad (a frozen-direction mutation fails by an order of magnitude); the recorded reference channel points at the station within `1e-6` rad per tick, every wheel torque respects the `0.2` N·m limit, and the single-entry timeline records no transition. |
| `ground_station_track_closed_loop_replay_bit_identical` | Integration (`adcs_ground_station_track_c9.rs`, determinism, `to_bits` tolerance 0): two identical `GroundStationTrack` closed-loop requests (independent facet `Arc`s) produce bit-identical telemetry — times, truth and reference quaternions, wheel columns. |
| `ground_station_track_without_facet_rejected_at_request_boundary` | Integration (`adcs_ground_station_track_c9.rs`, exact message): a tracking timeline with `guidance_targets: None` is rejected by `AocsComponentRunRequest::validate` naming `guidance_targets` and the tracking mode — never a mid-run first-tick failure. |
| `tracking_reference_points_and_rates_match_closed_form` | `adcs/guidance/modes.rs` (C9 tracking core): the `GroundStationTrack` reference rotates the boresight onto the spacecraft-to-target line of sight within `1e-12` for static and moving hand geometries; the reference rate equals the EXACT line-of-sight angular velocity `u × u̇` (closed form `[0, 2e-3, 1e-3]` rad/s within `1e-15`, exactly zero for static geometry, perpendicular to the boresight); the facet is sampled AT the context time; repeated evaluation is bit-identical; `TargetTrack` shares the construction bit-for-bit. |
| `tracking_rejections` | `adcs/guidance/modes.rs` (exact messages): a context without the targets facet, an unknown target id, coincident spacecraft/target (`<= 1e-6` km), non-finite target or orbit state each fail loudly naming the mode; empty ids and non-unit boresights reject at construction and through the config validate arms; `requires_target_facet()` flags exactly the tracking variants. |
| `tracking_timeline_without_target_facet_rejected` | `adcs/simulation/request.rs` (exact message): `AocsComponentRunRequest::validate` rejects any timeline containing a tracking mode when `guidance_targets` is `None` (naming the entry start time), accepts it with the facet, and accepts a facet on a non-tracking timeline. |
| `attitude_replay_bit_identical` | Integration (`comms_adcs_coupling_c9.rs`, determinism, `to_bits` tolerance 0): the attitude-gated contact pipeline (source → gate → series → report) repeated twice is bit-identical end to end — windows, series columns (including both pointing columns), and every report field. |
| `ideal_pointing_regression_unchanged` | Integration (`comms_adcs_coupling_c9.rs`, C9 regression pin, `to_bits` tolerance 0): the attitude-`None` run's per-sample `margin_db` equals the `LinkBudget` `ideal_free_space` closed form BIT-EXACTLY and both pointing columns are `None` on every sample. |
| `attitude_dto_rejections` | Transport (`operations/comms.rs`, `cargo test -p leibniz-config`, exact paths/messages): an unknown field inside the `attitude` block fails serde (`deny_unknown_fields`, Parse at `/spec`, naming it); the core lowering rejects channel-length mismatch, non-increasing times, non-unit quaternions (naming the `1.01` norm and the unit rule), and a non-finite epoch — each `Validation` at `/spec/attitude` naming the field; relay mode plus `attitude` rejects with the frozen v1 message at `/spec/attitude` on BOTH the validate and run paths, before any relay dispatch (`comms-schedule` carries no attitude field at all — serde rejects it structurally). |
| `contacts_rows_carry_pointing_columns` | Transport (`operations/comms.rs`, `cargo test -p leibniz-config`): the `off_boresight_rad`/`pointing_loss_db` row columns serialize as EXPLICIT nulls when attitude is absent (self-describing rows, the C4 modem-column precedent) with `attitude_enabled: false`, NO geometric summary keys, and no `geometric_contact`/`lost_interval` rows; populated pointing values round-trip exactly. |
| `comms_contacts_example_attitude_covers_default_time_span` | Transport (`operations/comms.rs`, `cargo test -p leibniz-config`): the canonical `comms-contacts` example's attitude time bounds CONTAIN the effective default link span (the full propagation `t_eval_s` grid, `0..5400` s) — the run-time containment check `ContactRequest::validate` applies but the structural roundtrip auto-test cannot see (the shipped example must never fail at run time). |
| `attitude_report_block_shape` | Transport (`operations/comms.rs`, `cargo test -p leibniz-config`): hand-built geometric/achieved windows through the report-enabled output builder emit `geometric_contact` and `lost_interval` rows in the documented per-terminal order (contact, geometric_contact, lost_interval, sample) with exact epochs, and the per-station summary matches an in-test `achieved_vs_geometric` recompute EXACTLY on the f64 fields. |
| `simulate_attitude_flag` | RETIRED transport regression (legacy `simulate-comms`, `operations/comms.rs`): the historical data-flow output builder carried the top-level `attitude_enabled` flag reflecting the input (`true` and `false` both asserted); no geometric double-run existed on that surface by construction. |
| `contacts_example_validates` | MILESTONE KEY TEST (transport, `operations/comms.rs`, `cargo test -p leibniz-config`): the canonical `comms-contacts` example carries the minimal inline `attitude` block (identity quaternions over `[0, 600]` s) and passes the full validate chain; the retired data-flow transport envelope stayed attitude-free (the field was optional — absent meant ideal pointing). |

Any test add/rename or acceptance-criteria change in the C9 set updates
this section in the same change (the matrix maintenance rule).

## Comms User Surface and External Validation (C10) Native Cases

These cases validate the comms C10 user surface (python bindings,
python facade, examples) and register the external-validation
baselines. The bindings unit tests live in the `#[cfg(test)]` modules
of `native/bindings/src/types/comms/specs.rs`,
`native/bindings/src/types/comms/modem.rs`,
`native/bindings/src/types/comms/results.rs`, and the export lock in
`native/bindings/src/types/mod.rs`, and run via
`cargo test -p native-python`. Two public-API integration files run
against native-core: `native/core/tests/comms_golden_c10.rs`
(`cargo test -p native-core --test comms_golden_c10`, the fixed-seed
golden replay ladder — the pipeline is deterministic by construction,
no RNG anywhere in C1–C9 production code) and
`native/core/tests/comms_dsn_link_budget_c10.rs`
(`cargo test -p native-core --test comms_dsn_link_budget_c10`, the
DSN 810-005 external-validation fixture). The transport golden runs via
`cargo test -p leibniz-config --test comms_golden_c10`
(`native/config/tests/comms_golden_c10.rs`). The python suite
(`python/tests/api/comms/`: `test_specs.py`, `test_link_budget.py`,
`test_simulation.py`, `test_schedule.py`, `test_golden.py`) runs via
`.venv/bin/maturin develop --release` then
`.venv/bin/pytest python/tests`; per the milestone tooling policy this
is recorded: the python toolchain (python 3.14.6, maturin 1.14.1,
pytest 9.1.1 in `.venv`) WAS available in the C10 implementation
environment and the suite was executed (the python-vs-CLI parity test
is `external`-marked and needs `LEIBNIZ_CLI` + `LEIBNIZ_CSPICE`; when
skipped, parity is recorded as deferred — the in-process fallback
`config_op_reproduces_python_golden_on_shared_fixture` in
`native/config/tests/comms_python_parity_c10.rs` exercises the same
cross-surface oracle against the committed python golden without the
CLI binary; the CLI parity test itself WAS executed and PASSED in the
C10 fix pass, 2026-07-03, with the cargo-built `leibniz` binary, the
`.venv` spiceypy libcspice, and the repo kernels). The Python comms
suite also carries retirement tests for the removed data-flow and
network facades. These cases are NOT part of
the `cargo test -p native-core --test validation` target above. C10
adds NO `validation/cases/*.yml` case ids and NO entries to the two
scanned manifests (`trajectory_cases.json`, `event_cases.json`), so
the documentation-guard scan
(`python/tests/validation/test_validation_documentation.py`) is
unaffected; the two NEW baseline artifacts
`validation/baselines/comms_c10_golden.json` and
`validation/baselines/comms_c10_python_golden.json` are golden
REGRESSION files (regenerated only via `LEIBNIZ_REGEN_GOLDEN=1`), not
case manifests.

| Case | What It Validates |
| --- | --- |
| `gaussian_lowering_hits_minus_3db_at_half_hpbw` | MILESTONE KEY TEST (bindings, `types/comms/specs.rs`, gain-pattern lowering): the `GainPattern.gaussian` staticmethod lowers degrees to radians so the CORE `gain_dbi` at half the HPBW (2.0 deg of a 4.0 deg beam) is `peak − 3.0` dB within `1e-12` dB. |
| `tabulated_lowering_converts_degrees_to_radians` | Bindings (`types/comms/specs.rs`): tabulated pattern points lower degree angles to radians point by point within `1e-12` rad while the gains stay UNTOUCHED (`to_bits`, tolerance 0). |
| `string_enums_reject_unknown_values_listing_alternatives` | MILESTONE KEY TEST (bindings, `types/comms/specs.rs`, exact): the polarization, link-direction, and rain-polarization parsers each reject an unknown string with a `PyValueError` LISTING every accepted value (`rhcp`/`lhcp`/`linear`; `uplink`/`downlink`; `horizontal`/`vertical`/`circular`). |
| `receiver_requires_exactly_one_noise_kwarg` | MILESTONE KEY TEST (bindings, `types/comms/specs.rs`, exact): `Receiver` requires EXACTLY one of `system_noise_temperature_k` / `g_over_t_db_k` — zero or two raise a `PyValueError` naming the exclusivity rule; each single keyword is accepted. |
| `antenna_surfaces_core_unit_vector_rejection` | MILESTONE KEY TEST (bindings, `types/comms/specs.rs`, exact message): a non-unit `boresight_b` surfaces the CORE unit-vector validation message — never a duplicated bindings-side check (the single-validation-source rule). |
| `attitude_telemetry_delegates_validation_to_core` | Bindings (`types/comms/specs.rs`, exact messages): `AttitudeTelemetry` surfaces the core parallel-channel and unit-quaternion rejections through `to_py_err`; the `(n, 4)` quaternion shape is the one bindings-boundary rejection; a valid slew anchors `time_bounds` at `epoch_et_s` exactly. |
| `modem_surfaces_core_most_robust_first_rejection` | MILESTONE KEY TEST (bindings, `types/comms/modem.rs`, exact message): an out-of-order MODCOD ladder surfaces the CORE most-robust-first rejection through the `Modem` constructor. |
| `modem_accepts_most_robust_first_ladder` | Bindings (`types/comms/modem.rs`, exact): a well-ordered ladder builds with the ladder order and symbol rate preserved on the wrapped core config. |
| `tracking_limits_delegate_core_validation` | Bindings (`types/comms/modem.rs`, exact message): all-unbounded `TrackingLimits` surface the core at-least-one-bound rule; each single bound is accepted. |
| `acm_hysteresis_delegates_core_threshold_ordering` | Bindings (`types/comms/modem.rs`, exact message): an inverted hysteresis hold band surfaces the core `up_threshold_db` strictly-greater rule. |
| `link_budget_result_round_trips_every_channel_bitwise` | MILESTONE KEY TEST (bindings, `types/comms/results.rs`, `to_bits` tolerance 0): every `CommsLinkBudgetResult` numpy channel (times, geometry, Doppler, the full dB breakdown) equals the core source values BITWISE; the bool mask channel exact; modem channels `None` when absent; counts exact; the min/max margin summary bitwise over above-mask samples only. |
| `link_budget_result_exports_modem_channels_when_present` | Bindings (`types/comms/results.rs`, `to_bits` tolerance 0): with a modem present the per-sample modcod list mirrors the samples exactly and the achieved-rate channel round-trips bitwise. |
| `link_budget_result_margin_summary_none_when_never_visible` | Bindings (`types/comms/results.rs`, exact): a pass that never rises above the elevation mask has a `None` margin summary and zero visible samples; both `min_margin_db`/`max_margin_db` getters DELEGATE to the single core home `LinkBudgetSeries::margin_summary_db` (shared with the `comms-link-budget` transport output — the fold is implemented exactly once). |
| `margin_summary_is_the_above_mask_min_max_and_none_when_never_visible` | Core (`comms/link/service.rs`, exact): `LinkBudgetSeries::margin_summary_db` — the SINGLE HOME of the above-mask margin fold consumed by the transport JSON summary AND the python getters — returns `None` with zero visible samples, `(min, max)` over ONLY the visible samples (below-mask extremes of ±1e6 dB must not leak in), and collapses `min = max` for a single visible sample. |
| `span_is_epoch_anchored_when_metadata_carries_an_epoch` | Bindings (`support/time_span.rs`, exact): the SINGLE-HOME trajectory default-time-span rule shared by the access AND comms python entry points — `epoch_et` set offsets the sample span (`(510, 610)` for times `[10, 110]` anchored at 500), no anchor returns the raw span (previously two hand-rolled copies in `modules/analysis/access.rs` and `modules/comms/compute.rs` could diverge). |
| `register_exports_comms_dtos` | Bindings (`types/mod.rs`, exact): `types::register` exports every current comms DTO under its FROZEN python name — the 20 link-budget / contacts / schedule spec, modem, and result classes asserted by `getattr`; retired data-flow and network DTO names are not part of the export set. |
| `test_every_dataclass_to_native_constructs` | Python facade (`test_specs.py`, exact): every `api/comms/specs.py` dataclass lowers through `to_native()` to its `_native` DTO (construction only, no SPICE). |
| `test_gaussian_pattern_lowers_degrees_to_radians` | MILESTONE KEY TEST (python facade, `test_specs.py`, deg-to-rad lowering): the gaussian HPBW crosses the python boundary in DEGREES and is stored in core as RADIANS within `1e-12` rad; tabulated angles lower the same way. |
| `test_invalid_polarization_raises_listing_accepted_values` | Python facade (`test_specs.py`, exact): an unknown polarization raises `ValueError` listing `rhcp`/`lhcp`/`linear`. |
| `test_invalid_direction_raises_listing_accepted_values` | Python facade (`test_specs.py`, exact): an unknown link direction raises `ValueError` listing `uplink`/`downlink` (the FROZEN unidirectional set). |
| `test_invalid_rain_polarization_raises_listing_accepted_values` | Python facade (`test_specs.py`, exact): an unknown rain polarization raises `ValueError` listing `horizontal`/`vertical`/`circular`. |
| `test_receiver_noise_exclusivity` | MILESTONE KEY TEST (python facade, `test_specs.py`, exact): the receiver noise exclusivity rule holds through the dataclass lowering — zero or two figures raise, each single figure lowers. |
| `test_rf_propagation_itu_defaults_mirror_native` | Python facade (`test_specs.py`, exact): the `RfPropagation.itu_analytic` dataclass defaults mirror the native defaults exactly (7.5 g/m³, 0.0 mm/h, 0.01 %, 4.0 km, circular). |
| `test_rf_propagation_validates_at_construction` | MILESTONE KEY TEST (python facade, `test_specs.py`, constructor delegation, exact messages): `_native.RfPropagation.itu_analytic` delegates to the core validator — `rain_rate_mm_h = -3` raises at the DTO boundary with the core message; the api dataclass surfaces the same rejection when lowered. |
| `test_retired_simulation_spec_classes_are_absent` | Retirement test (python facade, `test_specs.py`): retired data-flow/network spec classes (`DataGeneration`, `Recorder`, `Battery`, `SolarArray`, `PowerSubsystem`, `DuplexSpec`, `Network*`, etc.) are absent from both `leibniz.api.comms.specs` and `_native`. |
| `rf_propagation_itu_analytic_delegates_validation_to_core` | MILESTONE KEY TEST (bindings, `types/comms/specs.rs`, constructor delegation, exact messages): the current RF propagation constructor rejects out-of-window/invalid fields at construction with the core wording (`rain_rate_mm_h`, `water_vapor_density_g_m3`), preserving the module-header contract that constructors delegate validation to core. |
| `test_terminal_from_catalog_dss14` | MILESTONE KEY TEST (python facade, `test_specs.py`, catalog bridge, exact): `terminal_from_catalog(gs_dss14)` builds a terminal whose receiver G/T is EXACTLY the 810-005 representative `61.0` dB/K and whose antenna is a 70 m parabolic dish (η 0.55), with the documented placeholder boresight/reference and default scheduling capacity; the terminal lowers to native. |
| `test_terminal_from_catalog_missing_rf_metadata_names_key_and_field` | Python facade (`test_specs.py`, exact messages): a catalog station without `g_over_t_db_k` or `antenna_diameter_m` rejects naming the station key AND the missing field; a non-positive carrier rejects naming `frequency_hz`. |
| `test_terminal_from_catalog_rejects_band_mismatched_g_over_t` | MILESTONE KEY TEST (python facade, `test_specs.py`, band bookkeeping, exact messages): the catalog G/T figures are 810-005 X-BAND values (`GroundStation.g_over_t_band = "X"`), so `terminal_from_catalog(gs_dss14, frequency_hz=2.2e9)` RAISES naming the station key, the figure's band, and the requested band — the X-band-only 61.0 dB/K composite G/T is never silently applied to an S-band link (previously ~10 dB optimistic with no warning); overriding BOTH `g_over_t_db_k` and `g_over_t_band` (or clearing the band to `None`) is the documented per-configuration escape hatch. |
| `test_terminal_from_catalog_rejects_frequency_outside_declared_bands` | Python facade (`test_specs.py`, exact messages): a carrier mapping outside the station's declared `bands` raises naming the key, the mapped band, and the supported set (gs_dss13 at S-band); an unmapped carrier (100 GHz) is called out as unmapped; a custom station with NO declared bands skips both checks; the deep-space X-band uplink allocation (7.1x GHz) classifies as X per the space-comms band table `band_for_frequency_hz`. |
| `test_closed_form_margin_chain` | MILESTONE KEY TEST (python facade, `test_link_budget.py`, closed-form chain): with isotropic ends, zero line losses, a composite-G/T receiver, and free space, the exported margin channel equals the closed-form dB chain `eirp − fspl + G/T + 228.59916717321767 − 10·log10(rate) − required` at every above-mask sample within `1e-9` dB; the isotropic/zero-loss sub-terms pin exactly. |
| `test_fspl_matches_closed_form` | MILESTONE KEY TEST (python facade, `test_link_budget.py`): the `fspl_db` channel equals `20·log10(4π·d_m·f/c)` recomputed from `range_km` within `1e-9` dB (the ONE km-to-m conversion). |
| `test_above_min_elevation_consistent_with_mask` | Python facade (`test_link_budget.py`, exact): `above_min_elevation` is exactly `elevation_rad >= mask` element-wise. |
| `test_channel_lengths_all_equal_sample_count` | Python facade (`test_link_budget.py`, exact): all 22 exported channels are parallel to the time channel; modem channels are `None` (never empty) without a modem block; the counting getters agree with the boolean channels. |
| `test_comms_analyzer_no_longer_exposes_data_flow_simulation` | Retirement test (python facade, `test_simulation.py`): `CommsAnalyzer` no longer exposes `simulate`, and `_native` no longer exposes `simulate_comms` or the historical retired `CommsSimulationResult`; data-flow simulation remains internal/native-core coverage, not a Python user surface. |
| `test_contention_priority_and_no_overlap` | MILESTONE KEY TEST (python facade, `test_schedule.py`, contention + no-overlap): two spacecraft with overlapping DSS-14 passes over ONE single-antenna station — the higher-priority spacecraft is scheduled, the loser rejected (stable reason) or trimmed, the conflict counted; the per-(station, antenna) busy intervals NEVER overlap and `busy = [start − setup_s, end + teardown_s]` within `1e-9` s. |
| `test_deterministic_replay` | Python facade (`test_schedule.py`, exact): two `schedule()` calls return identical scheduled/rejected/utilization lists with BIT-IDENTICAL floats (the frozen determinism invariant). |
| `test_golden_reproduces_committed_baseline` | MILESTONE KEY TEST (python facade, `test_golden.py`, golden replay): a fresh run of the frozen case (the EXACT example-13 configuration over et 0–5400 s at 30 s) reproduces `validation/baselines/comms_c10_python_golden.json` — window epochs within `1e-3` s, margin within `1e-6` dB, Doppler within `1e-6` Hz, elevation within `1e-9` rad, summary counts exact, margin extrema within `1e-6` dB; the echoed case inputs must match EXACTLY; `LEIBNIZ_REGEN_GOLDEN=1` rewrites the baseline. |
| `test_back_to_back_runs_are_bitwise_identical` | Python facade (`test_golden.py`, determinism): two in-process runs of the golden case agree BITWISE on every channel and window epoch (numpy `array_equal` — no stochastic model exists in the pipeline). |
| `config_op_reproduces_python_golden_on_shared_fixture` | MILESTONE KEY TEST (cross-surface parity fallback, `native/config/tests/comms_python_parity_c10.rs`, `cargo test -p leibniz-config --test comms_python_parity_c10`): the CONFIG-OP transport (`run_comms_link_budget`) rebuilds the `comms-link-budget` envelope from the `case` block echoed in the COMMITTED python golden `comms_c10_python_golden.json` (the exact example-13 fixture) and, against the REAL native SPICE backend with the SAME kernel set the python conftest loads (libcspice auto-discovered from the repo `.venv` or `LEIBNIZ_CSPICE`), reproduces the bindings-path numbers — series channels at the stored stride within the artifact's own tolerances (times `1e-9` s, margin `1e-6` dB, Doppler `1e-6` Hz, elevation `1e-9` rad), summary counts EXACT, margin extrema within `1e-6` dB. This is the SHARED-FIXTURE assertion between the two transport lowerings: a divergence in rf_propagation defaults, `epoch_et` time-span anchoring, or the central-mu Doppler-rate term fails it; skips with a printed note only when libcspice/kernels are absent (the same precondition as the python suite itself). |
| `test_parity_python_vs_cli` | Python facade (`test_golden.py`, `external`-marked): the equivalent `comms-link-budget` envelope through `leibniz comms link-budget` reproduces `margin_db` and `fspl_db` per matching `t_et_s` sample within `1e-6` dB; runs only with `LEIBNIZ_CLI` + `LEIBNIZ_CSPICE` set — skipped otherwise with parity recorded as DEFERRED (tooling-policy compliant). EXECUTED and PASSED in the C10 fix pass (2026-07-03: cargo-built `leibniz` + `.venv` spiceypy libcspice + repo kernels). The in-process fallback `config_op_reproduces_python_golden_on_shared_fixture` (below) covers the same cross-surface oracle without the CLI binary. |
| `golden_contacts_bit_identical_replay_and_pinned_values` | MILESTONE KEY TEST (integration, `comms_golden_c10.rs`): two in-process `ContactService::compute` runs replay every window field and every series column BIT-IDENTICALLY (`to_bits` tolerance 0); the single pass matches the embedded golden constants — window epochs within `1e-6` s, margin (dB) and Doppler (Hz) at the 5 pinned sample indices within `1e-9` absolute, ids exact. |
| `golden_simulate_power_schedule_conservation_and_pinned_values` | MILESTONE KEY TEST (integration, `comms_golden_c10.rs`): two `CommsDataFlowService::simulate` runs (recorder, constant-rate generation, explicit schedule intervals, sun-tracking power subsystem) replay every telemetry channel, window, and summary field BIT-IDENTICALLY (`to_bits` tolerance 0); the FROZEN conservation identity holds within `1e-6` bits; embedded golden constants — window epochs within `1e-6` s, summary bits within `1e-6`, margin (dB) and battery (Wh) at the pinned indices within `1e-9`; both battery clamps exercised (start-full 200 Wh, 80 Wh DoD floor mid-eclipse). |
| `golden_schedule_contention_deterministic` | MILESTONE KEY TEST (integration, `comms_golden_c10.rs`): two batch-search + greedy-schedule runs over the two staggered spacecraft replay every schedule epoch/rate/volume BIT-IDENTICALLY (`to_bits` tolerance 0); embedded golden constants — scheduled/rejected ids and order EXACT (sat-a placed, sat-b `no_free_antenna`), contact and busy epochs within `1e-6` s, scheduled volume within `1e-6` bits; metrics counts exact with `satisfied_fraction` bit-equal to `0.5`. |
| `regen_print_golden_constants` | Integration (`comms_golden_c10.rs`, `#[ignore]`): the regeneration helper — runs the three fixtures once and prints a replacement `mod golden` block (round-trip `{:?}` values); never asserts, run only with `--ignored --nocapture` after an INTENDED behavior change. |
| `config_ops_golden_matches_committed_baseline` | MILESTONE KEY TEST (transport, `native/config/tests/comms_golden_c10.rs`, `cargo test -p leibniz-config --test comms_golden_c10`): the live comms op envelopes (`comms-contacts`, `comms-schedule`) dispatch through the pub run entry points and (i) replay canonical-string IDENTICALLY across two dispatches, and (ii) match their blocks in the committed `validation/baselines/comms_c10_golden.json` within the documented tolerances — epochs/durations `1e-6` s, dB and other float leaves `1e-9`, bit volumes `1e-6`, counts and ids EXACT (per-key tolerance table `tolerance_for_key`; rate columns `range_rate_km_s`/`doppler_rate_hz_s` carry a per-second DENOMINATOR and are exempted from the `_s` epoch suffix branch, staying at the tight `1e-9` lock); the baseline meta must record `pending-external-comparison`; `LEIBNIZ_REGEN_GOLDEN=1` rewrites the live-op baseline blocks and round-trips them in the same run. |
| `tolerance_table_keeps_rate_columns_at_the_tight_lock` | Transport (`native/config/tests/comms_golden_c10.rs`, exact): guards the STRENGTH of the golden regression lock itself — `tolerance_for_key` returns `1e-9` for the rate columns (`range_rate_km_s`, `doppler_rate_hz_s`) even though their names end in `_s`, `1e-6` for epochs/durations (`t_et_s`, `start_epoch_et_s`, `duration_s`, `busy_s`) and bit volumes, `1e-9` for dB/Hz/utilization leaves (previously the two Doppler-critical rate columns silently got the 1000x looser epoch tolerance). |
| `dsn_810_005_style_xband_downlink_budget_terms` | MILESTONE KEY TEST (external-validation fixture, `comms_dsn_link_budget_c10.rs`, metric `budget_term_abs_db`): every term of the evaluated DSN 810-005-style X-band downlink chain (8.425 GHz, 20 W, 1.0 dB line loss, 1.5 m / η 0.55 dish, G/T 61.0 dB/K, 10 Mbit/s, required Eb/N0 2.5 dB, 2000 km) matches an independently hand-computed constant within `1e-6` dB absolute — the documented milestone acceptance bound for budget recomputation is `0.01` dB (plan C1 oracle), cleared by four orders of magnitude; the chain identities hold on the returned breakdown within `1e-12` dB; a 1 km range perturbation negative control moves `fspl_db` by the raw-f64 closed form within `1e-9` dB. |
| `dsn_810_005_uplink_eirp_cross_check` | MILESTONE KEY TEST (consistency cross-check + regression pin, `comms_dsn_link_budget_c10.rs`, metric `eirp_external_abs_db`): the 70 m / 20 kW X-band uplink EIRP (7.15 GHz, FITTED η 0.72) recomputed through the public chain lands within `0.1` dB of the PUBLISHED 810-005 module 101 figure of `116` dBW, and equals the Leibniz-side pinned baseline `115.978289952583` dBW within `1e-6` dB. Because η was fitted to the published figure THROUGH the model under test, the agreement is NOT an independent gain-model validation; two circularity guards make the test falsifiable — (i) both the fitted η and the η IMPLIED by the published figure through raw-f64 first principles must lie in the physically documented band `[0.60, 0.80]` (bounding any model error absorbable at fitting time to about +0.46/−0.79 dB), and (ii) the η-independent identity `gain(η=1) = 20·log10(π·D·f/c)` holds against a raw-f64 recomputation within `1e-9` dB (any multiplicative gain-model defect fails here regardless of the fit). |
| `contact_boundary_matches_analytic_closed_form` | MILESTONE KEY TEST (external-validation fixture, `comms_dsn_link_budget_c10.rs`, metric `contact_boundary_abs_s`): the single contact window of an analytic circular zenith pass (7000 km radius, 10 deg mask, spherical 6378.137 km body) matches the closed-form boundary epochs `t_c ∓ ψ*/n` (ψ* bisected IN THE TEST to `1e-12` rad) within `1e-3` s and its duration within `2e-3` s; the RF gate never binds (required Eb/N0 −100 dB — the plan C2 equivalence oracle, non-vacuously asserted); the window edges also match the PINNED Leibniz-side baseline epochs within the `1e-6` s interior Brent tolerance. |

### Pending External Comparison (C10)

The ADCS M12 policy analog: STK/GMAT were NOT runnable in this
environment, so the C10 external comparisons are registered as
Leibniz-side baselines with exact reproduction configs, pending an
external run. Every baseline below is regression-locked by the tests
above — drift beyond the stated tolerances is a defect until an
intended physics change regenerates it.

| Metric | Leibniz Baseline | Reproduction | Status |
| --- | --- | --- | --- |
| `budget_term_abs_db` | The ten pinned X-band downlink terms at 2000 km (`comms_dsn_link_budget_c10.rs` consts): `tx_power_dbw` 13.010299956640, `tx_line_loss_db` 1.0, `tx_gain_dbi` 39.843433662248, `eirp_dbw` 51.853733618888, `fspl_db` 176.979781326031, `polarization_db` 0.0, `g_over_t_db_k` 61.0, `cn0_dbhz` 164.473119466075, `ebn0_db` 94.473119466075, `margin_db` 91.973119466075 — pinned at `1e-6` dB (documented acceptance `0.01` dB) | The named `DL_*`/`EXPECTED_*` consts in `native/core/tests/comms_dsn_link_budget_c10.rs` (TEST A fixture: 8.425 GHz, 20 W, 1.0 dB, 1.5 m / η 0.55, G/T 61.0 dB/K, 10 Mbit/s, Eb/N0 2.5 dB) plus the example-13 configuration (`examples/python/13_link_budget.py` / `examples/rust/examples/13_link_budget.rs`) | Pending external comparison — STK/GMAT not runnable in this environment; Leibniz-side numbers stored with exact reproduction configs |
| `eirp_external_abs_db` | Uplink EIRP `115.978289952583` dBW vs the PUBLISHED 810-005 module 101 figure `116.0` dBW (abs deviation ~0.0217 dB against the `0.1` dB bound; Leibniz pin at `1e-6` dB). CONSISTENCY cross-check, not an independent external validation: η 0.72 was FITTED to the published figure through the model under test; the fit is constrained to the physically documented illumination-efficiency band `[0.60, 0.80]` and the η-independent `gain(η=1)` identity is separately asserted (see the test row above) | The named `UL_*` consts in `native/core/tests/comms_dsn_link_budget_c10.rs` (TEST B fixture: 7.15 GHz, 20 kW, 70 m dish, fitted η 0.72 in band `[0.60, 0.80]`, zero line loss) | Pending external comparison — STK/GMAT not runnable in this environment; a truly independent external anchor (an STK/GMAT worked case or a published figure with an unfitted gain term) is still required |
| `contact_boundary_abs_s` | Pinned window boundary epochs `start_et_s` 2652.1042084488954, `end_et_s` 3176.4124292105466 (`et` s; closed-form agreement within `1e-3` s, pin at `1e-6` s) | The `PINNED_WINDOW_*` consts and TEST C fixture in `native/core/tests/comms_dsn_link_budget_c10.rs`: 7000 km circular equatorial zenith pass (μ 398600.4418 km³/s²), lat 0 / lon 0 station, 10 deg mask, spherical 6378.137 km body, identity Earth rotation, Brent tolerance `1e-6` s | Pending external comparison — STK/GMAT not runnable in this environment; Leibniz-side numbers stored with exact reproduction configs |
| Python golden case channels | `validation/baselines/comms_c10_python_golden.json`: one contact window [2197.163333409822, 2480.637783815595] `et` s; STRIDE-10 subsample (19 of 181 samples) of the `times_et_s` / `margin_db` / `doppler_hz` / `elevation_rad` channels; summary counts 181/9/9 with margin extrema [90.8763361222469, 91.71793091159958] dB (tolerances recorded in the artifact's `tolerances` block) | The exact example-13 configuration echoed in the artifact's `case` block (X-band LEO downlink to DSS-14, 550 km / 51.6 deg, repo kernels listed in the artifact), replayed by `python/tests/api/comms/test_golden.py`; the transport twin is `validation/baselines/comms_c10_golden.json` with its reproduction envelopes embedded in `meta.reproduction` | Pending external comparison — STK/GMAT not runnable in this environment; Leibniz-side numbers stored with exact reproduction configs |

Any test add/rename or acceptance-criteria change in the C10 set
updates this section in the same change (the matrix maintenance rule).

## Comms Network Store-and-Forward (N1-N4) Native Cases

These cases validate the multi-node, multi-link, directed
store-and-forward comms network expansion (milestones N1-N4 on branch
`comms-network-leibniz`): bidirectional single links, inter-satellite
links, the time-expanded contact graph with greedy / min-cost-max-flow /
Contact-Graph-Routing policies, FDD/TDD duplex, per-spacecraft power
gating, generalized Tx-to-Rx antenna contention, and the retired `simulate-comms-network`
transport/Python surface. The live comms
registry does not expose a network data-flow operation; current
user-facing comms operations are `comms-link-budget`, `comms-contacts`,
and `comms-schedule`. The FROZEN accounting is
INTEGER BITS: `bits_per_step` (capacity times allocated seconds,
floored) is the SINGLE rounding point, and the conservation identity
`initial_in_transit + generated == delivered + in_transit_end +
dropped` is asserted with EXACT `==` (no float tolerance) everywhere.
Everything is deterministic — bit-identical replay is a required
invariant per suite.

Where the tests live and how to run them:
in-module `cargo test -p native-core` unit tests (the `#[cfg(test)]`
modules of `native/core/src/comms/network/` and
`native/core/src/comms/scheduling/txrx.rs`); public-API integration
suites `cargo test -p native-core --test comms_network_channel_n1
--test comms_network_flow_n1 --test comms_network_sim_n1 --test
comms_dataflow_n1 --test comms_network_isl_n2 --test
comms_network_graph_n3 --test comms_network_march_n3 --test
comms_network_routing_greedy_n3 --test comms_network_routing_maxflow_n3
--test comms_network_routing_cgr_n3 --test comms_network_sim_n3` and
the N4 suites `cargo test -p native-core --test comms_network_duplex_n4
--test comms_network_power_n4 --test comms_scheduling_txrx_n4 --test
comms_network_service_n4`; the registry retirement guard via
`cargo test -p leibniz-config --test roundtrip_examples` (the retired
`simulate-comms-network` operation is not advertised, ships no example,
and validates as unsupported); and the python facade retirement test via
`.venv/bin/maturin develop --release` then
`.venv/bin/pytest python/tests/api/comms/test_network.py`. N1-N4 add
NO `validation/cases/*.yml` case ids and NO entries to the two scanned
manifests, so the documentation-guard scan
(`python/tests/validation/test_validation_documentation.py`) is
unaffected; `validation/baselines/comms_n4_python_golden.json` is now a
retired historical golden artifact for the removed Python network
surface, not a live case manifest.

| Case | What It Validates |
| --- | --- |
| `bits_per_step_integer_products_round_trip_exactly` / `bits_per_step_fractional_products_floor_down` / `bits_per_step_boundary_at_two_pow_53` (`comms_network_channel_n1.rs`) | MILESTONE KEY TESTS (N1, exact): `bits_per_step` is the SINGLE rounding point of the integer-bit accounting — exact integer products round-trip unchanged, fractional products floor down (never round), and the 2^53 float-exactness boundary is handled loudly. |
| `downlink_only_exact_conservation` / `uplink_only_exact_conservation` / `simultaneous_fdd_exact_conservation_and_independence` / `half_duplex_time_share_exact_conservation` (`comms_network_flow_n1.rs`) | MILESTONE KEY TESTS (N1, EXACT `==`): the per-direction integer-bit conservation identity on downlink-only, uplink-only, simultaneous FDD (both directions independent), and half-duplex time-shared flows — the FROZEN N1 `allocated_transmit_time_s` allocation rule (both-closed splits the step by share; exactly-one-closed gets the full step). |
| `comms_network_sim_n1.rs` / `comms_dataflow_n1.rs` suites | N1 service level: the old downlink-only C6 scenario reproduced through the directed-channel abstraction (regression), uplink recorder fill alongside downlink drain, removal of the C6 rule (a2) downlink-only guard, and deterministic replay. |
| `comms_network_isl_n2.rs` suite | N2: A-to-B crosslink transfer conservation into the peer recorder (EXACT `==`), ISL windows equivalent to the C5 crosslink access (Earth-limb occlusion reused, never recomputed), backpressure when the receiving recorder fills, and bidirectional A/B determinism. |
| `topology_validation_matrix` / `demand_validation_matrix` / `capacity_grid_matches_hand_computed_bits` (`comms_network_graph_n3.rs`) | N3 graph layer: the FROZEN direction-vs-kind edge rules, node/edge registration and self-store demand rules (every rejection naming the field), and the lowered per-step capacity grid equal to hand-computed `bits_per_step` integers (exact). |
| `comms_network_march_n3.rs` suite | MILESTONE KEY TESTS (N3 march, EXACT `==`): the network conservation identity over scripted/deterministic policies on hand-built capacity grids, per-(node, destination) buffer series consistency, live-clamped assignments (policies may over-ask; execution clamps to capacity/available/free), and drop-new overflow accounting. |
| `line_topology_forwards_toward_ground` + the greedy suite (`comms_network_routing_greedy_n3.rs`) | N3 routing oracle (greedy): monotone-progress forwarding delivers the 3-node line's traffic via the relay; deterministic tie-breaks on the diamond topology. |
| `comms_network_routing_maxflow_n3.rs` suite | MILESTONE KEY TESTS (N3 routing oracles): min-cost/max-flow equals the hand-computed optimum on a small time-expanded net, achieves at least greedy throughput, and conserves exactly; per-destination latency totals match the cohort closed form. |
| `line_route_follows_the_contact_plan_and_delivers_within_predicted_arrival` / `disjoint_sequential_contacts_force_store_and_forward_waiting` / `volume_exhaustion_falls_over_to_the_next_contact` (`comms_network_routing_cgr_n3.rs`) | MILESTONE KEY TESTS (N3, CGR): Contact Graph Routing routes along the scheduled contact plan (earliest-arrival), waits out disjoint sequential contacts (store-and-forward), and falls over to the next contact when a contact's volume is exhausted. |
| `comms_network_sim_n3.rs` suite | N3 service level (kernel-gated): the 3-node line delivers A's data via B under ALL THREE policies through `CommsNetworkDataFlowService`; exact conservation on the reported series; bit-identical replay (`==` on the full `PartialEq` response). |
| `fdd_independent_up_down_conservation_closed_form` / `tdd_half_duplex_time_share_conservation_closed_form` / `half_duplex_one_direction_closed_gets_full_step` / `validate_duplexes_pairing_rule_matrix` / `all_fdd_lowering_bit_identical_to_n3_baseline` / `duplex_pipeline_bit_identical_replay` (`comms_network_duplex_n4.rs`) | MILESTONE KEY TESTS (N4 duplex, EXACT `==`): FDD keeps both directions independently conserved; TDD share `s` delivers exactly `floor(rate * s * step)` per both-closed step; exactly-one-closed gets the full step; the FROZEN reverse-pair rule (reverse edge exists, also half-duplex, shares sum at most 1.0, parallel duplicates rejected); all-FDD lowering bit-identical to the N3 baseline; deterministic replay. |
| `comms_network_power_n4.rs` suite (incl. `gate_at_least_boundary_transmits_onto_the_exact_floor`, `gate_recovers_after_solar_recharge`, `rx_edge_declared_as_transmit_load_rejected`, `exact_conservation_with_gating_active`) | MILESTONE KEY TESTS (N4 power, dyadic exact): power-gated vs ungated delivered-bits delta matches the closed form (dyadic battery/loads so every float op is exact — the C7 idiom); the gate recovers after recharge; ground Tx is UNGATED (power on non-spacecraft rejected); `power: None` is bit-identical to N3; conservation stays EXACT with gating active (power only zeroes whole-step transfers — no new rounding point); deterministic replay. |
| `mixed_net_no_overlap_invariant` / `tx_node_busy_across_ground_downlink_and_isl` / `trimming_floor_on_generalized_core` / `c8_wrapper_bit_identical_to_txrx_core` / `deterministic_replay_under_permutation` (`comms_scheduling_txrx_n4.rs`) | MILESTONE KEY TESTS (N4 Tx-to-Rx contention): per-Rx-node antenna occupancy and per-Tx-node exclusivity never overlap (touching endpoints allowed) on a mixed ISL + ground net; ISL antenna contention rejects the lower priority `no_free_antenna`; `tx_node_busy` exclusivity across a ground downlink and an ISL from one node; the trimming floor; the C8 `GreedyPriorityScheduler` re-expressed as a BIT-IDENTICAL thin wrapper over the generalized core (randomized equivalence); input-permutation determinism (the frozen total-order comparator). |
| `fdd_moves_both_directions_independently_with_exact_conservation` / `tdd_half_duplex_time_share_conserves_exactly` / `contention_isl_antenna_bottleneck_rejects_lower_priority_and_never_overlaps` / `composed_contention_duplex_power_golden` / `n4_responses_replay_bit_identically` / `n3_line_closed_forms_hold_under_all_policies_with_n4_defaults` (`comms_network_service_n4.rs`) | MILESTONE KEY TESTS (N4 service integration): end-to-end FDD and TDD conservation closed forms through `CommsNetworkDataFlowService`; the Tx-to-Rx no-overlap invariant on a 3-node net with an ISL Rx-antenna bottleneck; the composed contention + duplex + power golden (fixed scenario asserted against committed literals — the deterministic "fixed-seed" golden); bit-identical replay; all three routing policies still deliver on the N3 line with N4 fields at defaults (regression). |
| `retired_simulation_ops_are_not_registry_surfaces` (`roundtrip_examples.rs`) | Registry retirement guard: `simulate-comms-network` is not advertised by the operation catalog, ships no example envelope, and `registry::validate` rejects it as `Unsupported` with an unknown-operation message. |
| `network_rejects_half_duplex_pairing` (`operations/comms.rs`) | MILESTONE KEY TEST (N4 transport, the FROZEN reverse-pair rule through the PURE core home `graph::validate_duplex_pairs` — the config layer delegates, never re-implements): a half-duplex edge without a reverse edge, with a non-half-duplex reverse, with shares summing above 1.0, or with a share outside [0, 1] is rejected with the core message, the pointer anchored at the declaring edge's duplex block. |
| `network_rejects_self_loops_including_half_duplex` / `network_rejects_direction_kind_mismatches` / `network_rejects_demand_buffer_rules` (`operations/comms.rs`) | N4 transport validate-run parity (review-finding regressions): a self-loop edge is rejected structurally — including the HALF-DUPLEX SELF-LOOP that once passed validate when the old config-local duplex mirror paired the edge with itself; a ground edge whose `link.direction` disagrees with the endpoint node kinds (downlink = space to ground, uplink = ground to space) and a crosslink edge not running spacecraft -> spacecraft are rejected (the core topology direction-vs-kind mirror); a demand whose origin registers no buffer keyed by the destination, or whose destination registers no self-store, is rejected (the core `validate_demands` mirror) — `validate` now rejects everything `run` rejects for these classes. |
| `network_rejects_power_rules` / `network_rejects_contention_rules` (`operations/comms.rs`) | MILESTONE KEY TESTS (N4 transport, FROZEN conventions): a power block on a ground node is rejected (ground Tx is UNGATED); a powered node whose Tx-edge transmitter lacks a named transmit load is rejected naming the transmitter and edge; contention receivers must name registered nodes exactly once with bounded antenna counts, non-negative gaps, and a strictly positive trimming floor. |
| `network_output_shaping_exact` / `network_output_neutral_blocks` (`operations/comms.rs`) | MILESTONE KEY TEST (N4 transport output, exact): a synthetic domain response serializes integer-bit totals as EXACT JSON integers (`u64`), the `u128` latency accumulator as a DECIMAL STRING (a value above `u64::MAX` asserted verbatim), the duplex echo in the DTO JSON shape, the power/schedule report blocks (empty array / `null` when absent), and the frozen top-level keys — the single-json shape carries no duplicated ndjson rows. |
| `test_comms_analyzer_no_longer_exposes_network_simulation` (`test_network.py`) | Retirement test (python facade): `CommsAnalyzer` no longer exposes `simulate_network`, and `_native` no longer exposes `simulate_comms_network`; `validation/baselines/comms_n4_python_golden.json` remains only as a historical artifact for the retired network surface. |

Any test add/rename or acceptance-criteria change in the N1-N4 set
updates this section in the same change (the matrix maintenance rule).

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
| `two_identical_m5_runs_are_bit_identical` | `--test adcs_closed_loop_m5`: two independent 100-tick runs (50 Hz gyro + 10 Hz star tracker + MEKF) are bit-identical via `f64::to_bits` (tolerance 0) on every main telemetry channel, every navigation channel (including update records and dropouts field-by-field), and `final_attitude_flat` (K6: the attitude-only terminal block); the run exercised full M5 machinery (covariance-family channels full, star-tracker updates fused). |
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
| RETIRED (K3–K5 kernel unification): `coupled_layout_and_coupled_config_must_pair` / `coupled_mass_slot_must_pair_with_has_mass` / `coupled_config_reuses_the_kepler_orbit_geometry_guards` / `coupled_rcs_without_mass_state_rejected_naming_has_mass` | These request-validation tests were deleted with `CoupledTruthConfig` and the request truth seeds when truth became a LANE property: the coupled/mass pairing and orbit-geometry guards now gate the lane dynamics build (`LaneDynamicsSpec` + `SpacecraftState`), and the surviving request-boundary RCS/`has_mass` rule is pinned by `coupled_rcs_requires_mass_state_and_attitude_only_stays_torque_only` (in-module `rigid_body.rs`). |
| `mtq_and_rcs_suites_are_allowed_in_attitude_only_truth` | The M4/M5 no-MTQ/no-RCS request gate is gone: MTQ and RCS suites validate under attitude-only truth (exact accept). |
| `cmg_allocator_pairing_rules` | Primary-allocator rule: `cmg_allocator` requires at least 3 gimbal states backed by a matching CMG suite (wheels become optional); without it the wheel primary requires at least 3 wheels (exact accept/reject). |
| `bdot_requires_environment_field_and_magnetorquers` | B-dot pairing: `ControllerConfig::Bdot` requires `environment.magnetic_field` AND at least one suite magnetorquer (exact accept/reject). |
| `momentum_manager_requires_wheels_and_an_authority` | Momentum-manager pairing: a non-empty wheel suite plus at least one desaturation authority (MTQ path: gain, magnetorquers, environment field; or RCS path: stage config plus RCS suite) (exact accept/reject). |
| `sun_pointing_timeline_without_environment_sun_rejected` | SunPointing pairing: a `SunPointing` timeline entry without `environment.sun` is rejected (exact reject). |
| `bdot_detumble_reaches_the_frozen_rate_bound` | MILESTONE KEY TEST (`--test adcs_closed_loop_m6`): B-dot + MTQ closed-loop detumble from 5 deg/s (0.087266 rad/s) over 3300 ticks x 5 s reaches a final truth rate at most `1.7453e-3` rad/s (0.1 deg/s, the frozen milestone bound); successive 200-tick window maxima never grow beyond `1.05x` the previous window (monotone-ish, no divergence); the Dipole-only controller leaves every wheel momentum and torque sample exactly zero (`to_bits`). |
| `coupled_truth_base_is_unperturbed_by_the_attitude_stack` | Coupled-truth Kepler agreement: after 200 ticks of LVLH wheel control on the coupled mass-carrying layout (dim 17), the translational block matches the analytic Kepler oracle within `1e-6` km per position component and `1e-9` km/s per velocity component; the mass stays exactly `mass0` bitwise (no RCS); per wheel, the momentum change equals the summed ZOH torque commands times dt within `1e-9` N·m·s (coupled ZOH bookkeeping). |
| `mtq_desaturation_unloads_wheel_momentum_and_records_the_event` | End-to-end MTQ desaturation (`--test adcs_closed_loop_m6`): starting at 4 N·m·s stored momentum with trigger 3 / target 1, at least one desat window completes with `delta_momentum_nms >= 1.5`; the final wheel-momentum RSS is at most `1.5` N·m·s; the telemetry-isolated MTQ torque never exceeds the clamped-dipole bound `sqrt(3)·100·B_max` (per-device clamp respected). |
| `detumble_run_is_bit_identical_across_independent_requests` | MILESTONE KEY TEST — M6 determinism: two INDEPENDENTLY built detumble requests produce bit-identical responses via `f64::to_bits` (tolerance 0) on every main telemetry channel, every mode-transition and desat-event record field, every navigation channel, and `final_attitude_flat` (K6: the attitude-only terminal block). |
| `m4_shaped_request_still_validates_and_replays_bit_identically` | Regression: an M4-shaped request (wheel-only suite, PD, inertial hold, no sensors, all M6 fields `None`) still validates, produces `tick_count + 1` samples with empty desat/transition logs, and replays bit-identically (`to_bits`, tolerance 0) — the M6 additions do not perturb the M4/M5 surface. |

## ADCS User Surface (M7) Cases

These cases are (a) in-module `cargo test -p native-core` unit tests
(`#[cfg(test)]` blocks inside `native/core/src/adcs/control/scripted.rs`;
the former `native/core/src/adcs/simulation/batch.rs` was deleted with
the standalone batch runner at the unified-simulation cutover), (b)
public-API integration tests run via
`cargo test -p native-core --test adcs_scripted_controller_m7` (the
former `--test adcs_batch_m7` file was retired with the batch runner —
its rows below are marked RETIRED with historical criteria preserved),
(c) `leibniz-config` transport tests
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
| `scripted_pd_parity_every_channel_bit_identical` | MILESTONE KEY TEST (`--test adcs_scripted_controller_m7`): a scripted controller expressing the PD law (`-kp_i*y[4+i] - kd_i*y[7+i]` with the plan-frozen gains as params) run through the full closed loop is bit-identical via `f64::to_bits` (tolerance 0) to the native `QuaternionFeedbackPd` on EVERY telemetry channel — `times_s`, `q_true_bi`, `q_ref_bi`, `omega_true_b_rad_s`, `omega_ref_b_rad_s`, `torque_cmd_b_nm`, `torque_achieved_b_nm`, `wheel_momentum_nms`, `wheel_torque_nm` — and on `final_attitude_flat` (K6: the attitude-only terminal block). |
| `input_vector_slots_match_the_frozen_table_bit_exactly` | FROZEN input-vector regression: for each slot `k` in `0..22`, a probe expression `y[k]` reads back the documented slot value EXACTLY (bit-compare via `f64::to_bits` against values recomputed with the same public quaternion helpers, including the first-call integral `e_k*dt`, the wheel-momentum RSS `5.0` from momenta `[3, 4]`, `t_in_mode = 0.0` on the first call, and `dt_s`); the probe `t` reads `inputs.t_s` bit-exactly. |
| `integral_slot_leaks_clamps_and_resets` | Scripted integral law (update-then-evaluate): the leaky recursion `i_new = (1 - leak*dt)*i_old + e*dt` replays against a hand recursion, the clamp saturates exactly at `±integral_limit_rad_s`, and `reset()` then replay reproduces the first-call value bit-exactly (`to_bits`). |
| `t_in_mode_starts_at_zero_accumulates_and_resets` | `y[20]` reads exactly `0.0` on the first call after construction AND after `reset()`, and accumulates by exactly `dt_s` per call (bit-compare). |
| `outputs_clamp_to_the_per_axis_limit_for_both_output_kinds` | Per-axis output clamp: values beyond `±output_limit[axis]` clamp exactly to the limit for BOTH `body_torque` and `dipole` output kinds (exact). |
| `validation_rejections_name_the_axis_or_field` / `runtime_infinity_rejected_at_control_not_passed_through` | Scripted validation/fail-fast: unparsable expressions, `y[22]` out-of-range references, unknown identifiers, non-finite/duplicate params, negative leak, non-positive integral/output limits each rejected naming the axis/field/index; a runtime `1/0` (inf) is a validation error at `control()` naming the axis — never passed into the ZOH seam (exact reject). |
| `registry_builds_scripted_and_propagates_invalid_configs` | `ControllerConfig::Scripted` registry arm: `ControllerRegistry::build` yields a controller with id `scripted`; invalid configs propagate the validation rejection (exact accept/reject). |
| `scripted_dipole_request_requires_magnetorquers` | M7 request pairing: a Scripted controller with output `Dipole` requires at least one suite magnetorquer (rejected naming Scripted/Dipole/magnetorquer); with magnetorquers wired it validates, and a `BodyTorque` scripted request validates without them; the environment magnetic field is NOT required (`y[16..19]` legally read zeros) (exact accept/reject). |
| RETIRED (unified-simulation cutover): `milestone_key_seed_sweep_is_bit_identical_across_runs_and_thread_counts` | The standalone `adcs_batch_m7` test file (and the `BatchAocsSimulationService` batch runner it exercised) was retired with the standalone simulation kernels — the test source no longer exists, so this row never migrated to `final_attitude_flat`. Historical criteria: a 4-seed ADCS component sweep was per-item bit-identical via `f64::to_bits` (tolerance 0) on every telemetry channel and the terminal state block; sequential (`Some(1)`) vs the global rayon pool (`None`) was per-item bit-identical the same way (thread-count independence). Seed sweeps now run through `Simulation.run()` / `SimulationKernel::run`; determinism pins live in `unified_engine_refactor.rs` and the M4–M7 replay rows above. |
| RETIRED (unified-simulation cutover): `sweep_items_are_bit_identical_to_single_simulations` | Retired with the `adcs_batch_m7` test file and the batch runner. Historical criteria: each sweep item was bit-identical (`to_bits`, tolerance 0) to the same ADCS component request run alone (batch composition never perturbed an item). |
| RETIRED (unified-simulation cutover): `bounded_pool_matches_sequential_and_zero_threads_is_rejected` | Retired with the `adcs_batch_m7` test file and the batch runner. Historical criteria: a bounded `Some(2)` pool matched the sequential `Some(1)` run bit-identically; `max_threads == Some(0)` was a validation error naming `max_threads` (exact). |
| RETIRED (unified-simulation cutover): `results_preserve_input_order` | Retired with the `adcs_batch_m7` test file and the batch runner. Historical criteria: per-item results came back in exactly the input request order (seeds echoed per item, exact). |
| RETIRED (unified-simulation cutover): `per_item_failures_are_captured_without_aborting_the_batch` | Retired with the `adcs_batch_m7` test file and the batch runner. Historical criteria: failure isolation with exact counts — a 3-item batch whose middle item was invalid (`tick_count = 0`) succeeded as a whole with `results.len() == 3`, items 0 and 2 `Ok`, item 1 a captured `LeibnizError::Validation`, `success_count() == 2`, `failure_count() == 1`. |
| RETIRED (unified-simulation cutover): `empty_batch_returns_empty_results` / `oversize_batch_is_rejected_with_the_limit_in_the_message` | Retired with the `adcs_batch_m7` test file and the batch runner. Historical criteria: an empty batch returned immediately with zero results; `MAX_ADCS_BATCH_SIZE + 1` items were rejected with a validation error naming the `10000` limit (exact). |
| `every_implemented_op_example_validates` (roundtrip auto-cover) / `retired_simulation_ops_are_not_registry_surfaces` | `cargo test -p leibniz-config --test roundtrip_examples`: the unified `simulate` example (like every implemented op) deserializes into an `OperationEnvelope`, matches its operation name, declares `schema_version` `"1"`, and passes `registry::validate`; retired operation names such as `simulate-adcs`, `simulate-rpo`, `simulate-comms`, and `simulate-comms-network` are not advertised, ship no example envelope, and are rejected by registry validation. |
| `run_emits_adcs_and_rpo_component_outputs_on_unified_spacecraft_results` | `cargo test -p leibniz-config`: the unified `simulate` operation emits ADCS and RPO component outputs under the per-spacecraft generic `components` map, does not leak old `adcs` / `rpo` top-level result projections, preserves component ids, and labels component NDJSON rows by spacecraft id. |
| `test_adcs_seeded_rerun_is_bit_exact` / `test_adcs_different_seed_changes_a_nav_dependent_channel` (`python/tests/api/test_determinism.py`) | `pytest python/tests/api/test_determinism.py`: two Python-facade runs of the same seeded ADCS spec through `Simulation.run()` agree on the raw float64 bytes (`ndarray.tobytes()`, tolerance 0) of `times_s`, `q_true`, `q_ref`, `omega_true`, `torque_cmd`, and `wheel_momentum`, AND of the authoritative object-state trace (`object_state_times_s` / `object_state_array`). Seeded-substream plumbing guard: an MEKF run over a noisy gyro/star-tracker suite replays bit-exactly (`q_true`, `q_est`) under the same seed and CHANGES `q_true` under a different seed (the noisy estimates feed the PD commands, which steer the true attitude), while `times_s` stays seed-independent. |
| RETIRED (K8): `test_scripted_pd_matches_native_pd_bit_for_bit` | The Python-facade scripted-vs-native PD parity twin never migrated to the unified `Simulation.run()` surface (no such test exists in `python/tests`); the parity pin lives natively in `scripted_pd_parity_every_channel_bit_identical` (`--test adcs_scripted_controller_m7`, bit-identical on every telemetry channel). |
| `test_direct_adcs_runner_python_exports_are_absent` / `test_direct_adcs_runner_native_exports_are_absent` | Public execution unification guard: `AdcsComponentSpec` is a spec builder only (`run` absent); `leibniz.api` and `leibniz.api.adcs` do not export the retired `AdcsSimulation`, `run_sweep`, or `AdcsSweepError` names; native bindings do not export `simulate_adcs`, `simulate_adcs_batch`, `PyControlInputs`, or `PyAdcsBatchItem`, while result/assessment surfaces remain available. |
| `test_mixed_orbit_and_adcs_outputs_share_one_run` / `test_attitude_only_adcs_runs_without_trajectory_component` | Unified ADCS execution: ADCS components execute through `Simulation.run()` and return component payloads under the spacecraft result; coupled orbit+ADCS shares one run with a trajectory lane, while attitude-only ADCS runs without an automatic trajectory component. |
| `run_integrator_key_is_rejected_as_an_unknown_field` (`native/config/src/dto/adcs.rs`) | K5 config-DTO pin (`cargo test -p leibniz-config`): an embedded ADCS component spec carrying the removed `run.integrator` key fails deserialization LOUDLY via `deny_unknown_fields` — the error message contains `unknown field` and names `integrator` (exact reject; truth integration is a lane/simulation property, `/spec/simulate/integrator` for assess). |
| `test_run_options_rejects_integrator_keyword` | K5 Python facade pin (`pytest python/tests/api/test_adcs.py`): `AdcsComponentSpec.run_options(tick_count=2, seed=1, integrator={})` raises `TypeError`, and so do `to_spec_dict(integrator=...)` / `to_component_spec_dict(integrator=...)` — the removed kwarg fails loudly, never silently ignored (exact raise). |
| `test_run_block_carries_exactly_t_start_tick_count_seed` | K5 Python facade pin: the assembled ADCS spec `run` block key set equals exactly `{t_start_s, tick_count, seed}` (`{tick_count, seed}` in the embedded component form) — no truth seeds, no integrator (exact key-set equality). |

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
--test rpo_simulation_m9`, (c) `leibniz-config` transport tests (the RPO
component DTO inline tests in `native/config/src/dto/rpo.rs`, unified
`simulate` operation tests in `native/config/src/operations/simulate.rs`,
and `native/config/tests/roundtrip_examples.rs` auto-cover plus retired-op
guards), run via `cargo test -p leibniz-config`, and (d)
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
| `mode_manager_resolve_through_slot` | A single-entry `ModeManager` timeline resolves `target_pointing` through a slot-carrying context (no transition record on first activation, unit reference quaternion within `1e-12`, active mode id `target_pointing`); with the slot absent the mode's validation error surfaces through the manager and component validation path. |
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
| `replay_is_bit_identical` | MILESTONE KEY TEST (`--test rpo_simulation_m9`): two 250-tick runs of the identical request agree via `f64::to_bits` (tolerance 0) on EVERY channel — the full RPO derived nav telemetry (times, LVLH position/velocity, range, range rate, phase indices, target/chaser inertial series), the full ADCS telemetry view, the navigation telemetry (times, estimates, NEES), `total_dv_km_s`, `t_final_s`, the outcome, the transitions, and every burn record. K6 deleted `final_chaser_state_flat` from the payload; the terminal-truth determinism pin is the DERIVED nav-telemetry terminal row (`times_s`, `chaser_r_i_km`, `chaser_v_i_km_s`, `rel_position_lvlh_km`, `rel_velocity_lvlh_km_s` at the last sample, bit-identical, `to_bits` tolerance 0, plus `t_final_s`); the authoritative terminal state itself is pinned at the kernel-trace level by `unified_engine_refactor`. |
| `truth_nonlinearity_is_bounded` | Over the first glideslope leg the PRE-burn relative position at the leg's arrival tick misses the CW-planned closed-form waypoint by below `5e-3` km at the 2 km offset scale (nonlinear two-body truth vs the CW planning model — the M8 CW-vs-truth tolerance class). |
| `abort_on_budget` | With a `1e-4` km/s budget (breached by the first glideslope departure burn alone) and no abort phase, the run ends `Aborted` with a reason NAMING the breached budget at the NEXT sequencer poll (the frozen one-tick-late enforcement); the run stops early, the validated telemetry's terminal sample sits at `t_final_s`, and the total delta-v exceeds the budget. |
| `validation_gates` | `RpoComponentRunRequest::validate` gates: an attitude-only chaser layout (no translational block for burns), an empty phase list, and a non-unit target spin axis are each rejected as validation errors (exact reject). K5 removed the non-unit-chaser-quaternion gate with the deleted `chaser.q0_bi` truth seed — the initial attitude truth is validated on the parent `SpacecraftState`. |
| `target_slot_reaches_guidance` | The RPO guidance-target slot reaches the ADCS guidance layer: a `Coast` phase with `TargetPointing` attitude records a reference quaternion whose rotated boresight lands on the chaser-to-target line of sight computed from the recorded truth geometry at the same tick, within `1e-6` rad (with `PerfectNav` the construction is exact to rounding). |
| RETIRED (K8): `test_shapes_and_channels` | The shape/outcome/ledger pin never migrated to the unified `Simulation.run()` facade (no such test exists in `python/tests`); the row-count, frozen-outcome-set, and delta-v-equals-ledger pins live natively in `unified_engine_refactor.rs` and `rpo_simulation_m9.rs` (`vbar_approach_reaches_hold_box`, `replay_is_bit_identical`). |
| RETIRED (K8): `test_to_dict_passthrough` | The `RpoResult.to_dict` round-trip pin never migrated to the unified facade (no such test exists in `python/tests`); the serialized component-payload schema is pinned by `run_emits_adcs_and_rpo_component_outputs_on_unified_spacecraft_results` (`cargo test -p leibniz-config`). |
| `test_rpo_seeded_rerun_is_bit_exact` (`python/tests/api/test_determinism.py`) | `pytest python/tests/api/test_determinism.py`: two same-seed facade runs of a target + RPO-chaser pair through `Simulation.run()` agree on the raw float64 bytes (`ndarray.tobytes()`, tolerance 0) of every derived nav-telemetry float channel (`times_s`, `position_lvlh_km`, `velocity_lvlh_km_s`, `range_km`, `range_rate_km_s`, `q_true_bi`, `q_ref_bi`, `phase_index`), plus burns, transitions, outcome, `total_dv_km_s` / `t_final_s` (byte-equal), AND the chaser lane's authoritative object-state trace (`object_state_times_s` / `object_state_array`). |
| `test_adcs_different_seed_changes_a_nav_dependent_channel` (`python/tests/api/test_determinism.py`) | Seeded-substream plumbing guard at the Python facade: an MEKF run over a noisy gyro/star-tracker suite replays bit-exactly under the same seed and CHANGES the true-attitude channel `q_true` under a different seed (the noisy estimates feed the PD commands, which steer the true attitude). |
| RETIRED (K8): `test_vbar_glideslope_reaches_hold_box` | The compact v-bar pytest never migrated to the unified facade (no such test exists in `python/tests`); the scenario survives as the shipped smoke-test example `examples/python/11_rpo_vbar_approach.py` (asserts `sequence_complete` and final hold-box containment, nonzero exit on failure) and natively as `vbar_approach_reaches_hold_box` (`--test rpo_simulation_m9`). |
| RETIRED (K4–K5): `test_validation_errors_surface` | The non-unit-initial-quaternion `ValueError` half of this pin was deleted with the chaser truth seeds (`q0_bi` left the FSW spec; the initial attitude truth is validated on the parent `SpacecraftState.rigid_body`); the unknown-tag transport rejection survives inside the frozen component-DTO tests (`native/config/src/dto/rpo.rs`). |
| `test_missing_blocks_raise_value_error` | Building a spec without the required blocks raises `ValueError` naming the missing required blocks. |
| `test_direct_rpo_runner_python_export_is_absent` / `test_direct_rpo_runner_native_export_is_absent` | Public execution unification guard: `RpoComponentSpec` is a spec builder only (`run` absent); `leibniz.api` and `leibniz.api.mission.rpo` do not export the retired `RpoSimulation` name; native bindings do not export `simulate_rpo`, while `PyRpoResult` remains available. |
| `run_integrator_key_is_rejected_as_an_unknown_field` (`native/config/src/dto/rpo.rs`) | K5 config-DTO pin (`cargo test -p leibniz-config`): an embedded RPO component spec carrying the removed `run.integrator` key fails deserialization LOUDLY via `deny_unknown_fields` — the error message contains `unknown field` and names `integrator` (exact reject; truth integration is a lane/simulation property). |
| `test_component_spec_rejects_integrator_keyword` | K5 Python facade pin (`pytest python/tests/api/test_rpo.py`): `RpoComponentSpec.to_component_spec_dict(tick_count=..., seed=..., integrator={})` raises `TypeError` — the removed kwarg fails loudly, never silently ignored (exact raise). |
| `test_run_block_carries_exactly_tick_count_seed` | K5 Python facade pin: the assembled RPO component spec `run` block key set equals exactly `{tick_count, seed}` — no truth seeds, no integrator (exact key-set equality). |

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
| `m10_tags_round_trip_into_the_exact_core_values` / `bad_m10_tags_are_parse_errors_at_the_offending_block_path` | `cargo test -p leibniz-config`: the RPO component DTO lowers all M10 safety-condition variants, passive abort, docking, and `rcs_finite` burn-model tags into the exact core values; malformed safety, docking, and burn-model blocks are parse errors at the offending JSON pointer. M10 remains a component schema extension under unified `simulate`, not a separate operation. |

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
| `end_to_end_assessment_off_the_real_closed_loop` | Real-closed-loop report shape (`--test payload_assessment_m11`): feeding `AocsComponentRunResponse.telemetry` (the frozen FSW-to-analysis seam — the response field IS the SoA view, no adapter) straight into `PayloadAssessmentService::assess` yields ordered pointing statistics (`0 <= mean <= rms <= max`, finite p95), exactly one slew record with the commanded 0.1 rad retarget angle within `1e-9` rad, one budget report per declared wheel (3) with finite peaks, a `pointing_accuracy` verdict whose achieved value equals the assessed `max_rad` and whose margin equals `required − max_rad` within `1e-15`, and no access section without an access spec (exact `None`). |
| `repeated_runs_are_deterministic` | Same-seed determinism (`--test payload_assessment_m11`): two independent closed-loop simulations plus assessments agree structurally (derived `PartialEq`) on the pointing/agility/budgets/requirements sections and bit-identically via `f64::to_bits` (tolerance 0) on the headline pointing statistics (`mean_rad`, `rms_rad`, `max_rad`, `p95_rad`). |
| `access_tier_plumbing_over_exact_nadir_telemetry` | Service access-tier plumbing (`--test payload_assessment_m11`): exact-nadir synthetic telemetry over one orbit drives the access spec through the service — at least one geometric window, equal geometric/achieved window counts, efficiency `1.0` within `1e-12`, lost duration exactly `0.0`; perfect tracking keeps the assessed `max_rad` below `1e-9` rad and the `pointing_accuracy` verdict passes (exact). |
| `example_dispatches_end_to_end` | `cargo test -p leibniz-config --test assess_payload_op`: the canonical `assess-payload` example dispatches through `registry::dispatch` on the analytic backend — `ok` true, payload name echoed, pointing object with finite `mean_rad <= max_rad`, `per_wheel` array parallel to the 3 declared wheels, access object with geometric/achieved arrays and null-or-number efficiency, and a `pointing_accuracy` verdict present (exact shape). |
| `double_dispatch_is_bit_exact` | Two in-process dispatches of the identical example spec produce byte-identical serialized JSON bodies AND rows (exact string equality — fixed-seed determinism through the whole operation). |
| `validate_rejects_bad_specs_with_json_pointers` | JSON-pointer reject matrix: an unknown top-level key is rejected naming the offense (`deny_unknown_fields`); a pointing metric without a payload `boresight_b` and an access metric without a payload `fov` are rejected at `/spec/metrics`; a payload `reference_b` without `boresight_b` and a negative `accuracy_rad` are rejected at `/spec/payload` (exact reject with paths). |
| `registry_lists_and_covers_the_operation` | Catalog entry: `assess-payload` is listed with domain `adcs`, `needs_spice` false (fully analytic), and `implemented` true (exact). |
| `budgets_limits_come_from_declared_hardware` | Hardware-derived budget limits: every `per_wheel` entry in the example dispatch reports a numeric `peak_momentum_fraction` — the momentum/torque capacities derive from the declared reaction-wheel specs, not hand-entered limits (exact presence). |
| `every_implemented_op_example_validates` (roundtrip auto-cover) | `cargo test -p leibniz-config --test roundtrip_examples`: the new `assess-payload` registry entry is exercised like every implemented op — its example deserializes into an `OperationEnvelope`, matches its operation name, declares `schema_version` `"1"`, and passes `registry::validate` (exact). |
| `omitted_simulate_integrator_lowers_to_the_frozen_dop853_default` (`native/config/src/dto/assess.rs`) | K5 truth-integrator relocation pin (`cargo test -p leibniz-config`): an assess spec WITHOUT `/spec/simulate/integrator` lowers to the frozen DOP853 truth-segment default — exact equality on every field (`method` DOP853, order 4, rtol `1.0e-10`, atol `1.0e-12`, max_step `1.0e6`, min_step `1.0e-12`, max_steps `1_000_000`), the values mirrored from the K5-deleted `default_integrator` so a default-config assess run is numerically identical to the pre-K5 embedded run. |
| `explicit_simulate_integrator_lowers_verbatim` | K5: an explicit `/spec/simulate/integrator` block lowers verbatim into `AssessLowered.integrator` (exact field equality — the truth-integrator knob lives on the truth side of the schema, next to `dynamics`/`t_start_s`, never on the FSW component run block). |
| `invalid_simulate_integrator_tolerances_are_rejected_at_the_integrator_pointer` / `unknown_simulate_integrator_method_is_rejected_at_the_integrator_pointer` | K5 reject pins: a non-positive tolerance pair and an unknown integrator method are each rejected at lowering as validation errors carrying the exact `/spec/simulate/integrator` JSON pointer (exact reject with path). |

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

**K8 re-validation (kernel unification), 2026-07-08.** The four baseline
scenarios were re-derived per the frozen re-baselining policy (plan Part 2
item 8; `.agents/architecture/kernel-unification.md` section 8) now that
truth integration steps through the unified kernel — a single lane dynamics
component as the only writer of `ObjectState`/`Trajectory`, with the
`Integrate` phase always the last executable phase. Regression mode passed
15/15 against the pre-K0 artifacts (stamp `2026-07-03`) before regeneration.
Re-derivation outcome per artifact: `gg_capture_libration.csv` and
`lvlh_relative_state.csv` were byte-identical in data (the GG artifact
carries only the shared header restamp of its suite); `detumble_bdot.csv`
and `fov_access_windows.csv` differed at ULP level and were re-frozen at
stamp `2026-07-08` after passing their independent oracles on the fresh
data — detumble max-abs per-column delta `3.0e-12` (quaternion columns),
`2.9e-14` rad/s (omega columns), `0` (time), gated by
`detumble_baseline_artifact_satisfies_energy_decay_physics`; FOV max-abs
per-column delta `1.9e-12` s (window edges/durations), `0` (tier/index),
gated by `fov_baseline_edges_match_closed_form_oracle`. ATTRIBUTION NOTE
(FOV): unlike the ADCS/RPO scenarios, the FOV scenario executes no
simulation-kernel or lane-dynamics code at all (analytic in-test telemetry,
closed-form Kepler observer, `analysis::access` Brent refinement), and its
entire computation chain is byte-identical to the pre-K0 merge base — its
`1.9e-12` s delta is therefore same-source environmental drift (plausibly a
floating-`nightly` rustc codegen change between the `2026-07-03` and
`2026-07-08` generation environments), NOT an effect of the unified kernel;
same-environment reruns remain bit-identical and the oracle acceptance
stands (see `validation/baselines/leibniz_fov/README.md`). The LVLH artifact
remains gated by `lvlh_baseline_matches_independent_kepler_fg_oracle` and
the GG artifact by `gg_baseline_pitch_matches_independent_pendulum_oracle`;
no artifact was accepted by comparison against its previous CSV. A second
`LEIBNIZ_WRITE_BASELINES=1` rerun was byte-identical (frozen-stamp
invariant) and regression mode is green (15/15) against the re-frozen
artifacts. The per-case tolerances in the Test Function / Acceptance
Criteria rows below are UNCHANGED; no `validation/cases/*.yml` ids or
trajectory/event-manifest ids were added, removed, or renamed.

**K8 comms-golden gate (C10/N-suite), 2026-07-08.** The plan makes the C10
comms goldens an explicit K8 gate. Outcome: the native comms suites
(C0–C10, N1–N4, `cargo test -p native-core --test comms_*`) and the config
crate goldens pass unchanged. The python-side C10 golden
(`python/tests/api/comms/test_golden.py::test_golden_reproduces_committed_baseline`)
was RED when first rerun at K8: the first access-window start drifted
`0.5728 s` against the `1e-3 s` replay tolerance, with all series channels
(margin/Doppler/elevation) above tolerance. Root cause — NOT this branch
and NOT SPICE-kernel drift (removing the `.bpc` kernels reproduces the
identical numbers; the elevation frame is `IAU_EARTH` from the text PCK):
during the pre-K0 unified-simulation-API refactor on main (between the
golden's generation commit `24b8bbf1` and the merge base `e252b31f`,
reproduced on the untouched merge-base checkout), the run-surface
output-grid resample began dropping the trajectory's derivative columns, so
the comms evaluation silently degraded from cubic Hermite to LINEAR
interpolation of the ~28 s propagation grid (~0.7 km position error on the
frozen LEO case). Fixed at K8 by carrying the interpolant's derivatives
through the output-grid resample
(`Trajectory::sample_at_carrying_derivatives`; state rows bit-identical to
the previous resample): the golden now passes against the ORIGINAL
committed baseline — it was NOT regenerated — and the in-process
python-vs-config-op parity gate
(`native/config/tests/comms_python_parity_c10.rs`), which had silently kept
matching the committed numbers through the config-op lowering, stays green.
Guards added:
`surface_trajectory_carries_derivatives_on_requested_grid` (native,
`kernel_dynamics_k2.rs` — asserts derivative carriage and checks the
carried rows against the two-body dynamics identity) and
`test_golden_case_trajectory_carries_derivatives` (python, co-located with
the golden).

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
| `igrf_field_dto_deserializes_and_lowers_to_the_core_variant`, `igrf_field_dto_defaults_n_max_to_the_full_degree_13`, `igrf_field_dto_rejects_unknown_keys`, `igrf_truth_field_spec_passes_request_validation`, `igrf_truth_field_with_n_max_zero_fails_naming_n_max`, `igrf_truth_field_epoch_outside_the_sanctioned_window_is_rejected` | `cargo test -p leibniz-config` (in-module tests in `native/config/src/dto/adcs.rs`): the tagged `igrf` DTO variant deserializes and lowers to `MagneticFieldConfig::Igrf`; `n_max` defaults to 13; unknown keys are rejected (`deny_unknown_fields`); a full ADCS component-builder spec with an IGRF truth field lowers into a validated request; `n_max = 0` and out-of-window epochs are rejected naming the offending field (exact rejects). |
| `test_truth_magnetic_field_igrf_emits_the_igrf_dict` / `test_truth_magnetic_field_unknown_model_raises_value_error` | Python facade: an IGRF B-dot ADCS component is built through `leibniz.api.adcs.AdcsComponentSpec`; `truth_magnetic_field(..., model="igrf")` emits the exact `{"type": "igrf", ...}` dict with `n_max` forwarded into both truth and FSW environment blocks, and unknown field models are rejected before execution. |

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

## Kernel Unification Trace-Only Contract (K6) Cases

K6 result-envelope de-duplication (frozen convention 7 of
`.agents/architecture/kernel-unification.md`: the `SimulationRun` trace is
the ONLY consumer surface for authoritative absolute state; no component
payload may carry it). These are hand-maintained Test Function /
Acceptance Criteria rows in the M12 style: K6 adds no
`validation/cases/*.yml` case ids and no baseline manifest entries, so
the documentation-guard scan is unaffected. Native rows run via
`cargo test -p native-core --test unified_engine_refactor` (and
`--test adcs_closed_loop_m6` / `--test rpo_simulation_m9` where named);
Python rows run via `.venv/bin/maturin develop` followed by
`.venv/bin/pytest python/tests/api/mission/test_visualization_contract.py`
and `.venv/bin/pytest python/tests/api/mission/test_simulation.py`
(the trace-surface rows live in `TestSimulationRun`); the ADCS envelope
pin `test_adcs_result_final_attitude_is_attitude_only` runs via
`.venv/bin/pytest python/tests/api/test_adcs.py`.

| Test Function | Acceptance Criteria |
| --- | --- |
| `mixed_adcs_uses_authoritative_object_state_without_private_truth_propagation` | MILESTONE KEY TEST (`cargo test -p native-core --test unified_engine_refactor`): the mixed orbit+ADCS lane publishes 61 object-state samples with EVERY sample `n` (all 61, looped — not spot-checked) exactly at the anchored grid time `t_start + n * dt` (exact equality); `component_state_samples(StateChannel::Attitude, "adcs")` is EMPTY (the K6-deleted per-tick truth echo, exact); `final_attitude_flat` equals the TRAILING slice of the terminal authoritative object-state vector (slice starting at `len - final_attitude_flat.len()`) bit-identically (`f64::to_bits`, tolerance 0) with length exactly `7 + wheel_count(3) + gimbal_count(0) = 10` for the fixture. |
| `run_with_parallelism_returns_one_unified_result_for_mixed_orbit_and_rpo` / `run_with_parallelism_compiles_rpo_from_simulation_object_state` / `mixed_rpo_uses_authoritative_object_state_without_private_truth_propagation` | K6 (`--test unified_engine_refactor`): every former `component_state_samples(StateChannel::RelativeMotion, "rpo")` pin is now an EMPTINESS assertion (exact) — the RPO per-tick truth echo is deleted; `StateChannel::RelativeMotion` carries FSW-derived relative-nav telemetry only. |
| `mixed_rpo_uses_authoritative_object_state_without_private_truth_propagation` / `mixed_rpo_impulsive_commands_are_realized_by_trajectory_lane` (kernel-trace terminal pins, `assert_rpo_terminal_truth_on_kernel_trace`) | K6 (`--test unified_engine_refactor`): with `final_chaser_state_flat` deleted (compile-enforced), the terminal truth is pinned on the kernel trace — the terminal `ObjectStateSample.time_s` equals the anchored `t_final = t_start + tick_count * dt` exactly (`f64::to_bits`, tolerance 0); the latest `object_state` record's provenance component id is `"trajectory"` (exact string equality); the `RpoComponentRunResponse` DERIVED nav-telemetry terminal chaser inertial row (`chaser_r_i_km` / `chaser_v_i_km_s`) matches the terminal authoritative object-state translational components BIT-IDENTICALLY (`to_bits`, tolerance 0 — the terminal row is reconstructed from the same truth sample, a verbatim copy of the translational block; this tightened pin holds empirically and is strictly within the plan's documented `1e-9` km / `1e-12` km/s acceptance bound). |
| `trace_only_consumer_surface_carries_no_component_truth_echoes` | MILESTONE KEY TEST — NEW K6 contract test (`cargo test -p native-core --test unified_engine_refactor`): a mixed orbit + ADCS + RPO run on one shared control grid (dt 2 s, 30 ticks; command-free, live-input ADCS, command-free target, and live-input RPO chaser lanes): for EVERY lane and EVERY observable component id, `component_state_samples` on `StateChannel::Attitude` AND `StateChannel::RelativeMotion` are empty (exact); every record on the `object_state` quantity carries producer `"kernel"` (the compile-time t0 seed) or `"trajectory"` (the lane dynamics component) — exact string equality. |
| `coupled_truth_base_is_unperturbed_by_the_attitude_stack` (K6 suffix pin) | MILESTONE KEY TEST (`cargo test -p native-core --test adcs_closed_loop_m6`): `final_attitude_flat` is the attitude-block suffix `[q(4), omega(3), h_wheels(3)]` of the terminal authoritative object state — length `7 + wheel_count(3) + gimbal_count(0) = 10`, bit-identical entry for entry (`f64::to_bits`, tolerance 0). |
| `replay_is_bit_identical` / `unified_component_replay_matches_bitwise` (K6 terminal-row pins, `assert_terminal_derived_telemetry_bits`) | K6 (`cargo test -p native-core --test rpo_simulation_m9`): with `final_chaser_state_flat` deleted, replay determinism of the terminal truth is pinned via the DERIVED nav-telemetry terminal row (`times_s`, `chaser_r_i_km`, `chaser_v_i_km_s`, `rel_position_lvlh_km`, `rel_velocity_lvlh_km_s` at the last sample) plus `t_final_s`, bit-identical across replays (`f64::to_bits`, tolerance 0). |
| `test_object_state_samples_layout_exact_against_state_records` | K6 Python trace pin (`pytest python/tests/api/mission/test_simulation.py`, translational6 output-sample lane): the `object_state_layout` descriptor is pinned key-for-key (exact dict equality); EVERY sample `k` (looped, no spot checks) sits exactly at the anchored `t_start + k * dt`, carries `sample_index == k`, and its `time_s`, flat `state_vector`, `object_state_array` row `k`, `object_state_times_s[k]`, and the typed `state.state_vector` are mutually BIT-IDENTICAL (`tobytes`, tolerance 0); the filtered `object_state` state records align one-to-one with the samples in history order (`history_index == k`), record 0 is the kernel t0 seed (producer `"kernel"`, commit time `None`), the terminal record is the finalize commit (producer `"trajectory"`, commit time `None`), and every tick-committed record's provenance `time_s` is bit-identical to the sample time; sample positions equal the trajectory state rows exactly (`np.array_equal`, tolerance 0). |
| `test_object_state_samples_rigid_body_quaternions_and_record_alignment` | K6 Python trace pin (`pytest python/tests/api/mission/test_simulation.py`, coupled rigid-body ADCS live-input lane, 61 samples): layout name `rigid_body` with a quaternion block present; EVERY sample `k` sits exactly at the anchored `t_start + k * dt` with `object_state_array` row `k` bit-identical to the typed sample `state_vector` (`tobytes`, tolerance 0); EVERY quaternion block is unit-norm within `1e-9` (scalar-first Hamilton, frozen); `object_state` records align `history_index == k` with record 0 the kernel t0 seed and every tick-committed record provenanced to `"trajectory"` at the tick-start commit time `t_start + (k - 1) * dt` (exact — the live-input lane commits tick `k`'s integrated state, which itself sits at `t_start + k * dt`). |
| `test_object_state_times_are_simulation_relative_not_epoch_absolute` | K6 time-base pin (`pytest python/tests/api/mission/test_simulation.py`): with `Scenario(epoch=700000000.0)` and `time_span=(0, 60)`, `object_state_times_s` is exactly `[0, 20, 40, 60]` and equals `trajectory.times` (`np.array_equal`, tolerance 0) — the trace time base is simulation-relative anchored grid seconds, the scenario epoch is NEVER folded in, and the absolute-epoch bookkeeping lives solely in the trajectory metadata epoch (`trajectory.epoch_et == 700000000.0`, exact). |
| `test_to_dict_pins_object_state_samples_schema` | K6 Python schema pin: `to_dict()` carries the `object_state_samples` key with the pinned per-sample schema (sample index, anchored time — exact equality — and the state payload/layout descriptor naming block offsets); key set pinned exactly. |
| `test_adcs_result_final_attitude_is_attitude_only` | K6 Python envelope pin: `AdcsResult.final_attitude` is the attitude-only terminal block `[q(4), omega(3), h_wheels(N), delta_gimbals(M)]` (length `7 + wheel_count + gimbal_count`, exact; quaternion unit-norm within `1e-9`) — the translational r/v prefix is DELETED and absent. |
| `test_render_inputs_constructible_from_simulation_run_alone` | K6 visualization-contract pin: a run's full render inputs (positions, attitudes, events, commands) are constructible from `SimulationRun` alone — no component payload consulted for authoritative absolute state (exact constructibility; dual-source positions cross-checked at tolerance 0, attitudes unit-norm within `1e-9`, command rows shape-pinned per control tick); the event leg of this event-free fixture is pinned EXACTLY EMPTY (event outcome `None` AND zero events-channel records — never a tautology). |
| `test_event_render_inputs_carry_a_real_event_from_the_run_alone` | K6 visualization-contract event pin: a run with a real terminal propagation event (descending `x = 0` plane crossing on the circular LEO orbit) exposes the located event THROUGH THE RUN ALONE with content — `edge == "falling"` (exact), surface `value` and the event state's monitored component within `1e-9` of the plane, located time within `1.0` s of the analytic quarter period; exactly ONE events-channel record (quantity `event`, producer `"trajectory"`, payload type `EventOutcome`); `to_dict()["event"]` carries the same edge and the bit-equal located time. |
| `test_examples_contain_no_analytic_reconstruction_patterns` | K6 example-hygiene grep gate: ALL shipped example trees — `examples/python/*.py` AND `examples/rust/**/*.rs` (excluding `target/` build artifacts; both globs must be non-empty) — contain no analytic truth-reconstruction patterns (rebuilding absolute state from component payloads instead of reading the `object_state_samples` trace) — exact (zero matches of the frozen forbidden-substring list). |

## Kernel Unification Read-Scoped Snapshot (K7) Cases

K7 read-scoped copy-on-write barrier snapshots (per-channel `Arc`-shared
latest maps with per-channel version counters in `kernel/state.rs`, the
per-run `SnapshotBuilder` scope derivation and store-version-keyed
snapshot reuse in `kernel/snapshot.rs`; see the K7 COMPLETE paragraph of
`.agents/architecture/kernel-unification.md`). Hand-maintained Test
Function / Acceptance Criteria rows in the M12 style: K7 adds no
`validation/cases/*.yml` case ids and no baseline artifacts. Unit rows
run via `cargo test -p native-core --lib simulation::kernel`; the
at-scale rows run via
`cargo test -p native-core --test kernel_snapshot_perf_k7` (frozen
10-lane constellation: 8 command-free two-body 7000 km ring lanes + 2
live-input closed-loop ADCS lanes, 900 ticks at dt 2 s).

| Test Function | Acceptance Criteria |
| --- | --- |
| `barrier_visibility_no_same_phase_reads` | MILESTONE KEY TEST — K7 barrier semantics (`cargo test -p native-core --lib simulation::kernel`): with two mutually-reading same-phase peer lanes, a reader NEVER observes a same-phase write — at tick 0 neither peer sees any sample, at tick k each sees exactly the other's tick k-1 sample (in-tick assertion, exact indices/times/values) — and the observation history is identical under sequential (`Some(1)`) and parallel scheduling, times compared via `f64::to_bits` (tolerance 0). |
| `undeclared_channel_invisible_at_barrier_but_kept_in_store` | K7 load-bearing declared-reads rule, zero-declarer half (`cargo test -p native-core --lib simulation::kernel`): a channel written on the lane but NOT declared on any contract read (`reads`, same-tick reads, or `cross_object_reads`) is invisible at the phase barrier — the probing reader sees no record at any tick (exact) — while the lane's own store keeps every record (exact count and sample indices) for history and the final trace. |
| `undeclared_read_visible_while_co_resident_contract_declares_channel` | K7 declared-reads rule, union half (`cargo test -p native-core --lib simulation::kernel`): barrier read scopes are a PER-OBJECT UNION, never per reader — while a co-resident contract declares `StateChannel::Power` as a read, a probe component that does NOT declare it still sees the writer's same-tick record at every barrier (exact index/time per tick, one observation per tick); removing the declarer reduces to the zero-declarer row above. Pins the documented union semantics: per-reader enforcement would fail this test and require revisiting the frozen visibility rule. |
| `store_clone_deep_copies_history_and_shares_channel_arcs` | K7 `ObjectStateStore::clone` cost-profile pin (`cargo test -p native-core --lib simulation::kernel`): the derived `Clone` deep-copies the history map (distinct record-vector allocations, O(total committed records) — NOT a cheap COW share) while `Arc`-sharing the per-channel latest maps, so the next write on the original counts exactly one real COW map clone in the `cow_clones` instrumentation and is invisible to the clone (latest value and history length unchanged, exact). |
| `sequential_and_parallel_bit_identical_at_scale` | MILESTONE KEY TEST — K7 at-scale barrier-semantics regression pin (`cargo test -p native-core --test kernel_snapshot_perf_k7`): one sequential (`Some(1)`) run vs one parallel (`None`) run of the frozen 10-lane workload — for EVERY lane, the `object_state_samples` histories have equal length and every sample's `time_s` and every component of the flat state vector are bit-identical via `f64::to_bits` (tolerance 0; any torn or same-phase read under rayon breaks bit-identity). |
| `replay_is_bit_identical_at_scale` | K7 replay determinism at scale (`--test kernel_snapshot_perf_k7`): two independent sequential (`Some(1)`) runs of INDEPENDENTLY built specs are bit-identical the same way (`f64::to_bits` on every sample time and flat-state component, tolerance 0). |
| `adcs_lanes_converge` | K7 workload realism pin (`--test kernel_snapshot_perf_k7`): both ADCS lanes carry an `AocsComponentRunResponse` payload and the terminal pointing error of the inertial hold is below `1e-3` rad (the PD loop drives the 0.05 rad initial offset to a gravity-gradient disturbance floor near `7e-5` rad, an order of magnitude under the bound) — the benchmark exercises real Control-phase barrier reads, not idle lanes. |
| `benchmark_constellation_reports_wall_time` | MILESTONE KEY TEST — K7 benchmark parity gate (`--test kernel_snapshot_perf_k7`, medians of 5 timed runs after 1 warm-up per mode, printed with `--nocapture`; dev profile, benchmark machine 6P+12E cores). Matched lineage comparison 2026-07-08 (this exact harness run against the PRE-K7 kernel at commit `4a7e30c1` via `git archive` export, identical Cargo.lock/toolchain, alternating processes, two passes per lineage): sequential (`Some(1)`) 381.7/383.4 ms PRE-K7 vs 387.7/389.7 ms POST-K7 (parity, ~+1.6%); PINNED parallel (`Some(4)`, the lineage-comparable parallel configuration) 197.4/198.1 ms PRE-K7 vs 201.0/203.8 ms POST-K7 (parity, ~+1.8%; ~1.9x over sequential in both lineages). Default-pool parallel (`None`) is reported but never gated: its in-benchmark medians (253.3–280.0 ms PRE vs 358.8–369.4 ms POST over 5 processes each) are a scheduler placement/mode-ordering artifact — isolated matched probes (`isolated_default_pool_probe`, fresh process, 100 consecutive `None` runs, `/usr/bin/time -l`) measured 35.66 s PRE vs 35.63 s POST wall at default width (356 ms/run, instructions equal to 0.4%) and 25.4 s vs 25.7 s (+1.3%) at `RAYON_NUM_THREADS=10`, i.e. no K7 parallel-path regression at matched isolated configurations. Always-on asserts: exactly 10 lane results and every lane's terminal `ObjectStateSample.time_s` bit-identical (`f64::to_bits`, tolerance 0) to the anchored grid endpoint `0.0 + 900.0 * 2.0`. The hard parity asserts — sequential median at most `1.10 x PRE_K7_SEQUENTIAL_MS` AND pinned-parallel median at most `1.10 x PRE_K7_PARALLEL_PINNED_MS` — are env-gated behind `LEIBNIZ_BENCH_STRICT=1` (wall-time asserts are flaky on shared machines), mutation-checked (an artificially small pinned baseline trips the gate), and PASSED on 2026-07-08 (389.3 ms vs the 419.9 ms bound; 201.3 ms vs the 217.1 ms bound). |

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
| External STK/GMAT link-budget and contact cross-validation for the stored C10 baselines | STK link-budget / access (or GMAT ContactLocator) runs reproducing the pinned DSN 810-005 fixture terms, the pinned contact-window boundary epochs, and the committed `comms_c10_golden.json` / `comms_c10_python_golden.json` artifacts (see "Pending External Comparison (C10)"). |
