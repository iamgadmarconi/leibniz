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

As of 2026-05-15, the validation acceptance targets are expected to pass:

| Target | Expected Result |
| --- | --- |
| `python -m pytest python\tests\validation -q` | `30 passed in 0.25s`. |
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

## Documentation Guard

| Test Function | Acceptance Criteria |
| --- | --- |
| `validation_documentation_lists_every_registered_case` | Every registered validation case id appears in this document. |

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
