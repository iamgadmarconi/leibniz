use std::sync::Arc;

use crate::{
    dynamics::{
        dynamics::context::UnitSystem,
        trajectory::Trajectory,
        transfers::kepler::{ic2par, propagate_kep},
    },
    environment::frames::{FrameAxes, InertialAxes},
    math::numerics::math::{cross3, norm3},
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        state_layout::StateLayout,
    },
};

/// Minimum sine of the angle between `r0` and `v0` accepted for Kepler
/// reference orbits: `|r0 x v0| > tol * |r0| * |v0|`. Rectilinear states
/// (`v0 = 0` or `r0` parallel to `v0`) have zero angular momentum and drive
/// the analytic Kepler propagation through divisions by `|h|`, producing NaN
/// states that downstream torque fail-soft guards would silently map to zero
/// torque.
const KEPLER_MIN_RELATIVE_ANGULAR_MOMENTUM: f64 = 1.0e-12;

/// Translational r,v source for attitude-only rigid-body propagation.
/// `t` shares the propagation time base (relative seconds from the epoch).
///
/// Units: r in km, v in km/s (inertial); mu in km^3/s^2.
#[derive(Debug, Clone)]
pub enum ReferenceOrbit {
    Kepler {
        mu_km3_s2: f64,
        r0_km: [f64; 3],
        v0_km_s: [f64; 3],
    },
    Sampled(Arc<Trajectory>),
}

impl ReferenceOrbit {
    /// Structural validation.
    ///
    /// Kepler requires a finite positive `mu`, finite `r0`/`v0`, a
    /// non-degenerate `|r0| > 0`, non-zero specific angular momentum
    /// (rectilinear states drive the analytic propagation through NaN), and
    /// initial conditions that map to finite orbital elements (exactly
    /// parabolic states have an undefined semi-major axis).
    ///
    /// Sampled requires a translational trajectory layout (`Translational6`
    /// or `TranslationalMass7`) in dimensional km/km/s units with
    /// J2000-equivalent inertial axes, so `r`,`v` are consistent with the
    /// body-to-J2000 attitude quaternion consumed by torque models
    /// (rotating/nondimensional trajectories such as CR3BP are rejected,
    /// mirroring the coupled rigid-body path).
    pub fn validate(&self) -> LeibnizResult<()> {
        match self {
            Self::Kepler {
                mu_km3_s2,
                r0_km,
                v0_km_s,
            } => {
                if !mu_km3_s2.is_finite() || *mu_km3_s2 <= 0.0 {
                    return Err(LeibnizError::validation(format!(
                        "reference orbit mu_km3_s2 must be finite and positive \
                         (got {mu_km3_s2})",
                    )));
                }
                if r0_km.iter().any(|c| !c.is_finite()) || v0_km_s.iter().any(|c| !c.is_finite()) {
                    return Err(LeibnizError::validation(
                        "reference orbit r0_km and v0_km_s components must be finite",
                    ));
                }
                // Components are finite (checked above), so `<= 0.0` is the
                // clippy-clean equivalent of the original `!(> 0.0)` guard.
                if norm3(*r0_km) <= 0.0 {
                    return Err(LeibnizError::validation(
                        "reference orbit r0_km must have a non-zero magnitude",
                    ));
                }
                // Zero angular momentum (v0 = 0, or r0 parallel to v0) is a
                // rectilinear "orbit": the analytic Kepler propagation
                // divides by |h| and returns NaN, which torque fail-soft
                // guards would silently map to zero torque.
                let h_km2_s = norm3(cross3(*r0_km, *v0_km_s));
                if h_km2_s <= KEPLER_MIN_RELATIVE_ANGULAR_MOMENTUM * norm3(*r0_km) * norm3(*v0_km_s)
                {
                    return Err(LeibnizError::validation(format!(
                        "reference orbit specific angular momentum |r0 x v0| = \
                         {h_km2_s:e} km^2/s is degenerate (v0_km_s zero or parallel \
                         to r0_km); rectilinear reference orbits are not supported",
                    )));
                }
                // Exactly parabolic states (e = 1) have an undefined
                // semi-major axis; reject non-finite sma/ecc rather than let
                // NaN propagate. Angle elements are deliberately NOT checked:
                // ic2par legitimately leaves them undefined (NaN) for
                // circular/equatorial orbits, which propagate_kep handles.
                let elements = ic2par(*r0_km, *v0_km_s, *mu_km3_s2);
                if !elements.sma.is_finite() || !elements.ecc.is_finite() {
                    return Err(LeibnizError::validation(format!(
                        "reference orbit initial conditions map to a non-finite \
                         semi-major axis or eccentricity (sma = {}, ecc = {}); \
                         exactly parabolic states are not supported",
                        elements.sma, elements.ecc,
                    )));
                }
                Ok(())
            }
            Self::Sampled(trajectory) => {
                match trajectory.metadata().state_layout {
                    StateLayout::Translational6 | StateLayout::TranslationalMass7 => {}
                    other => {
                        return Err(LeibnizError::validation(format!(
                            "sampled reference orbits require a Translational6 or \
                             TranslationalMass7 trajectory state layout (got {other:?})",
                        )));
                    }
                }
                // Torque models consume r,v in km/km/s: nondimensional
                // trajectories (e.g. CR3BP LU/TU) would silently corrupt
                // mu/r^3-style factors by ~19 orders of magnitude.
                if trajectory.units() != UnitSystem::DimensionalKm {
                    return Err(LeibnizError::validation(format!(
                        "sampled reference orbits require dimensional km/km/s \
                         trajectories (got {:?} units); rotating/nondimensional \
                         bases such as CR3BP are not supported",
                        trajectory.units(),
                    )));
                }
                // The attitude quaternion is body-to-J2000, so r,v must be
                // expressed in J2000-equivalent inertial axes for torque
                // directions to be meaningful.
                match trajectory.frame().axes {
                    FrameAxes::Inertial(InertialAxes::J2000 | InertialAxes::Icrf) => Ok(()),
                    ref axes => Err(LeibnizError::validation(format!(
                        "sampled reference orbits require J2000-equivalent inertial \
                         frame axes to match the body-to-J2000 attitude quaternion \
                         (got {axes}); rotating/nondimensional bases such as CR3BP \
                         are not supported",
                    ))),
                }
            }
        }
    }

    /// Inertial `(r_km, v_km_s)` at propagation time `t`.
    ///
    /// `t` is the propagation time variable and MUST share the time base of
    /// the attitude propagation: relative seconds from the same epoch.
    ///
    /// Kepler delegates to the analytic universal-variable propagation
    /// [`propagate_kep`] (km, km/s, km^3/s^2). Sampled interpolates the
    /// trajectory; queries outside its time span propagate the trajectory
    /// error.
    ///
    /// Non-finite reference states are rejected with an explicit error
    /// instead of being returned: downstream torque models fail-soft on
    /// non-finite inputs (mapping them to zero torque), which would silently
    /// turn a broken reference orbit into a torque-free propagation.
    pub fn state_at(&self, t: f64) -> LeibnizResult<([f64; 3], [f64; 3])> {
        let (r_km, v_km_s) = match self {
            Self::Kepler {
                mu_km3_s2,
                r0_km,
                v0_km_s,
            } => propagate_kep(*r0_km, *v0_km_s, t, *mu_km3_s2),
            Self::Sampled(trajectory) => trajectory.state_at(t)?.translational_components()?,
        };
        if r_km.iter().any(|c| !c.is_finite()) || v_km_s.iter().any(|c| !c.is_finite()) {
            return Err(LeibnizError::validation(format!(
                "reference orbit produced a non-finite state at t = {t} s \
                 (r_km = {r_km:?}, v_km_s = {v_km_s:?}); check the reference \
                 orbit initial conditions via validate()",
            )));
        }
        Ok((r_km, v_km_s))
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::TAU;

    use super::*;
    use crate::{
        dynamics::{dynamics::context::UnitSystem, trajectory::TrajectoryMetadata},
        environment::frames::Frame,
    };

    const MU_EARTH_KM3_S2: f64 = 398600.4418;
    const R_KM: f64 = 7000.0;

    fn circular_kepler() -> ReferenceOrbit {
        ReferenceOrbit::Kepler {
            mu_km3_s2: MU_EARTH_KM3_S2,
            r0_km: [R_KM, 0.0, 0.0],
            v0_km_s: [0.0, (MU_EARTH_KM3_S2 / R_KM).sqrt(), 0.0],
        }
    }

    fn translational_trajectory_in(
        state_layout: StateLayout,
        frame: Frame,
        units: UnitSystem,
    ) -> Trajectory {
        // 3 knots with distinct, exactly-representable values in every slot.
        let times = vec![0.0, 10.0, 20.0];
        let states_flat: Vec<f64> = (0..18).map(|i| 100.0 + i as f64 * 0.5).collect();
        Trajectory::new(
            times,
            states_flat,
            6,
            frame,
            units,
            TrajectoryMetadata {
                epoch_et: None,
                state_layout,
                accepted_steps: 0,
                rejected_steps: 0,
            },
            None,
        )
        .expect("test trajectory should build")
    }

    fn translational_trajectory(state_layout: StateLayout) -> Trajectory {
        translational_trajectory_in(
            state_layout,
            Frame::body_j2000("earth"),
            UnitSystem::DimensionalKm,
        )
    }

    #[test]
    fn kepler_reference_orbit_matches_closed_form_circular_motion() {
        let orbit = circular_kepler();
        orbit
            .validate()
            .expect("circular Kepler orbit should validate");

        let v_c = (MU_EARTH_KM3_S2 / R_KM).sqrt();
        let n = (MU_EARTH_KM3_S2 / (R_KM * R_KM * R_KM)).sqrt();
        let period = TAU / n;

        // Closed form for the circular orbit in the inertial xy-plane:
        // r(t) = R [cos nt, sin nt, 0], v(t) = v_c [-sin nt, cos nt, 0].
        for (label, t) in [
            ("quarter period", period / 4.0),
            ("half period", period / 2.0),
        ] {
            let (r, v) = orbit.state_at(t).expect("state_at should succeed");
            let (sin_nt, cos_nt) = (n * t).sin_cos();
            let r_ref = [R_KM * cos_nt, R_KM * sin_nt, 0.0];
            let v_ref = [-v_c * sin_nt, v_c * cos_nt, 0.0];
            for k in 0..3 {
                let r_err = (r[k] - r_ref[k]).abs();
                assert!(
                    r_err <= 1.0e-8,
                    "{label}: r[{k}] error {r_err:e} km > 1e-8 km",
                );
                let v_err = (v[k] - v_ref[k]).abs();
                assert!(
                    v_err <= 1.0e-11,
                    "{label}: v[{k}] error {v_err:e} km/s > 1e-11 km/s",
                );
            }
        }
    }

    #[test]
    fn sampled_reference_orbit_reads_back_trajectory_knots() {
        let trajectory = translational_trajectory(StateLayout::Translational6);
        let expected_r = [
            trajectory.states_flat()[6],
            trajectory.states_flat()[7],
            trajectory.states_flat()[8],
        ];
        let expected_v = [
            trajectory.states_flat()[9],
            trajectory.states_flat()[10],
            trajectory.states_flat()[11],
        ];
        let orbit = ReferenceOrbit::Sampled(Arc::new(trajectory));
        orbit
            .validate()
            .expect("Translational6 trajectory should validate");

        // At a knot the linear interpolation weight is exactly 0/1, so the
        // knot values are reproduced bit-exactly.
        let (r, v) = orbit.state_at(10.0).expect("knot query should succeed");
        assert_eq!(r, expected_r, "knot position must read back exactly");
        assert_eq!(v, expected_v, "knot velocity must read back exactly");

        // Out-of-span queries propagate the trajectory error.
        for t in [-1.0, 20.5] {
            let err = match orbit.state_at(t) {
                Ok(_) => panic!("out-of-span query t = {t} must fail"),
                Err(err) => err,
            };
            assert!(
                err.to_string().contains("outside"),
                "unexpected error for t = {t}: {err}",
            );
        }

        // Non-translational trajectory layouts are rejected by validate().
        let hamiltonian = ReferenceOrbit::Sampled(Arc::new(translational_trajectory(
            StateLayout::Hamiltonian6,
        )));
        let err = hamiltonian
            .validate()
            .expect_err("Hamiltonian6 trajectory layout must be rejected");
        assert!(
            err.to_string().contains("Hamiltonian6"),
            "unexpected error: {err}",
        );

        // TranslationalMass7-layout trajectories are accepted (mass ignored).
        let mass7_times = vec![0.0, 10.0];
        let mass7_states: Vec<f64> = (0..14).map(|i| 1.0 + i as f64).collect();
        let mass7 = Trajectory::new(
            mass7_times,
            mass7_states,
            7,
            Frame::body_j2000("earth"),
            UnitSystem::DimensionalKm,
            TrajectoryMetadata {
                epoch_et: None,
                state_layout: StateLayout::TranslationalMass7,
                accepted_steps: 0,
                rejected_steps: 0,
            },
            None,
        )
        .expect("mass-7 trajectory should build");
        ReferenceOrbit::Sampled(Arc::new(mass7))
            .validate()
            .expect("TranslationalMass7 trajectory should validate");
    }

    #[test]
    fn kepler_validate_rejects_degenerate_inputs() {
        for mu in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            let orbit = ReferenceOrbit::Kepler {
                mu_km3_s2: mu,
                r0_km: [R_KM, 0.0, 0.0],
                v0_km_s: [0.0, 7.5, 0.0],
            };
            assert!(orbit.validate().is_err(), "mu = {mu} must be rejected");
        }
        let zero_radius = ReferenceOrbit::Kepler {
            mu_km3_s2: MU_EARTH_KM3_S2,
            r0_km: [0.0, 0.0, 0.0],
            v0_km_s: [0.0, 7.5, 0.0],
        };
        assert!(zero_radius.validate().is_err(), "|r0| = 0 must be rejected");
        let non_finite_velocity = ReferenceOrbit::Kepler {
            mu_km3_s2: MU_EARTH_KM3_S2,
            r0_km: [R_KM, 0.0, 0.0],
            v0_km_s: [0.0, f64::NAN, 0.0],
        };
        assert!(
            non_finite_velocity.validate().is_err(),
            "non-finite v0 must be rejected"
        );
    }

    #[test]
    fn kepler_validate_rejects_zero_angular_momentum_and_parabolic_states() {
        // The easy configuration mistake: a spacecraft "at rest" (v0 = 0).
        let at_rest = ReferenceOrbit::Kepler {
            mu_km3_s2: MU_EARTH_KM3_S2,
            r0_km: [R_KM, 0.0, 0.0],
            v0_km_s: [0.0, 0.0, 0.0],
        };
        let err = at_rest
            .validate()
            .expect_err("v0 = 0 (|h| = 0) must be rejected");
        assert!(
            err.to_string().contains("angular momentum"),
            "unexpected error: {err}",
        );

        // Purely radial (rectilinear) motion: r0 parallel to v0.
        let radial = ReferenceOrbit::Kepler {
            mu_km3_s2: MU_EARTH_KM3_S2,
            r0_km: [R_KM, 0.0, 0.0],
            v0_km_s: [2.0, 0.0, 0.0],
        };
        let err = radial
            .validate()
            .expect_err("r0 parallel to v0 (|h| = 0) must be rejected");
        assert!(
            err.to_string().contains("angular momentum"),
            "unexpected error: {err}",
        );

        // Exactly parabolic: v^2 = 2 mu / r holds bit-exactly for these
        // values (v = 3 km/s, r = 7000 km, mu = 7000 * 9 / 2 km^3/s^2), so
        // ic2par yields e = 1 and a non-finite semi-major axis.
        let parabolic = ReferenceOrbit::Kepler {
            mu_km3_s2: 31_500.0,
            r0_km: [7_000.0, 0.0, 0.0],
            v0_km_s: [0.0, 3.0, 0.0],
        };
        let err = parabolic
            .validate()
            .expect_err("exactly parabolic states must be rejected");
        assert!(
            err.to_string().contains("parabolic"),
            "unexpected error: {err}",
        );
    }

    #[test]
    fn kepler_state_at_rejects_non_finite_states_instead_of_returning_nan() {
        // Bypass validate() and query a rectilinear orbit directly: the
        // analytic propagation divides by |h| = 0 and produces NaN, which
        // torque fail-soft guards downstream would silently map to zero
        // torque. state_at must surface an explicit error instead.
        let at_rest = ReferenceOrbit::Kepler {
            mu_km3_s2: MU_EARTH_KM3_S2,
            r0_km: [R_KM, 0.0, 0.0],
            v0_km_s: [0.0, 0.0, 0.0],
        };
        let err = match at_rest.state_at(30.0) {
            Ok((r, v)) => panic!("degenerate orbit must not return Ok((r={r:?}, v={v:?}))"),
            Err(err) => err,
        };
        assert!(
            err.to_string().contains("non-finite"),
            "unexpected error: {err}",
        );
    }

    #[test]
    fn sampled_reference_orbit_rejects_nondimensional_units_and_non_j2000_axes() {
        use crate::environment::frames::FrameOrigin;

        // CR3BP propagation output: Translational6 layout in a rotating
        // synodic frame with nondimensional units. The layout alone passes;
        // units and axes must both be rejected (mirrors the coupled rigid-body
        // path, which refuses rotating/nondimensional bases by name).
        let cr3bp_like = ReferenceOrbit::Sampled(Arc::new(translational_trajectory_in(
            StateLayout::Translational6,
            Frame::cr3bp_synodic("earth", "moon"),
            UnitSystem::Nondimensional,
        )));
        let err = cr3bp_like
            .validate()
            .expect_err("nondimensional trajectories must be rejected");
        assert!(
            err.to_string().contains("Nondimensional") && err.to_string().contains("CR3BP"),
            "unexpected error: {err}",
        );

        // Dimensional km but rotating (body-fixed) axes.
        let body_fixed = ReferenceOrbit::Sampled(Arc::new(translational_trajectory_in(
            StateLayout::Translational6,
            Frame::body_fixed("earth"),
            UnitSystem::DimensionalKm,
        )));
        let err = body_fixed
            .validate()
            .expect_err("body-fixed trajectories must be rejected");
        assert!(
            err.to_string().contains("inertial"),
            "unexpected error: {err}",
        );

        // Dimensional km, inertial, but not J2000-equivalent axes: the
        // attitude quaternion is body-to-J2000, so ecliptic r,v would rotate
        // every torque direction.
        let ecliptic = ReferenceOrbit::Sampled(Arc::new(translational_trajectory_in(
            StateLayout::Translational6,
            Frame::new(
                FrameOrigin::CentralBody("earth".into()),
                FrameAxes::Inertial(InertialAxes::EclipJ2000),
            ),
            UnitSystem::DimensionalKm,
        )));
        let err = ecliptic
            .validate()
            .expect_err("ecliptic-axes trajectories must be rejected");
        assert!(err.to_string().contains("J2000"), "unexpected error: {err}",);

        // ICRF is J2000-equivalent (the codebase maps it to the same SPICE
        // frame) and must stay accepted.
        ReferenceOrbit::Sampled(Arc::new(translational_trajectory_in(
            StateLayout::Translational6,
            Frame::new(
                FrameOrigin::CentralBody("earth".into()),
                FrameAxes::Inertial(InertialAxes::Icrf),
            ),
            UnitSystem::DimensionalKm,
        )))
        .validate()
        .expect("ICRF-axes dimensional trajectories should validate");
    }
}
