//! LVLH (Local Vertical Local Horizontal) frame.
//!
//! LVLH uses the RSW (Radial-Along-track-Cross-track) basis. Production
//! dispatch flows through `local_orbital::LocalOrbitalEngine`, which selects
//! `rsw_basis_from_rv` for the LVLH/RTN/QSW local-orbital types; there is no
//! separate per-frame transform entry point.

#[cfg(test)]
mod tests {
    use std::{collections::HashMap, f64::consts::PI};

    use crate::{
        environment::{
            bodies::BodyRegistry,
            frames::{
                Frame, FrameBody, FrameBundle, FrameContext,
                engines::{FrameEngine, local_orbital::LocalOrbitalEngine},
            },
            spice::SpiceBackend,
        },
        runtime::{context::Context, errors::LeibnizResult},
    };

    const MU: f64 = 398_600.4418;

    #[derive(Clone, Copy)]
    struct MockSpice;

    impl SpiceBackend for MockSpice {
        fn load_kernels(&self) -> LeibnizResult<()> {
            Ok(())
        }

        fn validate_body_fixed_frame(&self, body_name: &str) -> LeibnizResult<String> {
            Ok(format!("IAU_{}", body_name.to_ascii_uppercase()))
        }

        fn pxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 3]; 3]> {
            Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
        }

        fn sxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 6]; 6]> {
            Ok([
                [1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
                [0.0, 0.0, 0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
            ])
        }

        fn spkezr(
            &self,
            _target: &str,
            _et: f64,
            _frame: &str,
            _abcorr: &str,
            _observer: &str,
        ) -> LeibnizResult<[f64; 6]> {
            Ok([0.0; 6])
        }
    }

    fn domain_context() -> Context<'static> {
        let spice: &'static MockSpice = Box::leak(Box::new(MockSpice));
        let bodies: &'static BodyRegistry = Box::leak(Box::new(BodyRegistry::new()));
        Context::new(spice, bodies)
    }

    /// Build a circular orbit in the x-y plane and verify spacecraft-centered
    /// LVLH output:
    /// 1. Trajectory maps to approximately [0, 0, 0] (spacecraft is the origin)
    /// 2. Earth appears at [-r, 0, 0] (radially below the spacecraft)
    /// 3. Earth position rotates in inertial coords as the orbit progresses,
    ///    visible through the changing LVLH coordinates of a distant body (Sun)
    #[test]
    fn lvlh_spacecraft_centered() {
        let r = 7000.0;
        let v = (MU / r).sqrt();
        let period = 2.0 * PI * (r.powi(3) / MU).sqrt();
        let n = 100;

        let mut states = Vec::with_capacity(n);
        let mut times = Vec::with_capacity(n);
        for i in 0..n {
            let t = (i as f64) / ((n - 1) as f64) * period;
            let theta = v * t / r;
            times.push(t);
            states.push(vec![
                r * theta.cos(),
                r * theta.sin(),
                0.0,
                -v * theta.sin(),
                v * theta.cos(),
                0.0,
            ]);
        }

        // Earth at origin, Sun far along +x
        let sun_dist = 1.5e8;
        let earth_pos: Vec<[f64; 3]> = (0..n).map(|_| [0.0, 0.0, 0.0]).collect();
        let sun_pos: Vec<[f64; 3]> = (0..n).map(|_| [sun_dist, 0.0, 0.0]).collect();

        let bundle = FrameBundle::new(vec![
            FrameBody {
                name: "earth".into(),
                positions: earth_pos,
                velocities: None,
            },
            FrameBody {
                name: "sun".into(),
                positions: sun_pos,
                velocities: None,
            },
        ])
        .unwrap();

        let ctx = FrameContext {
            body_ephemeris: &bundle,
            trajectory: crate::environment::frames::TrajectoryData {
                trajectory_states: Some(&states),
                sample_times: Some(&times),
                trajectory_times: Some(&times),
            },
            reference: crate::environment::frames::ReferenceData {
                reference_states: None,
                reference_times: None,
            },
        };

        let frame = Frame::parse("lvlh", "earth", &HashMap::new()).unwrap();
        let (result_bundle, result_states) = LocalOrbitalEngine
            .transform(&domain_context(), &frame, &ctx)
            .unwrap();

        // 1. Trajectory ≈ [0, 0, 0] — spacecraft is the origin
        let traj = result_states.unwrap();
        for (i, s) in traj.iter().enumerate() {
            assert!(
                s[0].abs() < 1.0 && s[1].abs() < 1.0 && s[2].abs() < 1.0,
                "traj[{i}] should be ~[0,0,0], got [{}, {}, {}]",
                s[0],
                s[1],
                s[2]
            );
        }

        // 2. Earth at [-r, 0, 0] — radially below spacecraft at all times
        let earth_lvlh = result_bundle
            .body_positions("earth")
            .expect("earth should exist");
        for (i, pos) in earth_lvlh.iter().enumerate() {
            assert!(
                (pos[0] - (-r)).abs() < 1.0,
                "earth[{i}] R should be ~{}, got {}",
                -r,
                pos[0]
            );
            assert!(
                pos[1].abs() < 1.0,
                "earth[{i}] S should be ~0, got {}",
                pos[1]
            );
        }

        // 3. Sun orbits the spacecraft in LVLH (distant body rotation)
        let sun_lvlh = result_bundle
            .body_positions("sun")
            .expect("sun should exist");
        let quarter = n / 4;
        let half = n / 2;

        // t=0: Sun at [sun_dist - r, 0, 0] (to the right of spacecraft)
        let sun_r0 = sun_dist - r;
        assert!(
            sun_lvlh[0][0] > sun_r0 * 0.9,
            "Sun at t=0 R component should be ~{sun_r0}, got {}",
            sun_lvlh[0][0]
        );

        // t=T/4: Sun mostly along -S
        assert!(
            sun_lvlh[quarter][1] < -sun_dist * 0.9,
            "Sun at t=T/4 should be along -S, got {:?}",
            sun_lvlh[quarter]
        );

        // t=T/2: Sun mostly along -R
        assert!(
            sun_lvlh[half][0] < -sun_dist * 0.9,
            "Sun at t=T/2 should be along -R, got {:?}",
            sun_lvlh[half]
        );
    }

    /// Two spacecraft: sc1 in a circular orbit, sc2 offset by +100 km radially.
    /// Transform sc2's trajectory using sc1's LVLH (via reference_states).
    /// sc2 should appear at roughly [+100, 0, 0] in sc1's LVLH (radially above).
    #[test]
    fn lvlh_multi_spacecraft_reference_states() {
        let r1 = 7000.0;
        let r2 = 7100.0; // 100 km higher
        let v1 = (MU / r1).sqrt();
        let v2 = (MU / r2).sqrt();
        let period = 2.0 * PI * (r1.powi(3) / MU).sqrt();
        let n = 50;

        let mut sc1_states = Vec::with_capacity(n);
        let mut sc2_states = Vec::with_capacity(n);
        let mut times = Vec::with_capacity(n);
        for i in 0..n {
            let t = (i as f64) / ((n - 1) as f64) * period * 0.25;
            let theta1 = v1 * t / r1;
            let theta2 = v2 * t / r2;
            times.push(t);
            sc1_states.push(vec![
                r1 * theta1.cos(),
                r1 * theta1.sin(),
                0.0,
                -v1 * theta1.sin(),
                v1 * theta1.cos(),
                0.0,
            ]);
            sc2_states.push(vec![
                r2 * theta2.cos(),
                r2 * theta2.sin(),
                0.0,
                -v2 * theta2.sin(),
                v2 * theta2.cos(),
                0.0,
            ]);
        }

        let earth_pos: Vec<[f64; 3]> = (0..n).map(|_| [0.0, 0.0, 0.0]).collect();
        let bundle = FrameBundle::new(vec![FrameBody {
            name: "earth".into(),
            positions: earth_pos,
            velocities: None,
        }])
        .unwrap();

        // Transform sc2 in sc1's LVLH
        let ctx = FrameContext {
            body_ephemeris: &bundle,
            trajectory: crate::environment::frames::TrajectoryData {
                trajectory_states: Some(&sc2_states),
                sample_times: Some(&times),
                trajectory_times: Some(&times),
            },
            reference: crate::environment::frames::ReferenceData {
                reference_states: Some(&sc1_states),
                reference_times: Some(&times),
            },
        };

        let frame = Frame::parse("lvlh", "earth", &HashMap::new()).unwrap();
        let (_result_bundle, result_states) = LocalOrbitalEngine
            .transform(&domain_context(), &frame, &ctx)
            .unwrap();
        let traj = result_states.unwrap();

        // At t=0 both s/c are along +x, sc2 is 100 km further out.
        // In sc1's LVLH, sc2 should be near [+100, 0, 0] (radially outward).
        assert!(
            (traj[0][0] - 100.0).abs() < 5.0,
            "sc2 at t=0 should be ~+100 km radial, got R={}",
            traj[0][0]
        );
        assert!(
            traj[0][1].abs() < 5.0,
            "sc2 at t=0 S should be ~0, got S={}",
            traj[0][1]
        );
        assert!(
            traj[0][2].abs() < 1.0,
            "sc2 at t=0 W should be ~0, got W={}",
            traj[0][2]
        );

        // sc2 should NOT be at the origin (the old bug would put it at ~[0,0,0])
        for (i, s) in traj.iter().enumerate() {
            let dist = (s[0] * s[0] + s[1] * s[1] + s[2] * s[2]).sqrt();
            assert!(
                dist > 50.0,
                "sc2[{i}] should not be near origin (old bug), dist={dist}"
            );
        }
    }
}
