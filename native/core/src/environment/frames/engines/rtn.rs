//! RTN frame.
//!
//! RTN uses the RSW (Radial-Along-track-Cross-track) basis, identical to LVLH.
//! The naming difference is conventional: RTN is common in relative-motion
//! literature, LVLH in spacecraft attitude control. Both are computed from the
//! same (r, v) decomposition.
//!
//! Production dispatch flows through `local_orbital::LocalOrbitalEngine`, which
//! selects `rsw_basis_from_rv` for the LVLH/RTN/QSW local-orbital types; there
//! is no separate per-frame transform entry point.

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

    /// RTN must produce identical body-ephemeris results to LVLH (both use the
    /// RSW basis).  We compare ephemeris positions element-by-element.
    #[test]
    fn rtn_matches_lvlh_ephemeris() {
        let r = 7000.0;
        let v = (MU / r).sqrt();
        let period = 2.0 * PI * (r.powi(3) / MU).sqrt();
        let n = 40;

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

        let earth_pos: Vec<[f64; 3]> = (0..n).map(|_| [0.0, 0.0, 0.0]).collect();
        let bundle = FrameBundle::new(vec![FrameBody {
            name: "earth".into(),
            positions: earth_pos,
            velocities: None,
        }])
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

        let rtn_frame = Frame::parse("rtn", "earth", &HashMap::new()).unwrap();
        let (rtn_bundle, _) = LocalOrbitalEngine
            .transform(&domain_context(), &rtn_frame, &ctx)
            .unwrap();
        let rtn_earth = rtn_bundle.body_positions("earth").unwrap();

        let lvlh_frame = Frame::parse("lvlh", "earth", &HashMap::new()).unwrap();
        let (lvlh_bundle, _) = LocalOrbitalEngine
            .transform(&domain_context(), &lvlh_frame, &ctx)
            .unwrap();
        let lvlh_earth = lvlh_bundle.body_positions("earth").unwrap();

        for i in 0..n {
            for k in 0..3 {
                assert!(
                    (rtn_earth[i][k] - lvlh_earth[i][k]).abs() < 1e-10,
                    "earth[{i}][{k}]: rtn={} lvlh={}",
                    rtn_earth[i][k],
                    lvlh_earth[i][k]
                );
            }
        }
    }

    /// Earth at [-r, 0, 0] in RTN (along -R) for a circular orbit.
    #[test]
    fn rtn_spacecraft_centered() {
        let r = 7000.0;
        let v = (MU / r).sqrt();
        let n = 20;

        let mut states = Vec::with_capacity(n);
        let mut times = Vec::with_capacity(n);
        for i in 0..n {
            let t = (i as f64) / ((n - 1) as f64) * 1000.0;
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

        let earth_pos: Vec<[f64; 3]> = (0..n).map(|_| [0.0, 0.0, 0.0]).collect();
        let bundle = FrameBundle::new(vec![FrameBody {
            name: "earth".into(),
            positions: earth_pos,
            velocities: None,
        }])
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

        let frame = Frame::parse("rtn", "earth", &HashMap::new()).unwrap();
        let (result_bundle, _) = LocalOrbitalEngine
            .transform(&domain_context(), &frame, &ctx)
            .unwrap();
        let earth_rtn = result_bundle.body_positions("earth").unwrap();

        for (i, pos) in earth_rtn.iter().enumerate() {
            assert!(
                (pos[0] - (-r)).abs() < 1.0,
                "earth[{i}] R should be ~{}, got {}",
                -r,
                pos[0]
            );
            assert!(
                pos[1].abs() < 1.0,
                "earth[{i}] T should be ~0, got {}",
                pos[1]
            );
        }
    }

    /// Multi-spacecraft: sc2 100 km radially above sc1 -> [+100, 0, 0] in RTN.
    #[test]
    fn rtn_multi_spacecraft() {
        let r1 = 7000.0;
        let r2 = 7100.0;
        let v1 = (MU / r1).sqrt();
        let v2 = (MU / r2).sqrt();
        let n = 20;

        let mut sc1 = Vec::with_capacity(n);
        let mut sc2 = Vec::with_capacity(n);
        let mut times = Vec::with_capacity(n);
        for i in 0..n {
            let t = (i as f64) / ((n - 1) as f64) * 1000.0;
            let t1 = v1 * t / r1;
            let t2 = v2 * t / r2;
            times.push(t);
            sc1.push(vec![
                r1 * t1.cos(),
                r1 * t1.sin(),
                0.0,
                -v1 * t1.sin(),
                v1 * t1.cos(),
                0.0,
            ]);
            sc2.push(vec![
                r2 * t2.cos(),
                r2 * t2.sin(),
                0.0,
                -v2 * t2.sin(),
                v2 * t2.cos(),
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

        let ctx = FrameContext {
            body_ephemeris: &bundle,
            trajectory: crate::environment::frames::TrajectoryData {
                trajectory_states: Some(&sc2),
                sample_times: Some(&times),
                trajectory_times: Some(&times),
            },
            reference: crate::environment::frames::ReferenceData {
                reference_states: Some(&sc1),
                reference_times: Some(&times),
            },
        };

        let frame = Frame::parse("rtn", "earth", &HashMap::new()).unwrap();
        let (_, result_states) = LocalOrbitalEngine
            .transform(&domain_context(), &frame, &ctx)
            .unwrap();
        let traj = result_states.unwrap();

        assert!(
            (traj[0][0] - 100.0).abs() < 5.0,
            "sc2 at t=0 should be ~+100 km radial, got R={}",
            traj[0][0]
        );
        assert!(
            traj[0][1].abs() < 5.0,
            "sc2 at t=0 T should be ~0, got T={}",
            traj[0][1]
        );
    }
}
