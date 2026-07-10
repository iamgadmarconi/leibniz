use std::{cell::Cell, fs, path::Path};

use native_core::{
    dynamics::integrators::{
        EventFn, dop853::integrate_dop853, fixed::integrate_fixed, rk45::integrate_rk45,
        symplectic::integrate_symplectic_until_event,
    },
    math::polynomial::PolynomialSystem,
};

#[test]
fn direct_event_integrators_reject_invalid_tolerances_before_callbacks() {
    let rhs_calls = Cell::new(0_usize);
    let event_calls = Cell::new(0_usize);

    {
        let mut rhs = |_: f64, _: &[f64], out: &mut [f64]| {
            rhs_calls.set(rhs_calls.get() + 1);
            out.fill(0.0);
            Ok(())
        };
        let mut callback = |_: f64, _: &[f64]| {
            event_calls.set(event_calls.get() + 1);
            Ok(1.0)
        };
        let mut event = EventFn::Custom(&mut callback);
        let error = integrate_fixed(
            &mut rhs,
            &[0.0],
            &[0.0, 1.0],
            4,
            Some(&mut event),
            0,
            true,
            f64::NAN,
            1.0e-9,
        )
        .expect_err("fixed RK must reject invalid event tolerances");
        assert!(error.to_string().contains("xtol"));
    }
    assert_eq!(rhs_calls.get(), 0);
    assert_eq!(event_calls.get(), 0);

    {
        let mut rhs = |_: f64, _: &[f64], out: &mut [f64]| {
            rhs_calls.set(rhs_calls.get() + 1);
            out.fill(0.0);
            Ok(())
        };
        let mut callback = |_: f64, _: &[f64]| {
            event_calls.set(event_calls.get() + 1);
            Ok(1.0)
        };
        let mut event = EventFn::Custom(&mut callback);
        let error = integrate_rk45(
            &mut rhs,
            &[0.0],
            &[0.0, 1.0],
            1.0e-9,
            1.0e-12,
            1.0,
            1.0e-12,
            100,
            false,
            Some(&mut event),
            0,
            true,
            f64::NAN,
            1.0e-9,
        )
        .expect_err("RK45 must reject invalid event tolerances");
        assert!(error.to_string().contains("xtol"));
    }
    assert_eq!(rhs_calls.get(), 0);
    assert_eq!(event_calls.get(), 0);

    {
        let mut rhs = |_: f64, _: &[f64], out: &mut [f64]| {
            rhs_calls.set(rhs_calls.get() + 1);
            out.fill(0.0);
            Ok(())
        };
        let mut callback = |_: f64, _: &[f64]| {
            event_calls.set(event_calls.get() + 1);
            Ok(1.0)
        };
        let mut event = EventFn::Custom(&mut callback);
        let error = integrate_dop853(
            &mut rhs,
            &[0.0],
            &[0.0, 1.0],
            1.0e-9,
            1.0e-12,
            1.0,
            1.0e-12,
            100,
            false,
            Some(&mut event),
            0,
            true,
            f64::NAN,
            1.0e-9,
        )
        .expect_err("DOP853 must reject invalid event tolerances");
        assert!(error.to_string().contains("xtol"));
    }
    assert_eq!(rhs_calls.get(), 0);
    assert_eq!(event_calls.get(), 0);

    let system = zero_polynomial_system();
    let mut callback = |_: f64, _: &[f64]| {
        event_calls.set(event_calls.get() + 1);
        Ok(1.0)
    };
    let mut event = EventFn::Custom(&mut callback);
    let error = integrate_symplectic_until_event(
        &[0.0; 6],
        &[0.0, 1.0],
        &system,
        2,
        1.0,
        &mut event,
        0,
        f64::NAN,
        1.0e-9,
        true,
    )
    .expect_err("symplectic integration must reject invalid event tolerances");
    assert!(error.to_string().contains("xtol"));
    assert_eq!(event_calls.get(), 0);
}

#[test]
fn event_integrators_reject_nonfinite_initial_derivatives_before_event_output() {
    for method in ["fixed", "rk45", "dop853"] {
        let rhs_calls = Cell::new(0_usize);
        let event_calls = Cell::new(0_usize);
        let mut rhs = |_: f64, _: &[f64], out: &mut [f64]| {
            rhs_calls.set(rhs_calls.get() + 1);
            out.fill(f64::NAN);
            Ok(())
        };
        let mut callback = |_: f64, _: &[f64]| {
            event_calls.set(event_calls.get() + 1);
            Ok(0.0)
        };
        let mut event = EventFn::Custom(&mut callback);

        let error = match method {
            "fixed" => integrate_fixed(
                &mut rhs,
                &[0.0],
                &[0.0, 1.0],
                4,
                Some(&mut event),
                0,
                true,
                1.0e-9,
                1.0e-9,
            ),
            "rk45" => integrate_rk45(
                &mut rhs,
                &[0.0],
                &[0.0, 1.0],
                1.0e-9,
                1.0e-12,
                1.0,
                1.0e-12,
                100,
                false,
                Some(&mut event),
                0,
                true,
                1.0e-9,
                1.0e-9,
            ),
            "dop853" => integrate_dop853(
                &mut rhs,
                &[0.0],
                &[0.0, 1.0],
                1.0e-9,
                1.0e-12,
                1.0,
                1.0e-12,
                100,
                false,
                Some(&mut event),
                0,
                true,
                1.0e-9,
                1.0e-9,
            ),
            _ => unreachable!("enumerated integrator"),
        }
        .expect_err("non-finite derivatives must never enter successful event output");

        assert!(
            error.to_string().contains("non-finite derivative"),
            "unexpected {method} error: {error}"
        );
        assert_eq!(rhs_calls.get(), 1, "{method} must fail at the first RHS");
        assert_eq!(
            event_calls.get(),
            0,
            "{method} must reject the derivative before event evaluation"
        );
    }
}

#[test]
fn accepted_event_rows_reject_nonfinite_endpoint_derivatives() {
    let fixed_rhs_calls = Cell::new(0_usize);
    let fixed_event_calls = Cell::new(0_usize);
    let mut fixed_rhs = |_: f64, _: &[f64], out: &mut [f64]| {
        let call = fixed_rhs_calls.get() + 1;
        fixed_rhs_calls.set(call);
        out.fill(if call == 6 { f64::NAN } else { 0.0 });
        Ok(())
    };
    let mut fixed_callback = |_: f64, _: &[f64]| {
        fixed_event_calls.set(fixed_event_calls.get() + 1);
        Ok(1.0)
    };
    let mut fixed_event = EventFn::Custom(&mut fixed_callback);
    let fixed_error = integrate_fixed(
        &mut fixed_rhs,
        &[0.0],
        &[0.0, 1.0],
        4,
        Some(&mut fixed_event),
        0,
        false,
        1.0e-9,
        1.0e-9,
    )
    .expect_err("fixed RK must reject a non-finite endpoint derivative");
    assert!(fixed_error.to_string().contains("non-finite derivative"));
    assert_eq!(fixed_rhs_calls.get(), 6);
    assert_eq!(fixed_event_calls.get(), 1);

    let dop_rhs_calls = Cell::new(0_usize);
    let dop_event_calls = Cell::new(0_usize);
    let mut dop_rhs = |_: f64, _: &[f64], out: &mut [f64]| {
        let call = dop_rhs_calls.get() + 1;
        dop_rhs_calls.set(call);
        out.fill(if call == 14 { f64::NAN } else { 0.0 });
        Ok(())
    };
    let mut dop_callback = |_: f64, _: &[f64]| {
        dop_event_calls.set(dop_event_calls.get() + 1);
        Ok(1.0)
    };
    let mut dop_event = EventFn::Custom(&mut dop_callback);
    let dop_error = integrate_dop853(
        &mut dop_rhs,
        &[0.0],
        &[0.0, 1.0e-6],
        1.0e-9,
        1.0e-12,
        1.0,
        1.0e-12,
        100,
        false,
        Some(&mut dop_event),
        0,
        false,
        1.0e-9,
        1.0e-9,
    )
    .expect_err("DOP853 must reject a non-finite accepted endpoint derivative");
    assert!(dop_error.to_string().contains("non-finite derivative"));
    assert_eq!(dop_rhs_calls.get(), 14);
    assert_eq!(dop_event_calls.get(), 1);
}

#[test]
fn release_event_finiteness_guards_are_not_debug_conditional() {
    let manifest = Path::new(env!("CARGO_MANIFEST_DIR"));
    for relative in [
        "src/dynamics/integrators/fixed.rs",
        "src/dynamics/integrators/adaptive.rs",
        "src/dynamics/integrators/rk45.rs",
        "src/dynamics/integrators/dop853.rs",
    ] {
        let path = manifest.join(relative);
        let source = fs::read_to_string(&path)
            .unwrap_or_else(|error| panic!("failed to read {}: {error}", path.display()));
        assert!(
            !source.contains("debug_assertions") && !source.contains("check_trial_debug"),
            "release-critical finiteness validation became debug-only in {relative}"
        );
    }
}

fn zero_polynomial_system() -> PolynomialSystem {
    PolynomialSystem::new(vec![vec![vec![0.0]]; 6], vec![vec![0]])
        .expect("zero polynomial system should validate")
}
