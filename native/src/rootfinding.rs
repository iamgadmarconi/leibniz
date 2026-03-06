/// Scalar root-finding utilities shared across algorithms.
///
/// Provides bracket expansion and Brent's method for scalar functions.
/// These are higher-level root-finders for use by the corrector, Poincaré-map,
/// and libration-point algorithms.  They are *not* the integrator-coupled
/// bisection helpers that live in `events/`; those refine crossing times
/// within a dense-output step loop.

// ---------------------------------------------------------------------------
// Bracket expansion
// ---------------------------------------------------------------------------

/// Expand a bracket around a root of a scalar function.
///
/// Starting from `x0`, probes `f` outward in steps of `dx0` (multiplied by
/// `grow` after each unsuccessful attempt). When `symmetric` is true both the
/// +dx and -dx directions are probed; otherwise only +dx.
///
/// Returns `Some((a, b))` with `a < b` such that `crossing_test(f(a), f(b))`
/// is satisfied.  Returns `None` if no bracket is found within `max_expand`
/// steps, or `Some((x0, x0))` if `|f(x0)| < 1e-14` (already at the root).
///
/// # Parameters
/// - `crossing_test`: predicate that accepts `(f_left, f_right)` and returns
///   `true` when the crossing is contained in the interval. The simplest
///   choice is `|fa, fb| fa * fb <= 0.0` for a plain sign change.
pub fn expand_bracket(
    f: &mut impl FnMut(f64) -> f64,
    x0: f64,
    dx0: f64,
    grow: f64,
    max_expand: usize,
    crossing_test: impl Fn(f64, f64) -> bool,
    symmetric: bool,
) -> Option<(f64, f64)> {
    let f0 = f(x0);
    if f0.abs() < 1e-14 {
        return Some((x0, x0));
    }

    let mut dx = dx0;
    for _ in 0..max_expand {
        let xr = x0 + dx;
        let fr = f(xr);
        if crossing_test(f0, fr) {
            return Some(if x0 < xr { (x0, xr) } else { (xr, x0) });
        }

        if symmetric {
            let xl = x0 - dx;
            let fl = f(xl);
            if crossing_test(f0, fl) {
                return Some(if xl < x0 { (xl, x0) } else { (x0, xl) });
            }
        }

        dx *= grow;
    }

    None
}

// ---------------------------------------------------------------------------
// Brent's method — infallible and fallible variants
// ---------------------------------------------------------------------------

/// Brent-style bracketed scalar root solver — **fallible** closure variant.
///
/// Same algorithm as [`brent`] but the closure may return `Err(E)`, which is
/// propagated immediately.  Use this when the function evaluation involves
/// I/O or can fail (e.g. calling into a Python callback via PyO3).
pub fn brent_try<E>(
    f: &mut impl FnMut(f64) -> Result<f64, E>,
    a: f64,
    b: f64,
    xtol: f64,
    max_iter: usize,
) -> Result<Option<f64>, E> {
    let mut a = a;
    let mut b = b;
    let mut fa = f(a)?;
    let mut fb = f(b)?;

    if fa == 0.0 {
        return Ok(Some(a));
    }
    if fb == 0.0 {
        return Ok(Some(b));
    }
    if fa * fb > 0.0 {
        return Ok(None);
    }

    let mut c = a;
    let mut fc = fa;
    let mut d = b - a;
    let mut e = d;
    let eps = f64::EPSILON;

    for _ in 0..max_iter {
        if fb == 0.0 {
            return Ok(Some(b));
        }

        if fb * fc > 0.0 {
            c = a;
            fc = fa;
            d = b - a;
            e = d;
        }

        if fc.abs() < fb.abs() {
            a = b;
            b = c;
            c = a;
            fa = fb;
            fb = fc;
            fc = fa;
        }

        let tol = 2.0 * eps * b.abs() + 0.5 * xtol;
        let m = 0.5 * (c - b);

        if m.abs() <= tol {
            return Ok(Some(b));
        }

        if e.abs() >= tol && fa.abs() > fb.abs() {
            let s = fb / fa;
            let (mut p, mut q) = if a == c {
                (2.0 * m * s, 1.0 - s)
            } else {
                let q_ = fa / fc;
                let r = fb / fc;
                (
                    s * (2.0 * m * q_ * (q_ - r) - (b - a) * (r - 1.0)),
                    (q_ - 1.0) * (r - 1.0) * (s - 1.0),
                )
            };

            if p > 0.0 {
                q = -q;
            } else {
                p = -p;
            }

            if (2.0 * p) < (3.0 * m * q - (tol * q).abs()).min((e * q).abs()) {
                e = d;
                d = p / q;
            } else {
                d = m;
                e = m;
            }
        } else {
            d = m;
            e = m;
        }

        a = b;
        fa = fb;
        if d.abs() > tol {
            b += d;
        } else {
            b += if m > 0.0 { tol } else { -tol };
        }
        fb = f(b)?;
    }

    let tol = 2.0 * eps * b.abs() + 0.5 * xtol;
    let m = 0.5 * (c - b);
    Ok(if m.abs() <= tol || fb == 0.0 { Some(b) } else { None })
}

/// Brent-style bracketed scalar root solver.
///
/// Blends bisection, secant, and inverse-quadratic interpolation while
/// preserving the bracket `[a, b]`.  Returns the root as `Some(x)` if
/// convergence is achieved within `max_iter` iterations, or `None` if
/// `f(a)` and `f(b)` have the same sign (invalid bracket) or the iteration
/// limit is exceeded without convergence.
///
/// Translation of `hiten/algorithms/utils/rootfinding.py::solve_bracketed_brent`.
pub fn brent(
    f: &mut impl FnMut(f64) -> f64,
    a: f64,
    b: f64,
    xtol: f64,
    max_iter: usize,
) -> Option<f64> {
    let mut a = a;
    let mut b = b;
    let mut fa = f(a);
    let mut fb = f(b);

    if fa == 0.0 {
        return Some(a);
    }
    if fb == 0.0 {
        return Some(b);
    }
    if fa * fb > 0.0 {
        return None;
    }

    let mut c = a;
    let mut fc = fa;
    let mut d = b - a;
    let mut e = d;
    let eps = f64::EPSILON;

    for _ in 0..max_iter {
        if fb == 0.0 {
            return Some(b);
        }

        if fb * fc > 0.0 {
            c = a;
            fc = fa;
            d = b - a;
            e = d;
        }

        if fc.abs() < fb.abs() {
            a = b;
            b = c;
            c = a;
            fa = fb;
            fb = fc;
            fc = fa;
        }

        let tol = 2.0 * eps * b.abs() + 0.5 * xtol;
        let m = 0.5 * (c - b);

        if m.abs() <= tol {
            return Some(b);
        }

        if e.abs() >= tol && fa.abs() > fb.abs() {
            // Attempt interpolation
            let s = fb / fa;
            let (mut p, mut q) = if a == c {
                // Secant step
                (2.0 * m * s, 1.0 - s)
            } else {
                // Inverse-quadratic interpolation
                let q_ = fa / fc;
                let r = fb / fc;
                (
                    s * (2.0 * m * q_ * (q_ - r) - (b - a) * (r - 1.0)),
                    (q_ - 1.0) * (r - 1.0) * (s - 1.0),
                )
            };

            // Ensure p is positive (mirrors Python: if p > 0: q = -q; else: p = -p)
            if p > 0.0 {
                q = -q;
            } else {
                p = -p;
            }

            if (2.0 * p) < (3.0 * m * q - (tol * q).abs()).min((e * q).abs()) {
                e = d;
                d = p / q;
            } else {
                d = m;
                e = m;
            }
        } else {
            d = m;
            e = m;
        }

        a = b;
        fa = fb;
        if d.abs() > tol {
            b += d;
        } else {
            b += if m > 0.0 { tol } else { -tol };
        }
        fb = f(b);
    }

    // One final convergence check (mirrors hiten's post-loop check)
    let tol = 2.0 * eps * b.abs() + 0.5 * xtol;
    let m = 0.5 * (c - b);
    if m.abs() <= tol || fb == 0.0 {
        Some(b)
    } else {
        None
    }
}
