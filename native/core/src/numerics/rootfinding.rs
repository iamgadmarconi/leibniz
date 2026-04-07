// Scalar root-finding and bounded-optimisation utilities shared across algorithms.
//
// Provides bracket expansion, Amsterdam (IQI + bisection), Brent's method,
// Newton's method, and golden-section search for scalar functions.  These are
// higher-level solvers for use by the corrector, Poincaré-map, libration-point,
// and coverage algorithms.  They are *not* the integrator-coupled bisection
// helpers that live in `events/`; those refine crossing times within a
// dense-output step loop.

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
// Amsterdam method (IQI + bisection) — infallible and fallible variants
// ---------------------------------------------------------------------------
//
// Inverse quadratic interpolation plus bisection, translated from PaGMO's
// ZeroFinder.h. Returns the root in the bracket [a, b] or None if the bracket
// is invalid (same sign at both ends) or the iteration limit is exceeded.

/// Amsterdam-style bracketed scalar root solver — **fallible** closure variant.
pub fn amsterdam_try<E>(
    f: &mut impl FnMut(f64) -> Result<f64, E>,
    a: f64,
    b: f64,
    xtol: f64,
    max_iter: usize,
) -> Result<Option<f64>, E> {
    let mut a = a;
    let mut c = b;
    let mut fa = f(a)?;
    let mut fc = f(c)?;

    if fa == 0.0 {
        return Ok(Some(a));
    }
    if fc == 0.0 {
        return Ok(Some(c));
    }
    if fa * fc > 0.0 {
        return Ok(None);
    }

    if a > c {
        std::mem::swap(&mut a, &mut c);
        std::mem::swap(&mut fa, &mut fc);
    }

    let mut b = 0.5 * (a + c);

    if fa > 0.0 {
        for _ in 0..max_iter {
            if (c - a) < xtol {
                return Ok(Some(0.5 * (a + c)));
            }
            let fb = f(b)?;
            if (c - a) < xtol {
                return Ok(Some(0.5 * (a + c)));
            }
            if (b - a) < xtol {
                if fb > 0.0 {
                    a = b;
                    fa = fb;
                    b = 0.5 * (a + c);
                    continue;
                } else {
                    return Ok(Some(b));
                }
            }
            if (c - b) < xtol {
                if fb < 0.0 {
                    c = b;
                    fc = fb;
                    b = 0.5 * (a + c);
                    continue;
                } else {
                    return Ok(Some(b));
                }
            }
            if (fa > fb) && (fb > fc) {
                let denom = (fc - fb) * (fa - fb) * (fa - fc);
                if denom != 0.0 {
                    let dab = a - b;
                    let dcb = c - b;
                    let delta = fb * (dab * fc * (fc - fb) - fa * dcb * (fa - fb)) / denom;
                    if delta > dab && delta < dcb {
                        if fb > 0.0 {
                            a = b;
                            fa = fb;
                        } else if fb < 0.0 {
                            c = b;
                            fc = fb;
                        } else {
                            return Ok(Some(b));
                        }
                        b += delta;
                        continue;
                    }
                }
            }
            if fb > 0.0 {
                a = b;
                fa = fb;
            } else {
                c = b;
                fc = fb;
            }
            b = 0.5 * (a + c);
        }
    } else {
        for _ in 0..max_iter {
            if (c - a) < xtol {
                return Ok(Some(0.5 * (a + c)));
            }
            let fb = f(b)?;
            if (b - a) < xtol {
                if fb < 0.0 {
                    a = b;
                    fa = fb;
                    b = 0.5 * (a + c);
                    continue;
                } else {
                    return Ok(Some(b));
                }
            }
            if (c - b) < xtol {
                if fb > 0.0 {
                    c = b;
                    fc = fb;
                    b = 0.5 * (a + c);
                    continue;
                } else {
                    return Ok(Some(b));
                }
            }
            if (fa < fb) && (fb < fc) {
                let denom = (fc - fb) * (fa - fb) * (fa - fc);
                if denom != 0.0 {
                    let dab = a - b;
                    let dcb = c - b;
                    let delta = fb * (dab * fc * (fc - fb) - fa * dcb * (fa - fb)) / denom;
                    if delta > dab && delta < dcb {
                        if fb < 0.0 {
                            a = b;
                            fa = fb;
                        } else if fb > 0.0 {
                            c = b;
                            fc = fb;
                        } else {
                            return Ok(Some(b));
                        }
                        b += delta;
                        continue;
                    }
                }
            }
            if fb < 0.0 {
                a = b;
                fa = fb;
            } else {
                c = b;
                fc = fb;
            }
            b = 0.5 * (a + c);
        }
    }

    Ok(None)
}

/// Amsterdam-style bracketed scalar root solver (inverse quadratic interpolation + bisection).
///
/// Returns the root as `Some(x)` if convergence is achieved within `max_iter`
/// iterations, or `None` if `f(a)` and `f(b)` have the same sign (invalid
/// bracket) or the iteration limit is exceeded.
///
/// Thin wrapper around [`amsterdam_try`] for infallible closures.
pub fn amsterdam(
    f: &mut impl FnMut(f64) -> f64,
    a: f64,
    b: f64,
    xtol: f64,
    max_iter: usize,
) -> Option<f64> {
    amsterdam_try(
        &mut |x| Ok::<f64, std::convert::Infallible>(f(x)),
        a,
        b,
        xtol,
        max_iter,
    )
    .expect("BUG: infallible closure returned Err")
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
    Ok(if m.abs() <= tol || fb == 0.0 {
        Some(b)
    } else {
        None
    })
}

/// Brent-style bracketed scalar root solver.
///
/// Blends bisection, secant, and inverse-quadratic interpolation while
/// preserving the bracket `[a, b]`.  Returns the root as `Some(x)` if
/// convergence is achieved within `max_iter` iterations, or `None` if
/// `f(a)` and `f(b)` have the same sign (invalid bracket) or the iteration
/// limit is exceeded without convergence.
///
/// Thin wrapper around [`brent_try`] for infallible closures.
pub fn brent(
    f: &mut impl FnMut(f64) -> f64,
    a: f64,
    b: f64,
    xtol: f64,
    max_iter: usize,
) -> Option<f64> {
    brent_try(
        &mut |x| Ok::<f64, std::convert::Infallible>(f(x)),
        a,
        b,
        xtol,
        max_iter,
    )
    .expect("BUG: infallible closure returned Err")
}

// ---------------------------------------------------------------------------
// Newton's method — unbounded scalar root-finding with analytical derivative
// ---------------------------------------------------------------------------

/// Scalar Newton–Raphson root solver — **fallible** closure variant.
///
/// Same algorithm as [`newton`] but both closures may return `Err(E)`, which
/// is propagated immediately.
pub fn newton_try<E>(
    f: &mut impl FnMut(f64) -> Result<f64, E>,
    df: &mut impl FnMut(f64) -> Result<f64, E>,
    x0: f64,
    xtol: f64,
    max_iter: usize,
) -> Result<Option<f64>, E> {
    let mut x = x0;
    for _ in 0..max_iter {
        let dfx = df(x)?;
        if dfx.abs() < 1e-30 {
            return Ok(None);
        }
        let delta = f(x)? / dfx;
        x -= delta;
        if delta.abs() < xtol {
            return Ok(Some(x));
        }
    }
    Ok(None)
}

/// Scalar Newton–Raphson root solver with an analytical derivative.
///
/// Iterates `x ← x − f(x)/f′(x)` from `x0` until `|f(x)/f′(x)| < xtol` or
/// `max_iter` iterations are exhausted.  Returns `Some(x)` on convergence,
/// `None` if `f′` vanishes or the iteration limit is reached.
///
/// Prefer bracketed solvers ([`brent`], [`amsterdam`]) when the derivative is
/// unavailable or convergence is uncertain.  Newton is the right choice when
/// the derivative is cheap, the function is well-conditioned, and quadratic
/// convergence matters (e.g. hot-path Kepler equation solving).
///
/// Thin wrapper around [`newton_try`] for infallible closures.
pub fn newton(
    f: &mut impl FnMut(f64) -> f64,
    df: &mut impl FnMut(f64) -> f64,
    x0: f64,
    xtol: f64,
    max_iter: usize,
) -> Option<f64> {
    newton_try(
        &mut |x| Ok::<f64, std::convert::Infallible>(f(x)),
        &mut |x| Ok::<f64, std::convert::Infallible>(df(x)),
        x0,
        xtol,
        max_iter,
    )
    .expect("BUG: infallible closure returned Err")
}

// ---------------------------------------------------------------------------
// Golden section search — bounded scalar maximisation
// ---------------------------------------------------------------------------

/// Find the argument that maximises `f` on `[a, b]` using golden section search.
///
/// Returns the `x` value at which `f(x)` is maximal, assuming `f` is unimodal
/// on the interval.  Convergence is guaranteed within `max_iter` iterations to
/// a bracket width of `tol`.
///
/// To **minimise** a function, pass `|x| -f(x)`.
pub fn golden_section_max(
    f: &mut impl FnMut(f64) -> f64,
    mut a: f64,
    mut b: f64,
    tol: f64,
    max_iter: usize,
) -> f64 {
    const PHI_INV: f64 = 0.618_033_988_749_895; // 1 / φ

    let mut x1 = b - PHI_INV * (b - a);
    let mut x2 = a + PHI_INV * (b - a);
    let mut f1 = f(x1);
    let mut f2 = f(x2);

    for _ in 0..max_iter {
        if (b - a).abs() < tol {
            break;
        }
        if f1 < f2 {
            a = x1;
            x1 = x2;
            f1 = f2;
            x2 = a + PHI_INV * (b - a);
            f2 = f(x2);
        } else {
            b = x2;
            x2 = x1;
            f2 = f1;
            x1 = b - PHI_INV * (b - a);
            f1 = f(x1);
        }
    }

    0.5 * (a + b)
}
