/// Small, dependency-free xorshift64 PRNG shared by the optimization solvers.
///
/// Kept in one place so the DE and MBH solvers do not each carry a private
/// copy. Each caller supplies its own non-zero fallback seed via
/// [`Rng::new_with_default`] so that the exact stream for `seed == 0` is
/// preserved per algorithm (the two solvers historically used different
/// default constants and must stay bit-for-bit reproducible).
pub struct Rng {
    state: u64,
}

impl Rng {
    /// Create an RNG from `seed`, falling back to `default_seed` when
    /// `seed == 0`. `default_seed` must be non-zero for the xorshift stream to
    /// be well-behaved.
    pub fn new_with_default(seed: u64, default_seed: u64) -> Self {
        Self {
            state: if seed == 0 { default_seed } else { seed },
        }
    }

    pub fn next_u64(&mut self) -> u64 {
        let mut x = self.state;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        self.state = x;
        x
    }

    /// Uniform f64 in [0, 1).
    pub fn uniform(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 / (1u64 << 53) as f64
    }

    /// Uniform f64 in [lo, hi).
    pub fn uniform_range(&mut self, lo: f64, hi: f64) -> f64 {
        lo + self.uniform() * (hi - lo)
    }

    /// Random usize in [0, n).
    pub fn index(&mut self, n: usize) -> usize {
        (self.next_u64() % n as u64) as usize
    }
}
