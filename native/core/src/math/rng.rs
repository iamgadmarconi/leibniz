//! Deterministic seeded RNG for ADCS sensor noise.
//!
//! This generator is deterministic and portable: seed whitening uses
//! splitmix64 and substream naming uses FNV-1a over UTF-8 bytes, so no
//! platform- or release-dependent hashing is involved anywhere. The output
//! streams are part of the public contract and are bit-frozen by the
//! regression tests in this module — any change to the constants or draw
//! order below is a breaking change to replay determinism.
//!
//! Independent from the bit-frozen optimization RNG in
//! `crate::math::optimization::rng` — that xorshift64 generator is a separate
//! frozen instance and must never be merged with this one. This module is a
//! new, separate home: a single master seed fans out into named per-sensor
//! substreams (splitmix64 of the master seed mixed with an FNV-1a hash of the
//! substream name), making replays bit-identical for a given seed.

/// One splitmix64 step: mixes `x` into a well-distributed 64-bit output.
pub fn splitmix64(x: u64) -> u64 {
    let mut z = x.wrapping_add(0x9E37_79B9_7F4A_7C15);
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^ (z >> 31)
}

/// FNV-1a 64-bit hash of `name` (used to derive named substream seeds).
///
/// Implemented directly over the UTF-8 bytes so the hash is stable across
/// Rust releases and platforms (unlike `std::hash::DefaultHasher`).
pub fn fnv1a64(name: &str) -> u64 {
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    for &b in name.as_bytes() {
        h ^= b as u64;
        h = h.wrapping_mul(0x0000_0100_0000_01B3);
    }
    h
}

/// Deterministic RNG with uniform and Gaussian sampling.
#[derive(Debug, Clone)]
pub struct SeededRng {
    state: u64,
    cached_gaussian: Option<f64>,
}

impl SeededRng {
    /// Create an RNG from an explicit seed.
    ///
    /// The seed is whitened with [`splitmix64`], so nearby seeds (e.g. 0
    /// and 1) produce unrelated streams; the zero check keeps the xorshift
    /// state well-defined (xorshift64 has 0 as a fixed point).
    pub fn new(seed: u64) -> Self {
        let mut state = splitmix64(seed);
        if state == 0 {
            state = 0x9E37_79B9_7F4A_7C15;
        }
        Self {
            state,
            cached_gaussian: None,
        }
    }

    /// Derive a named, independent substream from a master seed.
    ///
    /// This is the per-sensor substream derivation used from M5 on: each
    /// sensor gets `SeededRng::substream(master_seed, "<sensor name>")`, so a
    /// single master seed yields bit-reproducible yet decorrelated noise
    /// streams per sensor.
    pub fn substream(master_seed: u64, name: &str) -> Self {
        SeededRng::new(master_seed ^ fnv1a64(name))
    }

    /// Next raw 64-bit output (xorshift64 step).
    pub fn next_u64(&mut self) -> u64 {
        let mut x = self.state;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        self.state = x;
        x
    }

    /// Uniform sample in [0, 1).
    pub fn uniform(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 / (1u64 << 53) as f64
    }

    /// Uniform sample in [lo, hi).
    pub fn uniform_range(&mut self, lo: f64, hi: f64) -> f64 {
        lo + self.uniform() * (hi - lo)
    }

    /// Standard normal sample (mean 0, sigma 1).
    ///
    /// Box–Muller with pair caching; the draw order is frozen: a fresh pair
    /// consumes exactly two uniforms, returns `r*cos(theta)` and caches
    /// `r*sin(theta)` for the next call. `u1 = 1 - uniform()` lies in (0, 1],
    /// avoiding `ln(0)`.
    pub fn gaussian(&mut self) -> f64 {
        if let Some(cached) = self.cached_gaussian.take() {
            return cached;
        }
        let u1 = 1.0 - self.uniform();
        let u2 = self.uniform();
        let r = (-2.0 * u1.ln()).sqrt();
        let theta = 2.0 * std::f64::consts::PI * u2;
        self.cached_gaussian = Some(r * theta.sin());
        r * theta.cos()
    }

    /// Normal sample with standard deviation `sigma`.
    pub fn gaussian_scaled(&mut self, sigma: f64) -> f64 {
        sigma * self.gaussian()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// First 8 xorshift64 outputs for `SeededRng::new(42)`, bit-frozen.
    const STREAM_SEED_42: [u64; 8] = [
        0xFB4D_394F_8EAD_BD08,
        0x5ECA_1BF6_459A_A472,
        0x6848_8C8E_0042_CDBA,
        0x8514_5493_9804_66A1,
        0x5821_4E2F_FEA1_E62C,
        0x8037_1359_6820_AEE0,
        0x6EDB_082F_687D_57BD,
        0xBE14_5EF5_47AB_E252,
    ];

    /// First 8 xorshift64 outputs for `SeededRng::new(0)`, bit-frozen
    /// (exercises the splitmix64 whitening of the zero seed).
    const STREAM_SEED_0: [u64; 8] = [
        0x6661_260E_8CC5_7DF4,
        0x2ED7_A803_1B23_0A0F,
        0x1383_0DDD_EB20_2FDB,
        0xF16D_FBD5_6F8E_F944,
        0xBF9A_8B06_92AB_35B6,
        0xB4E5_0A0A_CF4F_CE5D,
        0x2306_FA96_3DEB_6681,
        0xD70E_9A63_6781_300C,
    ];

    /// `f64::to_bits()` of the first 6 `gaussian()` draws for seed 7,
    /// bit-frozen (this IS the replay invariant, tolerance 0).
    const GAUSSIAN_BITS_SEED_7: [u64; 6] = [
        0xBFC7_6164_0724_CF33,
        0xBFD9_D0A4_064D_59BC,
        0xBFE3_CA3C_1DFB_68D4,
        0xBFF1_3A0D_4E26_1809,
        0x3FE5_5C0B_0B1E_E5C7,
        0xBFD6_B64D_F844_A386,
    ];

    #[test]
    fn stream_seed_42_matches_frozen_regression_values() {
        let mut rng = SeededRng::new(42);
        for (i, &expected) in STREAM_SEED_42.iter().enumerate() {
            assert_eq!(rng.next_u64(), expected, "seed 42 draw {i} diverged");
        }
    }

    #[test]
    fn stream_seed_0_is_whitened_well_defined_and_distinct_from_seed_42() {
        let mut rng = SeededRng::new(0);
        for (i, &expected) in STREAM_SEED_0.iter().enumerate() {
            let value = rng.next_u64();
            assert_eq!(value, expected, "seed 0 draw {i} diverged");
            assert_ne!(value, 0, "seed 0 draw {i} must be nonzero");
        }
        assert_ne!(
            STREAM_SEED_0, STREAM_SEED_42,
            "seed 0 stream must differ from seed 42 stream"
        );
    }

    #[test]
    fn gaussian_seed_7_matches_frozen_bit_patterns() {
        let mut rng = SeededRng::new(7);
        for (i, &expected_bits) in GAUSSIAN_BITS_SEED_7.iter().enumerate() {
            assert_eq!(
                rng.gaussian().to_bits(),
                expected_bits,
                "seed 7 gaussian draw {i} diverged bitwise"
            );
        }
    }

    #[test]
    fn substreams_are_deterministic_and_decorrelated() {
        let mut gyro_a = SeededRng::substream(123, "gyro");
        let mut gyro_b = SeededRng::substream(123, "gyro");
        for i in 0..100 {
            assert_eq!(
                gyro_a.next_u64(),
                gyro_b.next_u64(),
                "identical substreams diverged at draw {i}"
            );
        }

        let mut gyro = SeededRng::substream(123, "gyro");
        let mut star_tracker = SeededRng::substream(123, "star_tracker");
        let differs_by_name = (0..4).any(|_| gyro.next_u64() != star_tracker.next_u64());
        assert!(
            differs_by_name,
            "differently named substreams must differ within the first 4 draws"
        );

        let mut gyro_123 = SeededRng::substream(123, "gyro");
        let mut gyro_124 = SeededRng::substream(124, "gyro");
        let differs_by_seed = (0..4).any(|_| gyro_123.next_u64() != gyro_124.next_u64());
        assert!(
            differs_by_seed,
            "same-named substreams of different master seeds must differ"
        );
    }

    #[test]
    fn fnv1a64_matches_published_test_vectors() {
        assert_eq!(fnv1a64(""), 0xcbf2_9ce4_8422_2325);
        assert_eq!(fnv1a64("a"), 0xaf63_dc4c_8601_ec8c);
    }

    #[test]
    fn fixed_seed_statistics_are_sane() {
        const N: usize = 200_000;

        let mut rng = SeededRng::new(2024);
        let mut sum = 0.0;
        let mut sum_sq = 0.0;
        for _ in 0..N {
            let g = rng.gaussian();
            sum += g;
            sum_sq += g * g;
        }
        let mean = sum / N as f64;
        let variance = sum_sq / N as f64 - mean * mean;
        let stddev = variance.sqrt();
        assert!(mean.abs() < 0.01, "gaussian mean {mean} out of tolerance");
        assert!(
            (stddev - 1.0).abs() < 0.01,
            "gaussian stddev {stddev} out of tolerance"
        );

        let mut rng = SeededRng::new(2024);
        let mut sum = 0.0;
        for _ in 0..N {
            let u = rng.uniform();
            assert!((0.0..1.0).contains(&u), "uniform sample {u} outside [0, 1)");
            sum += u;
        }
        let mean = sum / N as f64;
        assert!(
            (mean - 0.5).abs() < 0.005,
            "uniform mean {mean} out of tolerance"
        );
    }

    #[test]
    fn gaussian_pair_caching_consumes_two_uniforms_per_pair() {
        // Two gaussians consume exactly two uniforms (one Box-Muller pair);
        // the third starts a new pair and consumes two more. So after 3
        // gaussian() calls the underlying stream has advanced by exactly 4
        // uniforms.
        let mut via_gaussian = SeededRng::new(5);
        for _ in 0..3 {
            via_gaussian.gaussian();
        }

        let mut via_uniform = SeededRng::new(5);
        for _ in 0..4 {
            via_uniform.uniform();
        }

        assert_eq!(
            via_gaussian.next_u64(),
            via_uniform.next_u64(),
            "3 gaussians must consume exactly 4 uniforms from the stream"
        );
    }

    #[test]
    fn gaussian_scaled_multiplies_by_sigma() {
        let mut scaled = SeededRng::new(9);
        let mut unscaled = SeededRng::new(9);
        for _ in 0..8 {
            let expected = 2.5 * unscaled.gaussian();
            assert_eq!(scaled.gaussian_scaled(2.5).to_bits(), expected.to_bits());
        }
    }

    #[test]
    fn uniform_range_maps_endpoints() {
        let mut ranged = SeededRng::new(11);
        let mut base = SeededRng::new(11);
        for _ in 0..8 {
            let u = base.uniform();
            let x = ranged.uniform_range(-3.0, 5.0);
            assert_eq!(x.to_bits(), (-3.0 + u * 8.0).to_bits());
            assert!((-3.0..5.0).contains(&x));
        }
    }
}
