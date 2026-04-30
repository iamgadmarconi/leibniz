use std::sync::OnceLock;

pub const RP_MISSING_DENSITY: f64 = 9.999e-38;

pub const PI: f64 = 3.1415926535897932384626433832795_f64;
pub const DEG2RAD: f64 = PI / 180.0;
pub const DOY2RAD: f64 = 2.0 * PI / 365.0;
pub const LST2RAD: f64 = PI / 12.0;
pub const TANH1: f64 = 0.7615941559557649;

pub const KB: f64 = 1.380649e-23;
pub const NA: f64 = 6.02214076e23;
pub const G0: f64 = 9.80665;

pub const NSPEC: usize = 11;
pub const ND: usize = 27;
pub const P: usize = 4;
pub const NL: usize = ND - P;
pub const NLS: usize = 9;
pub const BWALT: f64 = 122.5;
pub const ZETA_F: f64 = 70.0;
pub const ZETA_B: f64 = BWALT;
pub const ZETA_A: f64 = 85.0;
pub const ZETA_GAMMA: f64 = 100.0;
pub const H_GAMMA: f64 = 1.0 / 30.0;

pub const NDO1: usize = 13;
pub const NSPLO1: usize = NDO1 - 5;
pub const NDNO: usize = 13;
pub const NSPLNO: usize = NDNO - 5;

pub const IZFMX: usize = 13;
pub const IZFX: usize = 14;
pub const IZAX: usize = 17;
pub const ITEX: usize = NL;
pub const ITGB0: usize = NL - 1;
pub const ITB0: usize = NL - 2;

pub const MAXNBF: usize = 512;
pub const MAXN: usize = 6;
pub const MAXL: usize = 3;
pub const MAXM: usize = 2;
pub const MAXS: usize = 2;
pub const AMAXN: usize = 6;
pub const AMAXS: usize = 2;
pub const TMAXL: usize = 3;
pub const TMAXN: usize = 6;
pub const TMAXS: usize = 2;
pub const PMAXM: usize = 2;
pub const PMAXN: usize = 6;
pub const PMAXS: usize = 2;
pub const NSFX: usize = 5;
pub const NSFXMOD: usize = 5;
pub const NMAG: usize = 54;
pub const NUT: usize = 12;

pub const CTIMEIND: usize = 0;
pub const CINTANN: usize = CTIMEIND + (AMAXN + 1);
pub const CTIDE: usize = CINTANN + ((AMAXN + 1) * 2 * AMAXS);
pub const CSPW: usize = CTIDE + (4 * TMAXS + 2) * (TMAXL * (TMAXN + 1) - (TMAXL * (TMAXL + 1)) / 2);
pub const CSFX: usize = CSPW + (4 * PMAXS + 2) * (PMAXM * (PMAXN + 1) - (PMAXM * (PMAXM + 1)) / 2);
pub const CEXTRA: usize = CSFX + NSFX;
pub const MBF: usize = 383;
pub const CNONLIN: usize = MBF + 1;
pub const CSFXMOD: usize = CNONLIN;
pub const CMAG: usize = CSFXMOD + NSFXMOD;
pub const CUT: usize = CMAG + NMAG;

pub const SPECMASS: [f64; NSPEC] = [
    0.0,
    0.0,
    28.0134 / (1.0e3 * NA),
    31.9988 / (1.0e3 * NA),
    (31.9988 / 2.0) / (1.0e3 * NA),
    4.0 / (1.0e3 * NA),
    1.0 / (1.0e3 * NA),
    39.948 / (1.0e3 * NA),
    (28.0134 / 2.0) / (1.0e3 * NA),
    (31.9988 / 2.0) / (1.0e3 * NA),
    ((28.0134 + 31.9988) / 2.0) / (1.0e3 * NA),
];

pub const MBAR: f64 = 28.96546 / (1.0e3 * NA);
pub const LNP0: f64 = 11.515614;
pub const G0_DIV_KB: f64 = G0 / KB * 1.0e3;
pub const MBAR_G0_DIV_KB: f64 = MBAR * G0 / KB * 1.0e3;

pub const NODES_TN: [f64; ND + 3] = [
    -15.0, -10.0, -5.0, 0.0, 5.0, 10.0, 15.0, 20.0, 25.0, 30.0, 35.0, 40.0, 45.0, 50.0, 55.0, 60.0,
    65.0, 70.0, 75.0, 80.0, 85.0, 92.5, 102.5, 112.5, 122.5, 132.5, 142.5, 152.5, 162.5, 172.5,
];

pub const NODES_O1: [f64; NDO1 + 1] = [
    35.0, 40.0, 45.0, 50.0, 55.0, 60.0, 65.0, 70.0, 75.0, 80.0, 85.0, 92.5, 102.5, 112.5,
];

pub const NODES_NO: [f64; NDNO + 1] = [
    47.5, 55.0, 62.5, 70.0, 77.5, 85.0, 92.5, 100.0, 107.5, 115.0, 122.5, 130.0, 137.5, 145.0,
];

pub const ZETA_REF_O1: f64 = ZETA_A;
pub const ZETA_REF_NO: f64 = ZETA_B;
pub const ZETA_REF_OA: f64 = ZETA_B;
pub const T_OA: f64 = 4000.0;
pub const H_OA: f64 = (KB * T_OA) / ((16.0 / (1.0e3 * NA)) * G0) * 1.0e-3;

pub const C2TN: [[f64; 3]; 3] = [
    [1.0, 1.0, 1.0],
    [-10.0, 0.0, 10.0],
    [33.333333333333336, -16.666666666666668, 33.333333333333336],
];

pub const C1O1: [[f64; 2]; 2] = [
    [1.75, -1.624999900076852],
    [-2.916666573405061, 21.458332647194382],
];
pub const C1O1_ADJ: [f64; 2] = [0.257142857142857, -0.102857142686844];

pub const C1NO: [[f64; 2]; 2] = [[1.5, 0.0], [-3.75, 15.0]];
pub const C1NO_ADJ: [f64; 2] = [0.166666666666667, -0.066666666666667];

pub const GWHT: [f64; 4] = [5.0 / 24.0, 55.0 / 24.0, 55.0 / 24.0, 5.0 / 24.0];

pub const S5_ZETA_B: [f64; 4] = [
    0.041666666666667,
    0.458333333333333,
    0.458333333333333,
    0.041666666666667,
];
pub const S6_ZETA_B: [f64; 5] = [
    0.008771929824561,
    0.216228070175439,
    0.55,
    0.216666666666667,
    0.008333333333333,
];
pub const WGHT_AX_DZ: [f64; 3] = [-0.102857142857, 0.0495238095238, 0.053333333333];
pub const S4_ZETA_A: [f64; 3] = [0.257142857142857, 0.653968253968254, 0.088888888888889];
pub const S5_ZETA_A: [f64; 4] = [
    0.085714285714286,
    0.587590187590188,
    0.313020313020313,
    0.013675213675214,
];
pub const S6_ZETA_A: [f64; 5] = [
    0.023376623376623,
    0.378732378732379,
    0.500743700743701,
    0.095538448479625,
    0.001608848667672,
];
pub const S4_ZETA_F: [f64; 3] = [0.166666666666667, 0.666666666666667, 0.166666666666667];
pub const S5_ZETA_F: [f64; 4] = [
    0.041666666666667,
    0.458333333333333,
    0.458333333333333,
    0.041666666666667,
];
pub const S5_ZETA_0: [f64; 3] = [0.458333333333333, 0.458333333333333, 0.041666666666667];

pub fn lnvmr() -> &'static [f64; NSPEC] {
    static LNVMR: OnceLock<[f64; NSPEC]> = OnceLock::new();
    LNVMR.get_or_init(|| {
        [
            0.0,
            0.0,
            0.780848_f64.ln(),
            0.209390_f64.ln(),
            1.0_f64.ln(),
            0.0000052_f64.ln(),
            1.0_f64.ln(),
            0.009332_f64.ln(),
            1.0_f64.ln(),
            1.0_f64.ln(),
            1.0_f64.ln(),
        ]
    })
}

pub fn wbeta() -> &'static [f64; NL + 1] {
    static WBETA: OnceLock<[f64; NL + 1]> = OnceLock::new();
    WBETA.get_or_init(|| {
        let mut out = [0.0_f64; NL + 1];
        let mut j = 0;
        while j <= NL {
            out[j] = (NODES_TN[j + 4] - NODES_TN[j]) / 4.0;
            j += 1;
        }
        out
    })
}

pub fn wgamma() -> &'static [f64; NL + 1] {
    static WGAMMA: OnceLock<[f64; NL + 1]> = OnceLock::new();
    WGAMMA.get_or_init(|| {
        let mut out = [0.0_f64; NL + 1];
        let mut j = 0;
        while j <= NL {
            out[j] = (NODES_TN[j + 5] - NODES_TN[j]) / 5.0;
            j += 1;
        }
        out
    })
}
