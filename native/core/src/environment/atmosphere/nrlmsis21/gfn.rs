use crate::environment::atmosphere::nrlmsis21::{
    constants::{
        AMAXN, AMAXS, CMAG, CSFX, CSFXMOD, CUT, DEG2RAD, DOY2RAD, LST2RAD, MAXN, MAXNBF, MBF, NMAG,
        NSFX, NSFXMOD, NUT, PMAXM, PMAXN, PMAXS, TMAXL, TMAXN, TMAXS,
    },
    params::BasisSubset,
    state::MsisState,
};

#[derive(Clone)]
pub struct GfnCache {
    pub plg: [[f64; MAXN + 1]; MAXN + 1],
    pub cdoy: [f64; 2],
    pub sdoy: [f64; 2],
    pub clst: [f64; 3],
    pub slst: [f64; 3],
    pub clon: [f64; 2],
    pub slon: [f64; 2],
    pub sfluxavg_ref: f64,
    pub sfluxavg_quad_cutoff: f64,
    pub last_lat: f64,
    pub last_doy: f64,
    pub last_lst: f64,
    pub last_lon: f64,
}

impl Default for GfnCache {
    fn default() -> Self {
        Self::new()
    }
}

impl GfnCache {
    pub fn new() -> Self {
        Self {
            plg: [[0.0; MAXN + 1]; MAXN + 1],
            cdoy: [0.0; 2],
            sdoy: [0.0; 2],
            clst: [0.0; 3],
            slst: [0.0; 3],
            clon: [0.0; 2],
            slon: [0.0; 2],
            sfluxavg_ref: 150.0,
            sfluxavg_quad_cutoff: 150.0,
            last_lat: -999.9,
            last_doy: -999.9,
            last_lst: -999.9,
            last_lon: -999.9,
        }
    }
}

pub fn globe(
    state: &MsisState,
    cache: &mut GfnCache,
    doy: f64,
    utsec: f64,
    lat: f64,
    lon: f64,
    sfluxavg: f64,
    sflux: f64,
    ap: &[f64; 7],
    bf: &mut [f64; MAXNBF],
) {
    if lat != cache.last_lat {
        let clat = (lat * DEG2RAD).sin();
        let slat = (lat * DEG2RAD).cos();
        let clat2 = clat * clat;
        let clat4 = clat2 * clat2;
        let slat2 = slat * slat;

        cache.plg[0][0] = 1.0;
        cache.plg[1][0] = clat;
        cache.plg[2][0] = 0.5 * (3.0 * clat2 - 1.0);
        cache.plg[3][0] = 0.5 * (5.0 * clat * clat2 - 3.0 * clat);
        cache.plg[4][0] = (35.0 * clat4 - 30.0 * clat2 + 3.0) / 8.0;
        cache.plg[5][0] = (63.0 * clat2 * clat2 * clat - 70.0 * clat2 * clat + 15.0 * clat) / 8.0;
        cache.plg[6][0] = (11.0 * clat * cache.plg[5][0] - 5.0 * cache.plg[4][0]) / 6.0;

        cache.plg[1][1] = slat;
        cache.plg[2][1] = 3.0 * clat * slat;
        cache.plg[3][1] = 1.5 * (5.0 * clat2 - 1.0) * slat;
        cache.plg[4][1] = 2.5 * (7.0 * clat2 * clat - 3.0 * clat) * slat;
        cache.plg[5][1] = 1.875 * (21.0 * clat4 - 14.0 * clat2 + 1.0) * slat;
        cache.plg[6][1] = (11.0 * clat * cache.plg[5][1] - 6.0 * cache.plg[4][1]) / 5.0;

        cache.plg[2][2] = 3.0 * slat2;
        cache.plg[3][2] = 15.0 * slat2 * clat;
        cache.plg[4][2] = 7.5 * (7.0 * clat2 - 1.0) * slat2;
        cache.plg[5][2] = 3.0 * clat * cache.plg[4][2] - 2.0 * cache.plg[3][2];
        cache.plg[6][2] = (11.0 * clat * cache.plg[5][2] - 7.0 * cache.plg[4][2]) / 4.0;

        cache.plg[3][3] = 15.0 * slat2 * slat;
        cache.plg[4][3] = 105.0 * slat2 * slat * clat;
        cache.plg[5][3] = (9.0 * clat * cache.plg[4][3] - 7.0 * cache.plg[3][3]) / 2.0;
        cache.plg[6][3] = (11.0 * clat * cache.plg[5][3] - 8.0 * cache.plg[4][3]) / 3.0;

        cache.last_lat = lat;
    }

    if doy != cache.last_doy {
        cache.cdoy[0] = (DOY2RAD * doy).cos();
        cache.sdoy[0] = (DOY2RAD * doy).sin();
        cache.cdoy[1] = (DOY2RAD * doy * 2.0).cos();
        cache.sdoy[1] = (DOY2RAD * doy * 2.0).sin();
        cache.last_doy = doy;
    }

    let lst = (utsec / 3600.0 + lon / 15.0 + 24.0).rem_euclid(24.0);
    if lst != cache.last_lst {
        cache.clst[0] = (LST2RAD * lst).cos();
        cache.slst[0] = (LST2RAD * lst).sin();
        cache.clst[1] = (LST2RAD * lst * 2.0).cos();
        cache.slst[1] = (LST2RAD * lst * 2.0).sin();
        cache.clst[2] = (LST2RAD * lst * 3.0).cos();
        cache.slst[2] = (LST2RAD * lst * 3.0).sin();
        cache.last_lst = lst;
    }

    if lon != cache.last_lon {
        cache.clon[0] = (DEG2RAD * lon).cos();
        cache.slon[0] = (DEG2RAD * lon).sin();
        cache.clon[1] = (DEG2RAD * lon * 2.0).cos();
        cache.slon[1] = (DEG2RAD * lon * 2.0).sin();
        cache.last_lon = lon;
    }

    bf.fill(0.0);
    let mut c = crate::environment::atmosphere::nrlmsis21::constants::CTIMEIND;
    for n in 0..=AMAXN {
        bf[c] = cache.plg[n][0];
        c += 1;
    }

    if c != crate::environment::atmosphere::nrlmsis21::constants::CINTANN {
        panic!("problem with basis definitions");
    }
    for s in 1..=AMAXS {
        let cosdoy = cache.cdoy[s - 1];
        let sindoy = cache.sdoy[s - 1];
        for n in 0..=AMAXN {
            let pl = cache.plg[n][0];
            bf[c] = pl * cosdoy;
            bf[c + 1] = pl * sindoy;
            c += 2;
        }
    }

    if c != crate::environment::atmosphere::nrlmsis21::constants::CTIDE {
        panic!("problem with basis definitions");
    }
    for l in 1..=TMAXL {
        let coslst = cache.clst[l - 1];
        let sinlst = cache.slst[l - 1];
        for n in l..=TMAXN {
            let pl = cache.plg[n][l];
            bf[c] = pl * coslst;
            bf[c + 1] = pl * sinlst;
            c += 2;
        }
        for s in 1..=TMAXS {
            let cosdoy = cache.cdoy[s - 1];
            let sindoy = cache.sdoy[s - 1];
            for n in l..=TMAXN {
                let pl = cache.plg[n][l];
                bf[c] = pl * coslst * cosdoy;
                bf[c + 1] = pl * sinlst * cosdoy;
                bf[c + 2] = pl * coslst * sindoy;
                bf[c + 3] = pl * sinlst * sindoy;
                c += 4;
            }
        }
    }

    if c != crate::environment::atmosphere::nrlmsis21::constants::CSPW {
        panic!("problem with basis definitions");
    }
    for m in 1..=PMAXM {
        let coslon = cache.clon[m - 1];
        let sinlon = cache.slon[m - 1];
        for n in m..=PMAXN {
            let pl = cache.plg[n][m];
            bf[c] = pl * coslon;
            bf[c + 1] = pl * sinlon;
            c += 2;
        }
        for s in 1..=PMAXS {
            let cosdoy = cache.cdoy[s - 1];
            let sindoy = cache.sdoy[s - 1];
            for n in m..=PMAXN {
                let pl = cache.plg[n][m];
                bf[c] = pl * coslon * cosdoy;
                bf[c + 1] = pl * sinlon * cosdoy;
                bf[c + 2] = pl * coslon * sindoy;
                bf[c + 3] = pl * sinlon * sindoy;
                c += 4;
            }
        }
    }

    if c != crate::environment::atmosphere::nrlmsis21::constants::CSFX {
        panic!("problem with basis definitions");
    }
    let dfa = sfluxavg - cache.sfluxavg_ref;
    let df = sflux - sfluxavg;
    bf[c] = dfa;
    bf[c + 1] = dfa * dfa;
    bf[c + 2] = df;
    bf[c + 3] = df * df;
    bf[c + 4] = df * dfa;
    c += NSFX;

    if c != crate::environment::atmosphere::nrlmsis21::constants::CEXTRA {
        panic!("problem with basis definitions");
    }
    let sza = solzen(doy, lst, lat, lon);
    bf[c] = -0.5 * ((sza - 98.0) / 6.0).tanh();
    bf[c + 1] = -0.5 * ((sza - 101.5) / 20.0).tanh();
    bf[c + 2] = dfa * bf[c];
    bf[c + 3] = dfa * bf[c + 1];
    bf[c + 4] = dfa * cache.plg[2][0];
    bf[c + 5] = dfa * cache.plg[4][0];
    bf[c + 6] = dfa * cache.plg[0][0] * cache.cdoy[0];
    bf[c + 7] = dfa * cache.plg[0][0] * cache.sdoy[0];
    bf[c + 8] = dfa * cache.plg[0][0] * cache.cdoy[1];
    bf[c + 9] = dfa * cache.plg[0][0] * cache.sdoy[1];
    if sfluxavg <= cache.sfluxavg_quad_cutoff {
        bf[c + 10] = dfa * dfa;
    } else {
        bf[c + 10] = (cache.sfluxavg_quad_cutoff - cache.sfluxavg_ref)
            * (2.0 * dfa - (cache.sfluxavg_quad_cutoff - cache.sfluxavg_ref));
    }
    bf[c + 11] = bf[c + 10] * cache.plg[2][0];
    bf[c + 12] = bf[c + 10] * cache.plg[4][0];
    bf[c + 13] = df * cache.plg[2][0];
    bf[c + 14] = df * cache.plg[4][0];

    c = crate::environment::atmosphere::nrlmsis21::constants::CNONLIN;
    if c != crate::environment::atmosphere::nrlmsis21::constants::CSFXMOD {
        panic!("problem with basis definitions");
    }
    bf[c] = dfa;
    bf[c + 1] = dfa * dfa;
    bf[c + 2] = df;
    bf[c + 3] = df * df;
    bf[c + 4] = df * dfa;
    c += NSFXMOD;

    if c != CMAG {
        panic!("problem with basis set");
    }
    for i in 0..7 {
        bf[c + i] = ap[i] - 4.0;
    }
    bf[c + 8] = DOY2RAD * doy;
    bf[c + 9] = LST2RAD * lst;
    bf[c + 10] = DEG2RAD * lon;
    bf[c + 11] = LST2RAD * utsec / 3600.0;
    bf[c + 12] = lat.abs();
    c += 13;
    for m in 0..=1 {
        for n in 0..=AMAXN {
            bf[c] = cache.plg[n][m];
            c += 1;
        }
    }

    c = CUT;
    bf[c] = LST2RAD * utsec / 3600.0;
    bf[c + 1] = DOY2RAD * doy;
    bf[c + 2] = dfa;
    bf[c + 3] = DEG2RAD * lon;
    bf[c + 4] = cache.plg[1][0];
    bf[c + 5] = cache.plg[3][0];
    bf[c + 6] = cache.plg[5][0];
    bf[c + 7] = cache.plg[3][2];
    bf[c + 8] = cache.plg[5][2];

    for i in 0..=MBF {
        if !state.flags.swg[i] {
            bf[i] = 0.0;
        }
    }
}

pub fn solzen(ddd: f64, lst: f64, lat: f64, lon: f64) -> f64 {
    let p = [
        0.017203534,
        0.034407068,
        0.051610602,
        0.068814136,
        0.103221204,
    ];
    let _wlon = 360.0 - lon;
    let teqnx = ddd + 0.9369;
    let mut dec = 23.256 * (p[0] * (teqnx - 82.242)).sin()
        + 0.381 * (p[1] * (teqnx - 44.855)).sin()
        + 0.167 * (p[2] * (teqnx - 23.355)).sin()
        - 0.013 * (p[3] * (teqnx + 11.97)).sin()
        + 0.011 * (p[4] * (teqnx - 10.410)).sin()
        + 0.339137;
    dec *= DEG2RAD;

    let tf = teqnx - 0.5;
    let teqt = -7.38 * (p[0] * (tf - 4.0)).sin() - 9.87 * (p[1] * (tf + 9.0)).sin()
        + 0.27 * (p[2] * (tf - 53.0)).sin()
        - 0.2 * (p[3] * (tf - 17.0)).cos();
    let phi = (std::f64::consts::PI / 12.0) * (lst - 12.0) + teqt * DEG2RAD / 4.0;
    let rlat = lat * DEG2RAD;
    let mut cosx = rlat.sin() * dec.sin() + rlat.cos() * dec.cos() * phi.cos();
    if cosx.abs() > 1.0 {
        cosx = cosx.signum();
    }
    cosx.acos() / DEG2RAD
}

pub fn sfluxmod(
    state: &MsisState,
    iz: usize,
    gf: &[f64; MAXNBF],
    parmset: &BasisSubset,
    dffact: f64,
) -> f64 {
    let f1 = if state.flags.swg[CSFXMOD] {
        parmset.get(CSFXMOD, iz) * gf[CSFXMOD]
            + (parmset.get(CSFX + 2, iz) * gf[CSFXMOD + 2]
                + parmset.get(CSFX + 3, iz) * gf[CSFXMOD + 3])
                * dffact
    } else {
        0.0
    };
    let f2 = if state.flags.swg[CSFXMOD + 1] {
        parmset.get(CSFXMOD + 1, iz) * gf[CSFXMOD]
            + (parmset.get(CSFX + 2, iz) * gf[CSFXMOD + 2]
                + parmset.get(CSFX + 3, iz) * gf[CSFXMOD + 3])
                * dffact
    } else {
        0.0
    };
    let f3 = if state.flags.swg[CSFXMOD + 2] {
        parmset.get(CSFXMOD + 2, iz) * gf[CSFXMOD]
    } else {
        0.0
    };

    let mut sum = 0.0;
    for j in 0..=MBF {
        if state.flags.zsfx[j] {
            sum += parmset.get(j, iz) * gf[j] * f1;
            continue;
        }
        if state.flags.tsfx[j] {
            sum += parmset.get(j, iz) * gf[j] * f2;
            continue;
        }
        if state.flags.psfx[j] {
            sum += parmset.get(j, iz) * gf[j] * f3;
            continue;
        }
    }
    sum
}

fn g0fn(a: f64, k00r: f64, k00s: f64) -> f64 {
    a + (k00r - 1.0) * (a + ((-a * k00s).exp() - 1.0) / k00s)
}

fn plg01(flat: &[f64; 14], n: usize, m: usize) -> f64 {
    flat[m * (AMAXN + 1) + n]
}

pub fn geomag(state: &MsisState, p0: &[f64; NMAG], bf: &[f64; 13], plg_flat: &[f64; 14]) -> f64 {
    if !(state.flags.swg[CMAG] || state.flags.swg[CMAG + 1]) {
        return 0.0;
    }

    let mut p = *p0;
    let mut swg1 = [false; NMAG];
    for i in 0..NMAG {
        swg1[i] = state.flags.swg[CMAG + i];
    }

    if swg1[0] == swg1[1] {
        if p[1] == 0.0 {
            return 0.0;
        }
        for i in 2..=25 {
            if !swg1[i] {
                p[i] = 0.0;
            }
        }
        p[8] = p0[8];
        let del_a = g0fn(bf[0], p[0], p[1]);
        (p[2] * plg01(plg_flat, 0, 0)
            + p[3] * plg01(plg_flat, 2, 0)
            + p[4] * plg01(plg_flat, 4, 0)
            + (p[5] * plg01(plg_flat, 1, 0)
                + p[6] * plg01(plg_flat, 3, 0)
                + p[7] * plg01(plg_flat, 5, 0))
                * (bf[8] - p[8]).cos()
            + (p[9] * plg01(plg_flat, 1, 1)
                + p[10] * plg01(plg_flat, 3, 1)
                + p[11] * plg01(plg_flat, 5, 1))
                * (bf[9] - p[12]).cos()
            + (1.0 + p[13] * plg01(plg_flat, 1, 0))
                * (p[14] * plg01(plg_flat, 2, 1)
                    + p[15] * plg01(plg_flat, 4, 1)
                    + p[16] * plg01(plg_flat, 6, 1))
                * (bf[10] - p[17]).cos()
            + (p[18] * plg01(plg_flat, 1, 1)
                + p[19] * plg01(plg_flat, 3, 1)
                + p[20] * plg01(plg_flat, 5, 1))
                * (bf[10] - p[21]).cos()
                * (bf[8] - p[8]).cos()
            + (p[22] * plg01(plg_flat, 1, 0)
                + p[23] * plg01(plg_flat, 3, 0)
                + p[24] * plg01(plg_flat, 5, 0))
                * (bf[11] - p[25]).cos())
            * del_a
    } else {
        if p[28] == 0.0 {
            return 0.0;
        }
        for i in 30..NMAG {
            if !swg1[i] {
                p[i] = 0.0;
            }
        }
        p[36] = p0[36];
        let gbeta = p[28] / (1.0 + p[29] * (45.0 - bf[12]));
        let ex = (-10800.0 * gbeta).exp();
        let sumex = 1.0 + (1.0 - ex.powf(19.0)) * ex.powf(0.5) / (1.0 - ex);
        let mut g = [0.0_f64; 6];
        for i in 0..6 {
            g[i] = g0fn(bf[i], p[26], p[27]);
        }
        let del_a = (g[0]
            + (g[1] * ex
                + g[2] * ex * ex
                + g[3] * ex.powf(3.0)
                + (g[4] * ex.powf(4.0) + g[5] * ex.powf(12.0)) * (1.0 - ex.powf(8.0))
                    / (1.0 - ex)))
            / sumex;
        (p[30] * plg01(plg_flat, 0, 0)
            + p[31] * plg01(plg_flat, 2, 0)
            + p[32] * plg01(plg_flat, 4, 0)
            + (p[33] * plg01(plg_flat, 1, 0)
                + p[34] * plg01(plg_flat, 3, 0)
                + p[35] * plg01(plg_flat, 5, 0))
                * (bf[8] - p[36]).cos()
            + (p[37] * plg01(plg_flat, 1, 1)
                + p[38] * plg01(plg_flat, 3, 1)
                + p[39] * plg01(plg_flat, 5, 1))
                * (bf[9] - p[40]).cos()
            + (1.0 + p[41] * plg01(plg_flat, 1, 0))
                * (p[42] * plg01(plg_flat, 2, 1)
                    + p[43] * plg01(plg_flat, 4, 1)
                    + p[44] * plg01(plg_flat, 6, 1))
                * (bf[10] - p[45]).cos()
            + (p[46] * plg01(plg_flat, 1, 1)
                + p[47] * plg01(plg_flat, 3, 1)
                + p[48] * plg01(plg_flat, 5, 1))
                * (bf[10] - p[49]).cos()
                * (bf[8] - p[36]).cos()
            + (p[50] * plg01(plg_flat, 1, 0)
                + p[51] * plg01(plg_flat, 3, 0)
                + p[52] * plg01(plg_flat, 5, 0))
                * (bf[11] - p[53]).cos())
            * del_a
    }
}

pub fn utdep(state: &MsisState, p0: &[f64; NUT], bf: &[f64; 9]) -> f64 {
    let mut p = *p0;
    let mut swg1 = [false; NUT];
    for i in 0..NUT {
        swg1[i] = state.flags.swg[CUT + i];
    }
    for i in 3..NUT {
        if !swg1[i] {
            p[i] = 0.0;
        }
    }
    (bf[0] - p[0]).cos()
        * (1.0 + p[3] * bf[4] * (bf[1] - p[1]).cos())
        * (1.0 + p[4] * bf[2])
        * (1.0 + p[5] * bf[4])
        * (p[6] * bf[4] + p[7] * bf[5] + p[8] * bf[6])
        + (bf[0] - p[2] + 2.0 * bf[3]).cos()
            * (p[9] * bf[7] + p[10] * bf[8])
            * (1.0 + p[11] * bf[2])
}
