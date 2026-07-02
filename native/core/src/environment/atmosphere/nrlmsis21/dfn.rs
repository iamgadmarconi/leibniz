use crate::environment::atmosphere::nrlmsis21::{
    constants::{
        C1NO, C1NO_ADJ, C1O1, C1O1_ADJ, CMAG, CUT, G0_DIV_KB, H_OA, MAXNBF, MBAR, MBF, NDNO, NDO1,
        NMAG, NODES_NO, NODES_O1, NODES_TN, NSPLNO, NSPLO1, NUT, SPECMASS, TANH1, ZETA_A, ZETA_B,
        ZETA_F, ZETA_REF_NO, ZETA_REF_O1, ZETA_REF_OA, lnvmr,
    },
    error::Nrlmsis21Error,
    gfn::{geomag, sfluxmod, utdep},
    state::MsisState,
    tfn::TnProfile,
    utils::{bspline, dilog, s_get},
};

#[derive(Clone)]
pub struct DnProfile {
    pub ln_phi_f: f64,
    pub lndref: f64,
    pub zeta_m: f64,
    pub hml: f64,
    pub hmu: f64,
    pub c: f64,
    pub zeta_c: f64,
    pub hc: f64,
    pub r: f64,
    pub zeta_r: f64,
    pub hr: f64,
    pub cf: [f64; NSPLO1 + 2], // covers O1/NO constrained spline vectors (0..9)
    pub zref: f64,
    pub mi: [f64; 5],
    pub zeta_mi: [f64; 5],
    pub a_mi: [f64; 5],
    pub w_mi: [f64; 5],
    pub x_mi: [f64; 5],
    pub izref: f64,
    pub tref: f64,
    pub zmin: f64,
    pub zhyd: f64,
    pub ispec: usize,
}

impl Default for DnProfile {
    fn default() -> Self {
        Self {
            ln_phi_f: 0.0,
            lndref: 0.0,
            zeta_m: 0.0,
            hml: 0.0,
            hmu: 0.0,
            c: 0.0,
            zeta_c: 0.0,
            hc: 0.0,
            r: 0.0,
            zeta_r: 0.0,
            hr: 0.0,
            cf: [0.0; NSPLO1 + 2],
            zref: 0.0,
            mi: [0.0; 5],
            zeta_mi: [0.0; 5],
            a_mi: [0.0; 5],
            w_mi: [0.0; 5],
            x_mi: [0.0; 5],
            izref: 0.0,
            tref: 0.0,
            zmin: 0.0,
            zhyd: 0.0,
            ispec: 0,
        }
    }
}

fn gf_window<const N: usize>(gf: &[f64; MAXNBF], start: usize) -> [f64; N] {
    let mut out = [0.0_f64; N];
    let mut i = 0usize;
    while i < N {
        out[i] = gf[start + i];
        i += 1;
    }
    out
}

fn subset_col_window<const N: usize>(
    subset: &crate::environment::atmosphere::nrlmsis21::params::BasisSubset,
    level: usize,
    start: usize,
) -> [f64; N] {
    let mut out = [0.0_f64; N];
    for i in 0..N {
        out[i] = subset.get(start + i, level);
    }
    out
}

pub fn dfnparm(
    state: &MsisState,
    ispec: usize,
    gf: &[f64; MAXNBF],
    tpro: &TnProfile,
) -> Result<DnProfile, Nrlmsis21Error> {
    let mut dpro = DnProfile::default();
    dpro.ispec = ispec;
    let lnvmr = lnvmr();

    match ispec {
        2 => {
            dpro.ln_phi_f = lnvmr[ispec];
            dpro.lndref = tpro.lndtot_f + dpro.ln_phi_f;
            dpro.zref = ZETA_F;
            dpro.zmin = -1.0;
            dpro.zhyd = ZETA_F;
            dpro.zeta_m = state.params.params.n2.dot_with_gf(1, gf, MBF);
            dpro.hml = state.params.params.n2.get(0, 2);
            dpro.hmu = state.params.params.n2.get(0, 3);
            dpro.r = 0.0;
            if state.flags.n2rflag {
                dpro.r = state.params.params.n2.dot_with_gf(7, gf, MBF);
            }
            dpro.zeta_r = state.params.params.n2.get(0, 8);
            dpro.hr = state.params.params.n2.get(0, 9);
        }
        3 => {
            dpro.ln_phi_f = lnvmr[ispec];
            dpro.lndref = tpro.lndtot_f + dpro.ln_phi_f;
            dpro.zref = ZETA_F;
            dpro.zmin = -1.0;
            dpro.zhyd = ZETA_F;
            dpro.zeta_m = state.params.params.o2.get(0, 1);
            dpro.hml = state.params.params.o2.get(0, 2);
            dpro.hmu = state.params.params.o2.get(0, 3);
            dpro.r = state.params.params.o2.dot_with_gf(7, gf, MBF)
                + geomag(
                    state,
                    &subset_col_window::<NMAG>(&state.params.params.o2, 7, CMAG),
                    &gf_window::<13>(gf, CMAG),
                    &gf_window::<14>(gf, CMAG + 13),
                );
            dpro.zeta_r = state.params.params.o2.get(0, 8);
            dpro.hr = state.params.params.o2.get(0, 9);
        }
        4 => {
            dpro.ln_phi_f = 0.0;
            dpro.lndref = state.params.params.o1.dot_with_gf(0, gf, MBF);
            dpro.zref = ZETA_REF_O1;
            dpro.zmin = NODES_O1[3];
            dpro.zhyd = ZETA_REF_O1;
            dpro.zeta_m = state.params.params.o1.get(0, 1);
            dpro.hml = state.params.params.o1.get(0, 2);
            dpro.hmu = state.params.params.o1.get(0, 3);
            dpro.c = state.params.params.o1.dot_with_gf(4, gf, MBF);
            dpro.zeta_c = state.params.params.o1.get(0, 5);
            dpro.hc = state.params.params.o1.get(0, 6);
            dpro.r = state.params.params.o1.dot_with_gf(7, gf, MBF)
                + sfluxmod(state, 7, gf, &state.params.params.o1, 0.0)
                + geomag(
                    state,
                    &subset_col_window::<NMAG>(&state.params.params.o1, 7, CMAG),
                    &gf_window::<13>(gf, CMAG),
                    &gf_window::<14>(gf, CMAG + 13),
                )
                + utdep(
                    state,
                    &subset_col_window::<NUT>(&state.params.params.o1, 7, CUT),
                    &gf_window::<9>(gf, CUT),
                );
            dpro.zeta_r = state.params.params.o1.get(0, 8);
            dpro.hr = state.params.params.o1.get(0, 9);
            for izf in 0..NSPLO1 {
                dpro.cf[izf] = state.params.params.o1.dot_with_gf(izf + 10, gf, MBF);
            }
        }
        5 => {
            dpro.ln_phi_f = lnvmr[ispec];
            dpro.lndref = tpro.lndtot_f + dpro.ln_phi_f;
            dpro.zref = ZETA_F;
            dpro.zmin = -1.0;
            dpro.zhyd = ZETA_F;
            dpro.zeta_m = state.params.params.he.get(0, 1);
            dpro.hml = state.params.params.he.get(0, 2);
            dpro.hmu = state.params.params.he.get(0, 3);
            dpro.r = state.params.params.he.dot_with_gf(7, gf, MBF)
                + sfluxmod(state, 7, gf, &state.params.params.he, 1.0)
                + geomag(
                    state,
                    &subset_col_window::<NMAG>(&state.params.params.he, 7, CMAG),
                    &gf_window::<13>(gf, CMAG),
                    &gf_window::<14>(gf, CMAG + 13),
                )
                + utdep(
                    state,
                    &subset_col_window::<NUT>(&state.params.params.he, 7, CUT),
                    &gf_window::<9>(gf, CUT),
                );
            dpro.zeta_r = state.params.params.he.get(0, 8);
            dpro.hr = state.params.params.he.get(0, 9);
        }
        6 => {
            dpro.ln_phi_f = 0.0;
            dpro.lndref = state.params.params.h1.dot_with_gf(0, gf, MBF);
            dpro.zref = ZETA_A;
            dpro.zmin = 75.0;
            dpro.zhyd = ZETA_F;
            dpro.zeta_m = state.params.params.h1.get(0, 1);
            dpro.hml = state.params.params.h1.get(0, 2);
            dpro.hmu = state.params.params.h1.get(0, 3);
            dpro.c = state.params.params.h1.dot_with_gf(4, gf, MBF);
            dpro.zeta_c = state.params.params.h1.dot_with_gf(5, gf, MBF);
            dpro.hc = state.params.params.h1.get(0, 6);
            dpro.r = state.params.params.h1.dot_with_gf(7, gf, MBF)
                + sfluxmod(state, 7, gf, &state.params.params.h1, 0.0)
                + geomag(
                    state,
                    &subset_col_window::<NMAG>(&state.params.params.h1, 7, CMAG),
                    &gf_window::<13>(gf, CMAG),
                    &gf_window::<14>(gf, CMAG + 13),
                )
                + utdep(
                    state,
                    &subset_col_window::<NUT>(&state.params.params.h1, 7, CUT),
                    &gf_window::<9>(gf, CUT),
                );
            dpro.zeta_r = state.params.params.h1.get(0, 8);
            dpro.hr = state.params.params.h1.get(0, 9);
        }
        7 => {
            dpro.ln_phi_f = lnvmr[ispec];
            dpro.lndref = tpro.lndtot_f + dpro.ln_phi_f;
            dpro.zref = ZETA_F;
            dpro.zmin = -1.0;
            dpro.zhyd = ZETA_F;
            dpro.zeta_m = state.params.params.ar.get(0, 1);
            dpro.hml = state.params.params.ar.get(0, 2);
            dpro.hmu = state.params.params.ar.get(0, 3);
            dpro.r = state.params.params.ar.dot_with_gf(7, gf, MBF)
                + geomag(
                    state,
                    &subset_col_window::<NMAG>(&state.params.params.ar, 7, CMAG),
                    &gf_window::<13>(gf, CMAG),
                    &gf_window::<14>(gf, CMAG + 13),
                )
                + utdep(
                    state,
                    &subset_col_window::<NUT>(&state.params.params.ar, 7, CUT),
                    &gf_window::<9>(gf, CUT),
                );
            dpro.zeta_r = state.params.params.ar.get(0, 8);
            dpro.hr = state.params.params.ar.get(0, 9);
        }
        8 => {
            dpro.ln_phi_f = 0.0;
            dpro.lndref = state.params.params.n1.dot_with_gf(0, gf, MBF)
                + sfluxmod(state, 0, gf, &state.params.params.n1, 0.0)
                + geomag(
                    state,
                    &subset_col_window::<NMAG>(&state.params.params.n1, 0, CMAG),
                    &gf_window::<13>(gf, CMAG),
                    &gf_window::<14>(gf, CMAG + 13),
                )
                + utdep(
                    state,
                    &subset_col_window::<NUT>(&state.params.params.n1, 0, CUT),
                    &gf_window::<9>(gf, CUT),
                );
            dpro.zref = ZETA_B;
            dpro.zmin = 90.0;
            dpro.zhyd = ZETA_F;
            dpro.zeta_m = state.params.params.n1.get(0, 1);
            dpro.hml = state.params.params.n1.get(0, 2);
            dpro.hmu = state.params.params.n1.get(0, 3);
            dpro.c = state.params.params.n1.get(0, 4);
            dpro.zeta_c = state.params.params.n1.get(0, 5);
            dpro.hc = state.params.params.n1.get(0, 6);
            dpro.r = state.params.params.n1.dot_with_gf(7, gf, MBF);
            dpro.zeta_r = state.params.params.n1.get(0, 8);
            dpro.hr = state.params.params.n1.get(0, 9);
        }
        9 => {
            dpro.lndref = state.params.params.oa.dot_with_gf(0, gf, MBF)
                + geomag(
                    state,
                    &subset_col_window::<NMAG>(&state.params.params.oa, 0, CMAG),
                    &gf_window::<13>(gf, CMAG),
                    &gf_window::<14>(gf, CMAG + 13),
                );
            dpro.zref = ZETA_REF_OA;
            dpro.zmin = 120.0;
            dpro.zhyd = 0.0;
            dpro.c = state.params.params.oa.get(0, 4);
            dpro.zeta_c = state.params.params.oa.get(0, 5);
            dpro.hc = state.params.params.oa.get(0, 6);
            return Ok(dpro);
        }
        10 => {
            if state.params.params.no.get(0, 0) == 0.0 {
                dpro.lndref = 0.0;
                return Ok(dpro);
            }
            dpro.ln_phi_f = 0.0;
            dpro.lndref = state.params.params.no.dot_with_gf(0, gf, MBF)
                + geomag(
                    state,
                    &subset_col_window::<NMAG>(&state.params.params.no, 0, CMAG),
                    &gf_window::<13>(gf, CMAG),
                    &gf_window::<14>(gf, CMAG + 13),
                );
            dpro.zref = ZETA_REF_NO;
            dpro.zmin = 72.5;
            dpro.zhyd = ZETA_REF_NO;
            dpro.zeta_m = state.params.params.no.dot_with_gf(1, gf, MBF);
            dpro.hml = state.params.params.no.dot_with_gf(2, gf, MBF);
            dpro.hmu = state.params.params.no.dot_with_gf(3, gf, MBF);
            dpro.c = state.params.params.no.dot_with_gf(4, gf, MBF)
                + geomag(
                    state,
                    &subset_col_window::<NMAG>(&state.params.params.no, 4, CMAG),
                    &gf_window::<13>(gf, CMAG),
                    &gf_window::<14>(gf, CMAG + 13),
                );
            dpro.zeta_c = state.params.params.no.dot_with_gf(5, gf, MBF);
            dpro.hc = state.params.params.no.dot_with_gf(6, gf, MBF);
            dpro.r = state.params.params.no.dot_with_gf(7, gf, MBF);
            dpro.zeta_r = state.params.params.no.dot_with_gf(8, gf, MBF);
            dpro.hr = state.params.params.no.dot_with_gf(9, gf, MBF);
            for izf in 0..NSPLNO {
                dpro.cf[izf] = state.params.params.no.dot_with_gf(izf + 10, gf, MBF)
                    + geomag(
                        state,
                        &subset_col_window::<NMAG>(&state.params.params.no, izf + 10, CMAG),
                        &gf_window::<13>(gf, CMAG),
                        &gf_window::<14>(gf, CMAG + 13),
                    );
            }
        }
        _ => return Err(Nrlmsis21Error::SpeciesNotImplemented(ispec)),
    }

    dpro.zeta_mi[0] = dpro.zeta_m - 2.0 * dpro.hml;
    dpro.zeta_mi[1] = dpro.zeta_m - dpro.hml;
    dpro.zeta_mi[2] = dpro.zeta_m;
    dpro.zeta_mi[3] = dpro.zeta_m + dpro.hmu;
    dpro.zeta_mi[4] = dpro.zeta_m + 2.0 * dpro.hmu;
    dpro.mi[0] = MBAR;
    dpro.mi[4] = SPECMASS[ispec];
    dpro.mi[2] = (dpro.mi[0] + dpro.mi[4]) / 2.0;
    let del_m = TANH1 * (dpro.mi[4] - dpro.mi[0]) / 2.0;
    dpro.mi[1] = dpro.mi[2] - del_m;
    dpro.mi[3] = dpro.mi[2] + del_m;
    for i in 0..4 {
        dpro.a_mi[i] = (dpro.mi[i + 1] - dpro.mi[i]) / (dpro.zeta_mi[i + 1] - dpro.zeta_mi[i]);
    }

    for i in 0..5 {
        let delz = dpro.zeta_mi[i] - ZETA_B;
        if dpro.zeta_mi[i] < ZETA_B {
            let (si, iz) = bspline(
                dpro.zeta_mi[i],
                &NODES_TN,
                crate::environment::atmosphere::nrlmsis21::constants::ND + 2,
                6,
                &state.params.eta_tn,
            );
            let mut dotv = 0.0;
            for l in -5..=0 {
                // Guard the spline index like `tfnx` does: for out-of-domain
                // reference heights `bspline` returns `iz < 0` together with an
                // all-zero basis table, so the corresponding `s_get(&si, l, 6)`
                // factors are zero and contribute nothing. Skipping negative
                // indices avoids a `usize` cast panic without changing `dotv`.
                if iz + l < 0 {
                    continue;
                }
                dotv += tpro.gamma[(iz + l) as usize] * s_get(&si, l, 6);
            }
            dpro.w_mi[i] = dotv + tpro.c_vs * delz + tpro.c_ws;
        } else {
            dpro.w_mi[i] = (0.5 * delz * delz
                + dilog(tpro.b * (-(tpro.sigma) * delz).exp()) / tpro.sigmasq)
                / tpro.tex
                + tpro.c_vb * delz
                + tpro.c_wb;
        }
    }
    dpro.x_mi[0] = -dpro.a_mi[0] * dpro.w_mi[0];
    for i in 1..4 {
        dpro.x_mi[i] = dpro.x_mi[i - 1] - dpro.w_mi[i] * (dpro.a_mi[i] - dpro.a_mi[i - 1]);
    }
    dpro.x_mi[4] = dpro.x_mi[3] + dpro.w_mi[4] * dpro.a_mi[3];

    let mzref;
    if dpro.zref == ZETA_F {
        mzref = MBAR;
        dpro.tref = tpro.tzeta_f;
        dpro.izref = MBAR * tpro.vzeta_f;
    } else if dpro.zref == ZETA_B {
        mzref = pwmp(dpro.zref, &dpro.zeta_mi, &dpro.mi, &dpro.a_mi)?;
        dpro.tref = tpro.tb0;
        dpro.izref = 0.0;
        if dpro.zref > dpro.zeta_mi[0] && dpro.zref < dpro.zeta_mi[4] {
            let mut i = 0usize;
            for i1 in 1..=3 {
                if dpro.zref < dpro.zeta_mi[i1] {
                    break;
                }
                i = i1;
            }
            dpro.izref -= dpro.x_mi[i];
        } else {
            dpro.izref -= dpro.x_mi[4];
        }
    } else if dpro.zref == ZETA_A {
        mzref = pwmp(dpro.zref, &dpro.zeta_mi, &dpro.mi, &dpro.a_mi)?;
        dpro.tref = tpro.tzeta_a;
        dpro.izref = mzref * tpro.vzeta_a;
        if dpro.zref > dpro.zeta_mi[0] && dpro.zref < dpro.zeta_mi[4] {
            let mut i = 0usize;
            for i1 in 1..=3 {
                if dpro.zref < dpro.zeta_mi[i1] {
                    break;
                }
                i = i1;
            }
            dpro.izref -= dpro.a_mi[i] * tpro.wzeta_a + dpro.x_mi[i];
        } else {
            dpro.izref -= dpro.x_mi[4];
        }
    } else {
        return Err(Nrlmsis21Error::Evaluation(
            "Integrals at reference height not available".to_string(),
        ));
    }

    if ispec == 4 {
        let cterm = dpro.c * (-(dpro.zref - dpro.zeta_c) / dpro.hc).exp();
        let rterm0 = ((dpro.zref - dpro.zeta_r) / (state.init.hrfact_o1_ref * dpro.hr)).tanh();
        let rterm = dpro.r * (1.0 + rterm0);
        let bc0 = dpro.lndref - cterm + rterm - dpro.cf[7] * C1O1_ADJ[0];
        let bc1 = -mzref * G0_DIV_KB / tpro.tzeta_a - tpro.dln_tdz_a
            + cterm / dpro.hc
            + rterm * (1.0 - rterm0) / dpro.hr * state.init.dhrfact_o1_ref
            - dpro.cf[7] * C1O1_ADJ[1];
        dpro.cf[8] = bc0 * C1O1[0][0] + bc1 * C1O1[1][0];
        dpro.cf[9] = bc0 * C1O1[0][1] + bc1 * C1O1[1][1];
    }

    if ispec == 10 {
        let cterm = dpro.c * (-(dpro.zref - dpro.zeta_c) / dpro.hc).exp();
        let rterm0 = ((dpro.zref - dpro.zeta_r) / (state.init.hrfact_no_ref * dpro.hr)).tanh();
        let rterm = dpro.r * (1.0 + rterm0);
        let bc0 = dpro.lndref - cterm + rterm - dpro.cf[7] * C1NO_ADJ[0];
        let bc1 = -mzref * G0_DIV_KB / tpro.tb0 - tpro.tgb0 / tpro.tb0
            + cterm / dpro.hc
            + rterm * (1.0 - rterm0) / dpro.hr * state.init.dhrfact_no_ref
            - dpro.cf[7] * C1NO_ADJ[1];
        dpro.cf[8] = bc0 * C1NO[0][0] + bc1 * C1NO[1][0];
        dpro.cf[9] = bc0 * C1NO[0][1] + bc1 * C1NO[1][1];
    }

    Ok(dpro)
}

pub fn dfnx(
    state: &MsisState,
    z: f64,
    tnz: f64,
    lndtotz: f64,
    vz: f64,
    wz: f64,
    hrfact: f64,
    _tpro: &TnProfile,
    dpro: &DnProfile,
) -> Result<f64, Nrlmsis21Error> {
    if z < dpro.zmin {
        return Ok(crate::environment::atmosphere::nrlmsis21::constants::RP_MISSING_DENSITY);
    }

    if dpro.ispec == 9 {
        let ln =
            dpro.lndref - (z - dpro.zref) / H_OA - dpro.c * (-(z - dpro.zeta_c) / dpro.hc).exp();
        return Ok(ln.exp());
    }

    if dpro.ispec == 10 && dpro.lndref == 0.0 {
        return Ok(crate::environment::atmosphere::nrlmsis21::constants::RP_MISSING_DENSITY);
    }

    let ccor = match dpro.ispec {
        2 | 3 | 5 | 7 => dpro.r * (1.0 + ((z - dpro.zeta_r) / (hrfact * dpro.hr)).tanh()),
        4 | 6 | 8 | 10 => {
            -dpro.c * (-(z - dpro.zeta_c) / dpro.hc).exp()
                + dpro.r * (1.0 + ((z - dpro.zeta_r) / (hrfact * dpro.hr)).tanh())
        }
        _ => 0.0,
    };

    if z < dpro.zhyd {
        match dpro.ispec {
            2 | 3 | 5 | 7 => return Ok((lndtotz + dpro.ln_phi_f + ccor).exp()),
            4 => {
                let (sz, iz) = bspline(z, &NODES_O1, NDO1, 4, &state.params.eta_o1);
                let mut dotv = 0.0;
                for l in -3..=0 {
                    dotv += dpro.cf[(iz + l) as usize] * s_get(&sz, l, 4);
                }
                return Ok(dotv.exp());
            }
            10 => {
                let (sz, iz) = bspline(z, &NODES_NO, NDNO, 4, &state.params.eta_no);
                let mut dotv = 0.0;
                for l in -3..=0 {
                    dotv += dpro.cf[(iz + l) as usize] * s_get(&sz, l, 4);
                }
                return Ok(dotv.exp());
            }
            _ => {}
        }
    }

    let mz = pwmp(z, &dpro.zeta_mi, &dpro.mi, &dpro.a_mi)?;
    let mut ihyd = mz * vz - dpro.izref;
    if z > dpro.zeta_mi[0] && z < dpro.zeta_mi[4] {
        let mut i = 0usize;
        for i1 in 1..=3 {
            if z < dpro.zeta_mi[i1] {
                break;
            }
            i = i1;
        }
        ihyd -= dpro.a_mi[i] * wz + dpro.x_mi[i];
    } else if z >= dpro.zeta_mi[4] {
        ihyd -= dpro.x_mi[4];
    }

    let mut out = dpro.lndref - ihyd * G0_DIV_KB + ccor;
    out = out.exp() * dpro.tref / tnz;
    Ok(out)
}

pub fn pwmp(z: f64, zm: &[f64; 5], m: &[f64; 5], dmdz: &[f64; 5]) -> Result<f64, Nrlmsis21Error> {
    if z >= zm[4] {
        return Ok(m[4]);
    }
    if z <= zm[0] {
        return Ok(m[0]);
    }
    for inode in 0..4 {
        if z < zm[inode + 1] {
            return Ok(m[inode] + dmdz[inode] * (z - zm[inode]));
        }
    }
    Err(Nrlmsis21Error::Evaluation("Error in pwmp".to_string()))
}
