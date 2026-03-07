use crate::atmosphere::nrlmsis2_1::constants::{
    C2TN, CMAG, CUT, ITB0, ITEX, ITGB0, IZAX, IZFX, KB, LNP0, MAXNBF, MBAR_G0_DIV_KB, MBF, NL,
    NMAG, NUT, S4_ZETA_A, S4_ZETA_F, S5_ZETA_0, S5_ZETA_A, S5_ZETA_B, S5_ZETA_F, S6_ZETA_A,
    S6_ZETA_B, WGHT_AX_DZ, ZETA_A, ZETA_B, wbeta, wgamma,
};
use crate::atmosphere::nrlmsis2_1::gfn::{geomag, sfluxmod, utdep};
use crate::atmosphere::nrlmsis2_1::state::MsisState;
use crate::atmosphere::nrlmsis2_1::utils::dilog;

#[derive(Clone)]
pub struct TnProfile {
    pub cf: [f64; NL + 1],
    pub tzeta_f: f64,
    pub tzeta_a: f64,
    pub dln_tdz_a: f64,
    pub lndtot_f: f64,
    pub tex: f64,
    pub tgb0: f64,
    pub tb0: f64,
    pub sigma: f64,
    pub sigmasq: f64,
    pub b: f64,
    pub beta: [f64; NL + 1],
    pub gamma: [f64; NL + 1],
    pub c_vs: f64,
    pub c_vb: f64,
    pub c_ws: f64,
    pub c_wb: f64,
    pub vzeta_f: f64,
    pub vzeta_a: f64,
    pub wzeta_a: f64,
    pub vzeta_0: f64,
}

impl Default for TnProfile {
    fn default() -> Self {
        Self {
            cf: [0.0; NL + 1],
            tzeta_f: 0.0,
            tzeta_a: 0.0,
            dln_tdz_a: 0.0,
            lndtot_f: 0.0,
            tex: 0.0,
            tgb0: 0.0,
            tb0: 0.0,
            sigma: 0.0,
            sigmasq: 0.0,
            b: 0.0,
            beta: [0.0; NL + 1],
            gamma: [0.0; NL + 1],
            c_vs: 0.0,
            c_vb: 0.0,
            c_ws: 0.0,
            c_wb: 0.0,
            vzeta_f: 0.0,
            vzeta_a: 0.0,
            wzeta_a: 0.0,
            vzeta_0: 0.0,
        }
    }
}

fn subset_col_window<const N: usize>(
    state: &MsisState,
    level: usize,
    start_col: usize,
) -> [f64; N] {
    let mut out = [0.0_f64; N];
    let mut i = 0usize;
    while i < N {
        out[i] = state.params.tn.get(start_col + i, level);
        i += 1;
    }
    out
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

pub fn tfnparm(state: &MsisState, gf: &[f64; MAXNBF]) -> TnProfile {
    let mut tpro = TnProfile::default();

    for ix in 0..ITB0 {
        tpro.cf[ix] = state.params.tn.dot_with_gf(ix, gf, MBF);
    }
    for ix in 0..ITB0 {
        if state.smod[ix] {
            tpro.cf[ix] += sfluxmod(
                state,
                ix,
                gf,
                &state.params.tn,
                1.0 / state.params.tn.get(0, ix),
            );
        }
    }

    tpro.tex = state.params.tn.dot_with_gf(ITEX, gf, MBF);
    tpro.tex += sfluxmod(
        state,
        ITEX,
        gf,
        &state.params.tn,
        1.0 / state.params.tn.get(0, ITEX),
    );
    let p_tex: [f64; NMAG] = {
        let mut p = [0.0_f64; NMAG];
        for i in 0..NMAG {
            p[i] = state.params.tn.get(CMAG + i, ITEX);
        }
        p
    };
    tpro.tex += geomag(
        state,
        &p_tex,
        &gf_window::<13>(gf, CMAG),
        &gf_window::<14>(gf, CMAG + 13),
    );
    let p_ut_tex: [f64; NUT] = {
        let mut p = [0.0_f64; NUT];
        for i in 0..NUT {
            p[i] = state.params.tn.get(CUT + i, ITEX);
        }
        p
    };
    tpro.tex += utdep(state, &p_ut_tex, &gf_window::<9>(gf, CUT));

    tpro.tgb0 = state.params.tn.dot_with_gf(ITGB0, gf, MBF);
    if state.smod[ITGB0] {
        tpro.tgb0 += sfluxmod(
            state,
            ITGB0,
            gf,
            &state.params.tn,
            1.0 / state.params.tn.get(0, ITGB0),
        );
    }
    let p_gmag_tgb0: [f64; NMAG] = {
        let mut p = [0.0_f64; NMAG];
        for i in 0..NMAG {
            p[i] = state.params.tn.get(CMAG + i, ITGB0);
        }
        p
    };
    tpro.tgb0 += geomag(
        state,
        &p_gmag_tgb0,
        &gf_window::<13>(gf, CMAG),
        &gf_window::<14>(gf, CMAG + 13),
    );

    tpro.tb0 = state.params.tn.dot_with_gf(ITB0, gf, MBF);
    if state.smod[ITB0] {
        tpro.tb0 += sfluxmod(
            state,
            ITB0,
            gf,
            &state.params.tn,
            1.0 / state.params.tn.get(0, ITB0),
        );
    }
    let p_gmag_tb0: [f64; NMAG] = {
        let mut p = [0.0_f64; NMAG];
        for i in 0..NMAG {
            p[i] = state.params.tn.get(CMAG + i, ITB0);
        }
        p
    };
    tpro.tb0 += geomag(
        state,
        &p_gmag_tb0,
        &gf_window::<13>(gf, CMAG),
        &gf_window::<14>(gf, CMAG + 13),
    );

    tpro.sigma = tpro.tgb0 / (tpro.tex - tpro.tb0);
    let bc = [
        1.0 / tpro.tb0,
        -tpro.tgb0 / (tpro.tb0 * tpro.tb0),
        -(-tpro.tgb0 / (tpro.tb0 * tpro.tb0)) * (tpro.sigma + 2.0 * tpro.tgb0 / tpro.tb0),
    ];
    for col in 0..3 {
        tpro.cf[ITB0 + col] = bc[0] * C2TN[0][col] + bc[1] * C2TN[1][col] + bc[2] * C2TN[2][col];
    }

    tpro.tzeta_f = 1.0
        / (tpro.cf[IZFX] * S4_ZETA_F[0]
            + tpro.cf[IZFX + 1] * S4_ZETA_F[1]
            + tpro.cf[IZFX + 2] * S4_ZETA_F[2]);
    tpro.tzeta_a = 1.0
        / (tpro.cf[IZAX] * S4_ZETA_A[0]
            + tpro.cf[IZAX + 1] * S4_ZETA_A[1]
            + tpro.cf[IZAX + 2] * S4_ZETA_A[2]);
    tpro.dln_tdz_a = -(tpro.cf[IZAX] * WGHT_AX_DZ[0]
        + tpro.cf[IZAX + 1] * WGHT_AX_DZ[1]
        + tpro.cf[IZAX + 2] * WGHT_AX_DZ[2])
        * tpro.tzeta_a;

    let wbeta = wbeta();
    let wgamma = wgamma();
    tpro.beta[0] = tpro.cf[0] * wbeta[0];
    for ix in 1..=NL {
        tpro.beta[ix] = tpro.beta[ix - 1] + tpro.cf[ix] * wbeta[ix];
    }
    tpro.gamma[0] = tpro.beta[0] * wgamma[0];
    for ix in 1..=NL {
        tpro.gamma[ix] = tpro.gamma[ix - 1] + tpro.beta[ix] * wgamma[ix];
    }

    tpro.b = 1.0 - tpro.tb0 / tpro.tex;
    tpro.sigmasq = tpro.sigma * tpro.sigma;
    tpro.c_vs = -(tpro.beta[ITB0 - 1] * S5_ZETA_B[0]
        + tpro.beta[ITB0] * S5_ZETA_B[1]
        + tpro.beta[ITB0 + 1] * S5_ZETA_B[2]
        + tpro.beta[ITB0 + 2] * S5_ZETA_B[3]);
    tpro.c_ws = -(tpro.gamma[ITB0 - 2] * S6_ZETA_B[0]
        + tpro.gamma[ITB0 - 1] * S6_ZETA_B[1]
        + tpro.gamma[ITB0] * S6_ZETA_B[2]
        + tpro.gamma[ITB0 + 1] * S6_ZETA_B[3]
        + tpro.gamma[ITB0 + 2] * S6_ZETA_B[4]);
    tpro.c_vb = -((1.0 - tpro.b).ln()) / (tpro.sigma * tpro.tex);
    tpro.c_wb = -dilog(tpro.b) / (tpro.sigmasq * tpro.tex);
    tpro.vzeta_f = tpro.beta[IZFX - 1] * S5_ZETA_F[0]
        + tpro.beta[IZFX] * S5_ZETA_F[1]
        + tpro.beta[IZFX + 1] * S5_ZETA_F[2]
        + tpro.beta[IZFX + 2] * S5_ZETA_F[3]
        + tpro.c_vs;
    tpro.vzeta_a = tpro.beta[IZAX - 1] * S5_ZETA_A[0]
        + tpro.beta[IZAX] * S5_ZETA_A[1]
        + tpro.beta[IZAX + 1] * S5_ZETA_A[2]
        + tpro.beta[IZAX + 2] * S5_ZETA_A[3]
        + tpro.c_vs;
    tpro.wzeta_a = tpro.gamma[IZAX - 2] * S6_ZETA_A[0]
        + tpro.gamma[IZAX - 1] * S6_ZETA_A[1]
        + tpro.gamma[IZAX] * S6_ZETA_A[2]
        + tpro.gamma[IZAX + 1] * S6_ZETA_A[3]
        + tpro.gamma[IZAX + 2] * S6_ZETA_A[4]
        + tpro.c_vs * (ZETA_A - ZETA_B)
        + tpro.c_ws;
    tpro.vzeta_0 = tpro.beta[0] * S5_ZETA_0[0]
        + tpro.beta[1] * S5_ZETA_0[1]
        + tpro.beta[2] * S5_ZETA_0[2]
        + tpro.c_vs;

    tpro.lndtot_f =
        LNP0 - MBAR_G0_DIV_KB * (tpro.vzeta_f - tpro.vzeta_0) - (KB * tpro.tzeta_f).ln();
    tpro
}

pub fn tfnx(z: f64, iz: isize, wght: &[f64; 4], tpro: &TnProfile) -> f64 {
    if z < ZETA_B {
        let mut i = (iz - 3).max(0) as usize;
        if i > NL {
            i = NL;
        }
        let j0 = if iz < 3 { -iz } else { -3 };
        let mut sum = 0.0;
        let mut j = j0;
        while j <= 0 {
            let cf_idx = i + (j - j0) as usize;
            sum += tpro.cf[cf_idx] * wght[(j + 3) as usize];
            j += 1;
        }
        1.0 / sum
    } else {
        tpro.tex - (tpro.tex - tpro.tb0) * (-(tpro.sigma) * (z - ZETA_B)).exp()
    }
}
