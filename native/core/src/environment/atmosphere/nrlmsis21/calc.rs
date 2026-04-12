use crate::{
    environment::atmosphere::nrlmsis21::{
        constants::{
            H_GAMMA, KB, LNP0, MAXNBF, MBAR_G0_DIV_KB, NSPEC, RP_MISSING_DENSITY, ZETA_B, ZETA_F,
            ZETA_GAMMA,
        },
        dfn::{DnProfile, dfnparm, dfnx},
        gfn::{GfnCache, globe},
        state::{MsisInitOptions, MsisState},
        tfn::{TnProfile, tfnparm, tfnx},
        utils::{SplineTable, alt2gph, bspline, dilog, s_get},
    },
    dynamics::dynamics::cache::{CacheHandle, CachePolicy, CacheSnapshot, CacheStats},
};

#[derive(Clone, Copy)]
pub struct MsisCalcInput {
    pub day: f64,
    pub utsec: f64,
    pub z: f64,
    pub lat: f64,
    pub lon: f64,
    pub sfluxavg: f64,
    pub sflux: f64,
    pub ap: [f64; 7],
}

#[derive(Clone)]
pub struct MsisCalcOutput {
    pub tn: f64,
    pub dn: [f64; NSPEC],
    pub tex: f64,
}

#[derive(Clone)]
pub struct MsisCalcCache {
    telemetry: CacheHandle,
    pub last_day: f64,
    pub last_utsec: f64,
    pub last_lat: f64,
    pub last_lon: f64,
    pub last_z: f64,
    pub last_sflux: f64,
    pub last_sfluxavg: f64,
    pub last_ap: [f64; 7],
    pub gf: [f64; MAXNBF],
    pub sz: SplineTable,
    pub iz: isize,
    pub tpro: TnProfile,
    pub dpro: Vec<DnProfile>,
}

impl Default for MsisCalcCache {
    fn default() -> Self {
        Self::new()
    }
}

impl MsisCalcCache {
    pub fn new() -> Self {
        let telemetry =
            CacheHandle::new(CachePolicy::model_state("cache.atmosphere.nrlmsis21.calc"));
        telemetry.set_entries(1);
        Self {
            telemetry,
            last_day: -9999.0,
            last_utsec: -9999.0,
            last_lat: -9999.0,
            last_lon: -9999.0,
            last_z: -9999.0,
            last_sflux: -9999.0,
            last_sfluxavg: -9999.0,
            last_ap: [-9999.0; 7],
            gf: [0.0; MAXNBF],
            sz: [[0.0; 5]; 6],
            iz: -1,
            tpro: TnProfile::default(),
            dpro: vec![DnProfile::default(); NSPEC],
        }
    }

    pub fn stats(&self) -> CacheStats {
        self.telemetry.stats()
    }

    pub fn snapshot(&self) -> CacheSnapshot {
        self.telemetry.snapshot()
    }
}

pub fn msiscalc(
    state: &mut MsisState,
    gcache: &mut GfnCache,
    cache: &mut MsisCalcCache,
    input: MsisCalcInput,
) -> Result<MsisCalcOutput, String> {
    if !state.initflag {
        state.msisinit(MsisInitOptions::default())?;
    }

    let zeta = if state.zaltflag {
        alt2gph(input.lat, input.z)
    } else {
        input.z
    };

    if zeta < ZETA_B && zeta != cache.last_z {
        let kmax = if zeta < ZETA_F { 5 } else { 6 };
        let (sz, iz) = bspline(
            zeta,
            &crate::environment::atmosphere::nrlmsis21::constants::NODES_TN,
            crate::environment::atmosphere::nrlmsis21::constants::ND + 2,
            kmax,
            &state.eta_tn,
        );
        cache.sz = sz;
        cache.iz = iz;
        cache.last_z = zeta;
    }

    let cache_needs_refresh = input.day != cache.last_day
        || input.utsec != cache.last_utsec
        || input.lat != cache.last_lat
        || input.lon != cache.last_lon
        || input.sflux != cache.last_sflux
        || input.sfluxavg != cache.last_sfluxavg
        || input.ap != cache.last_ap;

    if cache_needs_refresh {
        cache.telemetry.record_miss();
        globe(
            state,
            gcache,
            input.day,
            input.utsec,
            input.lat,
            input.lon,
            input.sfluxavg,
            input.sflux,
            &input.ap,
            &mut cache.gf,
        );
        cache.tpro = tfnparm(state, &cache.gf);
        for ispec in 2..NSPEC {
            if state.specflag[ispec] {
                cache.dpro[ispec] = dfnparm(state, ispec, &cache.gf, &cache.tpro)?;
            }
        }
        cache.last_day = input.day;
        cache.last_utsec = input.utsec;
        cache.last_lat = input.lat;
        cache.last_lon = input.lon;
        cache.last_sflux = input.sflux;
        cache.last_sfluxavg = input.sfluxavg;
        cache.last_ap = input.ap;
    } else {
        cache.telemetry.record_hit();
    }

    let w4 = [
        s_get(&cache.sz, -3, 4),
        s_get(&cache.sz, -2, 4),
        s_get(&cache.sz, -1, 4),
        s_get(&cache.sz, 0, 4),
    ];
    let tn = tfnx(zeta, cache.iz, &w4, &cache.tpro);

    let delz = zeta - ZETA_B;
    let vz;
    let wz;
    let mut lndtotz = 0.0;
    if zeta < ZETA_F {
        let i = (cache.iz - 4).max(0) as usize;
        let j0 = if cache.iz < 4 { -cache.iz } else { -4 };
        let mut dotv = 0.0;
        let mut l = j0;
        while l <= 0 {
            dotv += cache.tpro.beta[i + (l - j0) as usize] * s_get(&cache.sz, l, 5);
            l += 1;
        }
        vz = dotv + cache.tpro.c_vs;
        wz = 0.0;
        let lnpz = LNP0 - MBAR_G0_DIV_KB * (vz - cache.tpro.vzeta_0);
        lndtotz = lnpz - (KB * tn).ln();
    } else if zeta < ZETA_B {
        let mut dotv = 0.0;
        for l in -4..=0 {
            dotv += cache.tpro.beta[(cache.iz + l) as usize] * s_get(&cache.sz, l, 5);
        }
        vz = dotv + cache.tpro.c_vs;
        let mut dotw = 0.0;
        for l in -5..=0 {
            dotw += cache.tpro.gamma[(cache.iz + l) as usize] * s_get(&cache.sz, l, 6);
        }
        wz = dotw + cache.tpro.c_vs * delz + cache.tpro.c_ws;
    } else {
        vz = (delz + (tn / cache.tpro.tex).ln() / cache.tpro.sigma) / cache.tpro.tex
            + cache.tpro.c_vb;
        wz = (0.5 * delz * delz
            + dilog(cache.tpro.b * (-(cache.tpro.sigma) * delz).exp()) / cache.tpro.sigmasq)
            / cache.tpro.tex
            + cache.tpro.c_vb * delz
            + cache.tpro.c_wb;
    }

    let hrfact = 0.5 * (1.0 + (H_GAMMA * (zeta - ZETA_GAMMA)).tanh());
    let mut dn = [RP_MISSING_DENSITY; NSPEC];
    for ispec in 2..NSPEC {
        if state.specflag[ispec] {
            dn[ispec] = dfnx(
                state,
                zeta,
                tn,
                lndtotz,
                vz,
                wz,
                hrfact,
                &cache.tpro,
                &cache.dpro[ispec],
            )?;
        } else {
            dn[ispec] = RP_MISSING_DENSITY;
        }
    }

    if state.specflag[1] {
        let mut mass_density = 0.0;
        for i in 1..NSPEC {
            mass_density += dn[i] * state.masswgt[i];
        }
        dn[1] = mass_density;
    } else {
        dn[1] = RP_MISSING_DENSITY;
    }

    Ok(MsisCalcOutput {
        tn,
        dn,
        tex: cache.tpro.tex,
    })
}
