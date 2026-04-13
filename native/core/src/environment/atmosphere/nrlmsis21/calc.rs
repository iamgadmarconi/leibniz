use crate::{
    dynamics::dynamics::cache::{CacheHandle, CachePolicy, CacheSnapshot, CacheStats},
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

/// Sentinel value indicating an uninitialized or invalidated cache slot.
const CACHE_SENTINEL: f64 = -9999.0;

#[derive(Clone)]
pub struct MsisCalcCache {
    telemetry: CacheHandle,
    last_day: f64,
    last_utsec: f64,
    last_lat: f64,
    last_lon: f64,
    last_z: f64,
    last_sflux: f64,
    last_sfluxavg: f64,
    last_ap: [f64; 7],
    gf: [f64; MAXNBF],
    sz: SplineTable,
    iz: isize,
    tpro: TnProfile,
    dpro: Vec<DnProfile>,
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
            last_day: CACHE_SENTINEL,
            last_utsec: CACHE_SENTINEL,
            last_lat: CACHE_SENTINEL,
            last_lon: CACHE_SENTINEL,
            last_z: CACHE_SENTINEL,
            last_sflux: CACHE_SENTINEL,
            last_sfluxavg: CACHE_SENTINEL,
            last_ap: [CACHE_SENTINEL; 7],
            gf: [0.0; MAXNBF],
            sz: [[0.0; 5]; 6],
            iz: -1,
            tpro: TnProfile::default(),
            dpro: vec![DnProfile::default(); NSPEC],
        }
    }

    /// Reset all cached inputs so the next evaluation recomputes everything.
    pub fn invalidate(&mut self) {
        self.last_day = CACHE_SENTINEL;
        self.last_utsec = CACHE_SENTINEL;
        self.last_lat = CACHE_SENTINEL;
        self.last_lon = CACHE_SENTINEL;
        self.last_z = CACHE_SENTINEL;
        self.last_sflux = CACHE_SENTINEL;
        self.last_sfluxavg = CACHE_SENTINEL;
        self.last_ap = [CACHE_SENTINEL; 7];
    }

    /// Check whether the cached altitude-dependent spline state still matches `z`.
    pub fn has_altitude(&self, z: f64) -> bool {
        self.last_z == z
    }

    /// Check whether the cached globe computation is still valid for the given inputs.
    pub fn matches_globe_inputs(&self, input: &MsisCalcInput) -> bool {
        input.day == self.last_day
            && input.utsec == self.last_utsec
            && input.lat == self.last_lat
            && input.lon == self.last_lon
            && input.sflux == self.last_sflux
            && input.sfluxavg == self.last_sfluxavg
            && input.ap == self.last_ap
    }

    /// Record that the cache was refreshed with the given inputs and altitude.
    pub fn update(&mut self, input: &MsisCalcInput, z: f64) {
        self.last_day = input.day;
        self.last_utsec = input.utsec;
        self.last_lat = input.lat;
        self.last_lon = input.lon;
        self.last_z = z;
        self.last_sflux = input.sflux;
        self.last_sfluxavg = input.sfluxavg;
        self.last_ap = input.ap;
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
    if !state.flags.initflag {
        state.msisinit(MsisInitOptions::default())?;
    }

    let zeta = if state.flags.zaltflag {
        alt2gph(input.lat, input.z)
    } else {
        input.z
    };

    if zeta < ZETA_B && !cache.has_altitude(zeta) {
        let kmax = if zeta < ZETA_F { 5 } else { 6 };
        let (sz, iz) = bspline(
            zeta,
            &crate::environment::atmosphere::nrlmsis21::constants::NODES_TN,
            crate::environment::atmosphere::nrlmsis21::constants::ND + 2,
            kmax,
            &state.params.eta_tn,
        );
        cache.sz = sz;
        cache.iz = iz;
    }

    if !cache.matches_globe_inputs(&input) {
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
            if state.flags.specflag[ispec] {
                cache.dpro[ispec] = dfnparm(state, ispec, &cache.gf, &cache.tpro)?;
            }
        }
        cache.update(&input, zeta);
    } else {
        cache.telemetry.record_hit();
        if zeta < ZETA_B && !cache.has_altitude(zeta) {
            cache.update(&input, zeta);
        }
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
        if state.flags.specflag[ispec] {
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

    if state.flags.specflag[1] {
        let mut mass_density = 0.0;
        for i in 1..NSPEC {
            mass_density += dn[i] * state.params.masswgt[i];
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
