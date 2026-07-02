use crate::{
    dynamics::dynamics::cache::{CacheHandle, CachePolicy, CacheSnapshot, CacheStats},
    environment::atmosphere::nrlmsis21::{
        constants::{
            H_GAMMA, KB, LNP0, MAXNBF, MBAR_G0_DIV_KB, NSPEC, RP_MISSING_DENSITY, ZETA_B, ZETA_F,
            ZETA_GAMMA,
        },
        dfn::{DnProfile, dfnparm, dfnx},
        error::Nrlmsis21Error,
        gfn::{GfnCache, globe},
        state::MsisState,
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
        self.gf = [0.0; MAXNBF];
        self.sz = [[0.0; 5]; 6];
        self.iz = -1;
        self.tpro = TnProfile::default();
        self.dpro = vec![DnProfile::default(); NSPEC];
    }

    /// Check whether the cached altitude-dependent spline state still matches `z`.
    pub fn altitude_matches(&self, z: f64) -> bool {
        self.last_z == z
    }

    /// Check whether the cached globe computation is still valid for the given inputs.
    pub fn globe_matches(&self, input: &MsisCalcInput) -> bool {
        input.day == self.last_day
            && input.utsec == self.last_utsec
            && input.lat == self.last_lat
            && input.lon == self.last_lon
            && input.sflux == self.last_sflux
            && input.sfluxavg == self.last_sfluxavg
            && input.ap == self.last_ap
    }

    pub fn store_altitude_spline(&mut self, z: f64, sz: SplineTable, iz: isize) {
        self.last_z = z;
        self.sz = sz;
        self.iz = iz;
    }

    pub fn altitude_spline(&self) -> (&SplineTable, isize) {
        (&self.sz, self.iz)
    }

    /// Record that the globe-dependent cache was refreshed with the given inputs.
    pub fn store_globe_state(
        &mut self,
        input: &MsisCalcInput,
        gf: [f64; MAXNBF],
        tpro: TnProfile,
        dpro: Vec<DnProfile>,
    ) {
        self.last_day = input.day;
        self.last_utsec = input.utsec;
        self.last_lat = input.lat;
        self.last_lon = input.lon;
        self.last_sflux = input.sflux;
        self.last_sfluxavg = input.sfluxavg;
        self.last_ap = input.ap;
        self.gf = gf;
        self.tpro = tpro;
        self.dpro = dpro;
    }

    pub fn globe_factors(&self) -> &[f64; MAXNBF] {
        &self.gf
    }

    pub fn temperature_profile(&self) -> &TnProfile {
        &self.tpro
    }

    pub fn density_profile(&self, ispec: usize) -> &DnProfile {
        &self.dpro[ispec]
    }

    pub fn record_hit(&mut self) {
        self.telemetry.record_hit();
    }

    pub fn record_miss(&mut self) {
        self.telemetry.record_miss();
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
) -> Result<MsisCalcOutput, Nrlmsis21Error> {
    state.ensure_initialized()?;

    let zeta = if state.uses_geodetic_altitude() {
        alt2gph(input.lat, input.z)
    } else {
        input.z
    };

    if zeta < ZETA_B && !cache.altitude_matches(zeta) {
        let kmax = if zeta < ZETA_F { 5 } else { 6 };
        let (sz, iz) = bspline(
            zeta,
            &crate::environment::atmosphere::nrlmsis21::constants::NODES_TN,
            crate::environment::atmosphere::nrlmsis21::constants::ND + 2,
            kmax,
            state.temperature_eta(),
        );
        cache.store_altitude_spline(zeta, sz, iz);
    }

    if !cache.globe_matches(&input) {
        cache.record_miss();
        let mut gf = [0.0; MAXNBF];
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
            &mut gf,
        );
        let tpro = tfnparm(state, &gf);
        let mut dpro = vec![DnProfile::default(); NSPEC];
        for ispec in 2..NSPEC {
            if state.species_enabled(ispec) {
                dpro[ispec] = dfnparm(state, ispec, &gf, &tpro)?;
            }
        }
        cache.store_globe_state(&input, gf, tpro, dpro);
    } else {
        cache.record_hit();
    }

    let (sz, iz) = cache.altitude_spline();
    let tpro = cache.temperature_profile();
    let w4 = [
        s_get(sz, -3, 4),
        s_get(sz, -2, 4),
        s_get(sz, -1, 4),
        s_get(sz, 0, 4),
    ];
    let tn = tfnx(zeta, iz, &w4, tpro);

    let delz = zeta - ZETA_B;
    let vz;
    let wz;
    let mut lndtotz = 0.0;
    if zeta < ZETA_F {
        let i = (iz - 4).max(0) as usize;
        let j0 = if iz < 4 { -iz } else { -4 };
        let mut dotv = 0.0;
        let mut l = j0;
        while l <= 0 {
            dotv += tpro.beta[i + (l - j0) as usize] * s_get(sz, l, 5);
            l += 1;
        }
        vz = dotv + tpro.c_vs;
        wz = 0.0;
        let lnpz = LNP0 - MBAR_G0_DIV_KB * (vz - tpro.vzeta_0);
        lndtotz = lnpz - (KB * tn).ln();
    } else if zeta < ZETA_B {
        let mut dotv = 0.0;
        for l in -4..=0 {
            dotv += tpro.beta[(iz + l) as usize] * s_get(sz, l, 5);
        }
        vz = dotv + tpro.c_vs;
        let mut dotw = 0.0;
        for l in -5..=0 {
            dotw += tpro.gamma[(iz + l) as usize] * s_get(sz, l, 6);
        }
        wz = dotw + tpro.c_vs * delz + tpro.c_ws;
    } else {
        vz = (delz + (tn / tpro.tex).ln() / tpro.sigma) / tpro.tex + tpro.c_vb;
        wz = (0.5 * delz * delz + dilog(tpro.b * (-(tpro.sigma) * delz).exp()) / tpro.sigmasq)
            / tpro.tex
            + tpro.c_vb * delz
            + tpro.c_wb;
    }

    let hrfact = 0.5 * (1.0 + (H_GAMMA * (zeta - ZETA_GAMMA)).tanh());
    let mut dn = [RP_MISSING_DENSITY; NSPEC];
    for ispec in 2..NSPEC {
        if state.species_enabled(ispec) {
            dn[ispec] = dfnx(
                state,
                zeta,
                tn,
                lndtotz,
                vz,
                wz,
                hrfact,
                tpro,
                cache.density_profile(ispec),
            )?;
        } else {
            dn[ispec] = RP_MISSING_DENSITY;
        }
    }

    if state.mass_density_enabled() {
        let mut mass_density = 0.0;
        for i in 1..NSPEC {
            mass_density += dn[i] * state.mass_weight(i);
        }
        dn[1] = mass_density;
    } else {
        dn[1] = RP_MISSING_DENSITY;
    }

    Ok(MsisCalcOutput {
        tn,
        dn,
        tex: tpro.tex,
    })
}

#[cfg(test)]
mod tests {
    use super::{MsisCalcCache, MsisCalcInput};
    use crate::environment::atmosphere::nrlmsis21::{
        constants::{MAXNBF, NSPEC},
        dfn::DnProfile,
        tfn::TnProfile,
    };

    fn sample_input() -> MsisCalcInput {
        MsisCalcInput {
            day: 120.0,
            utsec: 43200.0,
            z: 250.0,
            lat: 10.0,
            lon: 20.0,
            sfluxavg: 150.0,
            sflux: 155.0,
            ap: [4.0; 7],
        }
    }

    #[test]
    fn cache_tracks_globe_inputs_separately_from_altitude_spline() {
        let mut cache = MsisCalcCache::new();
        let input = sample_input();
        let mut tpro = TnProfile::default();
        tpro.tex = 900.0;
        let mut dpro = vec![DnProfile::default(); NSPEC];
        dpro[3].ispec = 3;

        assert!(!cache.globe_matches(&input));
        assert!(!cache.altitude_matches(120.0));

        cache.store_globe_state(&input, [2.0; MAXNBF], tpro.clone(), dpro.clone());

        assert!(cache.globe_matches(&input));
        assert!(
            !cache.altitude_matches(120.0),
            "refreshing globe coefficients should not implicitly validate altitude splines"
        );
        assert_eq!(cache.globe_factors()[0], 2.0);
        assert_eq!(cache.temperature_profile().tex, 900.0);
        assert_eq!(cache.density_profile(3).ispec, 3);

        cache.store_altitude_spline(120.0, [[1.0; 5]; 6], 2);

        assert!(cache.altitude_matches(120.0));
        assert!(!cache.altitude_matches(121.0));

        let mut shifted = input;
        shifted.lon += 1.0;
        assert!(!cache.globe_matches(&shifted));
    }

    #[test]
    fn invalidate_clears_globe_and_altitude_validity() {
        let mut cache = MsisCalcCache::new();
        let input = sample_input();

        cache.store_globe_state(
            &input,
            [1.0; MAXNBF],
            TnProfile::default(),
            vec![DnProfile::default(); NSPEC],
        );
        cache.store_altitude_spline(95.0, [[0.0; 5]; 6], 1);

        cache.invalidate();

        assert!(!cache.globe_matches(&input));
        assert!(!cache.altitude_matches(95.0));
    }
}
