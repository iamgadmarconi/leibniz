use std::path::PathBuf;

use crate::environment::atmosphere::nrlmsis21::{
    constants::{
        CSFXMOD, CSPW, CTIDE, GWHT, H_GAMMA, IZFMX, MAXNBF, MBAR_G0_DIV_KB, MBF, NDNO, NDO1, NL,
        NODES_NO, NODES_O1, NODES_TN, NSPEC, SPECMASS, ZETA_GAMMA, ZETA_REF_NO, ZETA_REF_O1,
    },
    error::Nrlmsis21Error,
    parameter_adapter::Nrlmsis21ParameterFileAdapter,
    params::MsisParams,
};

#[derive(Clone, Default)]
pub struct MsisInitOptions {
    pub parameter_file: Option<PathBuf>,
    pub switch_gfn: Option<[bool; MAXNBF]>,
    pub zalt_type_geodetic: Option<bool>,
    pub spec_select: Option<[bool; NSPEC]>,
    pub mass_include: Option<[bool; NSPEC]>,
    pub n2_msis00: Option<bool>,
}

/// Species selection flags (all bool/bool-array fields from MsisState).
#[derive(Clone)]
pub struct MsisFlags {
    pub initflag: bool,
    pub haveparmspace: bool,
    pub zaltflag: bool,
    pub specflag: [bool; NSPEC],
    pub massflag: [bool; NSPEC],
    pub n2rflag: bool,
    pub zsfx: [bool; MBF + 1],
    pub tsfx: [bool; MBF + 1],
    pub psfx: [bool; MBF + 1],
    pub smod: [bool; NL + 1],
    pub swg: [bool; MAXNBF],
}

/// Loaded parameter tables (all float-array fields from MsisState).
#[derive(Clone)]
pub struct MsisParameters {
    pub params: MsisParams,
    pub masswgt: [f64; NSPEC],
    pub eta_tn: [[f64; 5]; 31],
    pub eta_o1: [[f64; 5]; 31],
    pub eta_no: [[f64; 5]; 31],
}

/// Initialization metadata and precomputed reference factors.
#[derive(Clone, Default)]
pub struct MsisInitState {
    pub options: MsisInitOptions,
    pub nvertparm: usize,
    pub hrfact_o1_ref: f64,
    pub dhrfact_o1_ref: f64,
    pub hrfact_no_ref: f64,
    pub dhrfact_no_ref: f64,
}

/// Composite state -- owns flags + parameters + init metadata.
#[derive(Clone)]
pub struct MsisState {
    pub flags: MsisFlags,
    pub params: MsisParameters,
    pub init: MsisInitState,
}

impl Default for MsisState {
    fn default() -> Self {
        Self::new()
    }
}

impl MsisState {
    pub fn new() -> Self {
        let mut specflag = [false; NSPEC];
        let mut massflag = [false; NSPEC];
        let mut i = 1usize;
        while i < NSPEC {
            specflag[i] = true;
            massflag[i] = true;
            i += 1;
        }
        let mut swg = [false; MAXNBF];
        swg.fill(true);
        Self {
            flags: MsisFlags {
                initflag: false,
                haveparmspace: false,
                zaltflag: true,
                specflag,
                massflag,
                n2rflag: false,
                zsfx: [false; MBF + 1],
                tsfx: [false; MBF + 1],
                psfx: [false; MBF + 1],
                smod: [false; NL + 1],
                swg,
            },
            params: MsisParameters {
                params: MsisParams::new_empty(),
                masswgt: [0.0; NSPEC],
                eta_tn: [[0.0; 5]; 31],
                eta_o1: [[0.0; 5]; 31],
                eta_no: [[0.0; 5]; 31],
            },
            init: MsisInitState::default(),
        }
    }

    pub fn ensure_initialized(&mut self) -> Result<(), Nrlmsis21Error> {
        if !self.flags.initflag {
            self.msisinit(MsisInitOptions::default())?;
        }
        Ok(())
    }

    pub fn uses_geodetic_altitude(&self) -> bool {
        self.flags.zaltflag
    }

    pub fn temperature_eta(&self) -> &[[f64; 5]; 31] {
        &self.params.eta_tn
    }

    pub fn species_enabled(&self, ispec: usize) -> bool {
        self.flags.specflag[ispec]
    }

    pub fn mass_density_enabled(&self) -> bool {
        self.flags.specflag[1]
    }

    pub fn mass_weight(&self, ispec: usize) -> f64 {
        self.params.masswgt[ispec]
    }

    pub fn msisinit(&mut self, options: MsisInitOptions) -> Result<(), Nrlmsis21Error> {
        if !self.flags.haveparmspace {
            self.initparmspace();
        }

        let parm = Nrlmsis21ParameterFileAdapter::resolve_parameter_file(
            options.parameter_file.as_deref(),
        )?;
        let parameter_values = Nrlmsis21ParameterFileAdapter::load_parameter_values(&parm)?;
        self.loadparmset(&parameter_values)?;

        self.flags.swg.fill(true);
        if let Some(swg) = options.switch_gfn {
            self.flags.swg = swg;
        }

        self.flags.zaltflag = options.zalt_type_geodetic.unwrap_or(true);

        if let Some(spec) = options.spec_select {
            self.flags.specflag = spec;
        } else {
            let mut i = 1usize;
            while i < NSPEC {
                self.flags.specflag[i] = true;
                i += 1;
            }
        }

        if self.flags.specflag[1] {
            if let Some(mass) = options.mass_include {
                self.flags.massflag = mass;
            } else {
                let mut i = 1usize;
                while i < NSPEC {
                    self.flags.massflag[i] = true;
                    i += 1;
                }
            }
        } else {
            let mut i = 1usize;
            while i < NSPEC {
                self.flags.massflag[i] = false;
                i += 1;
            }
        }

        let mut i = 1usize;
        while i < NSPEC {
            if self.flags.massflag[i] {
                self.flags.specflag[i] = true;
            }
            i += 1;
        }

        self.params.masswgt.fill(0.0);
        let mut i2 = 1usize;
        while i2 < NSPEC {
            if self.flags.massflag[i2] {
                self.params.masswgt[i2] = SPECMASS[i2];
            }
            i2 += 1;
        }
        self.params.masswgt[1] = 0.0;
        self.params.masswgt[10] = 0.0;

        self.flags.n2rflag = options.n2_msis00.unwrap_or(false);
        self.flags.initflag = true;
        self.init.options = options;
        Ok(())
    }

    fn initparmspace(&mut self) {
        self.params.params = MsisParams::new_empty();
        self.init.nvertparm = self.params.params.tn.levels()
            + self.params.params.n2.levels()
            + self.params.params.o2.levels()
            + self.params.params.o1.levels()
            + self.params.params.he.levels()
            + self.params.params.h1.levels()
            + self.params.params.ar.levels()
            + self.params.params.n1.levels()
            + self.params.params.oa.levels()
            + self.params.params.no.levels()
            + 1;

        self.flags.zsfx.fill(false);
        self.flags.tsfx.fill(false);
        self.flags.psfx.fill(false);
        self.flags.zsfx[9] = true;
        self.flags.zsfx[10] = true;
        self.flags.zsfx[13] = true;
        self.flags.zsfx[14] = true;
        self.flags.zsfx[17] = true;
        self.flags.zsfx[18] = true;
        set_range_bool(&mut self.flags.tsfx, CTIDE, CSPW - 1, true);
        set_range_bool(&mut self.flags.psfx, CSPW, CSPW + 59, true);

        let mut k = 2usize;
        while k <= 6 {
            let mut j = 0usize;
            while j <= NL {
                self.params.eta_tn[j][k - 2] = 1.0 / (NODES_TN[j + k - 1] - NODES_TN[j]);
                j += 1;
            }
            k += 1;
        }

        let mut k2 = 2usize;
        while k2 <= 4 {
            let mut j = 0usize;
            while j <= NDO1 - k2 + 1 {
                self.params.eta_o1[j][k2 - 2] = 1.0 / (NODES_O1[j + k2 - 1] - NODES_O1[j]);
                j += 1;
            }
            let mut jn = 0usize;
            while jn <= NDNO - k2 + 1 {
                self.params.eta_no[jn][k2 - 2] = 1.0 / (NODES_NO[jn + k2 - 1] - NODES_NO[jn]);
                jn += 1;
            }
            k2 += 1;
        }

        let g0_o1 = ((ZETA_REF_O1 - ZETA_GAMMA) * H_GAMMA).tanh();
        self.init.hrfact_o1_ref = 0.5 * (1.0 + g0_o1);
        self.init.dhrfact_o1_ref =
            (1.0 - (ZETA_REF_O1 - ZETA_GAMMA) * (1.0 - g0_o1) * H_GAMMA) / self.init.hrfact_o1_ref;
        let g0_no = ((ZETA_REF_NO - ZETA_GAMMA) * H_GAMMA).tanh();
        self.init.hrfact_no_ref = 0.5 * (1.0 + g0_no);
        self.init.dhrfact_no_ref =
            (1.0 - (ZETA_REF_NO - ZETA_GAMMA) * (1.0 - g0_no) * H_GAMMA) / self.init.hrfact_no_ref;

        self.flags.haveparmspace = true;
    }

    fn loadparmset(&mut self, parmin: &[f64]) -> Result<(), Nrlmsis21Error> {
        let expected = MAXNBF * self.init.nvertparm;
        if parmin.len() < expected {
            return Err(Nrlmsis21Error::ParameterSize(format!(
                "msis21.parm too short: got {} doubles, expected at least {}",
                parmin.len(),
                expected
            )));
        }

        let mut i0 = 0usize;
        let mut i1 = self.params.params.tn.nl - self.params.params.tn.bl;
        for iz in self.params.params.tn.bl..=self.params.params.tn.nl {
            self.params.params.tn.fill_level_from_linear_colmajor(
                parmin,
                i0 + (iz - self.params.params.tn.bl),
                iz,
            )?;
        }

        i0 = i1 + 1;
        i1 = i0;
        self.params
            .params
            .pr
            .fill_level_from_linear_colmajor(parmin, i0, 0)?;

        i0 = i1 + 1;
        i1 = i0 + self.params.params.n2.nl - self.params.params.n2.bl;
        for iz in self.params.params.n2.bl..=self.params.params.n2.nl {
            self.params.params.n2.fill_level_from_linear_colmajor(
                parmin,
                i0 + (iz - self.params.params.n2.bl),
                iz,
            )?;
        }

        i0 = i1 + 1;
        i1 = i0 + self.params.params.o2.nl - self.params.params.o2.bl;
        for iz in self.params.params.o2.bl..=self.params.params.o2.nl {
            self.params.params.o2.fill_level_from_linear_colmajor(
                parmin,
                i0 + (iz - self.params.params.o2.bl),
                iz,
            )?;
        }

        i0 = i1 + 1;
        i1 = i0 + self.params.params.o1.nl - self.params.params.o1.bl;
        for iz in self.params.params.o1.bl..=self.params.params.o1.nl {
            self.params.params.o1.fill_level_from_linear_colmajor(
                parmin,
                i0 + (iz - self.params.params.o1.bl),
                iz,
            )?;
        }

        i0 = i1 + 1;
        i1 = i0 + self.params.params.he.nl - self.params.params.he.bl;
        for iz in self.params.params.he.bl..=self.params.params.he.nl {
            self.params.params.he.fill_level_from_linear_colmajor(
                parmin,
                i0 + (iz - self.params.params.he.bl),
                iz,
            )?;
        }

        i0 = i1 + 1;
        i1 = i0 + self.params.params.h1.nl - self.params.params.h1.bl;
        for iz in self.params.params.h1.bl..=self.params.params.h1.nl {
            self.params.params.h1.fill_level_from_linear_colmajor(
                parmin,
                i0 + (iz - self.params.params.h1.bl),
                iz,
            )?;
        }

        i0 = i1 + 1;
        i1 = i0 + self.params.params.ar.nl - self.params.params.ar.bl;
        for iz in self.params.params.ar.bl..=self.params.params.ar.nl {
            self.params.params.ar.fill_level_from_linear_colmajor(
                parmin,
                i0 + (iz - self.params.params.ar.bl),
                iz,
            )?;
        }

        i0 = i1 + 1;
        i1 = i0 + self.params.params.n1.nl - self.params.params.n1.bl;
        for iz in self.params.params.n1.bl..=self.params.params.n1.nl {
            self.params.params.n1.fill_level_from_linear_colmajor(
                parmin,
                i0 + (iz - self.params.params.n1.bl),
                iz,
            )?;
        }

        i0 = i1 + 1;
        i1 = i0 + self.params.params.oa.nl - self.params.params.oa.bl;
        for iz in self.params.params.oa.bl..=self.params.params.oa.nl {
            self.params.params.oa.fill_level_from_linear_colmajor(
                parmin,
                i0 + (iz - self.params.params.oa.bl),
                iz,
            )?;
        }

        i0 = i1 + 1;
        let _i1 = i0 + self.params.params.no.nl - self.params.params.no.bl;
        for iz in self.params.params.no.bl..=self.params.params.no.nl {
            self.params.params.no.fill_level_from_linear_colmajor(
                parmin,
                i0 + (iz - self.params.params.no.bl),
                iz,
            )?;
        }

        self.flags.smod.fill(false);
        let mut iz = 0usize;
        while iz <= NL {
            if self.params.params.tn.get(CSFXMOD, iz) != 0.0
                || self.params.params.tn.get(CSFXMOD + 1, iz) != 0.0
                || self.params.params.tn.get(CSFXMOD + 2, iz) != 0.0
            {
                self.flags.smod[iz] = true;
            }
            iz += 1;
        }

        self.pressparm();
        Ok(())
    }

    fn pressparm(&mut self) {
        let mut j = 0usize;
        while j <= MBF {
            let mut lnz = 0.0;
            let mut b = 0usize;
            while b <= 3 {
                lnz += self.params.params.tn.get(j, b) * GWHT[b] * MBAR_G0_DIV_KB;
                b += 1;
            }
            self.params.params.pr.set(j, 1, -lnz);

            let mut iz = 1usize;
            while iz <= IZFMX {
                let mut lnz_iz = 0.0;
                let mut bb = 0usize;
                while bb <= 3 {
                    lnz_iz += self.params.params.tn.get(j, iz + bb) * GWHT[bb] * MBAR_G0_DIV_KB;
                    bb += 1;
                }
                let prev = self.params.params.pr.get(j, iz);
                self.params.params.pr.set(j, iz + 1, prev - lnz_iz);
                iz += 1;
            }
            j += 1;
        }
    }
}

fn set_range_bool(arr: &mut [bool], start: usize, end: usize, value: bool) {
    let hi = end.min(arr.len().saturating_sub(1));
    if start > hi {
        return;
    }
    let mut i = start;
    while i <= hi {
        arr[i] = value;
        i += 1;
    }
}
