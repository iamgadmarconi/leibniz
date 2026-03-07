use std::env;
use std::fs::File;
use std::io::Read;
use std::path::{Path, PathBuf};

use crate::atmosphere::nrlmsis2_1::constants::{
    CMAG, CSFX, CSFXMOD, CSPW, CTIDE, CUT, GWHT, H_GAMMA, IZFMX, MAXNBF, MBAR_G0_DIV_KB, MBF, NDNO,
    NDO1, NL, NODES_NO, NODES_O1, NODES_TN, NSFX, NSFXMOD, NSPEC, NUT, SPECMASS, ZETA_GAMMA,
    ZETA_REF_NO, ZETA_REF_O1,
};
use crate::atmosphere::nrlmsis2_1::params::MsisParams;

#[derive(Clone, Default)]
pub struct MsisInitOptions {
    pub parameter_file: Option<PathBuf>,
    pub switch_gfn: Option<[bool; MAXNBF]>,
    pub switch_legacy: Option<[f64; 25]>,
    pub zalt_type_geodetic: Option<bool>,
    pub spec_select: Option<[bool; NSPEC]>,
    pub mass_include: Option<[bool; NSPEC]>,
    pub n2_msis00: Option<bool>,
}

#[derive(Clone)]
pub struct MsisState {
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
    pub masswgt: [f64; NSPEC],
    pub swleg: [f64; 25],
    pub swc: [f64; 25],
    pub sav: [f64; 25],
    pub params: MsisParams,
    pub nvertparm: usize,
    pub eta_tn: [[f64; 5]; 31], // k=2..6
    pub eta_o1: [[f64; 5]; 31], // k=2..4 (remaining slots unused)
    pub eta_no: [[f64; 5]; 31], // k=2..4 (remaining slots unused)
    pub hrfact_o1_ref: f64,
    pub dhrfact_o1_ref: f64,
    pub hrfact_no_ref: f64,
    pub dhrfact_no_ref: f64,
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
        let mut swleg = [0.0_f64; 25];
        swleg.fill(1.0);
        Self {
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
            masswgt: [0.0; NSPEC],
            swleg,
            swc: [0.0; 25],
            sav: [0.0; 25],
            params: MsisParams::new_empty(),
            nvertparm: 0,
            eta_tn: [[0.0; 5]; 31],
            eta_o1: [[0.0; 5]; 31],
            eta_no: [[0.0; 5]; 31],
            hrfact_o1_ref: 0.0,
            dhrfact_o1_ref: 0.0,
            hrfact_no_ref: 0.0,
            dhrfact_no_ref: 0.0,
        }
    }

    pub fn msisinit(&mut self, options: MsisInitOptions) -> Result<(), String> {
        if !self.haveparmspace {
            self.initparmspace();
        }

        let parm = resolve_parameter_file(options.parameter_file.as_deref())?;
        self.loadparmset(&parm)?;

        self.swg.fill(true);
        self.swleg.fill(1.0);
        if let Some(swg) = options.switch_gfn {
            self.swg = swg;
        } else if let Some(swlegacy) = options.switch_legacy {
            self.swleg = swlegacy;
            let legacy = self.swleg;
            self.tselec(&legacy);
        }

        self.zaltflag = options.zalt_type_geodetic.unwrap_or(true);

        if let Some(spec) = options.spec_select {
            self.specflag = spec;
        } else {
            let mut i = 1usize;
            while i < NSPEC {
                self.specflag[i] = true;
                i += 1;
            }
        }

        if self.specflag[1] {
            if let Some(mass) = options.mass_include {
                self.massflag = mass;
            } else {
                let mut i = 1usize;
                while i < NSPEC {
                    self.massflag[i] = true;
                    i += 1;
                }
            }
        } else {
            let mut i = 1usize;
            while i < NSPEC {
                self.massflag[i] = false;
                i += 1;
            }
        }

        let mut i = 1usize;
        while i < NSPEC {
            if self.massflag[i] {
                self.specflag[i] = true;
            }
            i += 1;
        }

        self.masswgt.fill(0.0);
        let mut i2 = 1usize;
        while i2 < NSPEC {
            if self.massflag[i2] {
                self.masswgt[i2] = SPECMASS[i2];
            }
            i2 += 1;
        }
        self.masswgt[1] = 0.0;
        self.masswgt[10] = 0.0;

        self.n2rflag = options.n2_msis00.unwrap_or(false);
        self.initflag = true;
        Ok(())
    }

    fn initparmspace(&mut self) {
        self.params = MsisParams::new_empty();
        self.nvertparm = self.params.tn.levels()
            + self.params.n2.levels()
            + self.params.o2.levels()
            + self.params.o1.levels()
            + self.params.he.levels()
            + self.params.h1.levels()
            + self.params.ar.levels()
            + self.params.n1.levels()
            + self.params.oa.levels()
            + self.params.no.levels()
            + 1;

        self.zsfx.fill(false);
        self.tsfx.fill(false);
        self.psfx.fill(false);
        self.zsfx[9] = true;
        self.zsfx[10] = true;
        self.zsfx[13] = true;
        self.zsfx[14] = true;
        self.zsfx[17] = true;
        self.zsfx[18] = true;
        set_range_bool(&mut self.tsfx, CTIDE, CSPW - 1, true);
        set_range_bool(&mut self.psfx, CSPW, CSPW + 59, true);

        let mut k = 2usize;
        while k <= 6 {
            let mut j = 0usize;
            while j <= NL {
                self.eta_tn[j][k - 2] = 1.0 / (NODES_TN[j + k - 1] - NODES_TN[j]);
                j += 1;
            }
            k += 1;
        }

        let mut k2 = 2usize;
        while k2 <= 4 {
            let mut j = 0usize;
            while j <= NDO1 - k2 + 1 {
                self.eta_o1[j][k2 - 2] = 1.0 / (NODES_O1[j + k2 - 1] - NODES_O1[j]);
                j += 1;
            }
            let mut jn = 0usize;
            while jn <= NDNO - k2 + 1 {
                self.eta_no[jn][k2 - 2] = 1.0 / (NODES_NO[jn + k2 - 1] - NODES_NO[jn]);
                jn += 1;
            }
            k2 += 1;
        }

        let g0_o1 = ((ZETA_REF_O1 - ZETA_GAMMA) * H_GAMMA).tanh();
        self.hrfact_o1_ref = 0.5 * (1.0 + g0_o1);
        self.dhrfact_o1_ref =
            (1.0 - (ZETA_REF_O1 - ZETA_GAMMA) * (1.0 - g0_o1) * H_GAMMA) / self.hrfact_o1_ref;
        let g0_no = ((ZETA_REF_NO - ZETA_GAMMA) * H_GAMMA).tanh();
        self.hrfact_no_ref = 0.5 * (1.0 + g0_no);
        self.dhrfact_no_ref =
            (1.0 - (ZETA_REF_NO - ZETA_GAMMA) * (1.0 - g0_no) * H_GAMMA) / self.hrfact_no_ref;

        self.haveparmspace = true;
    }

    fn loadparmset(&mut self, file_path: &Path) -> Result<(), String> {
        let mut f = File::open(file_path).map_err(|e| {
            format!(
                "MSIS parameter set '{}' not found: {}",
                file_path.display(),
                e
            )
        })?;
        let mut buf = Vec::new();
        f.read_to_end(&mut buf)
            .map_err(|e| format!("failed reading '{}': {}", file_path.display(), e))?;
        if buf.len() % 8 != 0 {
            return Err(format!(
                "invalid msis21.parm byte size {}, expected multiple of 8",
                buf.len()
            ));
        }
        let mut parmin = Vec::with_capacity(buf.len() / 8);
        for chunk in buf.chunks_exact(8) {
            let mut arr = [0u8; 8];
            arr.copy_from_slice(chunk);
            parmin.push(f64::from_le_bytes(arr));
        }

        let expected = MAXNBF * self.nvertparm;
        if parmin.len() < expected {
            return Err(format!(
                "msis21.parm too short: got {} doubles, expected at least {}",
                parmin.len(),
                expected
            ));
        }

        let mut i0 = 0usize;
        let mut i1 = self.params.tn.nl - self.params.tn.bl;
        for iz in self.params.tn.bl..=self.params.tn.nl {
            self.params.tn.fill_level_from_linear_colmajor(
                &parmin,
                i0 + (iz - self.params.tn.bl),
                iz,
            )?;
        }

        i0 = i1 + 1;
        i1 = i0;
        self.params
            .pr
            .fill_level_from_linear_colmajor(&parmin, i0, 0)?;

        i0 = i1 + 1;
        i1 = i0 + self.params.n2.nl - self.params.n2.bl;
        for iz in self.params.n2.bl..=self.params.n2.nl {
            self.params.n2.fill_level_from_linear_colmajor(
                &parmin,
                i0 + (iz - self.params.n2.bl),
                iz,
            )?;
        }

        i0 = i1 + 1;
        i1 = i0 + self.params.o2.nl - self.params.o2.bl;
        for iz in self.params.o2.bl..=self.params.o2.nl {
            self.params.o2.fill_level_from_linear_colmajor(
                &parmin,
                i0 + (iz - self.params.o2.bl),
                iz,
            )?;
        }

        i0 = i1 + 1;
        i1 = i0 + self.params.o1.nl - self.params.o1.bl;
        for iz in self.params.o1.bl..=self.params.o1.nl {
            self.params.o1.fill_level_from_linear_colmajor(
                &parmin,
                i0 + (iz - self.params.o1.bl),
                iz,
            )?;
        }

        i0 = i1 + 1;
        i1 = i0 + self.params.he.nl - self.params.he.bl;
        for iz in self.params.he.bl..=self.params.he.nl {
            self.params.he.fill_level_from_linear_colmajor(
                &parmin,
                i0 + (iz - self.params.he.bl),
                iz,
            )?;
        }

        i0 = i1 + 1;
        i1 = i0 + self.params.h1.nl - self.params.h1.bl;
        for iz in self.params.h1.bl..=self.params.h1.nl {
            self.params.h1.fill_level_from_linear_colmajor(
                &parmin,
                i0 + (iz - self.params.h1.bl),
                iz,
            )?;
        }

        i0 = i1 + 1;
        i1 = i0 + self.params.ar.nl - self.params.ar.bl;
        for iz in self.params.ar.bl..=self.params.ar.nl {
            self.params.ar.fill_level_from_linear_colmajor(
                &parmin,
                i0 + (iz - self.params.ar.bl),
                iz,
            )?;
        }

        i0 = i1 + 1;
        i1 = i0 + self.params.n1.nl - self.params.n1.bl;
        for iz in self.params.n1.bl..=self.params.n1.nl {
            self.params.n1.fill_level_from_linear_colmajor(
                &parmin,
                i0 + (iz - self.params.n1.bl),
                iz,
            )?;
        }

        i0 = i1 + 1;
        i1 = i0 + self.params.oa.nl - self.params.oa.bl;
        for iz in self.params.oa.bl..=self.params.oa.nl {
            self.params.oa.fill_level_from_linear_colmajor(
                &parmin,
                i0 + (iz - self.params.oa.bl),
                iz,
            )?;
        }

        i0 = i1 + 1;
        i1 = i0 + self.params.no.nl - self.params.no.bl;
        for iz in self.params.no.bl..=self.params.no.nl {
            self.params.no.fill_level_from_linear_colmajor(
                &parmin,
                i0 + (iz - self.params.no.bl),
                iz,
            )?;
        }

        self.smod.fill(false);
        let mut iz = 0usize;
        while iz <= NL {
            if self.params.tn.get(CSFXMOD + 0, iz) != 0.0
                || self.params.tn.get(CSFXMOD + 1, iz) != 0.0
                || self.params.tn.get(CSFXMOD + 2, iz) != 0.0
            {
                self.smod[iz] = true;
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
                lnz += self.params.tn.get(j, b) * GWHT[b] * MBAR_G0_DIV_KB;
                b += 1;
            }
            self.params.pr.set(j, 1, -lnz);

            let mut iz = 1usize;
            while iz <= IZFMX {
                let mut lnz_iz = 0.0;
                let mut bb = 0usize;
                while bb <= 3 {
                    lnz_iz += self.params.tn.get(j, iz + bb) * GWHT[bb] * MBAR_G0_DIV_KB;
                    bb += 1;
                }
                let prev = self.params.pr.get(j, iz);
                self.params.pr.set(j, iz + 1, prev - lnz_iz);
                iz += 1;
            }
            j += 1;
        }
    }

    pub fn tselec(&mut self, sv: &[f64; 25]) {
        let mut i = 0usize;
        while i < 25 {
            self.sav[i] = sv[i];
            self.swleg[i] = sv[i] % 2.0;
            if sv[i].abs() == 1.0 || sv[i].abs() == 2.0 {
                self.swc[i] = 1.0;
            } else {
                self.swc[i] = 0.0;
            }
            i += 1;
        }

        self.swg[0] = true;
        set_range_bool(&mut self.swg, CSFX, CSFX + NSFX - 1, self.swleg[0] == 1.0);
        self.swg[310] = self.swleg[0] == 1.0;
        set_range_bool(&mut self.swg, 1, 6, self.swleg[1] == 1.0);
        set_range_bool(&mut self.swg, 304, 305, self.swleg[1] == 1.0);
        set_range_bool(&mut self.swg, 311, 312, self.swleg[1] == 1.0);
        set_range_bool(&mut self.swg, 313, 314, self.swleg[1] == 1.0);
        set_indices_bool(
            &mut self.swg,
            &[7, 8, 11, 12, 15, 16, 19, 20],
            self.swleg[2] == 1.0,
        );
        set_range_bool(&mut self.swg, 306, 307, self.swleg[2] == 1.0);
        set_indices_bool(
            &mut self.swg,
            &[21, 22, 25, 26, 29, 30, 33, 34],
            self.swleg[3] == 1.0,
        );
        set_range_bool(&mut self.swg, 308, 309, self.swleg[3] == 1.0);
        set_indices_bool(
            &mut self.swg,
            &[9, 10, 13, 14, 17, 18],
            self.swleg[4] == 1.0,
        );
        set_indices_bool(
            &mut self.swg,
            &[23, 24, 27, 28, 31, 32],
            self.swleg[5] == 1.0,
        );
        set_range_bool(&mut self.swg, 35, 94, self.swleg[6] == 1.0);
        set_range_bool(&mut self.swg, 300, 303, self.swleg[6] == 1.0);
        set_range_bool(&mut self.swg, 95, 144, self.swleg[7] == 1.0);
        set_range_bool(&mut self.swg, 145, 184, self.swleg[13] == 1.0);

        set_range_bool(&mut self.swg, CMAG, CMAG + 1, false);
        if self.swleg[8] > 0.0 || self.swleg[12] == 1.0 {
            self.swg[CMAG] = true;
            self.swg[CMAG + 1] = true;
        }
        if self.swleg[8] < 0.0 {
            self.swg[CMAG] = false;
            self.swg[CMAG + 1] = true;
        }
        set_range_bool(&mut self.swg, CMAG + 2, CMAG + 12, self.swleg[8] == 1.0);
        set_range_bool(&mut self.swg, CMAG + 28, CMAG + 40, self.swleg[8] == -1.0);
        set_range_bool(
            &mut self.swg,
            CSPW,
            CSFX - 1,
            self.swleg[10] == 1.0 && self.swleg[9] == 1.0,
        );
        set_range_bool(
            &mut self.swg,
            CUT,
            CUT + NUT - 1,
            self.swleg[11] == 1.0 && self.swleg[9] == 1.0,
        );
        set_range_bool(
            &mut self.swg,
            CMAG + 13,
            CMAG + 25,
            self.swleg[12] == 1.0 && self.swleg[9] == 1.0,
        );
        set_range_bool(
            &mut self.swg,
            CMAG + 41,
            CMAG + 53,
            self.swleg[12] == 1.0 && self.swleg[9] == 1.0,
        );

        set_range_bool(
            &mut self.swg,
            CSFXMOD,
            CSFXMOD + NSFXMOD - 1,
            self.swc[0] == 1.0,
        );
        if self.swc[0] == 0.0 {
            set_range_bool(&mut self.swg, 302, 303, false);
            set_range_bool(&mut self.swg, 304, 305, false);
            set_range_bool(&mut self.swg, 306, 307, false);
            set_range_bool(&mut self.swg, 308, 309, false);
            set_range_bool(&mut self.swg, 311, 314, false);
            self.swg[447] = false;
            self.swg[454] = false;
        }
        if self.swc[1] == 0.0 {
            set_range_bool(&mut self.swg, 9, 20, false);
            set_range_bool(&mut self.swg, 23, 34, false);
            set_range_bool(&mut self.swg, 35, 184, false);
            set_range_bool(&mut self.swg, 185, 294, false);
            set_range_bool(&mut self.swg, 392, 414, false);
            set_range_bool(&mut self.swg, 420, 442, false);
            set_range_bool(&mut self.swg, 449, 453, false);
        }
        if self.swc[2] == 0.0 {
            set_range_bool(&mut self.swg, 201, 204, false);
            set_range_bool(&mut self.swg, 209, 212, false);
            set_range_bool(&mut self.swg, 217, 220, false);
            set_range_bool(&mut self.swg, 255, 258, false);
            set_range_bool(&mut self.swg, 263, 266, false);
            set_range_bool(&mut self.swg, 271, 274, false);
            set_range_bool(&mut self.swg, 306, 307, false);
        }
        if self.swc[3] == 0.0 {
            set_range_bool(&mut self.swg, 225, 228, false);
            set_range_bool(&mut self.swg, 233, 236, false);
            set_range_bool(&mut self.swg, 241, 244, false);
            set_range_bool(&mut self.swg, 275, 278, false);
            set_range_bool(&mut self.swg, 283, 286, false);
            set_range_bool(&mut self.swg, 291, 294, false);
            set_range_bool(&mut self.swg, 308, 309, false);
        }
        if self.swc[4] == 0.0 {
            set_range_bool(&mut self.swg, 47, 50, false);
            set_range_bool(&mut self.swg, 51, 54, false);
            set_range_bool(&mut self.swg, 55, 58, false);
            set_range_bool(&mut self.swg, 59, 62, false);
            set_range_bool(&mut self.swg, 63, 66, false);
            set_range_bool(&mut self.swg, 67, 70, false);
            set_range_bool(&mut self.swg, 105, 108, false);
            set_range_bool(&mut self.swg, 109, 112, false);
            set_range_bool(&mut self.swg, 113, 116, false);
            set_range_bool(&mut self.swg, 117, 120, false);
            set_range_bool(&mut self.swg, 121, 124, false);
            set_range_bool(&mut self.swg, 153, 156, false);
            set_range_bool(&mut self.swg, 157, 160, false);
            set_range_bool(&mut self.swg, 161, 164, false);
            set_range_bool(&mut self.swg, 165, 168, false);
            set_range_bool(&mut self.swg, 197, 200, false);
            set_range_bool(&mut self.swg, 205, 208, false);
            set_range_bool(&mut self.swg, 213, 216, false);
            set_range_bool(&mut self.swg, 259, 262, false);
            set_range_bool(&mut self.swg, 267, 270, false);
            set_range_bool(&mut self.swg, 394, 397, false);
            set_range_bool(&mut self.swg, 407, 410, false);
            set_range_bool(&mut self.swg, 422, 425, false);
            set_range_bool(&mut self.swg, 435, 438, false);
            self.swg[446] = false;
        }
        if self.swc[5] == 0.0 {
            set_range_bool(&mut self.swg, 221, 224, false);
            set_range_bool(&mut self.swg, 229, 232, false);
            set_range_bool(&mut self.swg, 237, 240, false);
            set_range_bool(&mut self.swg, 279, 282, false);
            set_range_bool(&mut self.swg, 287, 290, false);
        }
        if self.swc[6] == 0.0 {
            set_range_bool(&mut self.swg, 398, 401, false);
            set_range_bool(&mut self.swg, 426, 429, false);
        }
        if self.swc[10] == 0.0 {
            set_range_bool(&mut self.swg, 402, 410, false);
            set_range_bool(&mut self.swg, 430, 438, false);
            set_range_bool(&mut self.swg, 452, 453, false);
        }
        if self.swc[11] == 0.0 {
            set_range_bool(&mut self.swg, 411, 414, false);
            set_range_bool(&mut self.swg, 439, 440, false);
        }
    }

    pub fn tretrv(&self) -> [f64; 25] {
        self.sav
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

fn set_indices_bool(arr: &mut [bool], indices: &[usize], value: bool) {
    for idx in indices {
        if *idx < arr.len() {
            arr[*idx] = value;
        }
    }
}

fn resolve_parameter_file(explicit: Option<&Path>) -> Result<PathBuf, String> {
    if let Some(path) = explicit {
        if path.exists() {
            return Ok(path.to_path_buf());
        }
        return Err(format!("MSIS parameter set '{}' not found", path.display()));
    }

    for env_name in ["LEIBNIZ_NRLMSIS_PARAM", "LEIBNIZ_NRLMSIS_PARAM_FILE"] {
        if let Ok(raw) = env::var(env_name) {
            let p = PathBuf::from(raw.trim());
            if p.exists() {
                return Ok(p);
            }
        }
    }

    let rel = PathBuf::from("data/atmosphere/nrlmsis2.1/msis21.parm");
    let candidates = [
        rel.clone(),
        PathBuf::from("../").join(&rel),
        PathBuf::from("../../").join(&rel),
        PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../")
            .join(rel),
    ];

    for p in candidates {
        if p.exists() {
            return Ok(p);
        }
    }

    Err("could not locate msis21.parm; set LEIBNIZ_NRLMSIS_PARAM to the file path".into())
}
