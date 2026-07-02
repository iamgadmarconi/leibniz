use crate::environment::atmosphere::nrlmsis21::{
    constants::{MAXNBF, NL, NLS, NSPLNO, NSPLO1},
    error::Nrlmsis21Error,
};

#[derive(Clone)]
pub struct BasisSubset {
    pub name: &'static str,
    pub bl: usize,
    pub nl: usize,
    // Stored as beta[j * levels + (iz - bl)].
    pub beta: Vec<f64>,
}

impl BasisSubset {
    pub fn new(name: &'static str, bl: usize, nl: usize) -> Self {
        let levels = nl - bl + 1;
        Self {
            name,
            bl,
            nl,
            beta: vec![0.0; MAXNBF * levels],
        }
    }

    #[inline]
    pub fn levels(&self) -> usize {
        self.nl - self.bl + 1
    }

    #[inline]
    fn idx(&self, j: usize, iz: usize) -> usize {
        debug_assert!(j < MAXNBF);
        debug_assert!(iz >= self.bl && iz <= self.nl);
        j * self.levels() + (iz - self.bl)
    }

    #[inline]
    pub fn get(&self, j: usize, iz: usize) -> f64 {
        self.beta[self.idx(j, iz)]
    }

    #[inline]
    pub fn set(&mut self, j: usize, iz: usize, value: f64) {
        let idx = self.idx(j, iz);
        self.beta[idx] = value;
    }

    pub fn dot_with_gf(&self, iz: usize, gf: &[f64; MAXNBF], upper: usize) -> f64 {
        let mut sum = 0.0;
        let stop = upper.min(MAXNBF - 1);
        let mut j = 0usize;
        while j <= stop {
            sum += self.get(j, iz) * gf[j];
            j += 1;
        }
        sum
    }

    pub fn fill_level_from_linear_colmajor(
        &mut self,
        linear: &[f64],
        source_col: usize,
        target_iz: usize,
    ) -> Result<(), Nrlmsis21Error> {
        if target_iz < self.bl || target_iz > self.nl {
            return Err(Nrlmsis21Error::ParameterRange(format!(
                "subset '{}' level index {} out of range [{}..={}]",
                self.name, target_iz, self.bl, self.nl
            )));
        }
        let need = MAXNBF * (source_col + 1);
        if linear.len() < need {
            return Err(Nrlmsis21Error::ParameterSize(format!(
                "parameter table too short for column {} (len={})",
                source_col,
                linear.len()
            )));
        }
        let mut j = 0usize;
        while j < MAXNBF {
            // Fortran column-major: value(i,j) -> linear[i + MAXNBF*j]
            let value = linear[j + MAXNBF * source_col];
            self.set(j, target_iz, value);
            j += 1;
        }
        Ok(())
    }
}

#[derive(Clone)]
pub struct MsisParams {
    pub tn: BasisSubset,
    pub pr: BasisSubset,
    pub n2: BasisSubset,
    pub o2: BasisSubset,
    pub o1: BasisSubset,
    pub he: BasisSubset,
    pub h1: BasisSubset,
    pub ar: BasisSubset,
    pub n1: BasisSubset,
    pub oa: BasisSubset,
    pub no: BasisSubset,
}

impl MsisParams {
    pub fn new_empty() -> Self {
        Self {
            tn: BasisSubset::new("TN", 0, NL),
            pr: BasisSubset::new("PR", 0, NL),
            n2: BasisSubset::new("N2", 0, NLS),
            o2: BasisSubset::new("O2", 0, NLS),
            o1: BasisSubset::new("O1", 0, NLS + NSPLO1),
            he: BasisSubset::new("HE", 0, NLS),
            h1: BasisSubset::new("H1", 0, NLS),
            ar: BasisSubset::new("AR", 0, NLS),
            n1: BasisSubset::new("N1", 0, NLS),
            oa: BasisSubset::new("OA", 0, NLS),
            no: BasisSubset::new("NO", 0, NLS + NSPLNO),
        }
    }
}
