#[derive(Debug)]
pub struct SphericalHarmonicCoefficients {
    pub n_max: usize,
    pub m_max: usize,
    pub c: Vec<f64>,
    pub s: Vec<f64>,
}

impl SphericalHarmonicCoefficients {
    pub fn idx(&self, n: usize, m: usize) -> usize {
        n * (self.m_max + 1) + m
    }
}
