use crate::errors::LeibnizResult;

pub trait SpiceBackend {
    fn load_kernels(&self) -> LeibnizResult<()>;
    fn validate_body_fixed_frame(&self, body_name: &str) -> LeibnizResult<String>;
    fn pxform(&self, from_frame: &str, to_frame: &str, et: f64) -> LeibnizResult<[[f64; 3]; 3]>;
    fn sxform(&self, from_frame: &str, to_frame: &str, et: f64) -> LeibnizResult<[[f64; 6]; 6]>;
}
