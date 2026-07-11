pub mod atmosphere;
pub mod bodies;
pub mod coordinates;
pub mod eclipse;
pub mod frames;
pub mod gravity;
pub mod magnetics;
pub mod rf;
pub(crate) mod source_snapshot;
pub mod spice;

/// Astronomical unit in km — the single named `AU_KM` home (re-homed
/// here from `dynamics/dynamics/perturbations/srp.rs` in power P0 so
/// the `power/` domain never imports `dynamics/`; the SRP module
/// re-exports it, keeping every pre-existing path compiling). Shared
/// by the SRP force model, the SRP torque model
/// (`dynamics/attitude/torques/srp.rs`), and the power sun-flux math
/// (`power/energy.rs`). Never write a second au literal in domain
/// code.
pub const AU_KM: f64 = 1.495978707e8;
