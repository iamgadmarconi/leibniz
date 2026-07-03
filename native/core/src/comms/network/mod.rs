//! Network topology: ground terminals (station + RF chain composition),
//! end-agnostic link ends/specs, and bent-pipe relay paths (C5).

pub mod link;
pub mod relay;
pub mod terminal;

pub use link::{LinkEnd, LinkSpec};
pub use relay::RelayPath;
pub use terminal::{GroundTerminalSpec, MAX_ANTENNA_COUNT};
