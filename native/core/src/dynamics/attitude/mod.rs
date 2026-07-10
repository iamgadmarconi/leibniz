//! Rigid-body attitude dynamics (ADCS milestone M1).
//!
//! FROZEN conventions: scalar-first Hamilton quaternion [qw, qx, qy, qz],
//! body-to-inertial (v_I = C_BI(q) v_B), single home
//! `math/numerics/quaternion.rs`. Units: translational km / km/s; rotational
//! SI (rad, rad/s, N*m, kg*m^2). Flat-state canonical order:
//! [r(3), v(3)] [m] [q(4), omega(3)] [h_wheels(N)] [delta_gimbals(M)];
//! attitude-only layouts drop the translational and mass blocks.
//! Composition order is frozen: translational perturbations compose INSIDE
//! (`compose_dynamics`), the rigid-body decorator wraps OUTSIDE
//! (`compose_rigid_body`).
//! M3 adds actuator commands (right-continuous ZOH `commands.rs`) and
//! actuator suites (RW + MTQ + RCS, `actuators/`) to the rigid-body EOM.
pub mod actuators;
pub mod commands;
pub(crate) mod composition;
pub mod reference_orbit;
pub(crate) mod rigid_body;
pub(crate) mod state;
pub mod torques;

pub use actuators::ActuatorSuiteSpec;
#[allow(unused_imports)]
pub(crate) use actuators::{ActuatorEvaluation, ActuatorSuite};
pub use commands::{
    ActuatorCommandSource, ActuatorCommands, MAX_ZOH_COMMAND_TICKS, ZohCommandSchedule,
};
pub use composition::RigidBodySpec;
pub use reference_orbit::ReferenceOrbit;
#[allow(unused_imports)]
pub(crate) use rigid_body::RigidBodyDynamics;
#[allow(unused_imports)]
pub(crate) use state::RigidBodyState;
pub use torques::MAX_TORQUE_MODELS;
