include!(concat!(env!("OUT_DIR"), "/protos/mod.rs"));

pub mod arm;
pub mod arm_builder;
pub mod arm_config;
mod arm_iter;
pub mod arm_proc;
mod arm_ref;
pub mod arm_state;
mod math;
pub(crate) mod motor_backend;
mod msg;
pub use motor_backend::MotorBackend;

pub use arm::*;
pub use arm_builder::*;
pub use arm_proc::*;
pub use math::*;

pub(crate) type DynErr = Box<dyn std::error::Error>;
