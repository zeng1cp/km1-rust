//! Protocol layer for TinyFrame-based KM1 communication.

mod codec;
mod runtime;
mod server;
mod types;

pub use runtime::{ProtocolRuntime, ProtocolRuntimeError};
pub use server::ProtocolServer;
pub use types::{
    ArmCommand, ConfigCommand, CycleCommand, CycleCreatePayload, CycleStatePayload,
    DEFAULT_CYCLE_POSES, DEFAULT_CYCLE_SLOTS, DebugCommand, MotionCommand, MotionStartPayload,
    MotionStatePayload, MotionValueMode, ProtoType, ProtocolBody, ProtocolDecodeError,
    ProtocolEncodeError, ProtocolHandleError, ProtocolHeader, ProtocolMessage, ProtocolRequest,
    ProtocolServerConfig, ProtocolServerStats, STATE_CMD_ARM, STATE_CMD_CONFIG, STATE_CMD_CYCLE,
    STATE_CMD_MOTION, STATE_CMD_SERVO, STATE_CMD_SYS, ServoCommand, ServoStatePayload,
    StateCommand, SysCommand,
};

#[cfg(test)]
mod tests;
