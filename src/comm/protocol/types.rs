use heapless::Vec;
use tinyframe::{Checksum, FrameChannel, ReceivedFrame, Transport};

pub const STATE_CMD_SYS: u8 = 0x01;
pub const STATE_CMD_SERVO: u8 = 0x02;
pub const STATE_CMD_MOTION: u8 = 0x03;
pub const STATE_CMD_CYCLE: u8 = 0x04;
pub const STATE_CMD_ARM: u8 = 0x05;
pub const STATE_CMD_CONFIG: u8 = 0x06;

pub const DEFAULT_CYCLE_SLOTS: usize = 6;
pub const DEFAULT_CYCLE_POSES: usize = 8;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum ProtoType {
    Sys = 0x01,
    Servo = 0x10,
    Motion = 0x11,
    Cycle = 0x12,
    Arm = 0x13,
    State = 0xD0,
    Config = 0xE0,
    Debug = 0xF0,
}

impl ProtoType {
    pub const fn as_u32(self) -> u32 {
        self as u8 as u32
    }
}

impl TryFrom<u32> for ProtoType {
    type Error = ProtocolDecodeError;

    fn try_from(value: u32) -> Result<Self, Self::Error> {
        match value {
            0x01 => Ok(Self::Sys),
            0x10 => Ok(Self::Servo),
            0x11 => Ok(Self::Motion),
            0x12 => Ok(Self::Cycle),
            0x13 => Ok(Self::Arm),
            0xD0 => Ok(Self::State),
            0xE0 => Ok(Self::Config),
            0xF0 => Ok(Self::Debug),
            other => Err(ProtocolDecodeError::UnknownType(other)),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ProtocolHeader {
    pub frame_id: u32,
    pub proto_type: ProtoType,
    pub cmd: u8,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ProtocolDecodeError {
    UnknownType(u32),
    MissingCommand,
    UnknownCommand {
        proto_type: ProtoType,
        cmd: u8,
    },
    InvalidPayloadLength {
        proto_type: ProtoType,
        cmd: u8,
        expected: usize,
        actual: usize,
    },
    InvalidPayloadRange {
        proto_type: ProtoType,
        cmd: u8,
        min: usize,
        max: usize,
        actual: usize,
    },
    InvalidPayloadFormat {
        proto_type: ProtoType,
        cmd: u8,
    },
    InvalidMode {
        proto_type: ProtoType,
        cmd: u8,
        mode: u8,
    },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ProtocolEncodeError {
    BufferTooSmall { capacity: usize, actual: usize },
    DeviceNameTooLong { actual: usize },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ProtocolHandleError {
    UnsupportedCommand { header: ProtocolHeader },
    Encode(ProtocolEncodeError),
}

impl From<ProtocolEncodeError> for ProtocolHandleError {
    fn from(value: ProtocolEncodeError) -> Self {
        Self::Encode(value)
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ProtocolServerStats {
    pub decoded_frames: u32,
    pub decode_errors: u32,
    pub handled_frames: u32,
    pub responded_frames: u32,
    pub unsupported_frames: u32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ProtocolServerConfig {
    pub proto_major: u8,
    pub proto_minor: u8,
    pub device_name: &'static str,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SysCommand<'a> {
    Ping {
        payload: &'a [u8],
    },
    Pong {
        payload: &'a [u8],
    },
    Reset,
    GetInfo,
    Info {
        proto_major: u8,
        proto_minor: u8,
        name: &'a [u8],
    },
    Heartbeat,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ServoStatePayload {
    pub subcmd: u8,
    pub id: u32,
    pub moving: bool,
    pub current_pwm: u32,
    pub target_angle_deg: f32,
    pub remaining_ms: u32,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ServoCommand {
    Enable,
    Disable {
        id: Option<u8>,
    },
    SetPwm {
        id: u8,
        pwm: u32,
        duration_ms: u32,
    },
    SetPos {
        id: u8,
        angle_deg: f32,
        duration_ms: u32,
    },
    GetStatus {
        id: u8,
    },
    Status(ServoStatePayload),
    Home,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MotionValueMode {
    Pwm = 0,
    AngleDeg = 1,
}

impl MotionValueMode {
    pub(crate) fn decode(
        proto_type: ProtoType,
        cmd: u8,
        mode: u8,
    ) -> Result<Self, ProtocolDecodeError> {
        match mode {
            0 => Ok(Self::Pwm),
            1 => Ok(Self::AngleDeg),
            other => Err(ProtocolDecodeError::InvalidMode {
                proto_type,
                cmd,
                mode: other,
            }),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct MotionStartPayload<'a> {
    pub mode: MotionValueMode,
    pub count: u8,
    pub duration_ms: u32,
    pub ids: &'a [u8],
    pub values: &'a [u8],
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct MotionStatePayload<'a> {
    pub subcmd: u8,
    pub group_id: u32,
    pub payload: &'a [u8],
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MotionCommand<'a> {
    Start(MotionStartPayload<'a>),
    Stop { group_id: u32 },
    Pause { group_id: u32 },
    Resume { group_id: u32 },
    SetPlan { payload: &'a [u8] },
    GetStatus { group_id: u32 },
    Status(MotionStatePayload<'a>),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CycleCreatePayload<'a> {
    pub mode: MotionValueMode,
    pub servo_count: u8,
    pub pose_count: u8,
    pub max_loops: u32,
    pub durations_ms: &'a [u8],
    pub ids: &'a [u8],
    pub values: &'a [u8],
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CycleStatePayload<'a> {
    pub subcmd: u8,
    pub payload: &'a [u8],
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CycleCommand<'a> {
    Create(CycleCreatePayload<'a>),
    Start { cycle_index: u32 },
    Restart { cycle_index: u32 },
    Pause { cycle_index: u32 },
    Release { cycle_index: u32 },
    GetStatus { cycle_index: u32 },
    Status(CycleStatePayload<'a>),
    List,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ArmCommand<'a> {
    Home {
        duration_ms: Option<u32>,
    },
    Stop,
    SetPose {
        duration_ms: u32,
        angles_deg_bytes: &'a [u8],
    },
    GetStatus,
    Status {
        moving_mask: u32,
    },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ConfigCommand<'a> {
    Get,
    Set { payload: &'a [u8] },
    Save { payload: &'a [u8] },
    Load { payload: &'a [u8] },
    Reset { payload: &'a [u8] },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct StateCommand<'a> {
    pub subcmd: u8,
    pub payload: &'a [u8],
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DebugCommand<'a> {
    pub subcmd: u8,
    pub payload: &'a [u8],
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ProtocolBody<'a> {
    Sys(SysCommand<'a>),
    Servo(ServoCommand),
    Motion(MotionCommand<'a>),
    Cycle(CycleCommand<'a>),
    Arm(ArmCommand<'a>),
    State(StateCommand<'a>),
    Config(ConfigCommand<'a>),
    Debug(DebugCommand<'a>),
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ProtocolRequest<'a> {
    pub header: ProtocolHeader,
    pub body: ProtocolBody<'a>,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ProtocolMessage<const N: usize> {
    proto_type: ProtoType,
    data: Vec<u8, N>,
}

impl<const N: usize> ProtocolMessage<N> {
    pub fn new(proto_type: ProtoType, cmd: u8) -> Result<Self, ProtocolEncodeError> {
        let mut data = Vec::new();
        data.push(cmd)
            .map_err(|_| ProtocolEncodeError::BufferTooSmall {
                capacity: N,
                actual: 1,
            })?;
        Ok(Self { proto_type, data })
    }

    pub fn proto_type(&self) -> ProtoType {
        self.proto_type
    }

    pub fn cmd(&self) -> u8 {
        self.data[0]
    }

    pub fn as_bytes(&self) -> &[u8] {
        self.data.as_slice()
    }

    pub fn payload(&self) -> &[u8] {
        &self.data[1..]
    }

    pub fn push_u8(&mut self, value: u8) -> Result<(), ProtocolEncodeError> {
        let actual = self.data.len() + 1;
        self.data
            .push(value)
            .map_err(|_| ProtocolEncodeError::BufferTooSmall {
                capacity: N,
                actual,
            })
    }

    pub fn extend_from_slice(&mut self, bytes: &[u8]) -> Result<(), ProtocolEncodeError> {
        let actual = self.data.len() + bytes.len();
        self.data
            .extend_from_slice(bytes)
            .map_err(|_| ProtocolEncodeError::BufferTooSmall {
                capacity: N,
                actual,
            })
    }

    pub fn push_u32_le(&mut self, value: u32) -> Result<(), ProtocolEncodeError> {
        self.extend_from_slice(&value.to_le_bytes())
    }

    pub fn push_f32_le(&mut self, value: f32) -> Result<(), ProtocolEncodeError> {
        self.extend_from_slice(&value.to_le_bytes())
    }

    pub fn respond<T, K, const ID: usize, const LEN: usize, const TY: usize>(
        &self,
        channel: &mut FrameChannel<'_, T, K, ID, LEN, TY>,
        request: ReceivedFrame<'_>,
    ) -> Result<(), tinyframe::Error<T::Error>>
    where
        T: Transport,
        K: Checksum,
    {
        channel.respond(request, self.proto_type.as_u32(), self.as_bytes())
    }

    pub fn sys_pong(payload: &[u8]) -> Result<Self, ProtocolEncodeError> {
        let mut message = Self::new(ProtoType::Sys, 0x02)?;
        message.extend_from_slice(payload)?;
        Ok(message)
    }

    pub fn sys_info(
        proto_major: u8,
        proto_minor: u8,
        device_name: &str,
    ) -> Result<Self, ProtocolEncodeError> {
        if device_name.len() > u8::MAX as usize {
            return Err(ProtocolEncodeError::DeviceNameTooLong {
                actual: device_name.len(),
            });
        }

        let mut message = Self::new(ProtoType::Sys, 0x05)?;
        message.push_u8(proto_major)?;
        message.push_u8(proto_minor)?;
        message.push_u8(device_name.len() as u8)?;
        message.extend_from_slice(device_name.as_bytes())?;
        Ok(message)
    }
}
