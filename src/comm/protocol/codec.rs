use tinyframe::ReceivedFrame;

use crate::comm::protocol::types::{
    ArmCommand, ConfigCommand, CycleCommand, CycleCreatePayload, CycleStatePayload, DebugCommand,
    MotionCommand, MotionStartPayload, MotionStatePayload, MotionValueMode, ProtoType,
    ProtocolBody, ProtocolDecodeError, ProtocolHeader, ProtocolRequest, ServoCommand,
    ServoStatePayload, StateCommand, SysCommand,
};

impl<'a> ProtocolRequest<'a> {
    pub fn decode(frame: ReceivedFrame<'a>) -> Result<Self, ProtocolDecodeError> {
        let proto_type = ProtoType::try_from(frame.typ)?;
        let (cmd, payload) = frame
            .data
            .split_first()
            .ok_or(ProtocolDecodeError::MissingCommand)?;
        let header = ProtocolHeader {
            frame_id: frame.id,
            proto_type,
            cmd: *cmd,
        };

        let body = match proto_type {
            ProtoType::Sys => ProtocolBody::Sys(decode_sys(*cmd, payload)?),
            ProtoType::Servo => ProtocolBody::Servo(decode_servo(*cmd, payload)?),
            ProtoType::Motion => ProtocolBody::Motion(decode_motion(*cmd, payload)?),
            ProtoType::Cycle => ProtocolBody::Cycle(decode_cycle(*cmd, payload)?),
            ProtoType::Arm => ProtocolBody::Arm(decode_arm(*cmd, payload)?),
            ProtoType::State => ProtocolBody::State(StateCommand {
                subcmd: *cmd,
                payload,
            }),
            ProtoType::Config => ProtocolBody::Config(decode_config(*cmd, payload)?),
            ProtoType::Debug => ProtocolBody::Debug(DebugCommand {
                subcmd: *cmd,
                payload,
            }),
        };

        Ok(Self { header, body })
    }
}

fn decode_sys<'a>(cmd: u8, payload: &'a [u8]) -> Result<SysCommand<'a>, ProtocolDecodeError> {
    match cmd {
        0x01 => Ok(SysCommand::Ping { payload }),
        0x02 => Ok(SysCommand::Pong { payload }),
        0x03 => {
            expect_len(ProtoType::Sys, cmd, payload, 0)?;
            Ok(SysCommand::Reset)
        }
        0x04 => {
            expect_len(ProtoType::Sys, cmd, payload, 0)?;
            Ok(SysCommand::GetInfo)
        }
        0x05 => {
            expect_min_len(ProtoType::Sys, cmd, payload, 3)?;
            let proto_major = payload[0];
            let proto_minor = payload[1];
            let name_len = payload[2] as usize;
            if payload.len() != 3 + name_len {
                return Err(ProtocolDecodeError::InvalidPayloadLength {
                    proto_type: ProtoType::Sys,
                    cmd,
                    expected: 3 + name_len,
                    actual: payload.len(),
                });
            }
            Ok(SysCommand::Info {
                proto_major,
                proto_minor,
                name: &payload[3..],
            })
        }
        0x06 => {
            expect_len(ProtoType::Sys, cmd, payload, 0)?;
            Ok(SysCommand::Heartbeat)
        }
        _ => Err(ProtocolDecodeError::UnknownCommand {
            proto_type: ProtoType::Sys,
            cmd,
        }),
    }
}

fn decode_servo(cmd: u8, payload: &[u8]) -> Result<ServoCommand, ProtocolDecodeError> {
    match cmd {
        0x01 => {
            expect_len(ProtoType::Servo, cmd, payload, 0)?;
            Ok(ServoCommand::Enable)
        }
        0x02 => match payload.len() {
            0 => Ok(ServoCommand::Disable { id: None }),
            1 => Ok(ServoCommand::Disable {
                id: Some(payload[0]),
            }),
            actual => Err(ProtocolDecodeError::InvalidPayloadRange {
                proto_type: ProtoType::Servo,
                cmd,
                min: 0,
                max: 1,
                actual,
            }),
        },
        0x03 => {
            expect_len(ProtoType::Servo, cmd, payload, 9)?;
            Ok(ServoCommand::SetPwm {
                id: payload[0],
                pwm: le_u32_at(payload, 1),
                duration_ms: le_u32_at(payload, 5),
            })
        }
        0x04 => {
            expect_len(ProtoType::Servo, cmd, payload, 9)?;
            Ok(ServoCommand::SetPos {
                id: payload[0],
                angle_deg: le_f32_at(payload, 1),
                duration_ms: le_u32_at(payload, 5),
            })
        }
        0x05 => {
            expect_len(ProtoType::Servo, cmd, payload, 1)?;
            Ok(ServoCommand::GetStatus { id: payload[0] })
        }
        0x06 => {
            expect_len(ProtoType::Servo, cmd, payload, 18)?;
            Ok(ServoCommand::Status(ServoStatePayload {
                subcmd: payload[0],
                id: le_u32_at(payload, 1),
                moving: payload[5] != 0,
                current_pwm: le_u32_at(payload, 6),
                target_angle_deg: le_f32_at(payload, 10),
                remaining_ms: le_u32_at(payload, 14),
            }))
        }
        0x07 => {
            expect_len(ProtoType::Servo, cmd, payload, 0)?;
            Ok(ServoCommand::Home)
        }
        _ => Err(ProtocolDecodeError::UnknownCommand {
            proto_type: ProtoType::Servo,
            cmd,
        }),
    }
}

fn decode_motion<'a>(cmd: u8, payload: &'a [u8]) -> Result<MotionCommand<'a>, ProtocolDecodeError> {
    match cmd {
        0x01 => {
            expect_min_len(ProtoType::Motion, cmd, payload, 6)?;
            let mode = MotionValueMode::decode(ProtoType::Motion, cmd, payload[0])?;
            let count = payload[1];
            let duration_ms = le_u32_at(payload, 2);
            let ids_end = 6 + count as usize;
            let values_len = count as usize * 4;
            let expected = ids_end + values_len;
            if payload.len() != expected {
                return Err(ProtocolDecodeError::InvalidPayloadLength {
                    proto_type: ProtoType::Motion,
                    cmd,
                    expected,
                    actual: payload.len(),
                });
            }
            Ok(MotionCommand::Start(MotionStartPayload {
                mode,
                count,
                duration_ms,
                ids: &payload[6..ids_end],
                values: &payload[ids_end..],
            }))
        }
        0x02 => Ok(MotionCommand::Stop {
            group_id: decode_exact_u32(ProtoType::Motion, cmd, payload)?,
        }),
        0x03 => Ok(MotionCommand::Pause {
            group_id: decode_exact_u32(ProtoType::Motion, cmd, payload)?,
        }),
        0x04 => Ok(MotionCommand::Resume {
            group_id: decode_exact_u32(ProtoType::Motion, cmd, payload)?,
        }),
        0x05 => Ok(MotionCommand::SetPlan { payload }),
        0x06 => Ok(MotionCommand::GetStatus {
            group_id: decode_exact_u32(ProtoType::Motion, cmd, payload)?,
        }),
        0x07 => {
            expect_min_len(ProtoType::Motion, cmd, payload, 5)?;
            Ok(MotionCommand::Status(MotionStatePayload {
                subcmd: payload[0],
                group_id: le_u32_at(payload, 1),
                payload: &payload[5..],
            }))
        }
        _ => Err(ProtocolDecodeError::UnknownCommand {
            proto_type: ProtoType::Motion,
            cmd,
        }),
    }
}

fn decode_cycle<'a>(cmd: u8, payload: &'a [u8]) -> Result<CycleCommand<'a>, ProtocolDecodeError> {
    match cmd {
        0x00 => {
            expect_min_len(ProtoType::Cycle, cmd, payload, 7)?;
            let mode = MotionValueMode::decode(ProtoType::Cycle, cmd, payload[0])?;
            let servo_count = payload[1];
            let pose_count = payload[2];
            let max_loops = le_u32_at(payload, 3);
            let durations_len = pose_count as usize * 4;
            let ids_len = servo_count as usize;
            let values_len = pose_count as usize * servo_count as usize * 4;
            let durations_end = 7 + durations_len;
            let ids_end = durations_end + ids_len;
            let expected = ids_end + values_len;

            if payload.len() != expected {
                return Err(ProtocolDecodeError::InvalidPayloadLength {
                    proto_type: ProtoType::Cycle,
                    cmd,
                    expected,
                    actual: payload.len(),
                });
            }

            Ok(CycleCommand::Create(CycleCreatePayload {
                mode,
                servo_count,
                pose_count,
                max_loops,
                durations_ms: &payload[7..durations_end],
                ids: &payload[durations_end..ids_end],
                values: &payload[ids_end..],
            }))
        }
        0x01 => Ok(CycleCommand::Start {
            cycle_index: decode_exact_u32(ProtoType::Cycle, cmd, payload)?,
        }),
        0x02 => Ok(CycleCommand::Restart {
            cycle_index: decode_exact_u32(ProtoType::Cycle, cmd, payload)?,
        }),
        0x03 => Ok(CycleCommand::Pause {
            cycle_index: decode_exact_u32(ProtoType::Cycle, cmd, payload)?,
        }),
        0x04 => Ok(CycleCommand::Release {
            cycle_index: decode_exact_u32(ProtoType::Cycle, cmd, payload)?,
        }),
        0x05 => Ok(CycleCommand::GetStatus {
            cycle_index: decode_exact_u32(ProtoType::Cycle, cmd, payload)?,
        }),
        0x06 => {
            expect_min_len(ProtoType::Cycle, cmd, payload, 1)?;
            Ok(CycleCommand::Status(CycleStatePayload {
                subcmd: payload[0],
                payload: &payload[1..],
            }))
        }
        0x07 => {
            expect_len(ProtoType::Cycle, cmd, payload, 0)?;
            Ok(CycleCommand::List)
        }
        _ => Err(ProtocolDecodeError::UnknownCommand {
            proto_type: ProtoType::Cycle,
            cmd,
        }),
    }
}

fn decode_arm<'a>(cmd: u8, payload: &'a [u8]) -> Result<ArmCommand<'a>, ProtocolDecodeError> {
    match cmd {
        0x01 => match payload.len() {
            0 => Ok(ArmCommand::Home { duration_ms: None }),
            4 => Ok(ArmCommand::Home {
                duration_ms: Some(le_u32_at(payload, 0)),
            }),
            actual => Err(ProtocolDecodeError::InvalidPayloadRange {
                proto_type: ProtoType::Arm,
                cmd,
                min: 0,
                max: 4,
                actual,
            }),
        },
        0x02 => {
            expect_len(ProtoType::Arm, cmd, payload, 0)?;
            Ok(ArmCommand::Stop)
        }
        0x03 => {
            expect_min_len(ProtoType::Arm, cmd, payload, 4)?;
            let angles_deg_bytes = &payload[4..];
            if !angles_deg_bytes.len().is_multiple_of(4) {
                return Err(ProtocolDecodeError::InvalidPayloadFormat {
                    proto_type: ProtoType::Arm,
                    cmd,
                });
            }
            Ok(ArmCommand::SetPose {
                duration_ms: le_u32_at(payload, 0),
                angles_deg_bytes,
            })
        }
        0x04 => {
            expect_len(ProtoType::Arm, cmd, payload, 0)?;
            Ok(ArmCommand::GetStatus)
        }
        0x05 => Ok(ArmCommand::Status {
            moving_mask: decode_exact_u32(ProtoType::Arm, cmd, payload)?,
        }),
        _ => Err(ProtocolDecodeError::UnknownCommand {
            proto_type: ProtoType::Arm,
            cmd,
        }),
    }
}

fn decode_config<'a>(cmd: u8, payload: &'a [u8]) -> Result<ConfigCommand<'a>, ProtocolDecodeError> {
    match cmd {
        0x01 => {
            expect_len(ProtoType::Config, cmd, payload, 0)?;
            Ok(ConfigCommand::Get)
        }
        0x02 => Ok(ConfigCommand::Set { payload }),
        0x03 => Ok(ConfigCommand::Save { payload }),
        0x04 => Ok(ConfigCommand::Load { payload }),
        0x05 => Ok(ConfigCommand::Reset { payload }),
        _ => Err(ProtocolDecodeError::UnknownCommand {
            proto_type: ProtoType::Config,
            cmd,
        }),
    }
}

fn decode_exact_u32(
    proto_type: ProtoType,
    cmd: u8,
    payload: &[u8],
) -> Result<u32, ProtocolDecodeError> {
    expect_len(proto_type, cmd, payload, 4)?;
    Ok(le_u32_at(payload, 0))
}

fn expect_len(
    proto_type: ProtoType,
    cmd: u8,
    payload: &[u8],
    expected: usize,
) -> Result<(), ProtocolDecodeError> {
    if payload.len() == expected {
        Ok(())
    } else {
        Err(ProtocolDecodeError::InvalidPayloadLength {
            proto_type,
            cmd,
            expected,
            actual: payload.len(),
        })
    }
}

fn expect_min_len(
    proto_type: ProtoType,
    cmd: u8,
    payload: &[u8],
    min: usize,
) -> Result<(), ProtocolDecodeError> {
    if payload.len() >= min {
        Ok(())
    } else {
        Err(ProtocolDecodeError::InvalidPayloadRange {
            proto_type,
            cmd,
            min,
            max: usize::MAX,
            actual: payload.len(),
        })
    }
}

pub(crate) fn le_u32_at(bytes: &[u8], offset: usize) -> u32 {
    u32::from_le_bytes([
        bytes[offset],
        bytes[offset + 1],
        bytes[offset + 2],
        bytes[offset + 3],
    ])
}

pub(crate) fn le_f32_at(bytes: &[u8], offset: usize) -> f32 {
    f32::from_le_bytes([
        bytes[offset],
        bytes[offset + 1],
        bytes[offset + 2],
        bytes[offset + 3],
    ])
}
