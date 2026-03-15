use tinyframe::ReceivedFrame;

use crate::comm::protocol::types::{
    ProtocolBody, ProtocolDecodeError, ProtocolHandleError, ProtocolMessage, ProtocolRequest,
    ProtocolServerConfig, ProtocolServerStats, SysCommand,
};

pub struct ProtocolServer {
    config: ProtocolServerConfig,
    stats: ProtocolServerStats,
}

impl ProtocolServer {
    pub const fn new(config: ProtocolServerConfig) -> Self {
        Self {
            config,
            stats: ProtocolServerStats {
                decoded_frames: 0,
                decode_errors: 0,
                handled_frames: 0,
                responded_frames: 0,
                unsupported_frames: 0,
            },
        }
    }

    pub fn stats(&self) -> ProtocolServerStats {
        self.stats
    }

    pub fn decode<'a>(
        &mut self,
        frame: ReceivedFrame<'a>,
    ) -> Result<ProtocolRequest<'a>, ProtocolDecodeError> {
        match ProtocolRequest::decode(frame) {
            Ok(request) => {
                self.stats.decoded_frames = self.stats.decoded_frames.saturating_add(1);
                Ok(request)
            }
            Err(error) => {
                self.stats.decode_errors = self.stats.decode_errors.saturating_add(1);
                Err(error)
            }
        }
    }

    pub fn handle<const N: usize>(
        &mut self,
        request: ProtocolRequest<'_>,
    ) -> Result<Option<ProtocolMessage<N>>, ProtocolHandleError> {
        self.stats.handled_frames = self.stats.handled_frames.saturating_add(1);

        let response = match request.body {
            ProtocolBody::Sys(SysCommand::Ping { payload }) => {
                Some(ProtocolMessage::sys_pong(payload)?)
            }
            ProtocolBody::Sys(SysCommand::GetInfo) => Some(ProtocolMessage::sys_info(
                self.config.proto_major,
                self.config.proto_minor,
                self.config.device_name,
            )?),
            ProtocolBody::Sys(SysCommand::Heartbeat)
            | ProtocolBody::Sys(SysCommand::Pong { .. })
            | ProtocolBody::Sys(SysCommand::Info { .. }) => None,
            _ => {
                self.stats.unsupported_frames = self.stats.unsupported_frames.saturating_add(1);
                return Err(ProtocolHandleError::UnsupportedCommand {
                    header: request.header,
                });
            }
        };

        if response.is_some() {
            self.stats.responded_frames = self.stats.responded_frames.saturating_add(1);
        }

        Ok(response)
    }
}
