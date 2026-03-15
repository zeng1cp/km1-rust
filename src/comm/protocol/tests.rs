use tinyframe::ReceivedFrame;

use super::*;

#[test]
fn decode_sys_ping() {
    let frame = ReceivedFrame {
        id: 1,
        typ: ProtoType::Sys.as_u32(),
        data: &[0x01, 0xAA, 0xBB],
        timed_out: false,
    };

    let request = ProtocolRequest::decode(frame).unwrap();
    assert_eq!(request.header.cmd, 0x01);
    assert_eq!(
        request.body,
        ProtocolBody::Sys(SysCommand::Ping {
            payload: &[0xAA, 0xBB]
        })
    );
}

#[test]
fn decode_motion_start_validates_lengths() {
    let frame = ReceivedFrame {
        id: 2,
        typ: ProtoType::Motion.as_u32(),
        data: &[
            0x01, 0x01, 0x02, 0x64, 0x00, 0x00, 0x00, 0x01, 0x02, 1, 0, 0, 0, 2, 0, 0, 0,
        ],
        timed_out: false,
    };

    let request = ProtocolRequest::decode(frame).unwrap();
    match request.body {
        ProtocolBody::Motion(MotionCommand::Start(payload)) => {
            assert_eq!(payload.mode, MotionValueMode::AngleDeg);
            assert_eq!(payload.count, 2);
            assert_eq!(payload.duration_ms, 100);
            assert_eq!(payload.ids, &[0x01, 0x02]);
            assert_eq!(payload.values.len(), 8);
        }
        other => panic!("unexpected request: {:?}", other),
    }
}

#[test]
fn encode_sys_info() {
    let message = ProtocolMessage::<32>::sys_info(1, 2, "KM1").unwrap();
    assert_eq!(message.proto_type(), ProtoType::Sys);
    assert_eq!(
        message.as_bytes(),
        &[0x05, 0x01, 0x02, 0x03, b'K', b'M', b'1']
    );
}
