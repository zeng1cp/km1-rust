#![no_std]
#![no_main]
#![deny(
    clippy::mem_forget,
    reason = "mem::forget is generally not safe to do with esp_hal types, especially those \
    holding buffers for the duration of a data transfer."
)]
#![deny(clippy::large_stack_frames)]

use defmt::{Debug2Format, info, warn};
use esp_hal::gpio::DriveMode;
use esp_hal::ledc::{
    LSGlobalClkSource, Ledc, LowSpeed,
    channel::{self, ChannelIFace},
    timer::{self, TimerIFace},
};
use esp_hal::time::{Instant, Rate};
use esp_hal::timer::timg::TimerGroup;
use esp_hal::{clock::CpuClock, main};
use esp_radio::ble::controller::BleConnector;
use km1_rust::ble_passthrough::{BlePassthrough, BlePassthroughConfig};
use km1_rust::comm::protocol::{ProtocolRuntime, ProtocolRuntimeError, ProtocolServerConfig};
use km1_rust::comm::transport::tinyframe_ble_port::{TinyFrameBlePort, TinyFrameBlePortError};
use km1_rust::servos::config::LoadStatus;
use km1_rust::servos::engine::{MotionEngine, quadratic_in_easing};
use km1_rust::servos::hal::{LedcPwmChannel, PwmOutput, ServoDrivers};
use km1_rust::servos::profile::SERVO_COUNT;
use km1_rust::storage::config::{ServoConfigFlashStorage, new_servo_config_manager_with_fallback};
use tinyframe::{Frame, FrameChannel, ListenerAction, NoChecksum, Peer, ReceivedFrame, TinyFrame};
use {esp_backtrace as _, esp_println as _};

// This creates a default app-descriptor required by the esp-idf bootloader.
// For more information see: <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/system/app_image_format.html#application-description>
esp_bootloader_esp_idf::esp_app_desc!();

const TF_BLE_FRAME_CAPACITY: usize = 244;
const TF_BLE_TX_QUEUE_DEPTH: usize = 8;
const TF_RX_CAPACITY: usize = 244;
const TF_ID_LISTENERS: usize = 4;
const TF_TYPE_LISTENERS: usize = 4;
const TF_SOF: u8 = 0x01;
const PROTOCOL_RESPONSE_CAPACITY: usize = 128;
const PROTOCOL_STATE_CAPACITY: usize = 128;
const PROTOCOL_STATE_QUEUE_DEPTH: usize = 8;
const PROTOCOL_MOTION_GROUP_SLOTS: usize = 8;
const PROTOCOL_CYCLE_SLOTS: usize = 6;
const PROTOCOL_CYCLE_POSES: usize = 8;

type TinyFrameBleTransport = TinyFrameBlePort<TF_BLE_FRAME_CAPACITY, TF_BLE_TX_QUEUE_DEPTH>;
type AppProtocol<'d> = ProtocolRuntime<
    ServoConfigFlashStorage<'d>,
    PROTOCOL_STATE_CAPACITY,
    PROTOCOL_STATE_QUEUE_DEPTH,
    PROTOCOL_MOTION_GROUP_SLOTS,
    PROTOCOL_CYCLE_SLOTS,
    PROTOCOL_CYCLE_POSES,
>;
type TinyFrameEngine = TinyFrame<
    AppContext<'static>,
    TinyFrameBleTransport,
    NoChecksum,
    TF_RX_CAPACITY,
    TF_ID_LISTENERS,
    TF_TYPE_LISTENERS,
    1,
    1,
    1,
>;

struct AppContext<'d> {
    received_frames: u32,
    protocol: AppProtocol<'d>,
}

fn log_tinyframe_frame(prefix: &str, frame: ReceivedFrame<'_>) {
    if frame.timed_out {
        warn!("{} timeout id={}", prefix, frame.id);
        return;
    }

    info!(
        "{} id={} type={} len={} payload={=[u8]:x}",
        prefix,
        frame.id,
        frame.typ,
        frame.data.len(),
        frame.data
    );
}

fn on_protocol_frame(
    ctx: &mut AppContext<'_>,
    channel: &mut FrameChannel<'_, TinyFrameBleTransport, NoChecksum, 1, 1, 1>,
    frame: ReceivedFrame<'_>,
) -> ListenerAction {
    if frame.timed_out {
        return ListenerAction::Close;
    }

    ctx.received_frames = ctx.received_frames.saturating_add(1);
    log_tinyframe_frame("TinyFrame RX", frame);
    info!("TinyFrame RX count={}", ctx.received_frames);

    let request = match ctx.protocol.decode(frame) {
        Ok(request) => request,
        Err(err) => {
            warn!("Protocol decode failed: {}", Debug2Format(&err));
            return ListenerAction::Stay;
        }
    };

    info!("Protocol RX: {}", Debug2Format(&request));

    match ctx.protocol.handle::<PROTOCOL_RESPONSE_CAPACITY>(request) {
        Ok(Some(response)) => {
            info!(
                "Protocol TX type={} cmd={} len={} payload={=[u8]:x}",
                response.proto_type().as_u32(),
                response.cmd(),
                response.payload().len(),
                response.payload()
            );
            if let Err(err) = response.respond(channel, frame) {
                warn!("Protocol respond failed: {}", Debug2Format(&err));
            }
        }
        Ok(None) => {}
        Err(ProtocolRuntimeError::UnsupportedCommand { header }) => {
            warn!(
                "Protocol unsupported type={} cmd={} frame_id={}",
                header.proto_type.as_u32(),
                header.cmd,
                header.frame_id
            );
        }
        Err(err) => {
            warn!("Protocol handle failed: {}", Debug2Format(&err));
        }
    }

    ListenerAction::Stay
}

fn current_millis() -> u64 {
    Instant::now().duration_since_epoch().as_millis()
}

#[allow(
    clippy::large_stack_frames,
    reason = "it's not unusual to allocate larger buffers etc. in main"
)]
#[main]
fn main() -> ! {
    let config = esp_hal::Config::default().with_cpu_clock(CpuClock::max());
    let peripherals = esp_hal::init(config);

    esp_alloc::heap_allocator!(#[esp_hal::ram(reclaimed)] size: 66320);

    let timg0 = TimerGroup::new(peripherals.TIMG0);
    let sw_interrupt =
        esp_hal::interrupt::software::SoftwareInterruptControl::new(peripherals.SW_INTERRUPT);
    esp_rtos::start(timg0.timer0, sw_interrupt.software_interrupt0);

    info!("RTOS support initialized");

    let mut ledc = Ledc::new(peripherals.LEDC);
    ledc.set_global_slow_clock(LSGlobalClkSource::APBClk);

    let mut timer0 = ledc.timer::<LowSpeed>(timer::Number::Timer0);
    if let Err(err) = timer0.configure(timer::config::Config {
        duty: timer::config::Duty::Duty13Bit,
        clock_source: timer::LSClockSource::APBClk,
        frequency: Rate::from_hz(50),
    }) {
        defmt::panic!("LEDC timer configure failed: {}", Debug2Format(&err));
    }

    let mut ch0 = ledc.channel(channel::Number::Channel0, peripherals.GPIO1);
    let mut ch1 = ledc.channel(channel::Number::Channel1, peripherals.GPIO2);
    let mut ch2 = ledc.channel(channel::Number::Channel2, peripherals.GPIO3);
    let mut ch3 = ledc.channel(channel::Number::Channel3, peripherals.GPIO4);
    let mut ch4 = ledc.channel(channel::Number::Channel4, peripherals.GPIO5);
    let mut ch5 = ledc.channel(channel::Number::Channel5, peripherals.GPIO6);

    for ch in [&mut ch0, &mut ch1, &mut ch2, &mut ch3, &mut ch4, &mut ch5] {
        if let Err(err) = ch.configure(channel::config::Config {
            timer: &timer0,
            duty_pct: 7,
            drive_mode: DriveMode::PushPull,
        }) {
            defmt::panic!("LEDC channel configure failed: {}", Debug2Format(&err));
        }
    }

    let mut pwm0 = LedcPwmChannel::new(ch0);
    let mut pwm1 = LedcPwmChannel::new(ch1);
    let mut pwm2 = LedcPwmChannel::new(ch2);
    let mut pwm3 = LedcPwmChannel::new(ch3);
    let mut pwm4 = LedcPwmChannel::new(ch4);
    let mut pwm5 = LedcPwmChannel::new(ch5);

    let drivers: [&mut dyn PwmOutput; SERVO_COUNT] = [
        &mut pwm0, &mut pwm1, &mut pwm2, &mut pwm3, &mut pwm4, &mut pwm5,
    ];
    let mut outputs = ServoDrivers::new(drivers);
    if let Err(err) = outputs.init_all() {
        defmt::panic!("Servo output init failed: {}", Debug2Format(&err));
    }

    let (mut config_mgr, load_status) =
        match new_servo_config_manager_with_fallback(peripherals.FLASH, "storage") {
            Ok(value) => value,
            Err(err) => defmt::panic!("Servo config init failed: {}", Debug2Format(&err)),
        };
    match load_status {
        LoadStatus::Loaded => info!("Servo config loaded from storage"),
        LoadStatus::Empty => info!("Servo config storage is empty"),
        LoadStatus::Defaulted(_) => {
            warn!("Servo config fallback to defaults");
            if let Err(err) = config_mgr.save() {
                defmt::panic!(
                    "Persist default servo config failed: {}",
                    Debug2Format(&err)
                );
            }
            info!("Default servo config persisted");
        }
    }

    let mut engine = MotionEngine::new();
    engine.set_easing_function(quadratic_in_easing);

    let radio_init = match esp_radio::init() {
        Ok(radio_init) => radio_init,
        Err(err) => defmt::panic!(
            "Failed to initialize Wi-Fi/BLE controller: {}",
            Debug2Format(&err)
        ),
    };
    let transport = match BleConnector::new(&radio_init, peripherals.BT, Default::default()) {
        Ok(transport) => transport,
        Err(err) => defmt::panic!("Failed to create BLE transport: {}", Debug2Format(&err)),
    };

    let mut ble = match BlePassthrough::new(BlePassthroughConfig::default()) {
        Ok(ble) => ble,
        Err(err) => defmt::panic!("BLE passthrough init failed: {}", Debug2Format(&err)),
    };

    let mut tinyframe = match TinyFrameEngine::new(
        AppContext {
            received_frames: 0,
            protocol: AppProtocol::new(
                ProtocolServerConfig {
                    proto_major: 1,
                    proto_minor: 0,
                    device_name: "KM1-BLE",
                },
                config_mgr,
                engine,
            ),
        },
        TinyFrameBleTransport::new(),
        NoChecksum,
        Peer::Slave,
        TF_SOF,
        200,
    ) {
        Ok(tinyframe) => tinyframe,
        Err(err) => defmt::panic!("TinyFrame init failed: {}", Debug2Format(&err)),
    };
    tinyframe.set_generic_listener(on_protocol_frame);
    let mut last_tick_ms = current_millis();

    let result = ble.run(transport, |passthrough| {
        let mut needs_output_sync = false;

        while let Some(frame) = tinyframe.transport_mut().try_recv_frame(passthrough) {
            tinyframe.accept(frame.as_slice());
            needs_output_sync = true;
        }

        let now_ms = current_millis();
        while last_tick_ms < now_ms {
            last_tick_ms += 1;
            if let Err(err) = tinyframe.context_mut().protocol.tick_1ms() {
                warn!("Protocol tick failed: {}", Debug2Format(&err));
                break;
            }
            needs_output_sync = true;
        }

        if needs_output_sync {
            if let Err(err) = tinyframe.context().protocol.sync_outputs(&mut outputs) {
                warn!("Servo hardware sync failed: {}", Debug2Format(&err));
            }
        }

        while let Some(message) = tinyframe.context_mut().protocol.pop_pending_message() {
            info!(
                "Protocol TX type={} cmd={} len={} payload={=[u8]:x}",
                message.proto_type().as_u32(),
                message.cmd(),
                message.payload().len(),
                message.payload()
            );
            if let Err(err) = tinyframe.send(
                Frame {
                    id: 0,
                    typ: message.proto_type().as_u32(),
                    is_response: false,
                },
                message.as_bytes(),
            ) {
                warn!("Protocol state send failed: {}", Debug2Format(&err));
                break;
            }
        }

        tinyframe.tick();

        if let Err(err) = tinyframe.transport_mut().flush_link(passthrough) {
            match err {
                TinyFrameBlePortError::Link(link_err) => {
                    warn!("TinyFrame BLE flush failed: {}", Debug2Format(&link_err));
                }
                other => {
                    warn!(
                        "TinyFrame BLE transport state error: {}",
                        Debug2Format(&other)
                    );
                }
            }
        }
    });

    match result {
        Ok(()) => defmt::panic!("BLE passthrough exited unexpectedly"),
        Err(err) => defmt::panic!("BLE passthrough failed: {}", Debug2Format(&err)),
    }
}
