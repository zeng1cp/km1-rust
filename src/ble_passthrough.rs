use core::{
    cell::{Cell, RefCell},
    cmp::min,
};

use bleps::{
    Addr, Ble, Error as BleError, HciConnector, PollResult,
    ad_structure::{
        AdStructure, BR_EDR_NOT_SUPPORTED, LE_GENERAL_DISCOVERABLE, create_advertising_data,
    },
    att::{AttErrorCode, Uuid},
    attribute_server::{
        AttributeServer, AttributeServerError, BASE_MTU, NotificationData, WorkResult,
    },
    event::EventType,
    gatt,
    no_rng::NoRng,
};
use defmt::info;
use embedded_io_06::{Read, Write};
use heapless::{Deque, Vec};

const MAX_FRAME_SIZE: usize = 244;
const RX_QUEUE_DEPTH: usize = 8;
const TX_QUEUE_DEPTH: usize = 8;
const SAFE_NOTIFY_PAYLOAD_LEN: usize = (BASE_MTU as usize) - 3;
const ADV_PAYLOAD_MAX_LEN: usize = 31;

/// 透传 Service UUID，对应 `0000ffe0-0000-1000-8000-00805f9b34fb`。
pub const PASSTHROUGH_SERVICE_UUID: &str = "0000ffe0-0000-1000-8000-00805f9b34fb";
/// 透传 TX 特征 UUID，对应 `0000ffe1-0000-1000-8000-00805f9b34fb`。
pub const PASSTHROUGH_TX_CHAR_UUID: &str = "0000ffe1-0000-1000-8000-00805f9b34fb";
/// 透传 RX 特征 UUID，对应 `0000ffe2-0000-1000-8000-00805f9b34fb`。
pub const PASSTHROUGH_RX_CHAR_UUID: &str = "0000ffe2-0000-1000-8000-00805f9b34fb";
/// CCCD UUID，对应 `00002902-0000-1000-8000-00805f9b34fb`。
pub const PASSTHROUGH_CCCD_UUID: u16 = 0x2902;

const SERVICE_UUID_LE_BYTES: [u8; 16] = [
    0xfb, 0x34, 0x9b, 0x5f, 0x80, 0x00, 0x00, 0x80, 0x00, 0x10, 0x00, 0x00, 0xe0, 0xff, 0x00, 0x00,
];

/// 单帧透传数据。
pub type BleFrame = Vec<u8, MAX_FRAME_SIZE>;

/// 透传模块静态配置。
#[derive(Clone, Copy)]
pub struct BlePassthroughConfig {
    /// 广播名，会出现在扫描响应包中。
    pub device_name: &'static str,
}

impl Default for BlePassthroughConfig {
    fn default() -> Self {
        Self {
            device_name: "KM1-BLE",
        }
    }
}

/// 构建透传模块时的错误。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BlePassthroughBuildError {
    /// 设备名过长，无法编码进扫描响应包。
    DeviceNameTooLong { max: usize, actual: usize },
}

/// 透传发送错误。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BlePassthroughTxError {
    /// 当前没有活动连接。
    Disconnected,
    /// 待发送帧超出本模块允许的最大长度。
    FrameTooLarge { max: usize, actual: usize },
    /// 待发送队列已满。
    QueueFull,
}

/// 透传运行错误。
#[derive(Debug)]
pub enum BlePassthroughRunError {
    /// BLE 控制器命令失败。
    Ble(BleError),
    /// Attribute server 处理失败。
    AttributeServer(AttributeServerError),
    /// 广播或扫描响应数据超长。
    AdvertisingDataTooLong,
}

impl From<BleError> for BlePassthroughRunError {
    fn from(value: BleError) -> Self {
        Self::Ble(value)
    }
}

impl From<AttributeServerError> for BlePassthroughRunError {
    fn from(value: AttributeServerError) -> Self {
        Self::AttributeServer(value)
    }
}

/// 模块运行期统计。
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct BlePassthroughStats {
    /// 当前是否已建立连接。
    pub connected: bool,
    /// 当前客户端是否开启通知。
    pub notifications_enabled: bool,
    /// 成功入队的 RX 帧数量。
    pub rx_frames: u32,
    /// 成功发送的通知数量。大帧分片时会累计多次。
    pub tx_notifications: u32,
    /// 因长度或队列限制丢弃的 RX 帧数量。
    pub dropped_rx_frames: u32,
    /// 因断链、长度或队列限制丢弃的 TX 帧数量。
    pub dropped_tx_frames: u32,
    /// 成功建链次数。
    pub connection_count: u32,
    /// 当前采用的单条通知安全负载长度。
    pub notify_payload_len: u16,
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct PendingTx {
    frame: BleFrame,
    offset: usize,
}

/// 项目内部使用的 BLE 透传模块。
///
/// 模块本身不依赖 `embassy`，而是使用 `esp-radio + bleps` 的轮询式 Attribute Server。
pub struct BlePassthrough {
    config: BlePassthroughConfig,
    rx_queue: Deque<BleFrame, RX_QUEUE_DEPTH>,
    tx_queue: Deque<BleFrame, TX_QUEUE_DEPTH>,
    tx_shadow: BleFrame,
    pending_tx: Option<PendingTx>,
    stats: BlePassthroughStats,
}

impl BlePassthrough {
    /// 创建透传模块实例。
    pub fn new(config: BlePassthroughConfig) -> Result<Self, BlePassthroughBuildError> {
        if config.device_name.len() > max_device_name_len() {
            return Err(BlePassthroughBuildError::DeviceNameTooLong {
                max: max_device_name_len(),
                actual: config.device_name.len(),
            });
        }

        Ok(Self {
            config,
            rx_queue: Deque::new(),
            tx_queue: Deque::new(),
            tx_shadow: BleFrame::new(),
            pending_tx: None,
            stats: BlePassthroughStats {
                notify_payload_len: SAFE_NOTIFY_PAYLOAD_LEN as u16,
                ..BlePassthroughStats::default()
            },
        })
    }

    /// 返回当前是否已建立连接。
    pub fn is_connected(&self) -> bool {
        self.stats.connected
    }

    /// 返回当前统计快照。
    pub fn stats(&self) -> BlePassthroughStats {
        self.stats
    }

    /// 尝试立刻取出一帧来自 BLE 客户端的数据。
    pub fn try_recv(&mut self) -> Option<BleFrame> {
        self.rx_queue.pop_front()
    }

    /// 尝试立刻将一帧数据放入待发送队列。
    pub fn try_send(&mut self, data: &[u8]) -> Result<(), BlePassthroughTxError> {
        if !self.stats.connected {
            self.stats.dropped_tx_frames += 1;
            return Err(BlePassthroughTxError::Disconnected);
        }

        let frame = frame_from_slice(data)?;
        if self.tx_queue.push_back(frame).is_err() {
            self.stats.dropped_tx_frames += 1;
            return Err(BlePassthroughTxError::QueueFull);
        }

        Ok(())
    }

    /// 启动透传主循环。
    ///
    /// `service` 会在每次轮询中被调用，用于让芯片内部业务消费 RX 队列并产生 TX 数据。
    pub fn run<C, F>(&mut self, connector: C, mut service: F) -> Result<(), BlePassthroughRunError>
    where
        C: Read + Write,
        F: FnMut(&mut Self),
    {
        let hci = HciConnector::new(connector, current_millis);
        let local_addr = {
            let mut ble = Ble::new(&hci);
            ble.init()?;
            Addr::from_le_bytes(false, ble.cmd_read_br_addr()?)
        };

        loop {
            let mut ble = Ble::new(&hci);
            self.configure_advertising(&mut ble)?;

            info!("BLE passthrough advertising");
            self.wait_for_connection(&mut ble, &mut service)?;
            self.stats.connected = true;
            self.stats.connection_count += 1;
            self.stats.notify_payload_len = SAFE_NOTIFY_PAYLOAD_LEN as u16;
            info!("BLE passthrough connected");

            let result: Result<(), BlePassthroughRunError> = {
                let module = RefCell::new(&mut *self);
                let notify_enabled = Cell::new(false);

                let mut tx_read = {
                    let module = &module;
                    move |offset: usize, data: &mut [u8]| -> Result<usize, AttErrorCode> {
                        Ok(module.borrow().read_tx_shadow(offset, data))
                    }
                };
                let mut tx_notify_cb = {
                    let module = &module;
                    let notify_enabled = &notify_enabled;
                    move |enabled: bool| -> Result<(), AttErrorCode> {
                        notify_enabled.set(enabled);
                        module.borrow_mut().stats.notifications_enabled = enabled;
                        Ok(())
                    }
                };
                let mut rx_write = {
                    let module = &module;
                    move |offset: usize, data: &[u8]| -> Result<(), AttErrorCode> {
                        module.borrow_mut().handle_rx_write(offset, data)
                    }
                };

                gatt!([service {
                    uuid: "0000ffe0-0000-1000-8000-00805f9b34fb",
                    characteristics: [
                        characteristic {
                            name: "passthrough_tx",
                            uuid: "0000ffe1-0000-1000-8000-00805f9b34fb",
                            notify: true,
                            read: tx_read,
                            notify_cb: tx_notify_cb,
                        },
                        characteristic {
                            uuid: "0000ffe2-0000-1000-8000-00805f9b34fb",
                            write: rx_write,
                        },
                    ],
                }]);

                let mut rng = NoRng;
                let mut server = AttributeServer::new_with_ltk(
                    &mut ble,
                    &mut gatt_attributes,
                    local_addr,
                    None,
                    &mut rng,
                );

                loop {
                    {
                        let mut module = module.borrow_mut();
                        service(&mut module);
                    }

                    let notification = {
                        let mut module = module.borrow_mut();
                        if notify_enabled.get() {
                            module.next_notification(passthrough_tx_handle)
                        } else {
                            None
                        }
                    };

                    match server.do_work_with_notification(notification)? {
                        WorkResult::DidWork => {}
                        WorkResult::GotDisconnected => break Ok(()),
                    }
                }
            };

            self.on_disconnected();
            info!("BLE passthrough disconnected");

            result?;
        }
    }

    fn handle_rx_write(&mut self, offset: usize, data: &[u8]) -> Result<(), AttErrorCode> {
        if offset != 0 {
            self.stats.dropped_rx_frames += 1;
            return Err(AttErrorCode::InvalidOffset);
        }

        let frame = BleFrame::from_slice(data).map_err(|_| {
            self.stats.dropped_rx_frames += 1;
            AttErrorCode::InvalidAttributeValueLength
        })?;

        if self.rx_queue.push_back(frame).is_err() {
            self.stats.dropped_rx_frames += 1;
            return Err(AttErrorCode::InsufficientResources);
        }

        self.stats.rx_frames += 1;
        Ok(())
    }

    fn read_tx_shadow(&self, offset: usize, data: &mut [u8]) -> usize {
        if offset >= self.tx_shadow.len() {
            return 0;
        }

        let len = min(data.len(), self.tx_shadow.len() - offset);
        data[..len].copy_from_slice(&self.tx_shadow[offset..offset + len]);
        len
    }

    fn next_notification(&mut self, handle: u16) -> Option<NotificationData> {
        if !self.stats.connected {
            return None;
        }

        if self.pending_tx.is_none() {
            let frame = self.tx_queue.pop_front()?;

            self.tx_shadow.clear();
            self.tx_shadow.extend_from_slice(frame.as_slice()).ok()?;

            self.pending_tx = Some(PendingTx { frame, offset: 0 });
        }

        let pending = self.pending_tx.as_mut()?;
        let end = min(
            pending.offset + (self.stats.notify_payload_len as usize),
            pending.frame.len(),
        );
        let notification = NotificationData::new(handle, &pending.frame[pending.offset..end]);
        pending.offset = end;

        if pending.offset >= pending.frame.len() {
            self.pending_tx = None;
        }

        self.stats.tx_notifications += 1;
        Some(notification)
    }

    fn configure_advertising(&self, ble: &mut Ble<'_>) -> Result<(), BlePassthroughRunError> {
        let adv_data = create_advertising_data(&[
            AdStructure::Flags(LE_GENERAL_DISCOVERABLE | BR_EDR_NOT_SUPPORTED),
            AdStructure::ServiceUuids128(&[Uuid::Uuid128(SERVICE_UUID_LE_BYTES)]),
        ])
        .map_err(|_| BlePassthroughRunError::AdvertisingDataTooLong)?;
        let scan_data =
            create_advertising_data(&[AdStructure::CompleteLocalName(self.config.device_name)])
                .map_err(|_| BlePassthroughRunError::AdvertisingDataTooLong)?;

        ble.cmd_set_le_advertising_data(adv_data)?;
        ble.cmd_set_le_scan_rsp_data(scan_data)?;
        ble.cmd_set_le_advertising_parameters()?;
        ble.cmd_set_le_advertise_enable(true)?;
        Ok(())
    }

    fn wait_for_connection<F>(
        &mut self,
        ble: &mut Ble<'_>,
        service: &mut F,
    ) -> Result<(), BlePassthroughRunError>
    where
        F: FnMut(&mut Self),
    {
        loop {
            service(self);

            match ble.poll() {
                Some(PollResult::Event(EventType::ConnectionComplete { status, .. }))
                    if status == 0 =>
                {
                    return Ok(());
                }
                Some(PollResult::Event(EventType::DisconnectComplete { .. })) => {}
                Some(PollResult::Event(_)) | Some(PollResult::AsyncData(_)) | None => {}
            }
        }
    }

    fn on_disconnected(&mut self) {
        self.stats.connected = false;
        self.stats.notifications_enabled = false;
        self.stats.notify_payload_len = SAFE_NOTIFY_PAYLOAD_LEN as u16;
        self.pending_tx = None;
        self.drop_queued_tx_frames();
    }

    fn drop_queued_tx_frames(&mut self) {
        while self.tx_queue.pop_front().is_some() {
            self.stats.dropped_tx_frames += 1;
        }
    }
}

fn frame_from_slice(data: &[u8]) -> Result<BleFrame, BlePassthroughTxError> {
    BleFrame::from_slice(data).map_err(|_| BlePassthroughTxError::FrameTooLarge {
        max: MAX_FRAME_SIZE,
        actual: data.len(),
    })
}

fn current_millis() -> u64 {
    esp_hal::time::Instant::now()
        .duration_since_epoch()
        .as_millis()
}

const fn max_device_name_len() -> usize {
    ADV_PAYLOAD_MAX_LEN - 2
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn passthrough_uuid_bytes_match_ble_order() {
        assert_eq!(
            SERVICE_UUID_LE_BYTES,
            [
                0xfb, 0x34, 0x9b, 0x5f, 0x80, 0x00, 0x00, 0x80, 0x00, 0x10, 0x00, 0x00, 0xe0, 0xff,
                0x00, 0x00,
            ]
        );
        assert_eq!(PASSTHROUGH_CCCD_UUID, 0x2902);
    }

    #[test]
    fn device_name_is_limited_by_scan_response_capacity() {
        let config = BlePassthroughConfig {
            device_name: "123456789012345678901234567890",
        };
        let error = match BlePassthrough::new(config) {
            Ok(_) => panic!("expected device name length validation to fail"),
            Err(error) => error,
        };
        assert_eq!(
            error,
            BlePassthroughBuildError::DeviceNameTooLong {
                max: max_device_name_len(),
                actual: 30,
            }
        );
    }

    #[test]
    fn disconnected_send_reports_error() {
        let mut ble = BlePassthrough::new(BlePassthroughConfig::default()).unwrap();
        let error = ble.try_send(b"abc").unwrap_err();
        assert_eq!(error, BlePassthroughTxError::Disconnected);
        assert_eq!(ble.stats().dropped_tx_frames, 1);
    }
}
