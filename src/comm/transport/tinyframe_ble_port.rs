use heapless::{Deque, Vec};
use tinyframe::Transport;

use crate::ble_passthrough::{BleFrame, BlePassthrough, BlePassthroughTxError};

/// BLE 透传链路需要实现的最小收发接口。
///
/// 该 trait 用于隔离 TinyFrame transport 层与具体 BLE 透传实现，
/// 这样上层既可以接真实 `BlePassthrough`，也可以在测试里接假链路。
pub trait BleFrameLink {
    /// 底层链路在发送 BLE 透传帧时返回的错误类型。
    type Error;

    /// 返回当前 BLE 链路是否已建立连接。
    fn is_connected(&self) -> bool;

    /// 尝试发送一帧 BLE 透传数据。
    fn try_send_frame(&mut self, frame: &[u8]) -> Result<(), Self::Error>;

    /// 尝试接收一帧来自 BLE 链路的数据。
    fn try_recv_frame(&mut self) -> Option<BleFrame>;
}

impl<T> BleFrameLink for &mut T
where
    T: BleFrameLink + ?Sized,
{
    type Error = T::Error;

    fn is_connected(&self) -> bool {
        (**self).is_connected()
    }

    fn try_send_frame(&mut self, frame: &[u8]) -> Result<(), Self::Error> {
        (**self).try_send_frame(frame)
    }

    fn try_recv_frame(&mut self) -> Option<BleFrame> {
        (**self).try_recv_frame()
    }
}

impl BleFrameLink for BlePassthrough {
    type Error = BlePassthroughTxError;

    fn is_connected(&self) -> bool {
        self.is_connected()
    }

    fn try_send_frame(&mut self, frame: &[u8]) -> Result<(), Self::Error> {
        self.try_send(frame)
    }

    fn try_recv_frame(&mut self) -> Option<BleFrame> {
        self.try_recv()
    }
}

/// TinyFrame over BLE 透传时的 transport 层错误。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TinyFrameBlePortError<E> {
    /// 当前待发 TinyFrame 编码后超出单帧缓冲区容量。
    TxFrameTooLarge { capacity: usize, actual: usize },
    /// 当前待发 TinyFrame 已编码完成，但待发送队列已满。
    TxQueueFull { capacity: usize },
    /// 底层 BLE 透传链路返回错误。
    Link(E),
}

/// 面向 BLE 透传链路的 TinyFrame transport 适配器。
///
/// 该端口只负责两件事：
/// 1. 将 TinyFrame 一次编码过程聚合成完整 BLE 帧；
/// 2. 将完整 TinyFrame BLE 帧排入待发送队列，等待外部 service loop 刷到底层链路。
///
/// 这样 `TinyFrame` 可以长期持有该 transport，而不需要直接持有 `BlePassthrough`。
pub struct TinyFrameBlePort<const TX_CAPACITY: usize, const TX_QUEUE_DEPTH: usize> {
    tx_buf: Vec<u8, TX_CAPACITY>,
    tx_queue: Deque<BleFrame, TX_QUEUE_DEPTH>,
}

impl<const TX_CAPACITY: usize, const TX_QUEUE_DEPTH: usize>
    TinyFrameBlePort<TX_CAPACITY, TX_QUEUE_DEPTH>
{
    /// 创建一个 BLE TinyFrame transport 端口。
    pub fn new() -> Self {
        Self {
            tx_buf: Vec::new(),
            tx_queue: Deque::new(),
        }
    }

    /// 返回当前待发送 TinyFrame BLE 帧数量。
    pub fn pending_tx_frames(&self) -> usize {
        self.tx_queue.len()
    }

    /// 从底层 BLE 链路中取出一帧收到的数据。
    ///
    /// 调用方通常会把返回的整帧继续喂给 `TinyFrame::accept(...)`。
    pub fn try_recv_frame<L>(&mut self, link: &mut L) -> Option<BleFrame>
    where
        L: BleFrameLink + ?Sized,
    {
        link.try_recv_frame()
    }

    /// 将待发送队列中的完整 TinyFrame BLE 帧刷到底层链路。
    ///
    /// 返回本次成功下发的 BLE 帧数量。
    pub fn flush_link<L>(&mut self, link: &mut L) -> Result<usize, TinyFrameBlePortError<L::Error>>
    where
        L: BleFrameLink + ?Sized,
    {
        let mut flushed = 0;

        while let Some(frame) = self.tx_queue.front() {
            link.try_send_frame(frame.as_slice())
                .map_err(TinyFrameBlePortError::Link)?;
            self.tx_queue.pop_front();
            flushed += 1;
        }

        Ok(flushed)
    }

    fn clear_tx_buf(&mut self) {
        self.tx_buf.clear();
    }
}

impl<const TX_CAPACITY: usize, const TX_QUEUE_DEPTH: usize> Default
    for TinyFrameBlePort<TX_CAPACITY, TX_QUEUE_DEPTH>
{
    fn default() -> Self {
        Self::new()
    }
}

impl<const TX_CAPACITY: usize, const TX_QUEUE_DEPTH: usize> Transport
    for TinyFrameBlePort<TX_CAPACITY, TX_QUEUE_DEPTH>
{
    type Error = TinyFrameBlePortError<BlePassthroughTxError>;

    fn begin_frame(&mut self) -> Result<(), Self::Error> {
        self.clear_tx_buf();
        Ok(())
    }

    fn write(&mut self, bytes: &[u8]) -> Result<(), Self::Error> {
        let actual = self.tx_buf.len() + bytes.len();
        self.tx_buf
            .extend_from_slice(bytes)
            .map_err(|_| TinyFrameBlePortError::TxFrameTooLarge {
                capacity: TX_CAPACITY,
                actual,
            })
    }

    fn end_frame(&mut self) -> Result<(), Self::Error> {
        let actual = self.tx_buf.len();
        let frame = BleFrame::from_slice(self.tx_buf.as_slice()).map_err(|_| {
            TinyFrameBlePortError::TxFrameTooLarge {
                capacity: TX_CAPACITY,
                actual,
            }
        })?;

        if self.tx_queue.push_back(frame).is_err() {
            self.clear_tx_buf();
            return Err(TinyFrameBlePortError::TxQueueFull {
                capacity: TX_QUEUE_DEPTH,
            });
        }

        self.clear_tx_buf();
        Ok(())
    }

    fn abort_frame(&mut self) {
        self.clear_tx_buf();
    }
}

#[cfg(test)]
mod tests {
    use tinyframe::{Frame, ListenerAction, NoChecksum, Peer, TinyFrame};

    use super::*;

    #[derive(Default)]
    struct FakeBleLink {
        connected: bool,
        rx: Deque<BleFrame, 4>,
        tx: Deque<BleFrame, 4>,
    }

    impl FakeBleLink {
        fn connected() -> Self {
            Self {
                connected: true,
                ..Self::default()
            }
        }
    }

    impl BleFrameLink for FakeBleLink {
        type Error = BlePassthroughTxError;

        fn is_connected(&self) -> bool {
            self.connected
        }

        fn try_send_frame(&mut self, frame: &[u8]) -> Result<(), Self::Error> {
            let frame =
                BleFrame::from_slice(frame).map_err(|_| BlePassthroughTxError::FrameTooLarge {
                    max: 244,
                    actual: frame.len(),
                })?;
            self.tx
                .push_back(frame)
                .map_err(|_| BlePassthroughTxError::QueueFull)
        }

        fn try_recv_frame(&mut self) -> Option<BleFrame> {
            self.rx.pop_front()
        }
    }

    #[derive(Default)]
    struct RxCtx {
        seen: bool,
        len: usize,
    }

    fn on_type_frame(
        ctx: &mut RxCtx,
        _channel: &mut tinyframe::FrameChannel<'_, TinyFrameBlePort<32, 4>, NoChecksum, 1, 1, 1>,
        frame: tinyframe::ReceivedFrame<'_>,
    ) -> ListenerAction {
        ctx.seen = true;
        ctx.len = frame.data.len();
        ListenerAction::Stay
    }

    #[test]
    fn tinyframe_send_is_queued_then_flushed_into_one_ble_frame() {
        type Tf = TinyFrame<RxCtx, TinyFrameBlePort<32, 4>, NoChecksum, 16, 2, 2, 1, 1, 1>;
        let mut tf = Tf::new(
            RxCtx::default(),
            TinyFrameBlePort::new(),
            NoChecksum,
            Peer::Slave,
            0x01,
            10,
        )
        .unwrap();
        let mut link = FakeBleLink::connected();

        tf.send(
            Frame {
                id: 0x10,
                typ: 0x20,
                is_response: true,
            },
            &[0xAA, 0xBB],
        )
        .unwrap();

        assert_eq!(tf.transport_mut().pending_tx_frames(), 1);
        assert_eq!(tf.transport_mut().flush_link(&mut link).unwrap(), 1);

        let sent = link.tx.pop_front().unwrap();
        assert_eq!(sent.as_slice(), &[0x01, 0x10, 0x02, 0x20, 0xAA, 0xBB]);
    }

    #[test]
    fn received_ble_frame_can_be_fed_into_tinyframe() {
        type Tf = TinyFrame<RxCtx, TinyFrameBlePort<32, 4>, NoChecksum, 16, 2, 2, 1, 1, 1>;
        let mut link = FakeBleLink::connected();
        link.rx
            .push_back(BleFrame::from_slice(&[0x01, 0x11, 0x03, 0x07, 1, 2, 3]).unwrap())
            .unwrap();

        let mut tf = Tf::new(
            RxCtx::default(),
            TinyFrameBlePort::new(),
            NoChecksum,
            Peer::Slave,
            0x01,
            10,
        )
        .unwrap();
        tf.add_type_listener(0x07, on_type_frame).unwrap();

        let rx_frame = tf.transport_mut().try_recv_frame(&mut link).unwrap();
        tf.accept(rx_frame.as_slice());

        assert!(tf.context().seen);
        assert_eq!(tf.context().len, 3);
    }

    #[test]
    fn oversized_frame_reports_capacity_error() {
        type Tf = TinyFrame<RxCtx, TinyFrameBlePort<4, 4>, NoChecksum, 16, 2, 2, 1, 1, 1>;
        let mut tf = Tf::new(
            RxCtx::default(),
            TinyFrameBlePort::new(),
            NoChecksum,
            Peer::Slave,
            0x01,
            10,
        )
        .unwrap();

        let error = tf
            .send(
                Frame {
                    id: 0x01,
                    typ: 0x02,
                    is_response: true,
                },
                &[0xAA, 0xBB],
            )
            .unwrap_err();

        assert_eq!(
            error,
            tinyframe::Error::Transport(TinyFrameBlePortError::TxFrameTooLarge {
                capacity: 4,
                actual: 6,
            })
        );
    }

    #[test]
    fn queue_full_reports_explicit_error() {
        type Tf = TinyFrame<RxCtx, TinyFrameBlePort<32, 1>, NoChecksum, 16, 2, 2, 1, 1, 1>;
        let mut tf = Tf::new(
            RxCtx::default(),
            TinyFrameBlePort::new(),
            NoChecksum,
            Peer::Slave,
            0x01,
            10,
        )
        .unwrap();

        tf.send(
            Frame {
                id: 0x01,
                typ: 0x10,
                is_response: true,
            },
            &[1],
        )
        .unwrap();

        let error = tf
            .send(
                Frame {
                    id: 0x02,
                    typ: 0x11,
                    is_response: true,
                },
                &[2],
            )
            .unwrap_err();

        assert_eq!(
            error,
            tinyframe::Error::Transport(TinyFrameBlePortError::TxQueueFull { capacity: 1 })
        );
    }
}
