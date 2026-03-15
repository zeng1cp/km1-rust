#![no_std]

//! `tinyframe`: a `no_std` TinyFrame-style protocol engine for embedded targets.
//!
//! Checksum coverage intentionally follows TinyFrame framing semantics:
//! - SOF is a framing sentinel and is **not** included in checksum calculation.
//! - LEN / ID / TYPE and payload bytes are included.

use core::cmp::min;

pub type ListenerId = usize;

/// TinyFrame peer role.
///
/// The highest ID bit inside configured ID-width is reserved as peer-bit.
/// `Master` sets it to `1`, `Slave` keeps it `0`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Peer {
    Master,
    Slave,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ListenerAction {
    /// Current listener does not consume the frame, continue dispatching.
    Next,
    /// Keep current listener active.
    Stay,
    /// Keep listener active and renew timeout (ID listener only).
    Renew,
    /// Remove current listener after callback returns.
    Close,
}

/// Parse-time protocol errors recorded by [`TinyFrame::last_parse_error`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ParseError {
    InvalidLength,
    PayloadTooLarge,
    ChecksumMismatch,
    InvalidChecksumWidth,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error<E> {
    /// Underlying transport write failure.
    Transport(E),
    /// Invalid compile-time field-width configuration.
    InvalidFieldWidth,
    /// Runtime value cannot fit configured field width.
    LengthOverflow,
    /// TX core is busy (re-entrant send during active TX transaction).
    TxBusy,
    /// Multipart TX is not active.
    MultipartNotStarted,
    /// Multipart TX closed with mismatched payload length.
    MultipartLengthMismatch,
    /// Listener table has no free slot.
    NoListenerSlot,
}

/// Byte output backend used by the protocol engine.
///
/// Typical embedded implementations wrap UART/SPI/USB CDC drivers.
pub trait Transport {
    type Error;
    fn begin_frame(&mut self) -> Result<(), Self::Error> {
        Ok(())
    }
    fn write(&mut self, bytes: &[u8]) -> Result<(), Self::Error>;
    fn end_frame(&mut self) -> Result<(), Self::Error> {
        Ok(())
    }
    fn abort_frame(&mut self) {}
}

pub trait Checksum {
    type Value: Copy + Default + PartialEq;
    const WIDTH: usize;

    fn start(&self) -> Self::Value;
    fn add(&self, sum: Self::Value, byte: u8) -> Self::Value;
    fn finish(&self, sum: Self::Value) -> Self::Value;
    fn encode(&self, sum: Self::Value, out: &mut [u8]) -> usize;
    fn decode(&self, bytes: &[u8]) -> Self::Value;
}

/// Checksum strategy that disables checksum bytes completely.
///
/// `WIDTH = 0` means no checksum field is present in encoded frames.
#[derive(Clone, Copy, Default)]
pub struct NoChecksum;

impl Checksum for NoChecksum {
    type Value = u8;
    const WIDTH: usize = 0;

    fn start(&self) -> Self::Value {
        0
    }
    fn add(&self, sum: Self::Value, _byte: u8) -> Self::Value {
        sum
    }
    fn finish(&self, sum: Self::Value) -> Self::Value {
        sum
    }
    fn encode(&self, _sum: Self::Value, _out: &mut [u8]) -> usize {
        0
    }
    fn decode(&self, _bytes: &[u8]) -> Self::Value {
        0
    }
}

/// TinyFrame XOR checksum (`~(xor of bytes)`).
#[derive(Clone, Copy, Default)]
pub struct XorChecksum;

impl Checksum for XorChecksum {
    type Value = u8;
    const WIDTH: usize = 1;

    fn start(&self) -> Self::Value {
        0
    }
    fn add(&self, sum: Self::Value, byte: u8) -> Self::Value {
        sum ^ byte
    }
    fn finish(&self, sum: Self::Value) -> Self::Value {
        !sum
    }
    fn encode(&self, sum: Self::Value, out: &mut [u8]) -> usize {
        out[0] = sum;
        1
    }
    fn decode(&self, bytes: &[u8]) -> Self::Value {
        bytes[0]
    }
}

/// Dallas/Maxim CRC8 (poly 0x31 reflected = 0x8C).
#[derive(Clone, Copy, Default)]
pub struct Crc8Maxim;

impl Checksum for Crc8Maxim {
    type Value = u8;
    const WIDTH: usize = 1;

    fn start(&self) -> Self::Value {
        0
    }
    fn add(&self, sum: Self::Value, byte: u8) -> Self::Value {
        let mut crc = sum;
        let mut b = byte;
        for _ in 0..8 {
            let mix = (crc ^ b) & 0x01;
            crc >>= 1;
            if mix != 0 {
                crc ^= 0x8C;
            }
            b >>= 1;
        }
        crc
    }
    fn finish(&self, sum: Self::Value) -> Self::Value {
        sum
    }
    fn encode(&self, sum: Self::Value, out: &mut [u8]) -> usize {
        out[0] = sum;
        1
    }
    fn decode(&self, bytes: &[u8]) -> Self::Value {
        bytes[0]
    }
}

/// CRC16 (poly 0x8005 reflected implementation with 0xA001).
#[derive(Clone, Copy, Default)]
pub struct Crc16;

impl Checksum for Crc16 {
    type Value = u16;
    const WIDTH: usize = 2;

    fn start(&self) -> Self::Value {
        0
    }
    fn add(&self, sum: Self::Value, byte: u8) -> Self::Value {
        let mut crc = sum ^ (byte as u16);
        for _ in 0..8 {
            crc = if (crc & 1) != 0 {
                (crc >> 1) ^ 0xA001
            } else {
                crc >> 1
            };
        }
        crc
    }
    fn finish(&self, sum: Self::Value) -> Self::Value {
        sum
    }
    fn encode(&self, sum: Self::Value, out: &mut [u8]) -> usize {
        out[0] = (sum >> 8) as u8;
        out[1] = (sum & 0xFF) as u8;
        2
    }
    fn decode(&self, bytes: &[u8]) -> Self::Value {
        ((bytes[0] as u16) << 8) | (bytes[1] as u16)
    }
}

/// CRC32 (poly 0x04C11DB7 reflected implementation with 0xEDB88320).
#[derive(Clone, Copy, Default)]
pub struct Crc32;

impl Checksum for Crc32 {
    type Value = u32;
    const WIDTH: usize = 4;

    fn start(&self) -> Self::Value {
        0xFFFF_FFFF
    }
    fn add(&self, sum: Self::Value, byte: u8) -> Self::Value {
        let mut crc = sum ^ (byte as u32);
        for _ in 0..8 {
            crc = if (crc & 1) != 0 {
                (crc >> 1) ^ 0xEDB8_8320
            } else {
                crc >> 1
            };
        }
        crc
    }
    fn finish(&self, sum: Self::Value) -> Self::Value {
        sum ^ 0xFFFF_FFFF
    }
    fn encode(&self, sum: Self::Value, out: &mut [u8]) -> usize {
        out[0] = (sum >> 24) as u8;
        out[1] = (sum >> 16) as u8;
        out[2] = (sum >> 8) as u8;
        out[3] = (sum & 0xFF) as u8;
        4
    }
    fn decode(&self, bytes: &[u8]) -> Self::Value {
        ((bytes[0] as u32) << 24)
            | ((bytes[1] as u32) << 16)
            | ((bytes[2] as u32) << 8)
            | (bytes[3] as u32)
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Frame {
    /// Frame ID (request ID, or response-correlated ID).
    pub id: u32,
    /// Application-defined message type.
    pub typ: u32,
    /// When true, `id` is used as-is and not auto-allocated.
    pub is_response: bool,
}

/// Borrowed decoded frame view.
///
/// `data` is zero-copy borrowed from internal RX buffer and is valid only
/// during listener callback execution.
#[derive(Clone, Copy)]
pub struct ReceivedFrame<'a> {
    pub id: u32,
    pub typ: u32,
    pub data: &'a [u8],
    pub timed_out: bool,
}

pub type FrameCallback<C, T, K, const ID: usize, const LEN: usize, const TY: usize> =
    fn(&mut C, &mut FrameChannel<'_, T, K, ID, LEN, TY>, ReceivedFrame<'_>) -> ListenerAction;

#[derive(Clone, Copy)]
struct IdListener<C, T, K, const ID: usize, const LEN: usize, const TY: usize>
where
    T: Transport,
    K: Checksum,
{
    id: u32,
    timeout_left: u16,
    timeout_max: u16,
    on_frame: FrameCallback<C, T, K, ID, LEN, TY>,
}

#[derive(Clone, Copy)]
struct TypeListener<C, T, K, const ID: usize, const LEN: usize, const TY: usize>
where
    T: Transport,
    K: Checksum,
{
    typ: u32,
    on_frame: FrameCallback<C, T, K, ID, LEN, TY>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum ParseStage {
    Sof,
    Id,
    Len,
    Type,
    HeadChecksum,
    Data,
    DataChecksum,
}

/// Internal streaming parser state.
///
/// Parsing is incremental and byte-driven (`accept_byte`).
#[derive(Clone, Copy)]
struct Parser<K: Checksum> {
    stage: ParseStage,
    len: u32,
    id: u32,
    typ: u32,
    field_idx: usize,
    data_idx: usize,
    head_checksum: K::Value,
    data_checksum: K::Value,
    checksum_buf: [u8; 4],
    checksum_idx: usize,
    timeout: u16,
}

impl<K: Checksum> Default for Parser<K> {
    fn default() -> Self {
        Self {
            stage: ParseStage::Sof,
            len: 0,
            id: 0,
            typ: 0,
            field_idx: 0,
            data_idx: 0,
            head_checksum: K::Value::default(),
            data_checksum: K::Value::default(),
            checksum_buf: [0; 4],
            checksum_idx: 0,
            timeout: 0,
        }
    }
}

pub struct FrameChannel<'a, T, K, const ID: usize, const LEN: usize, const TY: usize>
where
    T: Transport,
    K: Checksum,
{
    tx: &'a mut TxCore<T, K, ID, LEN, TY>,
}

impl<'a, T, K, const ID: usize, const LEN: usize, const TY: usize>
    FrameChannel<'a, T, K, ID, LEN, TY>
where
    T: Transport,
    K: Checksum,
{
    /// Send an arbitrary frame from within listener callback context.
    pub fn send(&mut self, frame: Frame, data: &[u8]) -> Result<(), Error<T::Error>> {
        self.tx.send(frame, data)
    }

    /// Convenience API to reply to a received request frame.
    pub fn respond(
        &mut self,
        request: ReceivedFrame<'_>,
        typ: u32,
        data: &[u8],
    ) -> Result<(), Error<T::Error>> {
        self.tx.send(
            Frame {
                id: request.id,
                typ,
                is_response: true,
            },
            data,
        )
    }

    pub fn begin_multipart(&mut self, frame: Frame, len: u32) -> Result<u32, Error<T::Error>> {
        self.tx.begin_multipart(frame, len)
    }

    pub fn multipart_payload(&mut self, data: &[u8]) -> Result<(), Error<T::Error>> {
        self.tx.multipart_payload(data)
    }

    pub fn multipart_close(&mut self) -> Result<(), Error<T::Error>> {
        self.tx.multipart_close()
    }
}

struct TxCore<T, K, const ID: usize, const LEN: usize, const TY: usize>
where
    T: Transport,
    K: Checksum,
{
    transport: T,
    checksum: K,
    sof: u8,
    peer_master: bool,
    tx_busy: bool,
    multipart: Option<MultipartTx<K::Value>>,
    next_id: u32,
}

#[derive(Clone, Copy)]
struct MultipartTx<S: Copy> {
    expected_len: u32,
    sent: u32,
    data_checksum: S,
}

impl<T, K, const ID: usize, const LEN: usize, const TY: usize> TxCore<T, K, ID, LEN, TY>
where
    T: Transport,
    K: Checksum,
{
    fn send(&mut self, mut frame: Frame, data: &[u8]) -> Result<(), Error<T::Error>> {
        if !is_valid_width(ID) || !is_valid_width(LEN) || !is_valid_width(TY) {
            return Err(Error::InvalidFieldWidth);
        }
        if K::WIDTH > 4 {
            return Err(Error::InvalidFieldWidth);
        }
        if self.tx_busy || self.multipart.is_some() {
            return Err(Error::TxBusy);
        }

        let len_u32 = u32::try_from(data.len()).map_err(|_| Error::LengthOverflow)?;
        if !fits_in_bytes(len_u32, LEN)
            || !fits_in_bytes(frame.id, ID)
            || !fits_in_bytes(frame.typ, TY)
        {
            return Err(Error::LengthOverflow);
        }

        if !frame.is_response {
            frame.id = if frame.id == 0 {
                self.alloc_id()
            } else {
                frame.id
            };
        }

        self.tx_busy = true;
        let result = (|| {
            self.transport.begin_frame().map_err(Error::Transport)?;

            // SOF is transport framing and is not part of checksum.
            let mut head_csum = self.checksum.start();
            self.transport
                .write(&[self.sof])
                .map_err(Error::Transport)?;

            let mut field_buf = [0u8; 4];
            // TinyFrame header field order: ID, LEN, TYPE.
            encode_be(frame.id, ID, &mut field_buf);
            self.transport
                .write(&field_buf[..ID])
                .map_err(Error::Transport)?;
            for &b in &field_buf[..ID] {
                head_csum = self.checksum.add(head_csum, b);
            }

            encode_be(len_u32, LEN, &mut field_buf);
            self.transport
                .write(&field_buf[..LEN])
                .map_err(Error::Transport)?;
            for &b in &field_buf[..LEN] {
                head_csum = self.checksum.add(head_csum, b);
            }

            encode_be(frame.typ, TY, &mut field_buf);
            self.transport
                .write(&field_buf[..TY])
                .map_err(Error::Transport)?;
            for &b in &field_buf[..TY] {
                head_csum = self.checksum.add(head_csum, b);
            }

            let sum = self.checksum.finish(head_csum);
            if K::WIDTH > 0 {
                let mut cksum_buf = [0u8; 4];
                let used = self.checksum.encode(sum, &mut cksum_buf);
                self.transport
                    .write(&cksum_buf[..used])
                    .map_err(Error::Transport)?;
            }

            self.transport.write(data).map_err(Error::Transport)?;
            if K::WIDTH > 0 && !data.is_empty() {
                let mut data_csum = self.checksum.start();
                for &b in data {
                    data_csum = self.checksum.add(data_csum, b);
                }
                let sum = self.checksum.finish(data_csum);
                let mut cksum_buf = [0u8; 4];
                let used = self.checksum.encode(sum, &mut cksum_buf);
                self.transport
                    .write(&cksum_buf[..used])
                    .map_err(Error::Transport)?;
            }

            self.transport.end_frame().map_err(Error::Transport)?;
            Ok(())
        })();
        self.tx_busy = false;
        if result.is_err() {
            self.transport.abort_frame();
        }
        result
    }

    fn id_value_mask(&self) -> u32 {
        (1u32 << (ID * 8 - 1)) - 1
    }

    fn id_peer_mask(&self) -> u32 {
        1u32 << (ID * 8 - 1)
    }

    fn alloc_id(&mut self) -> u32 {
        let raw = self.next_id & self.id_value_mask();
        self.next_id = self.next_id.wrapping_add(1) & self.id_value_mask();
        if self.peer_master {
            raw | self.id_peer_mask()
        } else {
            raw
        }
    }

    fn begin_multipart(&mut self, mut frame: Frame, len: u32) -> Result<u32, Error<T::Error>> {
        if self.tx_busy || self.multipart.is_some() {
            return Err(Error::TxBusy);
        }
        if !fits_in_bytes(len, LEN) || !fits_in_bytes(frame.id, ID) || !fits_in_bytes(frame.typ, TY)
        {
            return Err(Error::LengthOverflow);
        }
        if !frame.is_response {
            frame.id = if frame.id == 0 {
                self.alloc_id()
            } else {
                frame.id
            };
        }

        self.tx_busy = true;
        let result = (|| {
            self.transport.begin_frame().map_err(Error::Transport)?;

            let mut head_csum = self.checksum.start();
            self.transport
                .write(&[self.sof])
                .map_err(Error::Transport)?;

            let mut field_buf = [0u8; 4];
            encode_be(frame.id, ID, &mut field_buf);
            self.transport
                .write(&field_buf[..ID])
                .map_err(Error::Transport)?;
            for &b in &field_buf[..ID] {
                head_csum = self.checksum.add(head_csum, b);
            }

            encode_be(len, LEN, &mut field_buf);
            self.transport
                .write(&field_buf[..LEN])
                .map_err(Error::Transport)?;
            for &b in &field_buf[..LEN] {
                head_csum = self.checksum.add(head_csum, b);
            }

            encode_be(frame.typ, TY, &mut field_buf);
            self.transport
                .write(&field_buf[..TY])
                .map_err(Error::Transport)?;
            for &b in &field_buf[..TY] {
                head_csum = self.checksum.add(head_csum, b);
            }

            if K::WIDTH > 0 {
                let mut cksum_buf = [0u8; 4];
                let used = self
                    .checksum
                    .encode(self.checksum.finish(head_csum), &mut cksum_buf);
                self.transport
                    .write(&cksum_buf[..used])
                    .map_err(Error::Transport)?;
            }

            self.multipart = Some(MultipartTx {
                expected_len: len,
                sent: 0,
                data_checksum: self.checksum.start(),
            });
            Ok(frame.id)
        })();
        self.tx_busy = false;
        if result.is_err() {
            self.transport.abort_frame();
        }
        result
    }

    fn multipart_payload(&mut self, data: &[u8]) -> Result<(), Error<T::Error>> {
        let part = self.multipart.as_mut().ok_or(Error::MultipartNotStarted)?;
        if let Err(err) = self.transport.write(data) {
            self.multipart = None;
            self.transport.abort_frame();
            return Err(Error::Transport(err));
        }
        for &b in data {
            part.data_checksum = self.checksum.add(part.data_checksum, b);
        }
        part.sent = part.sent.saturating_add(data.len() as u32);
        Ok(())
    }

    fn multipart_close(&mut self) -> Result<(), Error<T::Error>> {
        let part = self.multipart.take().ok_or(Error::MultipartNotStarted)?;
        if part.sent != part.expected_len {
            self.transport.abort_frame();
            return Err(Error::MultipartLengthMismatch);
        }
        if K::WIDTH > 0 && part.expected_len > 0 {
            let mut cksum_buf = [0u8; 4];
            let used = self
                .checksum
                .encode(self.checksum.finish(part.data_checksum), &mut cksum_buf);
            if let Err(err) = self.transport.write(&cksum_buf[..used]) {
                self.transport.abort_frame();
                return Err(Error::Transport(err));
            }
        }
        if let Err(err) = self.transport.end_frame() {
            self.transport.abort_frame();
            return Err(Error::Transport(err));
        }
        Ok(())
    }
}

pub struct TinyFrame<
    C,
    T,
    K,
    const RX: usize,
    const IDS: usize,
    const TYPES: usize,
    const ID: usize,
    const LEN: usize,
    const TY: usize,
> where
    T: Transport,
    K: Checksum,
{
    ctx: C,
    tx: TxCore<T, K, ID, LEN, TY>,
    parser_timeout_ticks: u16,
    parser: Parser<K>,
    rx_buf: [u8; RX],
    id_listeners: [Option<IdListener<C, T, K, ID, LEN, TY>>; IDS],
    type_listeners: [Option<TypeListener<C, T, K, ID, LEN, TY>>; TYPES],
    generic_listener: Option<FrameCallback<C, T, K, ID, LEN, TY>>,
    last_parse_error: Option<ParseError>,
}

impl<
    C,
    T,
    K,
    const RX: usize,
    const IDS: usize,
    const TYPES: usize,
    const ID: usize,
    const LEN: usize,
    const TY: usize,
> TinyFrame<C, T, K, RX, IDS, TYPES, ID, LEN, TY>
where
    T: Transport,
    K: Checksum,
{
    /// Create a TinyFrame engine instance.
    ///
    /// # Type Parameters
    /// - `RX`: max accepted payload length in bytes.
    /// - `IDS`: ID listener slot count.
    /// - `TYPES`: type listener slot count.
    /// - `ID`/`LEN`/`TY`: encoded field widths in bytes (1..=4).
    pub fn new(
        ctx: C,
        transport: T,
        checksum: K,
        peer: Peer,
        sof: u8,
        parser_timeout_ticks: u16,
    ) -> Result<Self, Error<T::Error>> {
        if !is_valid_width(ID) || !is_valid_width(LEN) || !is_valid_width(TY) {
            return Err(Error::InvalidFieldWidth);
        }
        if K::WIDTH > 4 {
            return Err(Error::InvalidFieldWidth);
        }

        Ok(Self {
            ctx,
            tx: TxCore {
                transport,
                checksum,
                sof,
                peer_master: matches!(peer, Peer::Master),
                tx_busy: false,
                multipart: None,
                next_id: 0,
            },
            parser_timeout_ticks,
            parser: Parser::default(),
            rx_buf: [0; RX],
            id_listeners: core::array::from_fn(|_| None),
            type_listeners: core::array::from_fn(|_| None),
            generic_listener: None,
            last_parse_error: None,
        })
    }

    /// Immutable access to user context.
    pub fn context(&self) -> &C {
        &self.ctx
    }
    /// Mutable access to user context.
    pub fn context_mut(&mut self) -> &mut C {
        &mut self.ctx
    }
    /// Mutable access to transport backend.
    pub fn transport_mut(&mut self) -> &mut T {
        &mut self.tx.transport
    }
    /// Last parse error observed during `accept`/`accept_byte`.
    pub fn last_parse_error(&self) -> Option<ParseError> {
        self.last_parse_error
    }

    /// Send an outbound frame.
    pub fn send(&mut self, frame: Frame, data: &[u8]) -> Result<(), Error<T::Error>> {
        self.tx.send(frame, data)
    }

    /// Send a response frame reusing request ID.
    pub fn respond(
        &mut self,
        request: ReceivedFrame<'_>,
        typ: u32,
        data: &[u8],
    ) -> Result<(), Error<T::Error>> {
        self.send(
            Frame {
                id: request.id,
                typ,
                is_response: true,
            },
            data,
        )
    }

    pub fn send_multipart(&mut self, frame: Frame, len: u32) -> Result<u32, Error<T::Error>> {
        self.tx.begin_multipart(frame, len)
    }

    pub fn multipart_payload(&mut self, data: &[u8]) -> Result<(), Error<T::Error>> {
        self.tx.multipart_payload(data)
    }

    pub fn multipart_close(&mut self) -> Result<(), Error<T::Error>> {
        self.tx.multipart_close()
    }

    pub fn add_id_listener(
        &mut self,
        id: u32,
        timeout_ticks: u16,
        on_frame: FrameCallback<C, T, K, ID, LEN, TY>,
    ) -> Result<ListenerId, Error<T::Error>> {
        let slot = self
            .id_listeners
            .iter()
            .position(|x| x.is_none())
            .ok_or(Error::NoListenerSlot)?;
        self.id_listeners[slot] = Some(IdListener {
            id,
            timeout_left: timeout_ticks,
            timeout_max: timeout_ticks,
            on_frame,
        });
        Ok(slot)
    }

    /// Register a type-based listener.
    pub fn add_type_listener(
        &mut self,
        typ: u32,
        on_frame: FrameCallback<C, T, K, ID, LEN, TY>,
    ) -> Result<ListenerId, Error<T::Error>> {
        let slot = self
            .type_listeners
            .iter()
            .position(|x| x.is_none())
            .ok_or(Error::NoListenerSlot)?;
        self.type_listeners[slot] = Some(TypeListener { typ, on_frame });
        Ok(slot)
    }

    /// Register a catch-all listener when no ID/type listener handled frame.
    pub fn set_generic_listener(&mut self, cb: FrameCallback<C, T, K, ID, LEN, TY>) {
        self.generic_listener = Some(cb);
    }

    pub fn clear_generic_listener(&mut self) {
        self.generic_listener = None;
    }

    /// Remove an ID listener by slot index.
    pub fn remove_id_listener(&mut self, listener_id: ListenerId) -> bool {
        if listener_id >= IDS {
            return false;
        }
        self.id_listeners[listener_id].take().is_some()
    }

    /// Remove an ID listener by frame ID.
    pub fn remove_id_listener_by_frame_id(&mut self, frame_id: u32) -> bool {
        for slot in &mut self.id_listeners {
            if slot.as_ref().map(|x| x.id == frame_id).unwrap_or(false) {
                *slot = None;
                return true;
            }
        }
        false
    }

    /// Remove a type listener by slot index.
    pub fn remove_type_listener(&mut self, listener_id: ListenerId) -> bool {
        if listener_id >= TYPES {
            return false;
        }
        self.type_listeners[listener_id].take().is_some()
    }

    /// Remove a type listener by message type.
    pub fn remove_type_listener_by_type(&mut self, typ: u32) -> bool {
        for slot in &mut self.type_listeners {
            if slot.as_ref().map(|x| x.typ == typ).unwrap_or(false) {
                *slot = None;
                return true;
            }
        }
        false
    }

    /// Renew timeout for an ID listener matched by frame ID.
    pub fn renew_id_listener(&mut self, frame_id: u32) -> bool {
        for slot in &mut self.id_listeners {
            if let Some(listener) = slot {
                if listener.id == frame_id {
                    listener.timeout_left = listener.timeout_max;
                    return true;
                }
            }
        }
        false
    }

    /// Tick parser and listener timeout state machine.
    pub fn tick(&mut self) {
        if self.parser.timeout > 0 {
            self.parser.timeout -= 1;
            if self.parser.timeout == 0 {
                self.reset_parser();
            }
        }

        for i in 0..IDS {
            let mut entry = match self.id_listeners[i].take() {
                Some(e) => e,
                None => continue,
            };

            if entry.timeout_left > 0 {
                entry.timeout_left -= 1;
                if entry.timeout_left == 0 {
                    let frame = ReceivedFrame {
                        id: entry.id,
                        typ: 0,
                        data: &[],
                        timed_out: true,
                    };
                    let mut channel = FrameChannel { tx: &mut self.tx };
                    let _ = (entry.on_frame)(&mut self.ctx, &mut channel, frame);
                    continue;
                }
            }

            self.id_listeners[i] = Some(entry);
        }
    }

    /// Reset incremental parser state.
    pub fn reset_parser(&mut self) {
        self.parser = Parser::default();
    }

    /// Feed a byte slice into streaming parser.
    pub fn accept(&mut self, bytes: &[u8]) {
        for &b in bytes {
            self.accept_byte(b);
        }
    }

    /// Feed one byte into streaming parser.
    pub fn accept_byte(&mut self, byte: u8) {
        if self.parser.stage != ParseStage::Sof {
            self.parser.timeout = self.parser_timeout_ticks;
        }

        match self.parser.stage {
            ParseStage::Sof => {
                if byte == self.tx.sof {
                    self.parser = Parser {
                        stage: ParseStage::Id,
                        head_checksum: self.tx.checksum.start(),
                        data_checksum: self.tx.checksum.start(),
                        timeout: self.parser_timeout_ticks,
                        ..Parser::default()
                    };
                }
            }
            ParseStage::Id => {
                self.parse_field_byte(byte, ID, FieldKind::Id);
            }
            ParseStage::Len => {
                self.parse_field_byte(byte, LEN, FieldKind::Len);
            }
            ParseStage::Type => {
                self.parse_field_byte(byte, TY, FieldKind::Type);
            }
            ParseStage::Data => {
                if self.parser.data_idx < RX {
                    self.rx_buf[self.parser.data_idx] = byte;
                }
                self.parser.data_checksum = self.tx.checksum.add(self.parser.data_checksum, byte);
                self.parser.data_idx += 1;
                if self.parser.data_idx >= self.parser.len as usize {
                    if K::WIDTH == 0 {
                        self.dispatch_zero_copy();
                        self.reset_parser();
                    } else {
                        self.parser.checksum_idx = 0;
                        self.parser.stage = ParseStage::DataChecksum;
                    }
                }
            }
            ParseStage::HeadChecksum => {
                if K::WIDTH == 0 {
                    self.dispatch_zero_copy();
                    self.reset_parser();
                    return;
                }
                if self.parser.checksum_idx < self.parser.checksum_buf.len() {
                    self.parser.checksum_buf[self.parser.checksum_idx] = byte;
                }
                self.parser.checksum_idx += 1;
                if self.parser.checksum_idx >= K::WIDTH {
                    let calc = self.tx.checksum.finish(self.parser.head_checksum);
                    let recv = self
                        .tx
                        .checksum
                        .decode(&self.parser.checksum_buf[..K::WIDTH]);
                    if calc != recv {
                        self.last_parse_error = Some(ParseError::ChecksumMismatch);
                    } else {
                        if self.parser.len == 0 {
                            self.dispatch_zero_copy();
                            self.reset_parser();
                        } else {
                            self.parser.stage = ParseStage::Data;
                            self.parser.data_idx = 0;
                            self.parser.data_checksum = self.tx.checksum.start();
                        }
                    }
                }
            }
            ParseStage::DataChecksum => {
                if self.parser.checksum_idx < self.parser.checksum_buf.len() {
                    self.parser.checksum_buf[self.parser.checksum_idx] = byte;
                }
                self.parser.checksum_idx += 1;
                if self.parser.checksum_idx >= K::WIDTH {
                    let calc = self.tx.checksum.finish(self.parser.data_checksum);
                    let recv = self
                        .tx
                        .checksum
                        .decode(&self.parser.checksum_buf[..K::WIDTH]);
                    if calc != recv {
                        self.last_parse_error = Some(ParseError::ChecksumMismatch);
                    } else {
                        self.dispatch_zero_copy();
                    }
                    self.reset_parser();
                }
            }
        }
    }

    fn parse_field_byte(&mut self, byte: u8, width: usize, target: FieldKind) {
        self.parser.head_checksum = self.tx.checksum.add(self.parser.head_checksum, byte);
        let shift = ((width - 1 - self.parser.field_idx) * 8) as u32;
        match target {
            FieldKind::Len => self.parser.len |= (byte as u32) << shift,
            FieldKind::Id => self.parser.id |= (byte as u32) << shift,
            FieldKind::Type => self.parser.typ |= (byte as u32) << shift,
        }
        self.parser.field_idx += 1;

        if self.parser.field_idx >= width {
            self.parser.field_idx = 0;
            self.parser.stage = match target {
                FieldKind::Id => ParseStage::Len,
                FieldKind::Len => ParseStage::Type,
                FieldKind::Type => {
                    if self.parser.len as usize > RX {
                        self.last_parse_error = Some(ParseError::PayloadTooLarge);
                        self.reset_parser();
                        return;
                    }
                    if self.parser.len == 0 {
                        if K::WIDTH == 0 {
                            self.dispatch_zero_copy();
                            self.reset_parser();
                            return;
                        }
                        self.parser.checksum_idx = 0;
                        ParseStage::HeadChecksum
                    } else {
                        if K::WIDTH == 0 {
                            self.parser.data_idx = 0;
                            self.parser.data_checksum = self.tx.checksum.start();
                            ParseStage::Data
                        } else {
                            self.parser.checksum_idx = 0;
                            ParseStage::HeadChecksum
                        }
                    }
                }
            };
        }
    }

    fn dispatch_zero_copy(&mut self) {
        let frame = ReceivedFrame {
            id: self.parser.id,
            typ: self.parser.typ,
            data: &self.rx_buf[..self.parser.len as usize],
            timed_out: false,
        };

        let mut channel = FrameChannel { tx: &mut self.tx };
        let mut handled = false;

        for slot in &mut self.id_listeners {
            if let Some(listener) = slot.as_mut() {
                if listener.id == frame.id {
                    handled = true;
                    match (listener.on_frame)(&mut self.ctx, &mut channel, frame) {
                        ListenerAction::Close => *slot = None,
                        ListenerAction::Renew => listener.timeout_left = listener.timeout_max,
                        ListenerAction::Stay | ListenerAction::Next => {}
                    }
                }
            }
        }

        for slot in &mut self.type_listeners {
            if let Some(listener) = slot.as_mut() {
                if listener.typ == frame.typ {
                    handled = true;
                    if let ListenerAction::Close =
                        (listener.on_frame)(&mut self.ctx, &mut channel, frame)
                    {
                        *slot = None;
                    }
                }
            }
        }

        if !handled {
            if let Some(cb) = self.generic_listener {
                cb(&mut self.ctx, &mut channel, frame);
            }
        }
    }
}

#[derive(Clone, Copy)]
enum FieldKind {
    Len,
    Id,
    Type,
}

fn is_valid_width(width: usize) -> bool {
    (1..=4).contains(&width)
}

/// Returns whether value `v` is representable in a big-endian `width`-byte field.
fn fits_in_bytes(v: u32, width: usize) -> bool {
    if width == 4 {
        true
    } else {
        v <= ((1u32 << (width * 8)) - 1)
    }
}

/// Encode a `u32` value into the first `width` bytes of `out` in big-endian order.
fn encode_be(v: u32, width: usize, out: &mut [u8; 4]) {
    for (i, b) in out[..width].iter_mut().enumerate() {
        let shift = ((width - 1 - i) * 8) as u32;
        *b = ((v >> shift) & 0xFF) as u8;
    }
}

/// Fixed-size in-memory transport used by tests and host-side simulation.
pub struct BufferTransport<const N: usize> {
    tx: [u8; N],
    len: usize,
}

impl<const N: usize> BufferTransport<N> {
    /// Create empty transport buffer.
    pub fn new() -> Self {
        Self { tx: [0; N], len: 0 }
    }

    /// Return accumulated TX bytes.
    pub fn bytes(&self) -> &[u8] {
        &self.tx[..self.len]
    }

    /// Clear accumulated TX bytes.
    pub fn clear(&mut self) {
        self.len = 0;
    }
}

impl<const N: usize> Default for BufferTransport<N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const N: usize> Transport for BufferTransport<N> {
    type Error = ();

    fn write(&mut self, bytes: &[u8]) -> Result<(), Self::Error> {
        let take = min(N.saturating_sub(self.len), bytes.len());
        self.tx[self.len..self.len + take].copy_from_slice(&bytes[..take]);
        self.len += take;
        Ok(())
    }
}

#[cfg(test)]
extern crate std;

#[cfg(test)]
mod tests {
    use super::*;

    fn calc<K: Checksum>(ck: K, bytes: &[u8]) -> K::Value {
        let mut acc = ck.start();
        for &b in bytes {
            acc = ck.add(acc, b);
        }
        ck.finish(acc)
    }

    type Tf = TinyFrame<Ctx, BufferTransport<256>, NoChecksum, 64, 4, 4, 1, 1, 1>;

    #[derive(Default)]
    struct Ctx {
        seen_len: usize,
        seen_type: u32,
        timed_out: bool,
    }

    fn type_listener(
        ctx: &mut Ctx,
        tx: &mut FrameChannel<'_, BufferTransport<256>, NoChecksum, 1, 1, 1>,
        frame: ReceivedFrame<'_>,
    ) -> ListenerAction {
        if frame.timed_out {
            ctx.timed_out = true;
            return ListenerAction::Close;
        }
        ctx.seen_len = frame.data.len();
        ctx.seen_type = frame.typ;
        tx.send(
            Frame {
                id: frame.id,
                typ: 0x21,
                is_response: true,
            },
            &[9, 8],
        )
        .unwrap();
        ListenerAction::Stay
    }

    #[test]
    fn zero_copy_parse_and_listener_can_send() {
        let mut tf = Tf::new(
            Ctx::default(),
            BufferTransport::new(),
            NoChecksum,
            Peer::Slave,
            0x01,
            10,
        )
        .unwrap();
        tf.add_type_listener(0x07, type_listener).unwrap();

        // NoChecksum => frame has no trailing checksum byte.
        tf.accept(&[0x01, 0x11, 0x03, 0x07, 1, 2, 3]);

        assert_eq!(tf.context().seen_len, 3);
        assert_eq!(tf.context().seen_type, 0x07);
        assert!(!tf.transport_mut().bytes().is_empty());
    }

    #[test]
    fn remove_listener_apis_work() {
        let mut tf = Tf::new(
            Ctx::default(),
            BufferTransport::new(),
            NoChecksum,
            Peer::Slave,
            0x01,
            10,
        )
        .unwrap();
        let id_slot = tf.add_id_listener(0x44, 0, type_listener).unwrap();
        let type_slot = tf.add_type_listener(0x12, type_listener).unwrap();

        assert!(tf.remove_id_listener(id_slot));
        assert!(tf.remove_type_listener(type_slot));
        assert!(!tf.remove_id_listener(99));
        assert!(!tf.remove_type_listener(99));
    }

    #[test]
    fn listener_timeout_and_renew() {
        let mut tf = Tf::new(
            Ctx::default(),
            BufferTransport::new(),
            NoChecksum,
            Peer::Slave,
            0x01,
            10,
        )
        .unwrap();
        tf.add_id_listener(0x55, 2, type_listener).unwrap();
        assert!(tf.renew_id_listener(0x55));
        tf.tick();
        tf.tick();
        assert!(tf.context().timed_out);
    }

    #[test]
    fn configurable_field_width_send() {
        type TfWide = TinyFrame<Ctx, BufferTransport<256>, NoChecksum, 64, 2, 2, 2, 2, 2>;
        let mut tf = TfWide::new(
            Ctx::default(),
            BufferTransport::new(),
            NoChecksum,
            Peer::Master,
            0x01,
            10,
        )
        .unwrap();
        tf.send(
            Frame {
                id: 0x1234,
                typ: 0x00AA,
                is_response: true,
            },
            &[1, 2],
        )
        .unwrap();

        let bytes = tf.transport_mut().bytes();
        assert_eq!(bytes[0], 0x01);
        assert_eq!(&bytes[1..3], &[0x12, 0x34]);
        assert_eq!(&bytes[3..5], &[0x00, 0x02]);
        assert_eq!(&bytes[5..7], &[0x00, 0xAA]);
    }

    #[test]
    fn no_checksum_send_has_no_trailing_checksum_byte() {
        let mut tf = Tf::new(
            Ctx::default(),
            BufferTransport::new(),
            NoChecksum,
            Peer::Master,
            0x01,
            10,
        )
        .unwrap();
        tf.send(
            Frame {
                id: 0x11,
                typ: 0x22,
                is_response: true,
            },
            &[0xAA, 0xBB],
        )
        .unwrap();

        let bytes = tf.transport_mut().bytes();
        // SOF + ID + LEN + TYPE + DATA(2)
        assert_eq!(bytes.len(), 1 + 1 + 1 + 1 + 2);
        assert_eq!(bytes, &[0x01, 0x11, 0x02, 0x22, 0xAA, 0xBB]);
    }

    #[derive(Clone, Copy, Default)]
    struct Sum8;

    impl Checksum for Sum8 {
        type Value = u8;
        const WIDTH: usize = 1;

        fn start(&self) -> Self::Value {
            0
        }
        fn add(&self, sum: Self::Value, byte: u8) -> Self::Value {
            sum.wrapping_add(byte)
        }
        fn finish(&self, sum: Self::Value) -> Self::Value {
            sum
        }
        fn encode(&self, sum: Self::Value, out: &mut [u8]) -> usize {
            out[0] = sum;
            1
        }
        fn decode(&self, bytes: &[u8]) -> Self::Value {
            bytes[0]
        }
    }

    #[test]
    fn checksum_does_not_include_sof() {
        type TfCk = TinyFrame<Ctx, BufferTransport<256>, Sum8, 64, 2, 2, 1, 1, 1>;
        let mut tf = TfCk::new(
            Ctx::default(),
            BufferTransport::new(),
            Sum8,
            Peer::Slave,
            0x01,
            10,
        )
        .unwrap();

        // header checksum = ID+LEN+TYPE = 2+1+3 = 6, data checksum = 4
        tf.accept(&[0x01, 0x02, 0x01, 0x03, 0x06, 0x04, 0x04]);
        assert_eq!(tf.last_parse_error(), None);

        // if SOF were included header checksum would be 7, so this frame must fail
        tf.accept(&[0x01, 0x02, 0x01, 0x03, 0x07, 0x04, 0x04]);
        assert_eq!(tf.last_parse_error(), Some(ParseError::ChecksumMismatch));
    }

    #[test]
    fn builtin_checksum_vectors() {
        let v = b"123456789";
        assert_eq!(calc(Crc8Maxim, v), 0xA1);
        assert_eq!(calc(Crc16, v), 0xBB3D);
        assert_eq!(calc(Crc32, v), 0xCBF4_3926);
        assert_eq!(calc(XorChecksum, &[1, 2, 3]), !(1 ^ 2 ^ 3));
    }

    #[derive(Clone, Copy, Default)]
    struct Custom1;

    impl Checksum for Custom1 {
        type Value = u8;
        const WIDTH: usize = 1;

        fn start(&self) -> Self::Value {
            0
        }
        fn add(&self, sum: Self::Value, byte: u8) -> Self::Value {
            sum.wrapping_add(byte)
        }
        fn finish(&self, sum: Self::Value) -> Self::Value {
            sum
        }
        fn encode(&self, sum: Self::Value, out: &mut [u8]) -> usize {
            out[0] = sum;
            1
        }
        fn decode(&self, bytes: &[u8]) -> Self::Value {
            bytes[0]
        }
    }

    #[test]
    fn custom_checksum_support_via_trait_impl() {
        type TfCustom = TinyFrame<Ctx, BufferTransport<256>, Custom1, 64, 2, 2, 1, 1, 1>;
        let mut tf = TfCustom::new(
            Ctx::default(),
            BufferTransport::new(),
            Custom1,
            Peer::Master,
            0x01,
            10,
        )
        .unwrap();
        tf.send(
            Frame {
                id: 0x04,
                typ: 0x01,
                is_response: true,
            },
            &[0x02, 0x03],
        )
        .unwrap();
        // Rust port now follows TinyFrame-style split checksums: HEAD_CKSUM then DATA_CKSUM.
        assert_eq!(
            tf.transport_mut().bytes(),
            &[0x01, 0x04, 0x02, 0x01, 0x07, 0x02, 0x03, 0x05]
        );
    }

    #[test]
    fn multipart_send_header_payload_and_close() {
        type TfCustom = TinyFrame<Ctx, BufferTransport<256>, Custom1, 64, 2, 2, 1, 1, 1>;
        let mut tf = TfCustom::new(
            Ctx::default(),
            BufferTransport::new(),
            Custom1,
            Peer::Master,
            0x01,
            10,
        )
        .unwrap();
        let frame_id = tf
            .send_multipart(
                Frame {
                    id: 0x22,
                    typ: 0x10,
                    is_response: true,
                },
                3,
            )
            .unwrap();
        assert_eq!(frame_id, 0x22);
        tf.multipart_payload(&[1, 2]).unwrap();
        tf.multipart_payload(&[3]).unwrap();
        tf.multipart_close().unwrap();

        // SOF ID LEN TYPE HEAD_CKSUM DATA DATA_CKSUM
        assert_eq!(
            tf.transport_mut().bytes(),
            &[0x01, 0x22, 0x03, 0x10, 0x35, 1, 2, 3, 0x06]
        );
    }

    #[derive(Default)]
    struct HookTransport {
        buf: [u8; 32],
        len: usize,
        begin_count: usize,
        end_count: usize,
        abort_count: usize,
    }

    impl HookTransport {
        fn bytes(&self) -> &[u8] {
            &self.buf[..self.len]
        }
    }

    impl Transport for HookTransport {
        type Error = ();

        fn begin_frame(&mut self) -> Result<(), Self::Error> {
            self.begin_count += 1;
            self.len = 0;
            Ok(())
        }

        fn write(&mut self, bytes: &[u8]) -> Result<(), Self::Error> {
            let next = self.len + bytes.len();
            self.buf[self.len..next].copy_from_slice(bytes);
            self.len = next;
            Ok(())
        }

        fn end_frame(&mut self) -> Result<(), Self::Error> {
            self.end_count += 1;
            Ok(())
        }

        fn abort_frame(&mut self) {
            self.abort_count += 1;
            self.len = 0;
        }
    }

    #[test]
    fn transport_frame_hooks_wrap_send_once() {
        type TfHooks = TinyFrame<Ctx, HookTransport, NoChecksum, 64, 2, 2, 1, 1, 1>;
        let mut tf = TfHooks::new(
            Ctx::default(),
            HookTransport::default(),
            NoChecksum,
            Peer::Slave,
            0x01,
            10,
        )
        .unwrap();

        tf.send(
            Frame {
                id: 0x10,
                typ: 0x02,
                is_response: true,
            },
            &[0xAA],
        )
        .unwrap();

        let transport = tf.transport_mut();
        assert_eq!(transport.begin_count, 1);
        assert_eq!(transport.end_count, 1);
        assert_eq!(transport.abort_count, 0);
        assert_eq!(transport.bytes(), &[0x01, 0x10, 0x01, 0x02, 0xAA]);
    }
}
