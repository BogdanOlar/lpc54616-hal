//! CAN and CAN FD frames, as the driver sends and receives them.

use mcan::embedded_can;
pub use mcan::embedded_can::{ExtendedId, Id, StandardId};
use mcan::message::{Raw, TooMuchData, rx, tx};

/// Payload lengths of the 16 CAN FD data length codes.
const FD_LENGTHS: [u8; 16] = [0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64];

const FDF: u8 = 1 << 0;
const BRS: u8 = 1 << 1;
const ESI: u8 = 1 << 2;
const RTR: u8 = 1 << 3;

/// A classic CAN or CAN FD frame: identifier, data length code (DLC), up to 64 bytes of data and the FD flags.
#[derive(Clone, Copy)]
pub struct Frame {
    id: Id,
    dlc: u8,
    flags: u8,
    data: [u8; 64],
}

impl Frame {
    /// A classic data frame. `None` if `data` is longer than 8 bytes.
    pub fn new(id: impl Into<Id>, data: &[u8]) -> Option<Self> {
        if data.len() > 8 {
            return None;
        }
        Some(Self::with(id.into(), data.len() as u8, 0, data))
    }

    /// A classic remote frame requesting `dlc` (0..=8) bytes. `None` if `dlc` is above 8.
    pub fn new_remote(id: impl Into<Id>, dlc: u8) -> Option<Self> {
        if dlc > 8 {
            return None;
        }
        Some(Self::with(id.into(), dlc, RTR, &[]))
    }

    /// A CAN FD frame, sent with the data phase bit rate if `bit_rate_switching`. CAN FD payloads are 0..=8, 12, 16,
    /// 20, 24, 32, 48 or 64 bytes: other lengths up to 64 are padded with zeros to the next one. `None` if `data` is
    /// longer than 64 bytes.
    pub fn new_fd(id: impl Into<Id>, data: &[u8], bit_rate_switching: bool) -> Option<Self> {
        let dlc = FD_LENGTHS.iter().position(|&len| data.len() <= len as usize)? as u8;
        let flags = FDF | if bit_rate_switching { BRS } else { 0 };
        Some(Self::with(id.into(), dlc, flags, data))
    }

    fn with(id: Id, dlc: u8, flags: u8, data: &[u8]) -> Self {
        let mut buf = [0; 64];
        buf[..data.len()].copy_from_slice(data);
        Self {
            id,
            dlc,
            flags,
            data: buf,
        }
    }

    /// The identifier.
    pub fn id(&self) -> Id {
        self.id
    }

    /// `true` for a 29-bit identifier.
    pub fn is_extended(&self) -> bool {
        matches!(self.id, Id::Extended(_))
    }

    /// The data length code (0..=15) as sent on the bus. A classic frame received with a DLC of 9..=15 carries
    /// 8 bytes; in a CAN FD frame, 9..=15 mean 12..=64 bytes.
    pub fn dlc(&self) -> u8 {
        self.dlc
    }

    /// The payload: [`Self::dlc`] decoded to a length. Empty for a remote frame.
    pub fn data(&self) -> &[u8] {
        if self.is_remote_frame() {
            return &[];
        }
        let len = match self.is_fd() {
            true => FD_LENGTHS[self.dlc as usize & 15],
            false => self.dlc.min(8),
        };
        &self.data[..len as usize]
    }

    /// `true` for a remote frame (classic CAN only).
    pub fn is_remote_frame(&self) -> bool {
        self.flags & RTR != 0
    }

    /// `true` for a CAN FD frame.
    pub fn is_fd(&self) -> bool {
        self.flags & FDF != 0
    }

    /// `true` if the data phase uses the data bit rate (CAN FD frames only).
    pub fn bit_rate_switching(&self) -> bool {
        self.flags & BRS != 0
    }

    /// The error state indicator of a received CAN FD frame: `true` if its transmitter was error passive.
    pub fn error_state_indicator(&self) -> bool {
        self.flags & ESI != 0
    }

    /// The frame as `mcan` transmit buffer element (it is 76 bytes, hence by reference), with a transmit event carrying `marker` if it is `Some`.
    pub(super) fn tx_message<M: tx::AnyMessage>(&self, marker: Option<u8>) -> Result<M, TooMuchData> {
        let frame_type = if self.is_remote_frame() {
            tx::FrameType::Classic(tx::ClassicFrameType::Remote {
                desired_len: self.dlc as usize,
            })
        } else if self.is_fd() {
            tx::FrameType::FlexibleDatarate {
                payload: self.data(),
                bit_rate_switching: self.bit_rate_switching(),
                force_error_state_indicator: false,
            }
        } else {
            tx::FrameType::Classic(tx::ClassicFrameType::Data(self.data()))
        };
        M::new(tx::MessageBuilder {
            id: self.id,
            frame_type,
            store_tx_event: marker,
        })
    }

    /// A received `mcan` element as frame.
    pub(super) fn from_rx<M: rx::AnyMessage>(m: &M) -> Self {
        let flags = if m.fd_format() { FDF } else { 0 }
            | if m.bit_rate_switching() { BRS } else { 0 }
            | if m.is_transmitter_error_passive() { ESI } else { 0 }
            | if m.is_remote_frame() { RTR } else { 0 };
        Self::with(m.id(), m.dlc(), flags, m.data())
    }
}

impl PartialEq for Frame {
    fn eq(&self, other: &Self) -> bool {
        self.id == other.id && self.dlc == other.dlc && self.flags == other.flags && self.data() == other.data()
    }
}

impl Eq for Frame {}

impl core::fmt::Debug for Frame {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Frame")
            .field("id", &self.id)
            .field("dlc", &self.dlc)
            .field("fd", &self.is_fd())
            .field("brs", &self.bit_rate_switching())
            .field("esi", &self.error_state_indicator())
            .field("remote", &self.is_remote_frame())
            .field("data", &self.data())
            .finish()
    }
}

#[cfg(feature = "defmt")]
impl defmt::Format for Frame {
    fn format(&self, f: defmt::Formatter) {
        format_id(f, self.id);
        if self.is_fd() {
            defmt::write!(f, " FD{}", if self.bit_rate_switching() { "+BRS" } else { "" });
        }
        if self.error_state_indicator() {
            defmt::write!(f, " ESI");
        }
        match self.is_remote_frame() {
            true => defmt::write!(f, " RTR [{}]", self.dlc),
            false => defmt::write!(f, " [{}] {=[u8]:02x}", self.dlc, self.data()),
        }
    }
}

#[cfg(feature = "defmt")]
fn format_id(f: defmt::Formatter, id: Id) {
    match id {
        Id::Standard(id) => defmt::write!(f, "{=u16:03x}", id.as_raw()),
        Id::Extended(id) => defmt::write!(f, "{=u32:08x}", id.as_raw()),
    }
}

impl embedded_can::Frame for Frame {
    fn new(id: impl Into<Id>, data: &[u8]) -> Option<Self> {
        Frame::new(id, data)
    }

    fn new_remote(id: impl Into<Id>, dlc: usize) -> Option<Self> {
        Frame::new_remote(id, u8::try_from(dlc).ok()?)
    }

    fn is_extended(&self) -> bool {
        Frame::is_extended(self)
    }

    fn is_remote_frame(&self) -> bool {
        Frame::is_remote_frame(self)
    }

    fn id(&self) -> Id {
        self.id
    }

    fn dlc(&self) -> usize {
        self.dlc as usize
    }

    fn data(&self) -> &[u8] {
        Frame::data(self)
    }
}

/// A received frame with its timestamp.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Envelope {
    /// The M_CAN timestamp counter at the frame's start of frame: a 16-bit count of nominal bit times, wrapping.
    pub ts: u16,
    /// The frame.
    pub frame: Frame,
}

/// What the M_CAN stores in the transmit event FIFO once a frame written with a marker
/// (`write_marked`, [`CanTx::try_write_marked`](super::CanTx::try_write_marked)) is on the bus: sent and acknowledged.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TxEvent {
    /// The marker given to `write_marked`.
    pub marker: u8,
    /// The frame's identifier.
    pub id: Id,
    /// The frame's data length code.
    pub dlc: u8,
    /// `true` for a CAN FD frame.
    pub fd: bool,
    /// `true` if the frame was sent with bit rate switching.
    pub bit_rate_switching: bool,
}

impl TxEvent {
    pub(super) fn from_mcan(e: &mcan::message::TxEvent) -> Self {
        Self {
            marker: e.message_marker(),
            id: e.id(),
            dlc: e.dlc(),
            fd: e.fd_format(),
            bit_rate_switching: e.bit_rate_switching(),
        }
    }
}

#[cfg(feature = "defmt")]
impl defmt::Format for TxEvent {
    fn format(&self, f: defmt::Formatter) {
        defmt::write!(f, "TxEvent {{ marker: {}, id: ", self.marker);
        format_id(f, self.id);
        defmt::write!(
            f,
            ", dlc: {}, fd: {}, brs: {} }}",
            self.dlc,
            self.fd,
            self.bit_rate_switching
        );
    }
}
