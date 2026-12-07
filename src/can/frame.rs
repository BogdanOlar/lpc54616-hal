//! CAN and CAN FD frames, as the driver sends and receives them.

use mcan::embedded_can;
pub use mcan::embedded_can::{ExtendedId, Id, StandardId};
use mcan::message::{Raw, TooMuchData, tx};

/// Largest payload of a classic frame, in bytes.
const CLASSIC_MAX_LEN: u8 = 8;
/// Largest payload of a CAN FD frame, in bytes.
const FD_MAX_LEN: usize = 64;
/// Mask of a data length code (4 bits).
const DLC_MASK: u8 = 0xF;
/// Payload lengths of the CAN FD data length codes.
const FD_LENGTHS: [u8; DLC_MASK as usize + 1] = [0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, FD_MAX_LEN as u8];

const FDF: u8 = 1 << 0;
const BRS: u8 = 1 << 1;
const ESI: u8 = 1 << 2;
const RTR: u8 = 1 << 3;

// RX element header (UM10912 tables 759 and 760): word R0, then word R1.
/// Index of word R0 in the header.
const R0: usize = 0;
/// Index of word R1 in the header.
const R1: usize = 1;
/// Words in the header: R0 and R1.
const RX_HEADER_WORDS: usize = 2;
/// Size of the header.
pub(super) const RX_HEADER_BYTES: usize = RX_HEADER_WORDS * size_of::<u32>();
/// R0: error state indicator.
const R0_ESI: u32 = 1 << 31;
/// R0: extended (29-bit) identifier.
const R0_XTD: u32 = 1 << 30;
/// R0: remote transmission request.
const R0_RTR: u32 = 1 << 29;
/// R0: shift of a standard identifier (bits 28:18; an extended one is bits 28:0).
const R0_STD_ID_SHIFT: u32 = 18;
/// R1: CAN FD format.
const R1_FDF: u32 = 1 << 21;
/// R1: bit rate switching.
const R1_BRS: u32 = 1 << 20;
/// R1: shift and mask of the data length code (bits 19:16).
const R1_DLC_SHIFT: u32 = 16;
const R1_DLC_MASK: u32 = DLC_MASK as u32;
/// R1: mask of the RX timestamp (bits 15:0).
const R1_RXTS_MASK: u32 = 0xFFFF;

/// A classic CAN or CAN FD frame: identifier, data length code (DLC), up to 64 bytes of data and the FD flags.
#[derive(Clone, Copy)]
pub struct Frame {
    id: Id,
    dlc: u8,
    flags: u8,
    data: [u8; FD_MAX_LEN],
}

impl Frame {
    /// A classic data frame. `None` if `data` is longer than 8 bytes.
    pub fn new(id: impl Into<Id>, data: &[u8]) -> Option<Self> {
        if data.len() > CLASSIC_MAX_LEN as usize {
            return None;
        }
        Some(Self::with(id.into(), data.len() as u8, 0, data))
    }

    /// A classic remote frame requesting `dlc` (0..=8) bytes. `None` if `dlc` is above 8.
    pub fn new_remote(id: impl Into<Id>, dlc: u8) -> Option<Self> {
        if dlc > CLASSIC_MAX_LEN {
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
        let mut buf = [0; FD_MAX_LEN];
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
        &self.data[..decoded_len(self.dlc, self.is_fd())]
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

/// A received frame where the M_CAN stored it: in its RX FIFO element in the message RAM, from
/// [`CanRx::try_read_with`](super::CanRx::try_read_with) and [`CanRx::read_with`](super::CanRx::read_with).
///
/// Nothing is copied until asked for: [`Self::data`] borrows the element, so a frame can go straight to where it is
/// needed (a USB packet, a queue slot) without passing through a [`Frame`]. The element stays reserved, and the
/// M_CAN won't write to it, until the closure returns.
pub struct RxFrame<'a> {
    header: [u32; RX_HEADER_WORDS],
    data: &'a [u8],
}

impl<'a> RxFrame<'a> {
    /// The frame in the RX element at `element`, with room for `capacity` data bytes.
    ///
    /// # Safety
    /// `element` points to a word-aligned element of `RX_HEADER_BYTES + capacity` bytes that the M_CAN doesn't write
    /// during `'a` (a FIFO element not yet acknowledged).
    pub(super) unsafe fn from_element(element: *const u32, capacity: usize) -> Self {
        // SAFETY: the caller's.
        let header = core::array::from_fn(|i| unsafe { element.add(i).read_volatile() });
        let mut frame = Self { header, data: &[] };
        let len = match frame.is_remote_frame() {
            true => 0,
            false => decoded_len(frame.dlc(), frame.is_fd()).min(capacity),
        };
        // SAFETY: the caller's; `len` <= `capacity`.
        frame.data = unsafe { core::slice::from_raw_parts(element.cast::<u8>().add(RX_HEADER_BYTES), len) };
        frame
    }

    /// The identifier.
    pub fn id(&self) -> Id {
        let r0 = self.header[R0];
        match self.is_extended() {
            // SAFETY: the masks keep the values in range.
            true => Id::Extended(unsafe { ExtendedId::new_unchecked(r0 & ExtendedId::MAX.as_raw()) }),
            false => Id::Standard(unsafe {
                StandardId::new_unchecked((r0 >> R0_STD_ID_SHIFT) as u16 & StandardId::MAX.as_raw())
            }),
        }
    }

    /// `true` for a 29-bit identifier.
    pub fn is_extended(&self) -> bool {
        self.header[R0] & R0_XTD != 0
    }

    /// The data length code (0..=15) as received; see [`Frame::dlc`].
    pub fn dlc(&self) -> u8 {
        ((self.header[R1] >> R1_DLC_SHIFT) & R1_DLC_MASK) as u8
    }

    /// The payload, borrowed from the message RAM: [`Self::dlc`] decoded to a length. Empty for a remote frame.
    pub fn data(&self) -> &'a [u8] {
        self.data
    }

    /// `true` for a remote frame (classic CAN only).
    pub fn is_remote_frame(&self) -> bool {
        self.header[R0] & R0_RTR != 0
    }

    /// `true` for a CAN FD frame.
    pub fn is_fd(&self) -> bool {
        self.header[R1] & R1_FDF != 0
    }

    /// `true` if the data phase used the data bit rate.
    pub fn bit_rate_switching(&self) -> bool {
        self.header[R1] & R1_BRS != 0
    }

    /// The error state indicator: `true` if the transmitter was error passive.
    pub fn error_state_indicator(&self) -> bool {
        self.header[R0] & R0_ESI != 0
    }

    /// The timestamp counter at the frame's start of frame; see [`Envelope::ts`].
    pub fn ts(&self) -> u16 {
        (self.header[R1] & R1_RXTS_MASK) as u16
    }

    /// The frame, copied.
    pub fn to_frame(&self) -> Frame {
        let flags = if self.is_fd() { FDF } else { 0 }
            | if self.bit_rate_switching() { BRS } else { 0 }
            | if self.error_state_indicator() { ESI } else { 0 }
            | if self.is_remote_frame() { RTR } else { 0 };
        Frame::with(self.id(), self.dlc(), flags, self.data)
    }

    /// The frame and its timestamp, copied: what [`CanRx::try_read`](super::CanRx::try_read) returns.
    pub fn to_envelope(&self) -> Envelope {
        Envelope {
            ts: self.ts(),
            frame: self.to_frame(),
        }
    }
}

/// The payload length of a data length code.
fn decoded_len(dlc: u8, fd: bool) -> usize {
    match fd {
        true => FD_LENGTHS[(dlc & DLC_MASK) as usize] as usize,
        false => dlc.min(CLASSIC_MAX_LEN) as usize,
    }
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
