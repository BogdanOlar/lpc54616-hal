//! The CAN driver: [`Can`] and its parts, on top of `mcan`.

use core::marker::PhantomData;
use core::sync::atomic::{AtomicU8, AtomicU32, Ordering, compiler_fence};

use embassy_hal_internal::Peri;
use mcan::bus::{CanConfigurable, DynAux as _};
use mcan::config::{TimeStampSelect, Timestamp, TxQueueMode};
use mcan::core::fugit::HertzU32;
use mcan::filter::{ExtFilter, Filter};
use mcan::generic_array::typenum::consts::*;
use mcan::message::{rx, tx};
use mcan::messageram::{Capacities, SharedMemory};
use mcan::rx_fifo::{Fifo0, RxFifo};
use mcan::tx_buffers::{DynTx as _, Tx};
use mcan::tx_event_fifo::{DynTxEventFifo as _, TxEventFifo};

use super::frame::{Envelope, Frame, RX_HEADER_BYTES, RxFrame, TxEvent};
use super::{Dependencies, Instance, RxPin, TxPin};
use crate::interrupt::typelevel::Interrupt as _;
use crate::pac::can::{regs, vals};
use crate::{Blocking, Mode};

// ==== Configuration ==================================================================================================

/// Bit timing of one phase: a time quantum (tq) is `prescaler` M_CAN clock periods, a bit is
/// `1 + phase_seg_1 + phase_seg_2` tq, sampled after `1 + phase_seg_1`. [`NOMINAL_LIMITS`] and [`DATA_LIMITS`] give
/// the ranges; `Can::new` refuses others with [`ConfigError::BitTiming`].
///
/// With a 60 MHz CAN clock: 500 kbit/s = prescaler 6 x 20 tq (`BitTiming::new(6, 15, 4, 4)`, sample point 80 %);
/// 2 Mbit/s = prescaler 2 x 15 tq (`BitTiming::new(2, 11, 3, 3)`, 80 %). [`BitTiming::from_bitrate`] computes the
/// prescaler from a bit rate.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct BitTiming {
    /// M_CAN clock periods per tq.
    pub prescaler: u16,
    /// Propagation and phase segment 1 (`NTSEG1`/`DTSEG1` + 1), in tq.
    pub phase_seg_1: u8,
    /// Phase segment 2 (`NTSEG2`/`DTSEG2` + 1), in tq.
    pub phase_seg_2: u8,
    /// Synchronization jump width, in tq.
    pub sjw: u8,
}

impl BitTiming {
    /// A bit timing; see the type's docs.
    pub const fn new(prescaler: u16, phase_seg_1: u8, phase_seg_2: u8, sjw: u8) -> Self {
        Self {
            prescaler,
            phase_seg_1,
            phase_seg_2,
            sjw,
        }
    }

    /// The bit timing for `bitrate` with these segments, if the CAN clock divides evenly into bits of
    /// `1 + phase_seg_1 + phase_seg_2` tq (the prescaler is then `can_clock_hz / (bitrate * tq per bit)`). Doesn't
    /// check the limits.
    pub const fn from_bitrate(
        can_clock_hz: u32,
        bitrate: u32,
        phase_seg_1: u8,
        phase_seg_2: u8,
        sjw: u8,
    ) -> Option<Self> {
        let tq = 1 + phase_seg_1 as u64 + phase_seg_2 as u64;
        let periods = bitrate as u64 * tq;
        if periods == 0 || !(can_clock_hz as u64).is_multiple_of(periods) {
            return None;
        }
        let prescaler = can_clock_hz as u64 / periods;
        if prescaler > u16::MAX as u64 {
            return None;
        }
        Some(Self::new(prescaler as u16, phase_seg_1, phase_seg_2, sjw))
    }

    /// Time quanta per bit, `1 + phase_seg_1 + phase_seg_2`.
    pub const fn tq_per_bit(&self) -> u32 {
        1 + self.phase_seg_1 as u32 + self.phase_seg_2 as u32
    }

    /// M_CAN clock periods per bit.
    const fn clocks_per_bit(&self) -> u32 {
        self.prescaler as u32 * self.tq_per_bit()
    }

    /// Whether every field is within `limits`.
    pub const fn is_within(&self, limits: &BitTimingLimits) -> bool {
        1 <= self.prescaler
            && self.prescaler <= limits.prescaler_max
            && limits.phase_seg_1_min <= self.phase_seg_1
            && self.phase_seg_1 <= limits.phase_seg_1_max
            && limits.phase_seg_2_min <= self.phase_seg_2
            && self.phase_seg_2 <= limits.phase_seg_2_max
            && 1 <= self.sjw
            && self.sjw <= limits.sjw_max
    }

    /// The same timing for `mcan`, which takes a bit rate and derives the prescaler from its `can_clock`: the bit
    /// rate that gives back `self.prescaler` with a CAN clock of `timing_clock_hz` (a multiple of
    /// [`Self::clocks_per_bit`], see [`timing_clock`]).
    fn to_mcan(self, timing_clock_hz: u32) -> mcan::config::BitTiming {
        mcan::config::BitTiming {
            sjw: self.sjw,
            phase_seg_1: self.phase_seg_1,
            phase_seg_2: self.phase_seg_2,
            bitrate: HertzU32::from_raw(timing_clock_hz / self.clocks_per_bit()),
        }
    }
}

/// The ranges of a [`BitTiming`]'s fields (minimum prescaler and SJW: 1).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct BitTimingLimits {
    /// Highest prescaler.
    pub prescaler_max: u16,
    /// Lowest propagation and phase segment 1.
    pub phase_seg_1_min: u8,
    /// Highest propagation and phase segment 1.
    pub phase_seg_1_max: u8,
    /// Lowest phase segment 2.
    pub phase_seg_2_min: u8,
    /// Highest phase segment 2.
    pub phase_seg_2_max: u8,
    /// Highest synchronization jump width.
    pub sjw_max: u8,
}

/// Limits of the nominal bit timing (`NBTP`), from Bosch's M_CAN user manual: NTSEG1 and NTSEG2 must not be 0, so
/// both segments start at 2 tq. Phase segment 1 stops at 255, not the register's 256: `mcan` holds it in a `u8`.
pub const NOMINAL_LIMITS: BitTimingLimits = BitTimingLimits {
    prescaler_max: 512,
    phase_seg_1_min: 2,
    phase_seg_1_max: 255,
    phase_seg_2_min: 2,
    phase_seg_2_max: 128,
    sjw_max: 128,
};

/// Limits of the data phase bit timing (`DBTP`), from Bosch's M_CAN user manual: DTSEG2 must not be 0, so phase
/// segment 2 starts at 2 tq (`mcan` and UM10912 allow 1). With transmitter delay compensation the prescaler is at
/// most [`DATA_PRESCALER_MAX_TDC`].
pub const DATA_LIMITS: BitTimingLimits = BitTimingLimits {
    prescaler_max: 32,
    phase_seg_1_min: 1,
    phase_seg_1_max: 32,
    phase_seg_2_min: 2,
    phase_seg_2_max: 16,
    sjw_max: 16,
};

/// Highest data phase prescaler with transmitter delay compensation on (Bosch: DBRP 0 or 1 when DBTP.TDC = 1).
pub const DATA_PRESCALER_MAX_TDC: u16 = 2;

/// The CAN clock `mcan` is told, so that it computes the prescalers of `nominal` and `data` exactly: the least common
/// multiple of their clock periods per bit (at most 512 x 384 and 32 x 48 for timings within the limits, so it fits a
/// `u32`). `mcan` uses its `can_clock` for nothing else; the M_CAN's real clock is set by `CANnCLKDIV`.
fn timing_clock(nominal: &BitTiming, data: Option<&BitTiming>) -> u32 {
    const fn gcd(mut a: u32, mut b: u32) -> u32 {
        while b != 0 {
            (a, b) = (b, a % b);
        }
        a
    }
    let n = nominal.clocks_per_bit();
    match data {
        None => n,
        Some(d) => {
            let d = d.clocks_per_bit();
            n / gcd(n, d) * d
        }
    }
}

/// CAN FD: the data phase.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct DataPhase {
    /// Bit timing of the data phase of frames sent or received with bit rate switching.
    pub timing: BitTiming,
    /// Allow sending frames with bit rate switching. Received ones are accepted either way.
    pub bit_rate_switching: bool,
    /// Transmitter delay compensation, needed from about 1 Mbit/s data phase on: `None` leaves it off.
    pub tdc: Option<Tdc>,
}

/// Transmitter delay compensation (`TDCR`, `DBTP.TDC`): the M_CAN checks its own bits during the data phase at the
/// measured transceiver loop delay plus `offset`, in M_CAN clock periods (mtq). Usually `offset` = the data phase's
/// sample point, `prescaler * (1 + phase_seg_1)`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Tdc {
    /// Offset added to the measured delay, 0..=127 mtq.
    pub offset: u8,
    /// Filter window, 0..=127 mtq: delay measurements shorter than this are ignored (0 = off).
    pub filter_window: u8,
}

/// Operating mode.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum OperatingMode {
    /// On the bus.
    #[default]
    Normal,
    /// Off the bus (transmit pin recessive): sent frames are received back. For self-tests.
    InternalLoopback,
    /// Sent frames go out on the bus and are received back; no acknowledge is needed.
    ExternalLoopback,
    /// Listen only: frames are received, but the node sends nothing, not even acknowledges or error frames.
    BusMonitoring,
    /// Restricted operation (ISO 11898-1): receives and acknowledges, but sends no frames and no error frames.
    Restricted,
}

/// Order in which queued frames are sent.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum TxOrder {
    /// In the order they were written.
    #[default]
    Fifo,
    /// Lowest identifier first, as bus arbitration would.
    Priority,
}

/// CAN configuration for `Can::new` and [`Can::new_blocking`].
#[derive(Clone, Copy)]
#[non_exhaustive]
pub struct Config {
    /// M_CAN clock: the main clock divided by 1..=256, at most [`MAX_CAN_CLOCK_HZ`](super::MAX_CAN_CLOCK_HZ).
    pub can_clock_hz: u32,
    /// Bit timing of arbitration (and of whole classic frames).
    pub nominal: BitTiming,
    /// CAN FD: `None` = classic CAN only (receiving an FD frame is a format error, sending one is refused).
    pub data_phase: Option<DataPhase>,
    /// Operating mode.
    pub mode: OperatingMode,
    /// CAN FD frame format of Bosch's original specification (`CCCR.NISO`), not ISO 11898-1:2015.
    pub non_iso: bool,
    /// Send a frame again after it lost arbitration or met an error (`true`, the CAN default), or only once
    /// (`false`, `CCCR.DAR`: one-shot, for every frame of this instance). In one-shot mode a frame leaves the
    /// queue after its one attempt either way; a transmit event comes only if it was sent without error (Bosch:
    /// event type "transmission in spite of cancellation"), a failed one just disappears.
    pub automatic_retransmission: bool,
    /// Transmit queue order.
    pub tx_order: TxOrder,
    /// Acceptance filters for standard identifiers, at most `C::StandardFilters` (see [`DefaultCapacities`]). Use
    /// actions that store in FIFO 0 (or reject): the driver reads only FIFO 0.
    pub standard_filters: &'static [Filter],
    /// Acceptance filters for extended identifiers, at most `C::ExtendedFilters`.
    pub extended_filters: &'static [ExtFilter],
    /// Store frames no filter matches in FIFO 0 (`true`) or drop them. With no filters, `true` receives everything.
    pub accept_non_matching: bool,
}

impl Config {
    /// Classic CAN at the `nominal` bit timing, normal mode, every frame received.
    pub const fn new(can_clock_hz: u32, nominal: BitTiming) -> Self {
        Self {
            can_clock_hz,
            nominal,
            data_phase: None,
            mode: OperatingMode::Normal,
            non_iso: false,
            automatic_retransmission: true,
            tx_order: TxOrder::Fifo,
            standard_filters: &[],
            extended_filters: &[],
            accept_non_matching: true,
        }
    }
}

/// A [`Config`] the M_CAN refuses.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ConfigError {
    /// The message RAM crosses a 64 KB boundary (see the module docs).
    MessageRamNotAddressable,
    /// A bit timing is outside [`NOMINAL_LIMITS`] or [`DATA_LIMITS`], or the data prescaler is above
    /// [`DATA_PRESCALER_MAX_TDC`] with transmitter delay compensation on.
    BitTiming,
    /// More filters than the message RAM has room for.
    TooManyFilters,
}

/// Message RAM layout of [`MessageRam`] without a type argument: 32 received frames, 16 queued for sending, 16 transmit
/// events, 8 standard and 8 extended filters, all frames up to 64 bytes (about 3.7 KB).
///
/// For another layout, implement [`mcan::messageram::Capacities`] on your own type (see `mcan`'s docs; the driver uses
/// RX FIFO 0, the transmit queue and the transmit event FIFO, so RX FIFO 1 and the dedicated buffers can be `U0`).
pub struct DefaultCapacities;

impl Capacities for DefaultCapacities {
    type StandardFilters = U8;
    type ExtendedFilters = U8;
    type RxBufferMessage = rx::Message<64>;
    type DedicatedRxBuffers = U0;
    type RxFifo0Message = rx::Message<64>;
    type RxFifo0 = U32;
    type RxFifo1Message = rx::Message<64>;
    type RxFifo1 = U0;
    type TxMessage = tx::Message<64>;
    type TxBuffers = U16;
    type DedicatedTxBuffers = U0;
    type TxEventFifo = U16;
}

/// The memory an instance's M_CAN works in: RX FIFO, transmit queue, transmit events and filters. Give each instance
/// its own, e.g. `cortex_m::singleton!(: MessageRam = MessageRam::new())` or a `static` in a `StaticCell`.
pub type MessageRam<C = DefaultCapacities> = SharedMemory<C>;

// ==== Status and errors ==============================================================================================

/// Bus error state, from the error counters.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum BusState {
    /// Both error counters below 96.
    ErrorActive,
    /// An error counter at 96 or above (`PSR.EW`).
    ErrorWarning,
    /// An error counter at 128 or above (`PSR.EP`): the node only sends passive error flags.
    ErrorPassive,
    /// Transmit error counter overflowed (`PSR.BO`): the node is off the bus until [`Properties::recover`].
    BusOff,
}

/// The error counters (`ECR`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct ErrorCounters {
    /// Transmit error counter, 0..=255.
    pub tx: u8,
    /// Receive error counter, 0..=127.
    pub rx: u8,
    /// The receive error counter reached the error passive level (128).
    pub rx_passive: bool,
}

/// A CAN protocol error (`PSR.LEC`/`DLEC`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ProtocolError {
    /// More than 5 equal bits in a row.
    Stuff = 1,
    /// A fixed-format part of a frame had the wrong format.
    Form = 2,
    /// A sent frame wasn't acknowledged.
    Ack = 3,
    /// Sent a recessive bit, read a dominant one.
    Bit1 = 4,
    /// Sent a dominant bit, read a recessive one.
    Bit0 = 5,
    /// A received frame's CRC was wrong.
    Crc = 6,
}

const PROTOCOL_ERRORS: [ProtocolError; 6] = [
    ProtocolError::Stuff,
    ProtocolError::Form,
    ProtocolError::Ack,
    ProtocolError::Bit1,
    ProtocolError::Bit0,
    ProtocolError::Crc,
];

/// A set of [`ProtocolError`]s.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ProtocolErrors(u8);

impl ProtocolErrors {
    /// No error.
    pub fn is_empty(self) -> bool {
        self.0 == 0
    }

    /// `e` is in the set.
    pub fn contains(self, e: ProtocolError) -> bool {
        self.0 & (1 << e as u8) != 0
    }

    /// The errors in the set.
    pub fn iter(self) -> impl Iterator<Item = ProtocolError> {
        PROTOCOL_ERRORS.into_iter().filter(move |&e| self.contains(e))
    }
}

// `State::errors` bits: protocol errors (1 << LEC) in the nominal phase, then (1 << DLEC) << 8 in the data phase, then
// these.
const ERR_RX_OVERRUN: u32 = 1 << 16;
const ERR_TX_EVENT_LOST: u32 = 1 << 17;
const ERR_STATE_CHANGED: u32 = 1 << 18;

/// What went wrong since the last look: see [`Properties::take_errors`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Errors(u32);

impl Errors {
    /// Nothing went wrong.
    pub fn is_empty(self) -> bool {
        self.0 == 0
    }

    /// Protocol errors at the nominal bit rate (arbitration, and whole classic frames).
    pub fn nominal_phase(self) -> ProtocolErrors {
        ProtocolErrors(self.0 as u8)
    }

    /// Protocol errors in the data phase of CAN FD frames with bit rate switching.
    pub fn data_phase(self) -> ProtocolErrors {
        ProtocolErrors((self.0 >> 8) as u8)
    }

    /// A frame was dropped because the RX FIFO was full.
    pub fn rx_overrun(self) -> bool {
        self.0 & ERR_RX_OVERRUN != 0
    }

    /// A transmit event was dropped because the transmit event FIFO was full.
    pub fn tx_event_lost(self) -> bool {
        self.0 & ERR_TX_EVENT_LOST != 0
    }

    /// The [`BusState`] changed (warning, passive or bus-off entered or left).
    pub fn state_changed(self) -> bool {
        self.0 & ERR_STATE_CHANGED != 0
    }
}

#[cfg(feature = "defmt")]
impl defmt::Format for ProtocolErrors {
    fn format(&self, f: defmt::Formatter) {
        defmt::write!(f, "[");
        for (i, e) in self.iter().enumerate() {
            match i {
                0 => defmt::write!(f, "{}", e),
                _ => defmt::write!(f, ", {}", e),
            }
        }
        defmt::write!(f, "]");
    }
}

#[cfg(feature = "defmt")]
impl defmt::Format for Errors {
    fn format(&self, f: defmt::Formatter) {
        defmt::write!(f, "Errors {{");
        if !self.nominal_phase().is_empty() {
            defmt::write!(f, " nominal: {}", self.nominal_phase());
        }
        if !self.data_phase().is_empty() {
            defmt::write!(f, " data: {}", self.data_phase());
        }
        if self.rx_overrun() {
            defmt::write!(f, " rx_overrun");
        }
        if self.tx_event_lost() {
            defmt::write!(f, " tx_event_lost");
        }
        if self.state_changed() {
            defmt::write!(f, " state_changed");
        }
        defmt::write!(f, " }}");
    }
}

// ==== Interrupts and shared state ====================================================================================

// Interrupt register bits (IR, IE: M_CAN 3.2.1).
const RF0N: u32 = 1 << 0;
const RF0L: u32 = 1 << 3;
const TC: u32 = 1 << 9;
const TCF: u32 = 1 << 10;
const TFE: u32 = 1 << 11;
const TEFN: u32 = 1 << 12;
const TEFL: u32 = 1 << 15;
const EP: u32 = 1 << 23;
const EW: u32 = 1 << 24;
const BO: u32 = 1 << 25;
const PEA: u32 = 1 << 27;
const PED: u32 = 1 << 28;
const _: () = {
    let ir = regs::Ir(RF0N | RF0L | TC | TCF | TFE | TEFN | TEFL | EP | EW | BO | PEA | PED);
    core::assert!(ir.rf0n() && ir.rf0l() && ir.tc() && ir.tcf() && ir.tfe() && ir.tefn() && ir.tefl());
    core::assert!(ir.ep() && ir.ew() && ir.bo() && ir.pea() && ir.ped());
    core::assert!(ir.0.count_ones() == 12);
};

/// Error and status flags: recorded in `State::errors`.
const ERROR_FLAGS: u32 = RF0L | TEFL | EP | EW | BO | PEA | PED;
/// Flags whose cause shows in `PSR`.
const PSR_FLAGS: u32 = EP | EW | BO | PEA | PED;
/// Interrupts the async driver enables.
#[cfg(feature = "embassy")]
const ASYNC_INTERRUPTS: u32 = RF0N | TC | TCF | TFE | TEFN | ERROR_FLAGS;

/// Per-instance state shared with the interrupt handler.
pub(crate) struct State {
    /// Errors since the last `take_errors` (`ERR_*` and protocol error bits).
    errors: AtomicU32,
    /// Transmit queue buffers holding a frame written with a marker whose outcome isn't settled yet (bit i = buffer
    /// i): set after the frame is requested, cleared once it was sent or its "unsent" was reported.
    marked: AtomicU32,
    /// The marker of the frame in each transmit buffer (valid where `marked` is set).
    markers: [AtomicU8; 32],
    #[cfg(feature = "embassy")]
    unsent_waker: embassy_sync::waitqueue::AtomicWaker,
    #[cfg(feature = "embassy")]
    rx_waker: embassy_sync::waitqueue::AtomicWaker,
    #[cfg(feature = "embassy")]
    tx_waker: embassy_sync::waitqueue::AtomicWaker,
    #[cfg(feature = "embassy")]
    tx_event_waker: embassy_sync::waitqueue::AtomicWaker,
    #[cfg(feature = "embassy")]
    error_waker: embassy_sync::waitqueue::AtomicWaker,
}

impl State {
    pub(crate) const fn new() -> Self {
        Self {
            errors: AtomicU32::new(0),
            marked: AtomicU32::new(0),
            markers: [const { AtomicU8::new(0) }; 32],
            #[cfg(feature = "embassy")]
            unsent_waker: embassy_sync::waitqueue::AtomicWaker::new(),
            #[cfg(feature = "embassy")]
            rx_waker: embassy_sync::waitqueue::AtomicWaker::new(),
            #[cfg(feature = "embassy")]
            tx_waker: embassy_sync::waitqueue::AtomicWaker::new(),
            #[cfg(feature = "embassy")]
            tx_event_waker: embassy_sync::waitqueue::AtomicWaker::new(),
            #[cfg(feature = "embassy")]
            error_waker: embassy_sync::waitqueue::AtomicWaker::new(),
        }
    }
}

/// Reads `PSR` and records its protocol errors. Every `PSR` read goes through here: reading clears `LEC`/`DLEC`, so
/// whoever reads first (the interrupt handler or the application) records them, and none is lost.
fn read_psr<T: Instance>() -> regs::Psr {
    let psr = T::regs().psr().read();
    let mut errors = 0;
    let lec = psr.lec().to_bits();
    if (1..=6).contains(&lec) {
        errors |= 1 << lec;
    }
    let dlec = psr.dlec().to_bits();
    if (1..=6).contains(&dlec) {
        errors |= 1 << (8 + dlec);
    }
    if errors != 0 {
        T::state().errors.fetch_or(errors, Ordering::Relaxed);
    }
    psr
}

/// The marker of a marked frame that left the transmit queue unsent (cancelled: one-shot attempt failed, or
/// [`CanTx::cancel_all`]), and forgets it. Marked frames that were sent are forgotten on the way (their transmit
/// events report them).
///
/// Cheap when nothing new finished: one register read (TXBRP). There's no interrupt to wait for instead: a one-shot
/// attempt that fails sets TXBCF but not IR.TCF (seen on the board), and one that loses arbitration raises no
/// interrupt of its own.
fn take_unsent<T: Instance>() -> Option<u8> {
    let state = T::state();
    let marked = state.marked.load(Ordering::Acquire);
    if marked == 0 {
        return None;
    }
    let regs = T::regs();
    // Finished = no longer pending. Sent: TXBTO. Cancelled without being sent: TXBCF and not TXBTO.
    let finished = marked & !regs.txbrp().read().0;
    if finished == 0 {
        return None;
    }
    let sent_flags = regs.txbto().read().0;
    let sent = finished & sent_flags;
    if sent != 0 {
        state.marked.fetch_and(!sent, Ordering::AcqRel);
    }
    let unsent = finished & !sent_flags;
    if unsent == 0 {
        return None;
    }
    let unsent = unsent & regs.txbcf().read().0;
    if unsent == 0 {
        return None;
    }
    // In no particular order: after cancellations the put index no longer tells which buffer was written first (seen
    // on the board).
    let index = unsent.trailing_zeros() as usize;
    state.marked.fetch_and(!(1 << index), Ordering::AcqRel);
    Some(state.markers[index].load(Ordering::Relaxed))
}

/// Clears the interrupt flags in `mask` that are set, records the errors among them, and returns them. Called by the
/// interrupt handler and by the application (with `ERROR_FLAGS`, so that error reporting also works without
/// interrupts): each clears only the flags it read, so the two can't lose a flag.
fn service_flags<T: Instance>(mask: u32) -> u32 {
    let regs = T::regs();
    let flags = regs.ir().read().0 & mask;
    if flags == 0 {
        return 0;
    }
    regs.ir().write_value(regs::Ir(flags));
    let mut errors = 0;
    if flags & RF0L != 0 {
        errors |= ERR_RX_OVERRUN;
    }
    if flags & TEFL != 0 {
        errors |= ERR_TX_EVENT_LOST;
    }
    if flags & (EP | EW | BO) != 0 {
        errors |= ERR_STATE_CHANGED;
    }
    if errors != 0 {
        T::state().errors.fetch_or(errors, Ordering::Relaxed);
    }
    if flags & PSR_FLAGS != 0 {
        read_psr::<T>();
    }
    flags
}

/// Interrupt handler for the async driver: bind it to the instance's interrupt line 0 (`CANn_IRQ0`) with
/// [`bind_interrupts!`](crate::bind_interrupts). Line 1 isn't used.
#[cfg(feature = "embassy")]
pub struct InterruptHandler<T: Instance> {
    _instance: PhantomData<T>,
}

#[cfg(feature = "embassy")]
impl<T: Instance> crate::interrupt::typelevel::Handler<T::Interrupt0> for InterruptHandler<T> {
    unsafe fn on_interrupt() {
        let flags = service_flags::<T>(T::regs().ie().read().0);
        let state = T::state();
        if flags & RF0N != 0 {
            state.rx_waker.wake();
        }
        if flags & (TC | TCF) != 0 {
            state.tx_waker.wake();
        }
        // A frame may have left the queue unsent: after `cancel_all` (TCF); a failed one-shot attempt raises no TCF
        // (seen on the board), but an error (PEA/PED) or the queue running empty (TFE) follows it, and so does the
        // next marked frame's transmit event (TEFN, whose waker `read_outcome` also registers). Not on TC: that
        // would wake the reader a second time for every frame sent.
        if flags & (TCF | TFE | PEA | PED) != 0 {
            state.unsent_waker.wake();
        }
        if flags & TEFN != 0 {
            state.tx_event_waker.wake();
        }
        if flags & ERROR_FLAGS != 0 {
            state.error_waker.wake();
        }
    }
}

// ==== The driver =====================================================================================================

type McanCan<'d, T, C> = mcan::bus::Can<'d, T, Dependencies<'d, T>, C>;

/// A CAN FD controller (one M_CAN instance), in blocking ([`Blocking`]) or async ([`Async`](crate::Async)) mode.
///
/// Frames are received through RX FIFO 0 (`read`, [`try_read`](Self::try_read)) and sent through the transmit queue
/// (`write`, [`try_write`](Self::try_write)); a frame written with a marker (`write_marked`) leaves a
/// [`TxEvent`] once it has been sent and acknowledged. [`split`](Self::split) gives independent parts for concurrent
/// use; [`properties`](Self::properties) the bus state, errors and bus-off recovery.
///
/// To change the configuration, drop it and make a new one (pass the singletons with `reborrow()`). Dropping it puts
/// the instance back in reset with its clock off and releases the pins; frames not yet sent are lost.
pub struct Can<'d, T: Instance, M: Mode, C: Capacities = DefaultCapacities> {
    can: McanCan<'d, T, C>,
    _mode: PhantomData<M>,
}

impl<'d, T: Instance, C: Capacities> Can<'d, T, Blocking, C> {
    /// A blocking driver: no interrupts, the `try_*` and `blocking_*` methods poll the hardware.
    ///
    /// Panics if `config.can_clock_hz` isn't the main clock divided by 1..=256, or is above 80 MHz.
    pub fn new_blocking(
        instance: Peri<'d, T>,
        tx: Peri<'d, impl TxPin<T>>,
        rx: Peri<'d, impl RxPin<T>>,
        ram: &'d mut MessageRam<C>,
        config: Config,
    ) -> Result<Self, ConfigError> {
        Ok(Self {
            can: new_inner(instance, tx, rx, ram, &config, 0)?,
            _mode: PhantomData,
        })
    }
}

#[cfg(feature = "embassy")]
impl<'d, T: Instance, C: Capacities> Can<'d, T, crate::Async, C> {
    /// An async driver, woken by the instance's interrupt line 0 (`CANn_IRQ0`), which `_irq` proves bound to
    /// [`InterruptHandler`].
    ///
    /// Panics if `config.can_clock_hz` isn't the main clock divided by 1..=256, or is above 80 MHz.
    pub fn new(
        instance: Peri<'d, T>,
        tx: Peri<'d, impl TxPin<T>>,
        rx: Peri<'d, impl RxPin<T>>,
        _irq: impl crate::interrupt::typelevel::Binding<T::Interrupt0, InterruptHandler<T>> + 'd,
        ram: &'d mut MessageRam<C>,
        config: Config,
    ) -> Result<Self, ConfigError> {
        let can = new_inner(instance, tx, rx, ram, &config, ASYNC_INTERRUPTS)?;
        T::Interrupt0::unpend();
        // SAFETY: the handler only touches this instance's registers and `State`, both valid while `Can` lives; the
        // drop disables the interrupt before the instance's clock goes off.
        unsafe { T::Interrupt0::enable() };
        Ok(Self {
            can,
            _mode: PhantomData,
        })
    }
}

/// Clocks, configures and starts the instance; `interrupts` = `IE` (all on line 0), 0 for none.
fn new_inner<'d, T: Instance, C: Capacities>(
    instance: Peri<'d, T>,
    tx: Peri<'d, impl TxPin<T>>,
    rx: Peri<'d, impl RxPin<T>>,
    ram: &'d mut MessageRam<C>,
    config: &Config,
    interrupts: u32,
) -> Result<McanCan<'d, T, C>, ConfigError> {
    // Before anything is clocked: a refused timing leaves the instance untouched.
    let data = config.data_phase.as_ref().map(|d| &d.timing);
    let timing_ok = config.nominal.is_within(&NOMINAL_LIMITS)
        && match config.data_phase {
            None => true,
            Some(d) => {
                d.timing.is_within(&DATA_LIMITS) && (d.tdc.is_none() || d.timing.prescaler <= DATA_PRESCALER_MAX_TDC)
            }
        };
    if !timing_ok {
        return Err(ConfigError::BitTiming);
    }
    let timing_clock_hz = timing_clock(&config.nominal, data);

    let mut deps = Dependencies::new(instance, tx, rx, config.can_clock_hz, &*ram);
    deps.set_timing_clock(timing_clock_hz);
    T::state().errors.store(0, Ordering::Relaxed);
    T::state().marked.store(0, Ordering::Relaxed);

    // CCCR.INIT = CCE = 1 from here on.
    let nominal = config.nominal.to_mcan(timing_clock_hz);
    let mut can = CanConfigurable::<'d, T, _, C>::new(nominal.bitrate, deps, ram)
        .map_err(|_| ConfigError::MessageRamNotAddressable)?;
    let c = can.config();
    c.nominal_timing = nominal;
    c.mode = match config.data_phase {
        None => mcan::config::Mode::Classic,
        Some(d) => mcan::config::Mode::Fd {
            allow_bit_rate_switching: d.bit_rate_switching,
            data_phase_timing: d.timing.to_mcan(timing_clock_hz),
        },
    };
    c.loopback = matches!(
        config.mode,
        OperatingMode::InternalLoopback | OperatingMode::ExternalLoopback
    );
    c.timestamp = Timestamp {
        select: TimeStampSelect::INC,
        prescaler: 1,
    };
    c.tx.tx_queue_submode = match config.tx_order {
        TxOrder::Fifo => TxQueueMode::Fifo,
        TxOrder::Priority => TxQueueMode::Priority,
    };
    for f in config.standard_filters {
        can.filters_standard()
            .push(*f)
            .map_err(|_| ConfigError::TooManyFilters)?;
    }
    for f in config.extended_filters {
        can.filters_extended()
            .push(*f)
            .map_err(|_| ConfigError::TooManyFilters)?;
    }

    // `mcan` writes its configuration and leaves INIT = CCE = 1: set what it doesn't cover (some of which it
    // overwrote: GFC, DBTP), then start.
    let can = can.finalize_initialized().map_err(|_| ConfigError::BitTiming)?;
    let regs = T::regs();
    regs.cccr().modify(|w| {
        w.set_niso(config.non_iso);
        w.set_mon(matches!(
            config.mode,
            OperatingMode::InternalLoopback | OperatingMode::BusMonitoring
        ));
        w.set_asm(config.mode == OperatingMode::Restricted);
        w.set_dar(!config.automatic_retransmission);
    });
    let non_matching = match config.accept_non_matching {
        true => vals::NonMatchingFrames::AcceptFifo0,
        false => vals::NonMatchingFrames::Reject,
    };
    regs.gfc().write(|w| {
        w.set_anfs(non_matching);
        w.set_anfe(non_matching);
    });
    if let Some(DataPhase { tdc: Some(tdc), .. }) = config.data_phase {
        regs.tdcr().write(|w| {
            w.set_tdco(tdc.offset);
            w.set_tdcf(tdc.filter_window);
        });
        regs.dbtp().modify(|w| w.set_tdc(true));
    }
    regs.ie().write_value(regs::Ie(interrupts));
    regs.ils().write_value(regs::Ils(0));
    regs.ile().write(|w| w.set_eint(0, interrupts != 0));
    regs.txbtie().write_value(regs::Txbtie(u32::MAX));
    regs.txbcie().write_value(regs::Txbcie(u32::MAX));

    can.aux.operational_mode();
    Ok(can)
}

impl<'d, T: Instance, M: Mode, C: Capacities> Can<'d, T, M, C> {
    /// Splits the driver into its transmit, receive, transmit event and status parts, which can be used concurrently
    /// (e.g. in `select`, or in different tasks if the `Can` is `'static`).
    pub fn split(&mut self) -> Parts<'_, 'd, T, M, C> {
        Parts {
            tx: CanTx {
                tx: &mut self.can.tx,
                _mode: PhantomData,
            },
            rx: CanRx {
                _fifo: &mut self.can.rx_fifo_0,
                _mode: PhantomData,
            },
            tx_events: CanTxEvents {
                fifo: &mut self.can.tx_event_fifo,
                _mode: PhantomData,
            },
            properties: Properties { _borrow: PhantomData },
        }
    }

    /// Bus state, error counters, errors and bus-off recovery.
    pub fn properties(&mut self) -> Properties<'_, T, M> {
        Properties { _borrow: PhantomData }
    }

    /// Queues `frame` for sending; see [`CanTx::try_write`].
    pub fn try_write(&mut self, frame: &Frame) -> Result<(), WriteError> {
        self.split().tx.try_write(frame)
    }

    /// Queues `frame` for sending, waiting (spinning) for room; see [`CanTx::blocking_write`].
    pub fn blocking_write(&mut self, frame: &Frame) -> Result<(), WriteError> {
        self.split().tx.blocking_write(frame)
    }

    /// The oldest received frame, if any; see [`CanRx::try_read`].
    pub fn try_read(&mut self) -> Option<Envelope> {
        self.split().rx.try_read()
    }

    /// The oldest received frame, waiting (spinning) for one; see [`CanRx::blocking_read`].
    pub fn blocking_read(&mut self) -> Envelope {
        self.split().rx.blocking_read()
    }

    /// The oldest transmit event, if any; see [`CanTxEvents::try_read`].
    pub fn try_read_tx_event(&mut self) -> Option<TxEvent> {
        self.split().tx_events.try_read()
    }
}

#[cfg(feature = "embassy")]
impl<'d, T: Instance, C: Capacities> Can<'d, T, crate::Async, C> {
    /// Queues `frame` for sending, waiting for room; see [`CanTx::write`].
    pub async fn write(&mut self, frame: &Frame) -> Result<(), WriteError> {
        self.split().tx.write(frame).await
    }

    /// Queues `frame` for sending with a transmit event; see [`CanTx::write_marked`].
    pub async fn write_marked(&mut self, frame: &Frame, marker: u8) -> Result<(), WriteError> {
        self.split().tx.write_marked(frame, marker).await
    }

    /// The oldest received frame, waiting for one; see [`CanRx::read`].
    pub async fn read(&mut self) -> Envelope {
        self.split().rx.read().await
    }

    /// The oldest transmit event, waiting for one; see [`CanTxEvents::read`].
    pub async fn read_tx_event(&mut self) -> TxEvent {
        self.split().tx_events.read().await
    }
}

impl<T: Instance, M: Mode, C: Capacities> Drop for Can<'_, T, M, C> {
    fn drop(&mut self) {
        // Before the instance's clock goes off (dropping `Dependencies`): the handler must not run after that.
        T::Interrupt0::disable();
    }
}

/// The parts of a [`Can`], from [`Can::split`].
pub struct Parts<'a, 'd, T: Instance, M: Mode, C: Capacities = DefaultCapacities> {
    /// Sending.
    pub tx: CanTx<'a, 'd, T, M, C>,
    /// Receiving.
    pub rx: CanRx<'a, 'd, T, M, C>,
    /// Transmit events.
    pub tx_events: CanTxEvents<'a, 'd, T, M>,
    /// Bus state, errors, recovery.
    pub properties: Properties<'a, T, M>,
}

/// Why a frame wasn't queued.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum WriteError {
    /// The transmit queue is full (only from `try_write`; the other methods wait).
    Full,
    /// A CAN FD frame, but the configuration has no data phase.
    FdDisabled,
    /// A frame with bit rate switching, which the configuration doesn't allow.
    BitRateSwitchingDisabled,
    /// More data than the message RAM's transmit elements hold (`C::TxMessage`).
    TooLong,
}

/// The sending part of a [`Can`].
pub struct CanTx<'a, 'd, T: Instance, M: Mode, C: Capacities = DefaultCapacities> {
    tx: &'a mut Tx<'d, T, C>,
    _mode: PhantomData<M>,
}

impl<T: Instance, M: Mode, C: Capacities> CanTx<'_, '_, T, M, C> {
    fn try_write_inner(&mut self, frame: &Frame, marker: Option<u8>) -> Result<(), WriteError> {
        let message = frame
            .tx_message::<C::TxMessage>(marker)
            .map_err(|_| WriteError::TooLong)?;
        // The buffer `transmit_queued` will use (it reads the same put index; only this part writes).
        let q = T::regs().txfqs().read();
        if q.tfqf() {
            return Err(WriteError::Full);
        }
        let index = q.tfqpi() as usize;
        let state = T::state();
        // The buffer's previous frame is no longer tracked (if it left unsent and nobody read that, the report is
        // lost: see `CanTxEvents::try_read_outcome`).
        state.marked.fetch_and(!(1 << index), Ordering::AcqRel);
        if let Some(m) = marker {
            state.markers[index].store(m, Ordering::Relaxed);
        }
        self.tx.transmit_queued(message).map_err(|e| match e {
            nb::Error::WouldBlock => WriteError::Full,
            nb::Error::Other(mcan::tx_buffers::Error::FdDisabled) => WriteError::FdDisabled,
            nb::Error::Other(mcan::tx_buffers::Error::BitRateSwitchingDisabled) => WriteError::BitRateSwitchingDisabled,
            // Only for dedicated buffers.
            nb::Error::Other(mcan::tx_buffers::Error::OutOfBounds) => WriteError::Full,
        })?;
        // After the request: it reset the buffer's TXBTO/TXBCF, so `take_unsent` sees this frame's flags.
        if marker.is_some() {
            state.marked.fetch_or(1 << index, Ordering::Release);
        }
        Ok(())
    }

    /// Requests cancellation of every frame in the transmit queue. A frame being sent finishes its attempt first
    /// (and counts as sent if it succeeds); the others leave the queue unsent, and those written with a marker are
    /// reported as [`TxOutcome::Unsent`]. Doesn't wait. While the node is bus-off, nothing is being sent: all of them
    /// are cancelled at once.
    pub fn cancel_all(&mut self) {
        let regs = T::regs();
        let pending = regs.txbrp().read().0;
        if pending != 0 {
            regs.txbcr().write_value(regs::Txbcr(pending));
        }
    }

    /// Queues `frame` for sending, or returns [`WriteError::Full`] at once.
    pub fn try_write(&mut self, frame: &Frame) -> Result<(), WriteError> {
        self.try_write_inner(frame, None)
    }

    /// Queues `frame` for sending with a transmit event carrying `marker` (see [`CanTxEvents`]), or returns
    /// [`WriteError::Full`] at once.
    pub fn try_write_marked(&mut self, frame: &Frame, marker: u8) -> Result<(), WriteError> {
        self.try_write_inner(frame, Some(marker))
    }

    /// Queues `frame` for sending, spinning while the queue is full. Never returns while the node is bus-off.
    pub fn blocking_write(&mut self, frame: &Frame) -> Result<(), WriteError> {
        loop {
            match self.try_write_inner(frame, None) {
                Err(WriteError::Full) => continue,
                r => return r,
            }
        }
    }

    /// [`Self::blocking_write`] with a transmit event carrying `marker`.
    pub fn blocking_write_marked(&mut self, frame: &Frame, marker: u8) -> Result<(), WriteError> {
        loop {
            match self.try_write_inner(frame, Some(marker)) {
                Err(WriteError::Full) => continue,
                r => return r,
            }
        }
    }
}

#[cfg(feature = "embassy")]
impl<T: Instance, C: Capacities> CanTx<'_, '_, T, crate::Async, C> {
    async fn write_inner(&mut self, frame: &Frame, marker: Option<u8>) -> Result<(), WriteError> {
        core::future::poll_fn(|cx| {
            T::state().tx_waker.register(cx.waker());
            match self.try_write_inner(frame, marker) {
                Err(WriteError::Full) => core::task::Poll::Pending,
                r => core::task::Poll::Ready(r),
            }
        })
        .await
    }

    /// Queues `frame` for sending, waiting while the queue is full (a queued frame leaves it once sent). Returns once
    /// the frame is queued, not sent. While the node is bus-off, the queue doesn't move. Cancel-safe: dropped before
    /// completion, nothing was queued.
    pub async fn write(&mut self, frame: &Frame) -> Result<(), WriteError> {
        self.write_inner(frame, None).await
    }

    /// [`Self::write`] with a transmit event carrying `marker` once the frame was sent and acknowledged (see
    /// [`CanTxEvents`]).
    pub async fn write_marked(&mut self, frame: &Frame, marker: u8) -> Result<(), WriteError> {
        self.write_inner(frame, Some(marker)).await
    }
}

/// MRBA's `ba` field: the message RAM address's bits 31:16.
const MRBA_BA_SHIFT: u32 = 16;

/// The receiving part of a [`Can`].
///
/// [`try_read`](Self::try_read) and `read` return a copy of the frame ([`Envelope`]);
/// [`try_read_with`](Self::try_read_with) and `read_with` lend it where it lies in the message RAM ([`RxFrame`]),
/// for code that wants to copy it only once, straight to where it goes. `poll_ready` waits for a frame without
/// taking it, so that a `select` doesn't move frames through its result.
pub struct CanRx<'a, 'd, T: Instance, M: Mode, C: Capacities = DefaultCapacities> {
    // Not used: the FIFO is read through the registers (`try_read_with`). Held so that only this part reads it.
    _fifo: &'a mut RxFifo<'d, Fifo0, T, C::RxFifo0Message>,
    _mode: PhantomData<M>,
}

impl<T: Instance, M: Mode, C: Capacities> CanRx<'_, '_, T, M, C> {
    /// The oldest frame in the RX FIFO, if any.
    pub fn try_read(&mut self) -> Option<Envelope> {
        self.try_read_with(|f| f.to_envelope())
    }

    /// Calls `f` with the oldest frame in the RX FIFO, if any, still in its FIFO element, then frees the element.
    /// The frame is gone afterwards, whatever `f` did with it.
    pub fn try_read_with<R>(&mut self, f: impl FnOnce(&RxFrame<'_>) -> R) -> Option<R> {
        let regs = T::regs();
        let status = regs.rxf0s().read();
        if status.f0fl() == 0 {
            return None;
        }
        let index = status.f0gi();
        // The element as the M_CAN finds it: the message RAM base (MRBA, high half), the FIFO's start (a word
        // offset), the element size (that of `mcan`'s element type, which is what it writes to RXESC). No fence before
        // reading it: its address depends on the RXF0S read, and the Cortex-M4 doesn't reorder loads.
        let ram = (regs.mrba().read().ba() as usize) << MRBA_BA_SHIFT;
        let fifo = regs.rxf0c().read().f0sa() as usize * size_of::<u32>();
        let element = (ram | fifo) + index as usize * size_of::<C::RxFifo0Message>();
        let capacity = size_of::<C::RxFifo0Message>() - RX_HEADER_BYTES;
        // SAFETY: an element of the FIFO, which `Can` keeps in the `MessageRam` it borrows (word-aligned elements of
        // `size_of::<C::RxFifo0Message>()` bytes, a header and the data). In blocking mode (`mcan`'s default,
        // kept by the driver) the M_CAN doesn't write an element until it is acknowledged, below, after `f`: the
        // borrow can't outlive `f`.
        let frame = unsafe { RxFrame::from_element(element as *const u32, capacity) };
        let r = f(&frame);
        // Every read of the element before the acknowledgement hands it back to the M_CAN. Only the compiler needs
        // holding back: the Cortex-M4 doesn't let the store overtake earlier loads.
        compiler_fence(Ordering::Release);
        regs.rxf0a().write(|w| w.set_f0ai(index));
        Some(r)
    }

    /// The oldest frame in the RX FIFO, spinning until there is one.
    pub fn blocking_read(&mut self) -> Envelope {
        loop {
            if let Some(e) = self.try_read() {
                return e;
            }
        }
    }
}

#[cfg(feature = "embassy")]
impl<T: Instance, C: Capacities> CanRx<'_, '_, T, crate::Async, C> {
    /// The oldest frame in the RX FIFO, waiting for one. Cancel-safe: dropped before completion, no frame was taken.
    pub async fn read(&mut self) -> Envelope {
        self.read_with(|f| f.to_envelope()).await
    }

    /// [`Self::try_read_with`], waiting for a frame. Cancel-safe: dropped before completion, no frame was taken and
    /// `f` wasn't called.
    pub async fn read_with<R>(&mut self, f: impl FnOnce(&RxFrame<'_>) -> R) -> R {
        let mut f = Some(f);
        core::future::poll_fn(|cx| {
            T::state().rx_waker.register(cx.waker());
            if T::regs().rxf0s().read().f0fl() == 0 {
                return core::task::Poll::Pending;
            }
            // A frame waits, and only this part takes frames: `try_read_with` finds it.
            let r = self.try_read_with(unwrap!(f.take()));
            core::task::Poll::Ready(unwrap!(r))
        })
        .await
    }

    /// Ready when a frame waits in the RX FIFO; takes nothing. Then [`Self::try_read_with`] or
    /// [`Self::try_read`] returns it.
    pub fn poll_ready(&mut self, cx: &mut core::task::Context<'_>) -> core::task::Poll<()> {
        T::state().rx_waker.register(cx.waker());
        match T::regs().rxf0s().read().f0fl() {
            0 => core::task::Poll::Pending,
            _ => core::task::Poll::Ready(()),
        }
    }

    /// Waits until a frame waits in the RX FIFO, without taking it; see [`Self::poll_ready`].
    pub async fn ready(&mut self) {
        core::future::poll_fn(|cx| self.poll_ready(cx)).await
    }
}

/// The transmit event part of a [`Can`]: one [`TxEvent`] per frame written with a marker
/// (`write_marked`, [`CanTx::try_write_marked`]), in the order they went out on the bus, once each was sent and acknowledged.
///
/// Events are stored in the transmit event FIFO (`C::TxEventFifo` entries). When it is full, new events are dropped
/// ([`Errors::tx_event_lost`]); the frames are still sent.
pub struct CanTxEvents<'a, 'd, T: Instance, M: Mode> {
    fifo: &'a mut TxEventFifo<'d, T>,
    _mode: PhantomData<M>,
}

impl<T: Instance, M: Mode> CanTxEvents<'_, '_, T, M> {
    /// The oldest transmit event, if any.
    pub fn try_read(&mut self) -> Option<TxEvent> {
        self.fifo.pop().map(|e| TxEvent::from_mcan(&e))
    }

    /// What became of a frame written with a marker, if anything new: a frame that left the queue unsent, else the
    /// oldest transmit event. Unsent frames are reported before transmit events and in no particular order (after
    /// [`CanTx::cancel_all`], a frame that was being sent also leaves after those behind it): match outcomes to
    /// frames by marker, not by order.
    ///
    /// Read these before the transmit queue has gone round once more (as many writes as `C::TxBuffers`): an unsent
    /// frame whose buffer takes a new frame first is no longer reported.
    pub fn try_read_outcome(&mut self) -> Option<TxOutcome> {
        if let Some(marker) = take_unsent::<T>() {
            return Some(TxOutcome::Unsent { marker });
        }
        self.try_read().map(TxOutcome::Sent)
    }
}

/// What became of a frame written with a marker ([`CanTxEvents::try_read_outcome`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum TxOutcome {
    /// Sent and acknowledged.
    Sent(TxEvent),
    /// Left the queue without being sent: its one attempt failed in one-shot mode
    /// ([`Config::automatic_retransmission`] off), or it was cancelled ([`CanTx::cancel_all`]).
    Unsent {
        /// The frame's marker.
        marker: u8,
    },
}

#[cfg(feature = "embassy")]
impl<T: Instance> CanTxEvents<'_, '_, T, crate::Async> {
    /// The oldest transmit event, waiting for one. Cancel-safe.
    pub async fn read(&mut self) -> TxEvent {
        core::future::poll_fn(|cx| {
            T::state().tx_event_waker.register(cx.waker());
            match self.try_read() {
                Some(e) => core::task::Poll::Ready(e),
                None => core::task::Poll::Pending,
            }
        })
        .await
    }

    /// [`Self::try_read_outcome`], waiting for one. Cancel-safe.
    pub async fn read_outcome(&mut self) -> TxOutcome {
        core::future::poll_fn(|cx| {
            let state = T::state();
            state.tx_event_waker.register(cx.waker());
            state.unsent_waker.register(cx.waker());
            match self.try_read_outcome() {
                Some(o) => core::task::Poll::Ready(o),
                None => core::task::Poll::Pending,
            }
        })
        .await
    }
}

/// Bus state, error counters, errors and bus-off recovery of a [`Can`].
pub struct Properties<'a, T: Instance, M: Mode> {
    _borrow: PhantomData<(&'a mut (), T, M)>,
}

impl<T: Instance, M: Mode> Properties<'_, T, M> {
    /// The bus error state.
    pub fn bus_state(&self) -> BusState {
        let psr = read_psr::<T>();
        if psr.bo() {
            BusState::BusOff
        } else if psr.ep() {
            BusState::ErrorPassive
        } else if psr.ew() {
            BusState::ErrorWarning
        } else {
            BusState::ErrorActive
        }
    }

    /// The raw protocol status register (`PSR`), for hosts that want the M_CAN's own view (activity, last error
    /// codes, bus state, received FD/BRS/ESI flags, transmitter delay compensation value).
    ///
    /// Reading `PSR` clears its last error codes; the driver records them first, so they still show up in
    /// [`Self::take_errors`]. A second read right after this one sees `LEC` = `DLEC` = 7 ("no change").
    pub fn protocol_status(&self) -> u32 {
        read_psr::<T>().0
    }

    /// The error counters.
    pub fn error_counters(&self) -> ErrorCounters {
        let ecr = T::regs().ecr().read();
        ErrorCounters {
            tx: ecr.tec(),
            rx: ecr.rec(),
            rx_passive: ecr.rp(),
        }
    }

    /// The errors since the last call (or since [`Can`] was made), and clears them: protocol errors, RX FIFO
    /// overruns, lost transmit events, bus state changes. A protocol error seen several times is reported once.
    pub fn take_errors(&self) -> Errors {
        service_flags::<T>(ERROR_FLAGS);
        read_psr::<T>();
        Errors(T::state().errors.swap(0, Ordering::Relaxed))
    }

    /// Whether errors the interrupt handler has seen are waiting for [`Self::take_errors`]: one atomic load, no
    /// register access. In async mode the interrupt handler sees every error as it happens, so this tells whether
    /// errors happened before, e.g., a transmit outcome just read. Without the interrupt handler it only sees what
    /// earlier calls of driver functions collected.
    pub fn has_errors(&self) -> bool {
        T::state().errors.load(Ordering::Relaxed) != 0
    }

    /// Starts bus-off recovery: after bus-off the M_CAN stays off the bus (`CCCR.INIT`) until this is called, then
    /// rejoins after 129 x 11 recessive bits. Does nothing if not bus-off. Frames queued before bus-off are sent
    /// then.
    pub fn recover(&self) {
        let regs = T::regs();
        if read_psr::<T>().bo() && regs.cccr().read().init() {
            regs.cccr().modify(|w| w.set_init(false));
        }
    }
}

#[cfg(feature = "embassy")]
impl<T: Instance> Properties<'_, T, crate::Async> {
    /// Waits until [`Self::take_errors`] has something, and returns it.
    pub async fn wait_errors(&mut self) -> Errors {
        core::future::poll_fn(|cx| {
            T::state().error_waker.register(cx.waker());
            match self.take_errors() {
                e if e.is_empty() => core::task::Poll::Pending,
                e => core::task::Poll::Ready(e),
            }
        })
        .await
    }
}
