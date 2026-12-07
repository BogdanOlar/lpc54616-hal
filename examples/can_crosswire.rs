//! CAN bus test between the board's two ports, wired together ("CAN1" H/L to "CAN2" H/L, terminated): CAN0 sends
//! and CAN1 receives, then the other way round, in normal mode through the transceivers.
//!
//! `cargo run --release --example can_crosswire`
//!
//! 180 MHz from the crystal, M_CAN clock 60 MHz, 500 kbit/s nominal, 2 Mbit/s data phase. Each direction sends classic
//! and FD frames (standard and extended IDs, with and without bit rate switching); the receiver checks every frame,
//! the sender its TX event (which the M_CAN only writes once the frame was acknowledged), and both end with no bus
//! errors. Ends "all passed".

#![no_std]
#![no_main]

use cortex_m_rt::entry;
use defmt::{info, panic};
use lpc54616_hal::can::{self, mcan};
use lpc54616_hal::clocks::{ClkIn, ClockConfig, PllSource};
use lpc54616_hal::gpio::{Level, Output};
use lpc54616_hal::pac;
use mcan::bus::{Can, CanConfigurable};
use mcan::config::{BitTiming, Mode};
use mcan::core::fugit::RateExtU32 as _;
use mcan::embedded_can::{ExtendedId, Id, StandardId};
use mcan::filter::{Action, ExtFilter, Filter};
use mcan::generic_array::typenum::consts::*;
use mcan::message::{rx, tx};
use mcan::messageram::SharedMemory;
use mcan::prelude::*;
use {defmt_rtt as _, panic_probe as _};

const CLOCKS: ClockConfig = ClockConfig::pll(PllSource::ClkIn(ClkIn::Crystal(12_000_000)), 180_000_000);
const _: () = assert!(CLOCKS.validate().is_ok());
const CAN_CLOCK_HZ: u32 = 60_000_000;

struct Capacities;
impl mcan::messageram::Capacities for Capacities {
    type StandardFilters = U1;
    type ExtendedFilters = U1;
    type RxBufferMessage = rx::Message<64>;
    type DedicatedRxBuffers = U0;
    type RxFifo0Message = rx::Message<64>;
    type RxFifo0 = U8;
    type RxFifo1Message = rx::Message<64>;
    type RxFifo1 = U0;
    type TxMessage = tx::Message<64>;
    type TxBuffers = U4;
    type DedicatedTxBuffers = U0;
    type TxEventFifo = U4;
}

type Bus<T> = Can<'static, T, can::Dependencies<'static, T>, Capacities>;

#[entry]
fn main() -> ! {
    let mut config = lpc54616_hal::Config::default();
    config.clocks = CLOCKS;
    let p = lpc54616_hal::init(config);
    // PWR LED: a red and a blue LED in anti-parallel between PIO1_12 and PIO1_26; PIO1_12 high with PIO1_26 low = red.
    let mut led = Output::new(p.PIO1_12, Level::Low);
    let _pwr_blue = Output::new(p.PIO1_26, Level::Low);

    let ram0 = cortex_m::singleton!(: SharedMemory<Capacities> = SharedMemory::new()).unwrap();
    let ram1 = cortex_m::singleton!(: SharedMemory<Capacities> = SharedMemory::new()).unwrap();

    // Case label "CAN1" = CAN0 on PIO1_2/PIO1_3, "CAN2" = CAN1 on PIO0_1/PIO0_0.
    let deps0 = can::Dependencies::new(p.CAN0, p.PIO1_2, p.PIO1_3, CAN_CLOCK_HZ, ram0);
    let deps1 = can::Dependencies::new(p.CAN1, p.PIO0_1, p.PIO0_0, CAN_CLOCK_HZ, ram1);
    let mut can0 = setup("CAN0", deps0, ram0);
    let mut can1 = setup("CAN1", deps1, ram1);
    // A node leaving init mode only takes part in bus traffic after 11 recessive bits (bus integration): frames sent
    // before CAN1 is integrated go unacknowledged and are sent again. 1 ms is 500 bit times.
    cortex_m::asm::delay(180_000);
    info!("can_crosswire: both instances on the bus");

    exchange("CAN0 -> CAN1", &mut can0, &mut can1, pac::CAN0, pac::CAN1);
    exchange("CAN1 -> CAN0", &mut can1, &mut can0, pac::CAN1, pac::CAN0);

    info!("can_crosswire: all passed");
    loop {
        led.toggle();
        cortex_m::asm::delay(90_000_000);
    }
}

fn setup<T: can::Instance>(
    name: &str,
    deps: can::Dependencies<'static, T>,
    ram: &'static mut SharedMemory<Capacities>,
) -> Bus<T> {
    let mut can = match CanConfigurable::<'_, T, _, Capacities>::new(500.kHz(), deps, ram) {
        Ok(can) => can,
        Err(_) => panic!("{}: message RAM crosses a 64 KB boundary", name),
    };
    // 60 MHz / (6 * 20 tq) = 500 kbit/s, sample point 80 %.
    can.config().nominal_timing = BitTiming {
        sjw: 4,
        phase_seg_1: 15,
        phase_seg_2: 4,
        bitrate: 500.kHz(),
    };
    // 60 MHz / (2 * 15 tq) = 2 Mbit/s, sample point 80 %.
    can.config().mode = Mode::Fd {
        allow_bit_rate_switching: true,
        data_phase_timing: BitTiming {
            sjw: 3,
            phase_seg_1: 11,
            phase_seg_2: 3,
            bitrate: 2.MHz(),
        },
    };
    let all_std = Filter::Classic {
        action: Action::StoreFifo0,
        filter: StandardId::ZERO,
        mask: StandardId::ZERO,
    };
    let all_ext = ExtFilter::Classic {
        action: Action::StoreFifo0,
        filter: ExtendedId::ZERO,
        mask: ExtendedId::ZERO,
    };
    if can.filters_standard().push(all_std).is_err() || can.filters_extended().push(all_ext).is_err() {
        panic!("{}: filters", name);
    }
    match can.finalize() {
        Ok(can) => can,
        Err(_) => panic!("{}: bit timing rejected", name),
    }
}

fn exchange<A: can::Instance, B: can::Instance>(
    dir: &str,
    tx_can: &mut Bus<A>,
    rx_can: &mut Bus<B>,
    tx_regs: pac::can::Can,
    rx_regs: pac::can::Can,
) {
    let payload: [u8; 64] = core::array::from_fn(|i| (i as u8).wrapping_mul(29).wrapping_add(dir.len() as u8));
    let std_id = |id| Id::Standard(StandardId::new(id).unwrap());
    let ext_id = |id| Id::Extended(ExtendedId::new(id).unwrap());
    let frames: [(&str, Id, Option<bool>, &[u8]); 6] = [
        ("classic std 0", std_id(0x123), None, &[]),
        ("classic std 8", std_id(0x7FF), None, &payload[..8]),
        ("classic ext 3", ext_id(0x1ABC_DEF0), None, &payload[..3]),
        ("FD std 12, no BRS", std_id(0x001), Some(false), &payload[..12]),
        ("FD ext 48, BRS", ext_id(0x0000_0042), Some(true), &payload[..48]),
        ("FD std 64, BRS", std_id(0x555), Some(true), &payload[..64]),
    ];

    for (marker, (what, id, fd, data)) in frames.into_iter().enumerate() {
        let frame_type = match fd {
            None => tx::FrameType::Classic(tx::ClassicFrameType::Data(data)),
            Some(brs) => tx::FrameType::FlexibleDatarate {
                payload: data,
                bit_rate_switching: brs,
                force_error_state_indicator: false,
            },
        };
        let message = tx::MessageBuilder {
            id,
            frame_type,
            store_tx_event: Some(marker as u8),
        }
        .build()
        .unwrap();
        if tx_can.tx.transmit_queued(message).is_err() {
            panic!("{}: {}: transmit", dir, what);
        }

        // ~10 ms at 180 MHz: a frame takes well under 1 ms.
        let mut spins = 0u32;
        let rx = loop {
            if let Ok(m) = rx_can.rx_fifo_0.receive() {
                break m;
            }
            spins += 1;
            if spins > 1_000_000 {
                panic!(
                    "{}: {}: nothing received (sender PSR {=u32:#x} ECR {=u32:#x}, receiver PSR {=u32:#x})",
                    dir,
                    what,
                    tx_regs.psr().read().0,
                    tx_regs.ecr().read().0,
                    rx_regs.psr().read().0
                );
            }
        };
        assert!(rx.id() == id, "id");
        assert!(rx.data() == data, "data");
        assert!(rx.fd_format() == fd.is_some(), "FD format");
        assert!(rx.bit_rate_switching() == fd.unwrap_or(false), "BRS");

        let mut spins_ev = 0u32;
        let event = loop {
            if let Some(e) = tx_can.tx_event_fifo.pop() {
                break e;
            }
            spins_ev += 1;
            if spins_ev > 1_000_000 {
                panic!("{}: {}: no TX event", dir, what);
            }
        };
        assert!(event.message_marker() == marker as u8, "TX event marker");
        // PSR LEC (bits 2:0) and DLEC (10:8): 7 = no change since the last read, 0 = no error. Reading clears them.
        let psr = tx_regs.psr().read().0;
        let (lec, dlec) = (psr & 7, (psr >> 8) & 7);
        info!(
            "{}: {}: ok ({} spins, sender LEC {} DLEC {})",
            dir, what, spins, lec, dlec
        );
        assert!(lec == 0 || lec == 7, "sender LEC");
        assert!(dlec == 0 || dlec == 7, "sender DLEC");
    }

    let (tx_ecr, rx_ecr) = (tx_regs.ecr().read().0, rx_regs.ecr().read().0);
    info!("{}: sender ECR {=u32:#x}, receiver ECR {=u32:#x}", dir, tx_ecr, rx_ecr);
    assert!(tx_ecr & 0x00FF_FFFF == 0 && rx_ecr & 0x00FF_FFFF == 0, "bus errors");
}
