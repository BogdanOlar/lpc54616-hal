//! CAN self-test on both M_CAN instances in internal loopback: nothing goes out on the bus (TX stays recessive), so it
//! runs with or without anything connected.
//!
//! `cargo run --release --example can_loopback`
//!
//! 180 MHz from the crystal, M_CAN clock 60 MHz, 500 kbit/s nominal, 2 Mbit/s data phase.
//! Each instance sends classic and FD frames (standard and extended IDs, with and without bit rate switching) and
//! checks each one comes back through RX FIFO 0 unchanged. Ends "all passed".

#![no_std]
#![no_main]

use cortex_m_rt::entry;
use defmt::{info, panic};
use lpc54616_hal::can::{self, mcan};
use lpc54616_hal::clocks::{self, ClkIn, ClockConfig, PllSource};
use lpc54616_hal::gpio::{Level, Output};
use lpc54616_hal::pac;
use mcan::bus::CanConfigurable;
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
    type TxEventFifo = U0;
}

#[entry]
fn main() -> ! {
    let mut config = lpc54616_hal::Config::default();
    config.clocks = CLOCKS;
    let p = lpc54616_hal::init(config);
    // PWR LED: a red and a blue LED in anti-parallel between PIO1_12 and PIO1_26; PIO1_12 high with PIO1_26 low = red.
    let mut led = Output::new(p.PIO1_12, Level::Low);
    let _pwr_blue = Output::new(p.PIO1_26, Level::Low);
    info!("can_loopback: main clock {} Hz", clocks::main_clk());

    // Message RAM: statics in .bss, so in SRAM0 for a program this size (see the `can` module docs).
    let ram0 = cortex_m::singleton!(: SharedMemory<Capacities> = SharedMemory::new()).unwrap();
    let ram1 = cortex_m::singleton!(: SharedMemory<Capacities> = SharedMemory::new()).unwrap();

    // Case label "CAN1" = CAN0 on PIO1_2/PIO1_3, "CAN2" = CAN1 on PIO0_1/PIO0_0.
    let deps = can::Dependencies::new(p.CAN0, p.PIO1_2, p.PIO1_3, CAN_CLOCK_HZ, ram0);
    check_registers("CAN0", pac::CAN0, ram0 as *const _ as u32);
    loopback("CAN0", deps, ram0, pac::CAN0);

    let deps = can::Dependencies::new(p.CAN1, p.PIO0_1, p.PIO0_0, CAN_CLOCK_HZ, ram1);
    check_registers("CAN1", pac::CAN1, ram1 as *const _ as u32);
    loopback("CAN1", deps, ram1, pac::CAN1);

    info!("can_loopback: all passed");
    loop {
        led.toggle();
        cortex_m::asm::delay(90_000_000);
    }
}

/// The instance is clocked and out of reset (CREL/ENDN read), MRBA is the message RAM's 64 KB block, and the divider
/// gives 60 MHz.
fn check_registers(name: &str, regs: pac::can::Can, ram: u32) {
    let crel = regs.crel().read().0;
    let endn = regs.endn().read();
    let mrba = regs.mrba().read().0;
    info!(
        "{}: CREL {=u32:#x}, ENDN {=u32:#x}, MRBA {=u32:#x}, message RAM at {=u32:#x}",
        name, crel, endn, mrba, ram
    );
    assert!(endn == 0x8765_4321, "ENDN");
    assert!(crel >> 20 == 0x321, "CREL: M_CAN 3.2.1");
    assert!(mrba == ram & 0xFFFF_0000, "MRBA");
    let div = match name {
        "CAN0" => pac::SYSCON.can0clkdiv().read(),
        _ => pac::SYSCON.can1clkdiv().read(),
    };
    assert!(
        !div.halt() && clocks::main_clk() / (div.div() as u32 + 1) == CAN_CLOCK_HZ,
        "CANnCLKDIV"
    );
}

fn loopback<T: can::Instance>(
    name: &str,
    deps: can::Dependencies<'static, T>,
    ram: &'static mut SharedMemory<Capacities>,
    regs: pac::can::Can,
) {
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
    // TEST.LBCK (set by `mcan`) plus CCCR.MON = internal loopback. MON is only writable now (CCE = INIT = 1).
    can.config().loopback = true;
    regs.cccr().modify(|w| w.set_mon(true));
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
    let mut can = match can.finalize() {
        Ok(can) => can,
        Err(_) => panic!("{}: bit timing rejected", name),
    };
    let cccr = regs.cccr().read();
    assert!(
        cccr.mon() && cccr.test() && cccr.fdoe() && cccr.brse() && !cccr.init(),
        "CCCR"
    );

    let payload: [u8; 64] = core::array::from_fn(|i| (i as u8).wrapping_mul(37).wrapping_add(name.len() as u8));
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

    for (what, id, fd, data) in frames {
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
            store_tx_event: None,
        }
        .build()
        .unwrap();
        if can.tx.transmit_queued(message).is_err() {
            panic!("{}: {}: transmit", name, what);
        }

        // At 500 kbit/s a 64-byte FD frame takes well under 1 ms: allow ~10 ms at 180 MHz.
        let mut spins = 0u32;
        let rx = loop {
            if let Ok(m) = can.rx_fifo_0.receive() {
                break m;
            }
            spins += 1;
            if spins > 1_000_000 {
                panic!(
                    "{}: {}: nothing received (PSR {=u32:#x})",
                    name,
                    what,
                    regs.psr().read().0
                );
            }
        };
        assert!(rx.id() == id, "id");
        assert!(rx.data() == data, "data");
        assert!(rx.fd_format() == fd.is_some(), "FD format");
        assert!(rx.bit_rate_switching() == fd.unwrap_or(false), "BRS");
        info!("{}: {}: ok ({} spins)", name, what, spins);
    }

    let ecr = regs.ecr().read().0;
    info!("{}: ECR {=u32:#x}", name, ecr);
    assert!(ecr & 0x00FF_FFFF == 0, "error counters");

    // Dropping `Dependencies` puts the instance in reset with its clock off (its registers must not be read now: a
    // clock-gated block faults) and gives the pins back their reset IOCON value.
    drop(can.release());
    let clocked = match name {
        "CAN0" => pac::SYSCON.ahbclkctrl1().read().mcan0(),
        _ => pac::SYSCON.ahbclkctrl1().read().mcan1(),
    };
    assert!(!clocked, "clock gate off after drop");
}
