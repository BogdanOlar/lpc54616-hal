//! The `can::Can` driver on both instances, with the board's two ports wired together ("CAN1" H/L to "CAN2" H/L,
//! terminated), as `can_crosswire`.
//!
//! `cargo run --release --example can_async --features defmt,embassy,time-driver-ctimer4`
//!
//! 180 MHz from the crystal, M_CAN clock 60 MHz, 500 kbit/s nominal, 2 Mbit/s data phase:
//! 1. blocking driver, CAN0 in internal loopback: every frame comes back;
//! 2. async drivers, CAN0 -> CAN1 then CAN1 -> CAN0: a burst of 48 frames (more than the 16-entry transmit queue, so
//!    `write` has to wait for room), received and checked as they come, with a transmit event for each, in order;
//!    no errors on either side;
//! 3. error reporting: CAN1 rebuilt in bus monitoring mode (it doesn't acknowledge), so CAN0's frame gets acknowledge
//!    errors until CAN0 is error passive;
//! 4. both rebuilt in normal mode: traffic works again.
//!
//! Ends "all passed".

#![no_std]
#![no_main]

mod common;

use defmt::{assert, info, panic};
use embassy_executor::Spawner;
use embassy_futures::join::join3;
use embassy_time::{Duration, Instant, Timer, with_timeout};
use lpc54616_hal::can::{
    self, BitTiming, BusState, Can, Config, DataPhase, ExtendedId, Frame, MessageRam, OperatingMode, ProtocolError,
    StandardId,
};
use lpc54616_hal::clocks::{ClkIn, ClockConfig, PllSource};
use lpc54616_hal::{Async, bind_interrupts, peripherals};
use {defmt_rtt as _, panic_probe as _};

defmt::timestamp!("{=u64:us}", Instant::now().as_micros());

bind_interrupts!(struct Irqs {
    CAN0_IRQ0 => can::InterruptHandler<peripherals::CAN0>;
    CAN1_IRQ0 => can::InterruptHandler<peripherals::CAN1>;
});

const CLOCKS: ClockConfig = ClockConfig::pll(PllSource::ClkIn(ClkIn::Crystal(12_000_000)), 180_000_000);
const _: () = core::assert!(CLOCKS.validate().is_ok());

/// 60 MHz: 500 kbit/s = 6 x 20 tq, 2 Mbit/s = 2 x 15 tq, both sampled at 80 %.
fn can_config(mode: OperatingMode) -> Config {
    let mut c = Config::new(60_000_000, BitTiming::new(500_000, 15, 4, 4));
    c.data_phase = Some(DataPhase {
        timing: BitTiming::new(2_000_000, 11, 3, 3),
        bit_rate_switching: true,
        tdc: None,
    });
    c.mode = mode;
    c
}

/// Frame `i` of a test: classic, FD, FD with BRS; standard and extended identifiers; 0..=64 bytes.
fn frame(i: usize) -> Frame {
    let data: [u8; 64] = core::array::from_fn(|k| (k as u8).wrapping_mul(13).wrapping_add(i as u8));
    let std_id = StandardId::new((0x100 + i as u16) & 0x7FF).unwrap();
    let ext_id = ExtendedId::new(0x1000_0000 | (i as u32 * 0x1_0101)).unwrap();
    let f = match i % 6 {
        0 => Frame::new(std_id, &data[..i % 9]),
        1 => Frame::new(ext_id, &data[..8]),
        2 => Frame::new_remote(std_id, 4),
        3 => Frame::new_fd(std_id, &data[..12], false),
        4 => Frame::new_fd(ext_id, &data[..48], true),
        _ => Frame::new_fd(std_id, &data[..(i % 64) + 1], true),
    };
    f.unwrap()
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let mut config = lpc54616_hal::Config::default();
    config.clocks = CLOCKS;
    let mut p = lpc54616_hal::init(config);
    let mut led = pwr_led!(p);

    let ram0 = cortex_m::singleton!(: MessageRam = MessageRam::new()).unwrap();
    let ram1 = cortex_m::singleton!(: MessageRam = MessageRam::new()).unwrap();

    // 1. Blocking, internal loopback. Case label "CAN1" = CAN0 on PIO1_2/PIO1_3, "CAN2" = CAN1 on PIO0_1/PIO0_0.
    {
        let mut can = Can::new_blocking(
            p.CAN0.reborrow(),
            p.PIO1_2.reborrow(),
            p.PIO1_3.reborrow(),
            &mut *ram0,
            can_config(OperatingMode::InternalLoopback),
        )
        .unwrap();
        for i in 0..12 {
            let f = frame(i);
            can.blocking_write(&f).unwrap();
            let e = can.blocking_read();
            assert!(e.frame == f, "loopback: frame {} came back as {}", f, e.frame);
        }
        assert!(can.try_read().is_none(), "loopback: extra frame");
        let errors = can.properties().take_errors();
        assert!(errors.is_empty(), "loopback: errors {}", errors);
        info!("1. blocking loopback: ok");
    }

    // 2. Async, both ways.
    let mut can0 = Can::new(
        p.CAN0.reborrow(),
        p.PIO1_2.reborrow(),
        p.PIO1_3.reborrow(),
        Irqs,
        &mut *ram0,
        can_config(OperatingMode::Normal),
    )
    .unwrap();
    let mut can1 = Can::new(
        p.CAN1.reborrow(),
        p.PIO0_1.reborrow(),
        p.PIO0_0.reborrow(),
        Irqs,
        &mut *ram1,
        can_config(OperatingMode::Normal),
    )
    .unwrap();
    // Bus integration (11 recessive bits) before the first frame: see `can_crosswire`.
    Timer::after_millis(1).await;
    burst("2. CAN0 -> CAN1", &mut can0, &mut can1).await;
    burst("2. CAN1 -> CAN0", &mut can1, &mut can0).await;

    // 3. CAN1 listens only: CAN0's frame is never acknowledged.
    drop(can1);
    let mut can1 = Can::new(
        p.CAN1.reborrow(),
        p.PIO0_1.reborrow(),
        p.PIO0_0.reborrow(),
        Irqs,
        &mut *ram1,
        can_config(OperatingMode::BusMonitoring),
    )
    .unwrap();
    Timer::after_millis(1).await;
    can0.write(&frame(1)).await.unwrap();
    let mut props = can0.properties();
    let t0 = Instant::now();
    let mut seen_ack = false;
    while props.bus_state() != BusState::ErrorPassive {
        let Ok(errors) = with_timeout(Duration::from_millis(100), props.wait_errors()).await else {
            panic!(
                "3. no errors reported (bus state {}, counters {})",
                props.bus_state(),
                props.error_counters()
            );
        };
        info!("3. errors: {}", errors);
        seen_ack |= errors.nominal_phase().contains(ProtocolError::Ack);
    }
    let counters = props.error_counters();
    info!(
        "3. error passive after {} us, counters {}",
        t0.elapsed().as_micros(),
        counters
    );
    assert!(seen_ack, "3. no acknowledge error");
    assert!(counters.tx >= 128, "3. TEC");
    assert!(can1.try_read().is_none(), "3. monitor received an unacknowledged frame");

    // 4. Drop (the pending frame is lost) and rebuild both.
    drop(can0);
    drop(can1);
    let mut can0 = Can::new(
        p.CAN0.reborrow(),
        p.PIO1_2.reborrow(),
        p.PIO1_3.reborrow(),
        Irqs,
        &mut *ram0,
        can_config(OperatingMode::Normal),
    )
    .unwrap();
    let mut can1 = Can::new(
        p.CAN1.reborrow(),
        p.PIO0_1.reborrow(),
        p.PIO0_0.reborrow(),
        Irqs,
        &mut *ram1,
        can_config(OperatingMode::Normal),
    )
    .unwrap();
    Timer::after_millis(1).await;
    assert!(can0.properties().bus_state() == BusState::ErrorActive, "4. CAN0 state");
    burst("4. CAN0 -> CAN1", &mut can0, &mut can1).await;

    info!("can_async: all passed");
    loop {
        led.toggle();
        Timer::after_millis(500).await;
    }
}

/// Sends 48 frames from `a` to `b`, each with a transmit event, while `b` receives and `a` reads the events.
async fn burst<A: can::Instance, B: can::Instance>(dir: &str, a: &mut Can<'_, A, Async>, b: &mut Can<'_, B, Async>) {
    const N: usize = 48;
    const TIMEOUT: Duration = Duration::from_millis(100);
    let t0 = Instant::now();
    let tx_side = a.split();
    let mut tx = tx_side.tx;
    let mut events = tx_side.tx_events;
    let mut rx = b.split().rx;

    let send = async {
        for i in 0..N {
            tx.write_marked(&frame(i), i as u8).await.unwrap();
        }
    };
    let receive = async {
        let mut last_ts = None;
        for i in 0..N {
            let Ok(e) = with_timeout(TIMEOUT, rx.read()).await else {
                panic!("{}: frame {} not received", dir, i);
            };
            assert!(e.frame == frame(i), "{}: frame {}: got {}", dir, i, e.frame);
            if let Some(last) = last_ts {
                assert!(e.ts != last, "{}: timestamp not running", dir);
            }
            last_ts = Some(e.ts);
        }
    };
    let tx_events = async {
        for i in 0..N {
            let Ok(ev) = with_timeout(TIMEOUT, events.read()).await else {
                panic!("{}: TX event {} missing", dir, i);
            };
            let f = frame(i);
            assert!(
                ev.marker == i as u8 && ev.id == f.id() && ev.dlc == f.dlc() && ev.fd == f.is_fd(),
                "{}: TX event {}: {}",
                dir,
                i,
                ev
            );
        }
    };
    join3(send, receive, tx_events).await;

    let us = t0.elapsed().as_micros();
    let (ea, eb) = (a.properties().take_errors(), b.properties().take_errors());
    let (ca, cb) = (a.properties().error_counters(), b.properties().error_counters());
    info!(
        "{}: {} frames in {} us; sender errors {} counters {}, receiver errors {} counters {}",
        dir, N, us, ea, ca, eb, cb
    );
    assert!(ea.is_empty() && eb.is_empty(), "{}: errors", dir);
    assert!(ca.tx == 0 && cb.rx == 0, "{}: error counters", dir);
}
