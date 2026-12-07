//! The `can::Can` driver on both instances, with the board's two ports wired together ("CAN1" H/L to "CAN2" H/L,
//! terminated), as `can_crosswire`.
//!
//! `cargo run --release --example can_async --features defmt,embassy,time-driver-ctimer4`
//!
//! 180 MHz from the crystal, M_CAN clock 60 MHz, 500 kbit/s nominal, 2 Mbit/s data phase:
//! 1. blocking driver, CAN0 in internal loopback: every frame comes back, copied (`blocking_read`) and lent in place
//!    (`try_read_with`: every field as sent, the data in the message RAM);
//! 2. async drivers, CAN0 -> CAN1 then CAN1 -> CAN0: a burst of 48 frames (more than the 16-entry transmit queue, so
//!    `write` has to wait for room), received in turn by `read`, `read_with` and `ready` + `try_read_with`, and
//!    checked as they come, with a transmit event for each, in order;
//!    no errors on either side;
//! 3. error reporting: CAN1 rebuilt in bus monitoring mode (it doesn't acknowledge), so CAN0's frame gets acknowledge
//!    errors until CAN0 is error passive;
//! 4. both rebuilt in normal mode: traffic works again;
//! 5. bit timings outside the limits are refused (`ConfigError::BitTiming`);
//! 6. a timing whose bit rates aren't whole numbers (prescaler 7 x 17 tq = 504.2 kbit/s, data 3 x 13 tq =
//!    1.538 Mbit/s): the registers hold exactly the prescalers and segments given, and a burst gets through;
//! 7. one-shot (`automatic_retransmission = false`): against a monitoring CAN1, one attempt (TEC 8, outcome
//!    "unsent", nothing sent again); then with CAN1 back in normal mode, a burst with every transmit event;
//! 8. `cancel_all` while three frames are being retransmitted (nobody acknowledges): all three "unsent", once each;
//! 9. bus-off (CAN1 at 250 kbit/s answers with error flags), frames cancelled during bus-off, recovery (129 x 11
//!    recessive bits), then a burst; the cancelled frames never went out.
//!
//! Ends "all passed".

#![no_std]
#![no_main]

use defmt::{assert, info, panic, unwrap};
use embassy_executor::Spawner;
use embassy_futures::join::join3;
use embassy_time::{Duration, Instant, Timer, with_timeout};
use lpc54616_hal::can::{
    self, BitTiming, BusState, Can, Config, ConfigError, DataPhase, ExtendedId, Frame, MessageRam, OperatingMode,
    ProtocolError, StandardId, Tdc, TxOutcome,
};
use lpc54616_hal::clocks::{ClkIn, ClockConfig, PllSource};
use lpc54616_hal::gpio::{Level, Output};
use lpc54616_hal::{Async, bind_interrupts, pac, peripherals};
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
    let mut c = Config::new(60_000_000, BitTiming::new(6, 15, 4, 4));
    c.data_phase = Some(DataPhase {
        timing: BitTiming::new(2, 11, 3, 3),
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
    // PWR LED: a red and a blue LED in anti-parallel between PIO1_12 and PIO1_26; PIO1_12 high with PIO1_26 low = red.
    let mut led = Output::new(p.PIO1_12, Level::Low);
    let _pwr_blue = Output::new(p.PIO1_26, Level::Low);

    let ram0 = cortex_m::singleton!(: MessageRam = MessageRam::new()).unwrap();
    let ram1 = cortex_m::singleton!(: MessageRam = MessageRam::new()).unwrap();

    // Where CAN0's frames are received: `RxFrame::data` borrows them there.
    let ram0_range = {
        let start = &*ram0 as *const MessageRam as usize;
        start..start + size_of::<MessageRam>()
    };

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
        // The same frames lent in place (`try_read_with`): every field as sent, the data in the message RAM.
        for i in 0..12 {
            let f = frame(i);
            can.blocking_write(&f).unwrap();
            let mut rx = can.split().rx;
            let ok = loop {
                let r = rx.try_read_with(|m| {
                    let in_ram = m.data().is_empty() || ram0_range.contains(&(m.data().as_ptr() as usize));
                    m.id() == f.id()
                        && m.is_extended() == f.is_extended()
                        && m.dlc() == f.dlc()
                        && m.data() == f.data()
                        && m.is_remote_frame() == f.is_remote_frame()
                        && m.is_fd() == f.is_fd()
                        && m.bit_rate_switching() == f.bit_rate_switching()
                        && !m.error_state_indicator()
                        && m.to_frame() == f
                        && in_ram
                });
                if let Some(ok) = r {
                    break ok;
                }
            };
            assert!(ok, "loopback: frame {} differs when lent in place", f);
        }
        assert!(can.try_read().is_none(), "loopback: extra frame");
        let errors = can.properties().take_errors();
        assert!(errors.is_empty(), "loopback: errors {}", errors);
        info!("1. blocking loopback (copied and lent in place): ok");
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
    drop(can0);
    drop(can1);

    // 5. Refused timings: phase segment 2 of 1 tq (nominal, data), a data prescaler of 3 with TDC, a prescaler of 0.
    let mut refused = |c: Config| {
        let r = Can::new_blocking(
            p.CAN0.reborrow(),
            p.PIO1_2.reborrow(),
            p.PIO1_3.reborrow(),
            &mut *ram0,
            c,
        );
        assert!(matches!(r, Err(ConfigError::BitTiming)), "5. timing accepted");
    };
    let mut c = can_config(OperatingMode::Normal);
    c.nominal = BitTiming::new(6, 16, 1, 1);
    refused(c);
    let mut c = can_config(OperatingMode::Normal);
    c.data_phase.as_mut().unwrap().timing = BitTiming::new(2, 12, 1, 1);
    refused(c);
    let mut c = can_config(OperatingMode::Normal);
    let d = c.data_phase.as_mut().unwrap();
    d.timing = BitTiming::new(3, 7, 2, 2);
    d.tdc = Some(Tdc {
        offset: 24,
        filter_window: 0,
    });
    refused(c);
    let mut c = can_config(OperatingMode::Normal);
    c.nominal.prescaler = 0;
    refused(c);
    info!("5. refused timings: ok");

    // 6. Bit rates that aren't whole numbers.
    let odd = |mode| {
        let mut c = can_config(mode);
        c.nominal = BitTiming::new(7, 12, 4, 4);
        c.data_phase.as_mut().unwrap().timing = BitTiming::new(3, 8, 4, 2);
        c
    };
    let mut can0 = Can::new(
        p.CAN0.reborrow(),
        p.PIO1_2.reborrow(),
        p.PIO1_3.reborrow(),
        Irqs,
        &mut *ram0,
        odd(OperatingMode::Normal),
    )
    .unwrap();
    let mut can1 = Can::new(
        p.CAN1.reborrow(),
        p.PIO0_1.reborrow(),
        p.PIO0_0.reborrow(),
        Irqs,
        &mut *ram1,
        odd(OperatingMode::Normal),
    )
    .unwrap();
    for regs in [pac::CAN0, pac::CAN1] {
        let (n, d) = (regs.nbtp().read(), regs.dbtp().read());
        info!("6. NBTP {=u32:#010x} DBTP {=u32:#010x}", n.0, d.0);
        assert!((n.nbrp(), n.ntseg1(), n.ntseg2(), n.nsjw()) == (6, 11, 3, 3), "6. NBTP");
        assert!((d.dbrp(), d.dtseg1(), d.dtseg2(), d.dsjw()) == (2, 7, 3, 1), "6. DBTP");
    }
    Timer::after_millis(1).await;
    burst("6. CAN0 -> CAN1", &mut can0, &mut can1).await;
    drop(can0);
    drop(can1);

    // 7. One-shot.
    let mut one_shot = can_config(OperatingMode::Normal);
    one_shot.automatic_retransmission = false;
    let mut can0 = Can::new(
        p.CAN0.reborrow(),
        p.PIO1_2.reborrow(),
        p.PIO1_3.reborrow(),
        Irqs,
        &mut *ram0,
        one_shot,
    )
    .unwrap();
    let can1 = Can::new(
        p.CAN1.reborrow(),
        p.PIO0_1.reborrow(),
        p.PIO0_0.reborrow(),
        Irqs,
        &mut *ram1,
        can_config(OperatingMode::BusMonitoring),
    )
    .unwrap();
    Timer::after_millis(1).await;
    can0.write_marked(&frame(1), 7).await.unwrap();
    Timer::after_millis(10).await;
    let counters = can0.properties().error_counters();
    let errors = can0.properties().take_errors();
    info!("7. one-shot, unacknowledged: counters {}, errors {}", counters, errors);
    assert!(counters.tx == 8, "7. TEC: one attempt");
    assert!(
        errors.nominal_phase().contains(ProtocolError::Ack),
        "7. no acknowledge error"
    );
    {
        let mut events = can0.split().tx_events;
        let o = events.try_read_outcome();
        assert!(o == Some(TxOutcome::Unsent { marker: 7 }), "7. outcome {}", o);
        assert!(events.try_read_outcome().is_none(), "7. second outcome");
    }
    drop(can1);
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
    assert!(can1.try_read().is_none(), "7. the failed frame was sent again");
    burst("7. one-shot CAN0 -> CAN1", &mut can0, &mut can1).await;
    drop(can0);
    drop(can1);

    // 8. Cancelling frames that are being retransmitted (nobody acknowledges).
    let mut can0 = Can::new(
        p.CAN0.reborrow(),
        p.PIO1_2.reborrow(),
        p.PIO1_3.reborrow(),
        Irqs,
        &mut *ram0,
        can_config(OperatingMode::Normal),
    )
    .unwrap();
    let can1 = Can::new(
        p.CAN1.reborrow(),
        p.PIO0_1.reborrow(),
        p.PIO0_0.reborrow(),
        Irqs,
        &mut *ram1,
        can_config(OperatingMode::BusMonitoring),
    )
    .unwrap();
    Timer::after_millis(1).await;
    {
        let can::Parts {
            mut tx,
            tx_events: mut events,
            ..
        } = can0.split();
        for m in 10..13 {
            tx.write_marked(&frame(m as usize), m).await.unwrap();
        }
        Timer::after_millis(2).await;
        assert!(events.try_read_outcome().is_none(), "8. outcome before cancelling");
        tx.cancel_all();
        // Frame 10 is being sent: it ends its attempt (failing) after 11 and 12 are already out of the queue.
        let mut seen = [false; 3];
        for _ in 10..13 {
            let o = with_timeout(Duration::from_millis(10), events.read_outcome())
                .await
                .ok();
            info!("8. outcome {}", o);
            let Some(TxOutcome::Unsent { marker: m @ 10..13 }) = o else {
                panic!("8. outcome {}", o);
            };
            assert!(!seen[m as usize - 10], "8. reported twice");
            seen[m as usize - 10] = true;
        }
        assert!(events.try_read_outcome().is_none(), "8. extra outcome");
    }
    info!(
        "8. cancelled while retransmitting: ok (counters {})",
        can0.properties().error_counters()
    );
    drop(can0);
    drop(can1);

    // 9. Bus-off: CAN1 at 250 kbit/s answers CAN0's 500 kbit/s frames with error flags. Frames queued during bus-off
    // are cancelled at once; then recovery.
    let mut can0 = Can::new(
        p.CAN0.reborrow(),
        p.PIO1_2.reborrow(),
        p.PIO1_3.reborrow(),
        Irqs,
        &mut *ram0,
        can_config(OperatingMode::Normal),
    )
    .unwrap();
    let mut slow = Config::new(60_000_000, BitTiming::new(12, 15, 4, 4));
    slow.mode = OperatingMode::Normal;
    let can1 = Can::new(
        p.CAN1.reborrow(),
        p.PIO0_1.reborrow(),
        p.PIO0_0.reborrow(),
        Irqs,
        &mut *ram1,
        slow,
    )
    .unwrap();
    Timer::after_millis(1).await;
    {
        let can::Parts {
            mut tx,
            tx_events: mut events,
            properties: mut props,
            ..
        } = can0.split();
        tx.write_marked(&frame(1), 20).await.unwrap();
        let t0 = Instant::now();
        while props.bus_state() != BusState::BusOff {
            if with_timeout(Duration::from_millis(200), props.wait_errors())
                .await
                .is_err()
            {
                panic!(
                    "9. no bus-off (state {}, counters {})",
                    props.bus_state(),
                    props.error_counters()
                );
            }
        }
        info!("9. bus-off after {} us", t0.elapsed().as_micros());
        tx.write_marked(&frame(2), 21).await.unwrap();
        tx.cancel_all();
        let mut seen = [false; 2];
        for _ in 20..22 {
            let o = with_timeout(Duration::from_millis(10), events.read_outcome())
                .await
                .ok();
            let Some(TxOutcome::Unsent { marker: m @ 20..22 }) = o else {
                panic!("9. outcome {}", o);
            };
            assert!(!seen[m as usize - 20], "9. reported twice");
            seen[m as usize - 20] = true;
        }
        drop(can1);
        props.recover();
        let t0 = Instant::now();
        while props.bus_state() != BusState::ErrorActive {
            if with_timeout(Duration::from_millis(100), props.wait_errors())
                .await
                .is_err()
            {
                panic!("9. no recovery (state {})", props.bus_state());
            }
        }
        info!(
            "9. recovered after {} us, counters {}",
            t0.elapsed().as_micros(),
            props.error_counters()
        );
    }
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
    assert!(can1.try_read().is_none(), "9. a cancelled frame was sent");
    let _ = can0.properties().take_errors();
    burst("9. after recovery CAN0 -> CAN1", &mut can0, &mut can1).await;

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
            // The three ways to receive, in turn: a copy (`read`), lent in place (`read_with`), or waiting without
            // taking (`ready`) and then lent in place (`try_read_with`).
            let e = match i % 3 {
                0 => with_timeout(TIMEOUT, rx.read()).await,
                1 => with_timeout(TIMEOUT, rx.read_with(|m| m.to_envelope())).await,
                _ => match with_timeout(TIMEOUT, rx.ready()).await {
                    Ok(()) => Ok(unwrap!(rx.try_read_with(|m| m.to_envelope()))),
                    Err(t) => Err(t),
                },
            };
            let Ok(e) = e else {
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
