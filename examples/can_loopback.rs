//! CAN FD with the blocking driver: CAN0 in internal loopback sends a classic and an FD frame and receives them back.
//!
//! `cargo run --release --example can_loopback`
//!
//! Internal loopback keeps the controller off the bus: its frames go straight back to its own receiver, the transmit
//! pin stays recessive and nothing is sent on a CAN bus, so the example needs no other node and no wiring.
//!
//! **Check your board first.** Written for the Waveshare USB-CAN-FD-B (LPC54616J512BD100), whose CAN transceiver
//! for CAN0 sits on PIO1_2 (TD) and PIO1_3 (RD). The example still connects these pins to the CAN controller and
//! drives the transmit pin (recessive, high). On another board, check its schematic and pick your CAN0 pins
//! (`PIO0_5`/`PIO0_4` or `PIO1_2`/`PIO1_3` on every package) before running this, since driving a pin that something
//! else also drives can damage the board.

#![no_std]
#![no_main]

use cortex_m_rt::entry;
use defmt::{info, unwrap};
use lpc54616_hal::can::{BitTiming, Can, Config, DataPhase, Frame, MessageRam, OperatingMode, StandardId};
use {defmt_rtt as _, panic_probe as _};

#[entry]
fn main() -> ! {
    // Default clocks: the FRO at 12 MHz.
    let p = lpc54616_hal::init(Default::default());

    // The message RAM (RX FIFO, TX queue, filters): the M_CAN reads and writes it, so it must live as long as the
    // driver.
    let ram = unwrap!(cortex_m::singleton!(: MessageRam = MessageRam::new()));

    // CAN clock = the 12 MHz main clock. Nominal 500 kbit/s: prescaler 1, 1 + 19 + 4 = 24 time quanta, sampled at
    // 83 %. Data phase 2 Mbit/s: prescaler 1, 1 + 3 + 2 = 6 time quanta, sampled at 67 %.
    let mut config = Config::new(12_000_000, BitTiming::new(1, 19, 4, 4));
    config.data_phase = Some(DataPhase {
        timing: BitTiming::new(1, 3, 2, 2),
        bit_rate_switching: true,
        tdc: None,
    });
    config.mode = OperatingMode::InternalLoopback;
    let mut can = Can::new_blocking(p.CAN0, p.PIO1_2, p.PIO1_3, ram, config).unwrap();

    let id = unwrap!(StandardId::new(0x123));
    let frames = [
        // Classic CAN: up to 8 bytes.
        unwrap!(Frame::new(id, &[1, 2, 3, 4])),
        // CAN FD with bit rate switching: up to 64 bytes, the data at 2 Mbit/s.
        unwrap!(Frame::new_fd(id, &[0x55; 32], true)),
    ];
    for frame in &frames {
        can.blocking_write(frame).unwrap();
        let received = can.blocking_read().frame;
        info!(
            "received {} bytes (FD: {}): {=[u8]:02x}, as sent: {}",
            received.data().len(),
            received.is_fd(),
            received.data(),
            received == *frame
        );
    }

    info!("can_loopback: done");
    loop {
        cortex_m::asm::wfi();
    }
}
