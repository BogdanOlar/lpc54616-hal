//! Blink the PWR LED from an Embassy task with `Timer::after_millis`, and check the time driver against the CPU's
//! cycle counter.
//!
//! `cargo run --release --example embassy_blinky --features embassy,time-driver-ctimer0` (any `time-driver-*`).
//!
//! **Check your board first.** Written for the Waveshare USB-CAN-FD-B (LPC54616J512BD100), whose PWR LED sits
//! between PIO1_12 and PIO1_26. On another board these pins may be wired to something else: check its schematic and
//! change the pins to an LED of yours (or remove them) before running this, since driving a pin that something else
//! also drives can damage the board.

#![no_std]
#![no_main]

use cortex_m::peripheral::DWT;
use defmt::info;
use embassy_executor::Spawner;
use embassy_time::{Instant, Timer};
use lpc54616_hal::gpio::{Level, Output};
use {defmt_rtt as _, panic_probe as _};

defmt::timestamp!("{=u64:us}", Instant::now().as_micros());

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = lpc54616_hal::init(Default::default());
    // PWR LED: a red and a blue LED in anti-parallel between PIO1_12 and PIO1_26; PIO1_12 high with PIO1_26 low = red.
    let mut led = Output::new(p.PIO1_12, Level::Low);
    let _pwr_blue = Output::new(p.PIO1_26, Level::Low);

    let mut cp = cortex_m::Peripherals::take().unwrap();
    cp.DCB.enable_trace();
    cp.DWT.enable_cycle_counter();
    let cpu_mhz = (lpc54616_hal::clocks::ahb_clk() / 1_000_000) as u64;
    info!("embassy_blinky: up, CPU {} MHz", cpu_mhz);

    loop {
        let t0 = Instant::now();
        let c0 = DWT::cycle_count();
        Timer::after_millis(500).await;
        let dt = t0.elapsed().as_micros();
        let dc = DWT::cycle_count().wrapping_sub(c0) as u64 / cpu_mhz;
        led.toggle();
        info!(
            "500 ms timer: {} us by the time driver, {} us by the CPU cycle counter",
            dt, dc
        );
    }
}
