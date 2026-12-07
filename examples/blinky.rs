//! Blink the PWR LED with the GPIO driver, blocking, and log over defmt-rtt. No `embassy`, no time driver.
//!
//! Runs on the FRO 12 MHz the boot ROM leaves as main clock; the delay counts CPU cycles.
//!
//! `cargo run --release --example blinky`

#![no_std]
#![no_main]

use cortex_m_rt::entry;
use defmt::info;
use lpc54616_hal::gpio::{Level, Output};
use {defmt_rtt as _, panic_probe as _};

#[entry]
fn main() -> ! {
    let p = lpc54616_hal::init(Default::default());
    // PWR LED: a red and a blue LED in anti-parallel between PIO1_12 and PIO1_26; PIO1_12 high with PIO1_26 low = red.
    let mut led = Output::new(p.PIO1_12, Level::Low);
    let _pwr_blue = Output::new(p.PIO1_26, Level::Low);
    let cycles_per_half_second = lpc54616_hal::clocks::ahb_clk() / 2;
    info!("blinky: up");

    let mut n: u32 = 0;
    loop {
        led.toggle();
        info!("toggle {}", n);
        n = n.wrapping_add(1);
        cortex_m::asm::delay(cycles_per_half_second);
    }
}
