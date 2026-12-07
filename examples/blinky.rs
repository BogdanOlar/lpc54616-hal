//! Blink the PWR LED with the GPIO driver, blocking, and log over defmt-rtt. No `embassy`, no time driver.
//!
//! Runs on the FRO 12 MHz the boot ROM leaves as main clock; the delay counts CPU cycles.
//!
//! `cargo run --release --example blinky`

#![no_std]
#![no_main]

mod common;

use cortex_m_rt::entry;
use defmt::info;
use {defmt_rtt as _, panic_probe as _};

#[entry]
fn main() -> ! {
    let p = lpc54616_hal::init(Default::default());
    let mut led = pwr_led!(p);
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
