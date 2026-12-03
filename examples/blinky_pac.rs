//! Boot-path check: blink the PWR LED (PIO1_12) with plain PAC register writes and log over defmt-rtt.
//!
//! Proves the boot header, `memory.x`, the vector table and RTT work before any driver exists. Runs on the FRO
//! 12 MHz the boot ROM leaves as main clock.

#![no_std]
#![no_main]

mod common;

use cortex_m_rt::entry;
use defmt::info;
use {defmt_rtt as _, panic_probe as _};

#[entry]
fn main() -> ! {
    let _p = lpc54616_hal::init(Default::default());
    info!("blinky_pac: up");
    common::led_init();

    let mut n: u32 = 0;
    loop {
        common::led_toggle();
        info!("toggle {}", n);
        n = n.wrapping_add(1);
        cortex_m::asm::delay(6_000_000); // ~0.5 s at 12 MHz
    }
}
