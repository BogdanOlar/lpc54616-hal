//! Boot-path check: blink the PWR LED (PIO1_12) with plain PAC register writes and log over defmt-rtt.
//!
//! Proves the boot header, `memory.x`, the vector table and RTT work before any driver exists. Runs on the FRO
//! 12 MHz the boot ROM leaves as main clock.

#![no_std]
#![no_main]

use cortex_m_rt::entry;
use defmt::info;
use {defmt_rtt as _, panic_probe as _};

#[entry]
fn main() -> ! {
    let _p = lpc54616_hal::init(Default::default());
    info!("blinky_pac: up");
    led_init();

    let mut n: u32 = 0;
    loop {
        led_toggle();
        info!("toggle {}", n);
        n = n.wrapping_add(1);
        cortex_m::asm::delay(6_000_000); // ~0.5 s at 12 MHz
    }
}

// ==== PWR LED with raw PAC writes (the GPIO driver does this in the other examples) ====

use lpc54616_hal::pac::{self, iocon::vals::Digimode};

/// PIO1_12, flat index n = port * 32 + pin (as `iocon.pin(n)` / `gpio.b(n)`).
pub const LED: usize = 32 + 12;

/// The lines held low (the other LED pins, and PIO1_5/6): PIO1_22, PIO1_24, PIO0_8, PIO0_7, PIO1_5, PIO1_6, PIO1_23, PIO1_26, PIO1_29.
const AUX: [usize; 9] = [32 + 22, 32 + 24, 8, 7, 32 + 5, 32 + 6, 32 + 23, 32 + 26, 32 + 29];

/// Make the PWR LED (PIO1_12) an output, off. Each LED is a red and a blue LED in anti-parallel between two GPIOs
/// (PWR: PIO1_12 and PIO1_26): PIO1_12 high with PIO1_26 low shows PWR red. All the other lines are driven low first,
/// so the other LEDs stay off. Raw PAC writes until there is a GPIO driver.
pub fn led_init() {
    pac::SYSCON.ahbclkctrlset0().write(|w| {
        w.set_iocon(true);
        w.set_gpio0(true);
        w.set_gpio1(true);
    });
    for n in AUX.into_iter().chain([LED]) {
        pac::IOCON.pin(n).modify(|w| w.set_digimode(Digimode::Digital));
        pac::GPIO.clr(n / 32).write_value(1 << (n % 32));
        pac::GPIO.dirset(n / 32).write_value(1 << (n % 32));
    }
}

/// Toggle the PWR LED.
pub fn led_toggle() {
    pac::GPIO.not(LED / 32).write_value(1 << (LED % 32));
}
