//! PWM with the SCTimer: the PWR LED breathes.
//!
//! `cargo run --release --example pwm_led`
//!
//! PIO1_26 can be an SCT output (`SCT0_OUT3`), so it gets the PWM: the duty cycle is the LED's brightness.
//!
//! See `pwm_leds` for both colours, which needs a GPIO switched in step with the PWM.
//!
//! **Check your board first.** Written for the Waveshare USB-CAN-FD-B (LPC54616J512BD100), whose PWR LED sits
//! between PIO1_12 and PIO1_26. On another board these pins may be wired to something else: check its schematic and
//! change the pins to an LED of yours (or remove them) before running this, since driving a pin that something else
//! also drives can damage the board.

#![no_std]
#![no_main]

use cortex_m_rt::entry;
use defmt::{info, unwrap};
use lpc54616_hal::clocks;
use lpc54616_hal::gpio::{Level, Output};
use lpc54616_hal::pwm::{self, Pwm};
use {defmt_rtt as _, panic_probe as _};

#[entry]
fn main() -> ! {
    // Default clocks: the FRO at 12 MHz.
    let p = lpc54616_hal::init(Default::default());

    // The PWR LED can show two colours: a red and a blue LED in anti-parallel between PIO1_12 and PIO1_26. Holding
    // PIO1_12 low picks blue, lit while PIO1_26 is high.
    let _blue = Output::new(p.PIO1_12, Level::Low);

    // 1 kHz PWM: the counter runs at the AHB clock, so a period of 12 000 ticks, and duty cycles 0..=12 000.
    let pwm = Pwm::new_blocking(p.SCT0, unwrap!(pwm::Config::for_frequency(1_000)));
    let mut led = pwm.channel(p.PIO1_26, 0);
    let max = led.max_duty();
    info!("pwm_led: {} duty steps", max);

    // Brightness steps that look roughly even to the eye: in 1/1000 of full.
    const LEVELS: [u32; 8] = [0, 5, 15, 40, 100, 250, 500, 1000];

    loop {
        for &level in LEVELS.iter().chain(LEVELS.iter().rev()) {
            led.set_duty(max * level / 1000);
            delay_ms(150);
        }
    }
}

fn delay_ms(ms: u32) {
    cortex_m::asm::delay(clocks::ahb_clk() / 1000 * ms);
}
