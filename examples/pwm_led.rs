//! PWM with the SCTimer: the PWR LED breathes, blue then red.
//!
//! `cargo run --release --example pwm_led`
//!
//! The PWR LED is a blue and a red LED in anti-parallel between PIO1_12 (A) and PIO1_26 (B). PIO1_26 can be an SCT
//! output (`SCT0_OUT3`), so it gets the PWM; PIO1_12 stays a GPIO and picks the colour:
//! - A low: blue lights while B is high, so the duty cycle is the brightness;
//! - A high: red lights while B is low, so the brightness is the inverted duty cycle.

#![no_std]
#![no_main]

use cortex_m_rt::entry;
use defmt::{info, unwrap};
use lpc54616_hal::clocks;
use lpc54616_hal::gpio::{Level, Output};
use lpc54616_hal::pwm::{self, SctPwm};
use {defmt_rtt as _, panic_probe as _};

#[entry]
fn main() -> ! {
    // Default clocks: the FRO at 12 MHz.
    let p = lpc54616_hal::init(Default::default());

    // 1 kHz PWM: the counter runs at the AHB clock, so a period of 12 000 ticks, and duty cycles 0..=12 000.
    let sct = SctPwm::new(p.SCT0, unwrap!(pwm::Config::for_frequency(1_000)));
    let mut led_b = sct.channel(p.PIO1_26, 0);
    let mut led_a = Output::new(p.PIO1_12, Level::Low);
    let max = led_b.max_duty();
    info!("pwm_led: {} duty steps", max);

    // Brightness steps that look roughly even to the eye: in 1/1000 of full.
    const LEVELS: [u32; 8] = [0, 5, 15, 40, 100, 250, 500, 1000];

    loop {
        for red in [false, true] {
            // Switch colours with the LED off. Off is B low for blue but B high for red, and a new duty cycle only
            // starts with the next PWM period: set it, wait for that, then switch A (otherwise the LED flashes at
            // full brightness for up to a period).
            led_b.set_duty(if red { max } else { 0 });
            sct.wait_for_period();
            led_a.set_level(if red { Level::High } else { Level::Low });
            for &level in LEVELS.iter().chain(LEVELS.iter().rev()) {
                let duty = max * level / 1000;
                led_b.set_duty(if red { max - duty } else { duty });
                delay_ms(150);
            }
        }
    }
}

fn delay_ms(ms: u32) {
    cortex_m::asm::delay(clocks::ahb_clk() / 1000 * ms);
}
