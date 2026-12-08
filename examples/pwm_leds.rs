//! PWM with the SCTimer, switching a GPIO in step with a duty cycle: the PWR LED breathes blue, then red.
//!
//! `cargo run --release --example pwm_leds`
//!
//! The PWR LED is two LEDs in one package, a blue and a red one in anti-parallel between PIO1_12 (A) and PIO1_26 (B):
//! current from A to B lights red, from B to A blue. PIO1_26 can be an SCT output (`SCT0_OUT3`), so it gets the PWM;
//! PIO1_12 has no SCT output, so it stays a GPIO and picks the colour:
//! - A low: blue lights while B is high, so the duty cycle is the brightness;
//! - A high: red lights while B is low, so the brightness is the inverted duty cycle.
//!
//! See `pwm_led` for the plain version with one colour.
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

    // 1 kHz PWM: the counter runs at the AHB clock, so a period of 12 000 ticks, and duty cycles 0..=12 000.
    let pwm = Pwm::new_blocking(p.SCT0, unwrap!(pwm::Config::for_frequency(1_000)));
    let mut led_b = pwm.channel(p.PIO1_26, 0);
    let mut led_a = Output::new(p.PIO1_12, Level::Low);
    let max = led_b.max_duty();
    info!("pwm_leds: {} duty steps", max);

    // Brightness steps that look roughly even to the eye: in 1/1000 of full.
    const LEVELS: [u32; 8] = [0, 5, 15, 40, 100, 250, 500, 1000];

    loop {
        for red in [false, true] {
            // Switch colours with the LED off. "Off" means B at the same level as A: B low for blue (A low), B high
            // for red (A high). So the switch is two changes, B's duty (0 % <-> 100 %) and A's level, which must
            // happen together: if A changes while B still has the other colour's "off" level, the LED lights the
            // new colour at full brightness.
            //
            // The two don't take effect at the same time on their own. `set_duty` only writes the SCT's reload
            // register: the new duty starts with the next PWM period, up to a whole period (1 ms here) later. A GPIO
            // write takes effect at once. So: set the duty, wait for the period it starts in, then switch A.
            led_b.set_duty(if red { max } else { 0 });
            pwm.blocking_wait_for_period();
            led_a.set_level(if red { Level::High } else { Level::Low });

            // Breathe. Duty changes alone need no waiting: each one starts with the next period, so a period is
            // never cut short and there are no glitches. For red, the LED lights while B is low: invert the duty.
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
