//! Shared by the examples (included with `mod common;`).

#![allow(dead_code)]

use lpc54616_hal::gpio::{Level, Output};

/// The PWR LED (red). Each of the board's four LEDs is a red and a blue LED in anti-parallel between two GPIOs (PWR:
/// PIO1_12 and PIO1_26), so PIO1_12 high with PIO1_26 low lights PWR red. The other LED lines (and PIO1_5/6, not
/// LEDs) are driven low and kept so: the other LEDs stay off.
pub struct PwrLed {
    led: Output<'static>,
    _aux: [Output<'static>; 9],
}

impl PwrLed {
    /// Toggle the LED.
    pub fn toggle(&mut self) {
        self.led.toggle();
    }
}

/// `pwr_led!(p)`: a [`PwrLed`] (off) from PIO1_12 and the lines held low, PIO1_22, PIO1_24, PIO0_8, PIO0_7, PIO1_5,
/// PIO1_6, PIO1_23, PIO1_26, PIO1_29, taken from the `Peripherals` `p`.
#[macro_export]
macro_rules! pwr_led {
    ($p:ident) => {
        $crate::common::new_pwr_led(
            $p.PIO1_12.into(),
            [
                $p.PIO1_22.into(),
                $p.PIO1_24.into(),
                $p.PIO0_8.into(),
                $p.PIO0_7.into(),
                $p.PIO1_5.into(),
                $p.PIO1_6.into(),
                $p.PIO1_23.into(),
                $p.PIO1_26.into(),
                $p.PIO1_29.into(),
            ],
        )
    };
}

pub fn new_pwr_led(
    led: lpc54616_hal::Peri<'static, lpc54616_hal::gpio::AnyPin>,
    aux: [lpc54616_hal::Peri<'static, lpc54616_hal::gpio::AnyPin>; 9],
) -> PwrLed {
    let _aux = aux.map(|pin| Output::new(pin, Level::Low));
    PwrLed {
        led: Output::new(led, Level::Low),
        _aux,
    }
}
