//! Configuration passed to [`crate::init`].

use crate::clocks::ClockConfig;

/// HAL configuration.
///
/// `Config::default()` leaves the chip as the boot ROM left it (main clock = FRO 12 MHz).
#[derive(Default)]
#[non_exhaustive]
pub struct Config {
    /// Clocks: main clock, PLL, AHB divider (with the core voltages and flash wait states they need).
    pub clocks: ClockConfig,
}
