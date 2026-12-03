//! Configuration passed to [`crate::init`].

/// HAL configuration.
///
/// `Config::default()` leaves the chip as the boot ROM left it (main clock = FRO 12 MHz).
#[derive(Default)]
#[non_exhaustive]
pub struct Config {}
