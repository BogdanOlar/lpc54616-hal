//! Clock frequencies, as [`crate::init`] left them.
//!
//! `init` doesn't configure clocks yet, so these are the reset values (read on the board: MAINCLKSELA/B = 0, i.e.
//! main clock = FRO 12 MHz, AHBCLKDIV = 0, i.e. divide by 1).

use core::sync::atomic::{AtomicU32, Ordering};

/// FRO 12 MHz output frequency.
pub const FRO_12M_HZ: u32 = 12_000_000;

static AHB_CLK_HZ: AtomicU32 = AtomicU32::new(FRO_12M_HZ);

/// System (AHB) clock in Hz: the CPU, the AHB and synchronous APB peripherals (CTIMER0..2 among them).
pub fn ahb_clk() -> u32 {
    AHB_CLK_HZ.load(Ordering::Relaxed)
}
