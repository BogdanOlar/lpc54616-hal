//! Hardware abstraction layer for the NXP LPC54616 (Cortex-M4F, 180 MHz).
//!
//! Every driver has a blocking API, so the crate works without an async runtime. The `embassy` feature adds the
//! async APIs (and `embedded-hal-async` impls); a `time-driver-*` feature provides the `embassy-time` driver. The one
//! exception is the `usb` module, an `embassy-usb` driver that only exists with `embassy` (`embassy-usb` runs without an
//! executor too, under `embassy_futures::block_on`).
//!
//! Interrupts are bound by the application with [`bind_interrupts!`]: the HAL never defines an interrupt handler
//! itself (the time driver's, once there is one, is the only exception), so any vector can get a hand-written
//! handler instead.
//!
//! ```rust,ignore
//! let p = lpc54616_hal::init(Default::default());
//! ```
//!
//! ## Feature flags
#![doc = document_features::document_features!()]
#![no_std]
#![warn(missing_docs)]
#![warn(clippy::missing_safety_doc)]
#![cfg_attr(docsrs, feature(doc_cfg))]

// This mod MUST go first, so that the others see its macros.
pub(crate) mod fmt;

pub mod can;
pub mod clocks;
pub mod config;
pub mod eeprom;
pub mod gpio;
#[cfg(feature = "sram-all")]
mod sram;
#[cfg(feature = "embassy")]
pub mod usb;

#[cfg(feature = "_time-driver")]
mod time_driver;

// This mod MUST go last, so that it sees all the `impl_foo!` macros.
mod chip;

pub use chip::{Peripherals, interrupt, peripherals};
pub use config::Config;
pub use embassy_hal_internal::{Peri, PeripheralType};
/// The register-level API this HAL is built on, for whatever the drivers don't cover.
pub use lpc54616_pac as pac;

trait SealedMode {}

/// Driver mode: [`Blocking`] or [`Async`].
#[allow(private_bounds)]
pub trait Mode: SealedMode {}

/// Blocking mode: the driver polls the hardware, no interrupts.
pub struct Blocking;
/// Async mode: the driver's futures are woken by its interrupt handler (needs the `embassy` feature to construct).
pub struct Async;

impl SealedMode for Blocking {}
impl Mode for Blocking {}
impl SealedMode for Async {}
impl Mode for Async {}

/// Makes the link fail unless `lpc54616-boot.x` (the boot header with the vector checksum and ECRP = 0xFFFFFFFF) is
/// part of it: without the header, cortex-m-rt's vector table would sit at 0x0 with ECRP = 0, which may lock SWD.
#[cfg(feature = "rt")]
mod boot_header {
    unsafe extern "C" {
        /// Defined by `lpc54616-boot.x`.
        static __lpc54616_boot_header: u32;
    }

    struct Ref(#[allow(dead_code)] *const u32);
    // SAFETY: only an address, never dereferenced.
    unsafe impl Sync for Ref {}

    #[used]
    static REQUIRE_BOOT_HEADER: Ref = Ref(&raw const __lpc54616_boot_header);
}

/// Bind interrupts to their handlers.
///
/// Defines the interrupt handlers and a unit struct (`struct Irqs;`) that implements the [`Binding`]s, so drivers
/// can check at compile time that their interrupts are bound. Copied from embassy-nxp (originally embassy-rp).
///
/// ```rust,ignore
/// use lpc54616_hal::{bind_interrupts, can, peripherals};
///
/// bind_interrupts!(struct Irqs {
///     CAN0_IRQ0 => can::InterruptHandler<peripherals::CAN0>;
/// });
/// ```
///
/// [`Binding`]: crate::interrupt::typelevel::Binding
#[macro_export]
macro_rules! bind_interrupts {
    ($(#[$attr:meta])* $vis:vis struct $name:ident {
        $(
            $(#[cfg($cond_irq:meta)])?
            $irq:ident => $(
                $(#[cfg($cond_handler:meta)])?
                $handler:ty
            ),*;
        )*
    }) => {
        #[derive(Copy, Clone)]
        $(#[$attr])*
        $vis struct $name;

        $(
            #[allow(non_snake_case)]
            #[unsafe(no_mangle)]
            $(#[cfg($cond_irq)])?
            unsafe extern "C" fn $irq() {
                unsafe {
                    $(
                        $(#[cfg($cond_handler)])?
                        <$handler as $crate::interrupt::typelevel::Handler<$crate::interrupt::typelevel::$irq>>::on_interrupt();
                    )*
                }
            }

            $(#[cfg($cond_irq)])?
            $crate::bind_interrupts!(@inner
                $(
                    $(#[cfg($cond_handler)])?
                    unsafe impl $crate::interrupt::typelevel::Binding<$crate::interrupt::typelevel::$irq, $handler> for $name {}
                )*
            );
        )*
    };
    (@inner $($t:tt)*) => {
        $($t)*
    }
}

/// Initialize the HAL and return the peripheral singletons.
///
/// Call it once, at startup: a second call panics.
pub fn init(config: Config) -> Peripherals {
    // First, so that a second call panics before touching any hardware.
    let peripherals = Peripherals::take();

    clocks::init(&config.clocks);
    gpio::init();

    #[cfg(feature = "_time-driver")]
    time_driver::init();

    peripherals
}
