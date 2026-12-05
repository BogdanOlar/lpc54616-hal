//! CAN FD (Bosch M_CAN 3.2.1, two instances).
//!
//! [`Can`] is the driver: blocking ([`Can::new_blocking`]) or async (`Can::new`, feature `embassy`), in the style
//! of embassy-stm32's FDCAN driver. It runs on the [`mcan`] crate, which does the M_CAN work (bit timing, message RAM
//! layout, filters, transmit queue, FIFOs); the driver adds the interrupt handler, the configuration `mcan` doesn't
//! cover (operating modes, non-ISO CAN FD, transmitter delay compensation, the global filter), error reporting and
//! bus-off recovery.
//!
//! ```rust,ignore
//! use lpc54616_hal::can::{self, BitTiming, Can, Config, DataPhase, Frame, MessageRam, StandardId};
//!
//! bind_interrupts!(struct Irqs {
//!     CAN0_IRQ0 => can::InterruptHandler<peripherals::CAN0>;
//! });
//!
//! let ram = cortex_m::singleton!(: MessageRam = MessageRam::new()).unwrap();
//! // 60 MHz CAN clock: 500 kbit/s = 6 x 20 tq, 2 Mbit/s data phase = 2 x 15 tq, both sampled at 80 %.
//! let mut config = Config::new(60_000_000, BitTiming::new(6, 15, 4, 4));
//! config.data_phase = Some(DataPhase {
//!     timing: BitTiming::new(2, 11, 3, 3),
//!     bit_rate_switching: true,
//!     tdc: None,
//! });
//! let mut can = Can::new(p.CAN0, p.PIO1_2, p.PIO1_3, Irqs, ram, config).unwrap();
//!
//! can.write(&Frame::new(StandardId::new(0x123).unwrap(), &[1, 2, 3]).unwrap()).await?;
//! let envelope = can.read().await;
//!
//! // Concurrent use: the parts borrow disjoint pieces of the driver.
//! let can::Parts { mut tx, mut rx, mut tx_events, mut properties } = can.split();
//! ```
//!
//! Errors are collected in one place, whoever sees them first (the interrupt handler or a status call):
//! [`Properties::take_errors`] / `wait_errors` report protocol errors, RX FIFO overruns, lost transmit events and bus
//! state changes; after bus-off the node stays off the bus until [`Properties::recover`].
//!
//! For direct use of `mcan`, [`Dependencies`] is the [`mcan::core::Dependencies`] implementation the driver itself
//! uses: the CAN clock (`CANnCLKDIV`), the clock gate and reset, the pins, and the message RAM base address (`MRBA`).
//! The `can_loopback` and `can_crosswire` examples use it that way.
//!
//! # CAN clock
//!
//! The M_CAN clock is the main clock divided by 1..=256 (`CANnCLKDIV`); [`Config::can_clock_hz`] (and
//! [`Dependencies::new`]) give the frequency, and panic unless it is a whole fraction of the main clock and at most
//! [`MAX_CAN_CLOCK_HZ`] (80 MHz). A [`BitTiming`] counts in its periods (prescaler and segments, as the registers
//! do); [`BitTiming::from_bitrate`] needs a clock the bit rate divides: 60 MHz (180 MHz / 3) works for 125 kbit/s
//! to 5 Mbit/s. The host clock `mcan` is given is the AHB clock.
//!
//! # Message RAM
//!
//! The message RAM is any SRAM ([`MessageRam`], i.e. `mcan`'s `SharedMemory`, typically a `static`). The M_CAN
//! addresses it with 16-bit offsets from `MRBA`, which [`Dependencies::new`] sets to the 64 KB block the memory starts
//! in: the memory must not cross a 64 KB boundary (0x2001_0000, 0x2002_0000), or `Can::new` fails with
//! [`ConfigError::MessageRamNotAddressable`] (`CanConfigurable::new` with `MemoryNotAddressableError`). A static in a
//! small program's `.bss` sits in SRAM0 (0x2000_0000..0x2001_0000); a firmware can also give it its own linker section.
//! Each instance has its own `MRBA`, so the two can use different blocks.
//!
//! # Interrupts
//!
//! Each instance has two interrupt lines (`CANn_IRQ0`, `CANn_IRQ1`). The async driver uses line 0 only, with
//! `InterruptHandler`; the blocking driver none. With `mcan` used directly, its
//! `InterruptConfiguration` routes the interrupt sources to them: bind them with
//! [`bind_interrupts!`](crate::bind_interrupts) to your own handler, or leave them disabled and poll.

#![macro_use]

use embassy_hal_internal::{Peri, PeripheralType};
pub use mcan;
use mcan::core::fugit::HertzU32;
use mcan::messageram::{Capacities, SharedMemory};

mod driver;
mod frame;

#[cfg(feature = "embassy")]
pub use driver::InterruptHandler;
pub(crate) use driver::State;
pub use driver::{
    BitTiming, BitTimingLimits, BusState, Can, CanRx, CanTx, CanTxEvents, Config, ConfigError, DATA_LIMITS,
    DATA_PRESCALER_MAX_TDC, DataPhase, DefaultCapacities, ErrorCounters, Errors, MessageRam, NOMINAL_LIMITS,
    OperatingMode, Parts, Properties, ProtocolError, ProtocolErrors, Tdc, TxOrder, TxOutcome, WriteError,
};
pub use frame::{Envelope, ExtendedId, Frame, Id, StandardId, TxEvent};
pub use mcan::filter::{Action, ExtFilter, Filter};

use crate::gpio::{AfConfig, AnyPin, Pin, SealedPin as _};
use crate::pac::iocon::vals::Func;
use crate::{clocks, pac};

/// Highest M_CAN clock this driver accepts. UM10912 and the data sheet give no limit; NXP's SDK and the Zephyr board
/// code stay at or below 80 MHz (CiA 1301 recommends 20, 40 or 80 MHz for CAN FD).
pub const MAX_CAN_CLOCK_HZ: u32 = 80_000_000;

/// What `mcan` needs from the chip, for one CAN instance: its clocks, pins and message RAM base, held for as long as
/// `mcan` uses the instance. Dropping it puts the instance back in reset, stops its clocks and releases the pins.
pub struct Dependencies<'d, T: Instance> {
    _instance: Peri<'d, T>,
    tx: Peri<'d, AnyPin>,
    rx: Peri<'d, AnyPin>,
    mrba: u32,
    /// What `can_clock` tells `mcan`: the M_CAN clock, or the driver's timing clock (see `set_timing_clock`).
    can_clock_hz: u32,
}

impl<'d, T: Instance> Dependencies<'d, T> {
    /// Clocks and resets the instance, with an M_CAN clock of `can_clock_hz`, gives it the pins `tx` and `rx`, and sets
    /// its message RAM base to the 64 KB block `memory` starts in (see the module docs). Pass the same `memory` to
    /// `mcan::bus::CanConfigurable::new` next.
    ///
    /// Panics if `can_clock_hz` isn't the main clock divided by 1..=256, or is above [`MAX_CAN_CLOCK_HZ`].
    pub fn new<C: Capacities>(
        instance: Peri<'d, T>,
        tx: Peri<'d, impl TxPin<T>>,
        rx: Peri<'d, impl RxPin<T>>,
        can_clock_hz: u32,
        memory: &SharedMemory<C>,
    ) -> Self {
        let main = clocks::main_clk();
        assert!(
            can_clock_hz > 0 && can_clock_hz <= MAX_CAN_CLOCK_HZ && main.is_multiple_of(can_clock_hz),
            "CAN clock must divide the main clock and be <= 80 MHz"
        );
        let div = main / can_clock_hz;
        assert!((1..=256).contains(&div), "CAN clock divider out of range");

        T::set_clock_divider(div);
        T::enable_and_reset();

        let tx_func = tx.func();
        let rx_func = rx.func();
        let tx: Peri<'d, AnyPin> = tx.into();
        let rx: Peri<'d, AnyPin> = rx.into();
        tx.set_as_af(tx_func, AfConfig::DEFAULT);
        rx.set_as_af(rx_func, AfConfig::DEFAULT);

        // MRBA holds address bits 31:16; the M_CAN adds its 16-bit offsets, which `mcan` takes from the low half of
        // each section's address.
        let mrba = memory as *const _ as u32 & 0xFFFF_0000;
        T::regs().mrba().write(|w| w.set_ba((mrba >> 16) as u16));

        Self {
            _instance: instance,
            tx,
            rx,
            mrba,
            can_clock_hz,
        }
    }

    /// For the driver, which gives bit timings as prescalers: `mcan` takes a bit rate and divides its `can_clock` by
    /// it, and uses `can_clock` for nothing else. The driver reports a clock that comes out exactly to its prescalers
    /// (`driver::timing_clock`); the M_CAN's real clock stays what `new` set in `CANnCLKDIV`.
    pub(crate) fn set_timing_clock(&mut self, hz: u32) {
        self.can_clock_hz = hz;
    }
}

impl<T: Instance> Drop for Dependencies<'_, T> {
    fn drop(&mut self) {
        T::disable();
        self.tx.set_as_disconnected();
        self.rx.set_as_disconnected();
    }
}

// SAFETY: `Dependencies` owns the instance singleton (so it is the only one for `T`, and nothing else in the HAL
// touches the instance), and the pins. MRBA is written once, in `new`; the clocks don't change after `init`; the pins
// stay in their CAN function until the drop.
unsafe impl<T: Instance> mcan::core::Dependencies<T> for Dependencies<'_, T> {
    fn eligible_message_ram_start(&self) -> *const () {
        self.mrba as *const ()
    }

    fn host_clock(&self) -> HertzU32 {
        HertzU32::from_raw(clocks::ahb_clk())
    }

    fn can_clock(&self) -> HertzU32 {
        HertzU32::from_raw(self.can_clock_hz)
    }
}

pub(crate) trait SealedInstance {
    /// Instance number, 0 or 1.
    const N: usize;

    fn regs() -> pac::can::Can;

    /// State shared with the async driver's interrupt handler.
    fn state() -> &'static State;

    /// Sets `CANnCLKDIV` to divide by `div` (1..=256) and starts it.
    fn set_clock_divider(div: u32) {
        let reg = match Self::N {
            0 => pac::SYSCON.can0clkdiv(),
            _ => pac::SYSCON.can1clkdiv(),
        };
        // One write with HALT = 0, as the SDK's CLOCK_SetClkDiv(…, reset = false) that Zephyr's board code uses on
        // this chip. REQFLAG stays set until the divider has switched.
        reg.write(|w| w.set_div((div - 1) as u8));
        while reg.read().reqflag() {}
    }

    /// Clock gate on, then a reset pulse (which also clears MRBA).
    fn enable_and_reset() {
        let n = Self::N;
        pac::SYSCON.ahbclkctrlset1().write(|w| match n {
            0 => w.set_mcan0(true),
            _ => w.set_mcan1(true),
        });
        pac::SYSCON.presetctrlset1().write(|w| match n {
            0 => w.set_mcan0_rst(true),
            _ => w.set_mcan1_rst(true),
        });
        pac::SYSCON.presetctrlclr1().write(|w| match n {
            0 => w.set_mcan0_rst(true),
            _ => w.set_mcan1_rst(true),
        });
    }

    /// Stops the M_CAN, then: reset asserted, clock gate off, divider halted.
    ///
    /// The M_CAN is an AHB master (it reads and writes the message RAM itself), so it is stopped the way the Bosch
    /// M_CAN manual describes before its clocks go off (3.1.8): CCCR.INIT first (stops CAN traffic at once, 3.1.1),
    /// then a clock stop request (CCCR.CSR), whose acknowledge (CSA) means it is ready. CSA waits for pending
    /// transmissions, which INIT stopped, so the wait is bounded.
    fn disable() {
        let n = Self::N;
        let cccr = Self::regs().cccr();
        cccr.modify(|w| w.set_init(true));
        while !cccr.read().init() {}
        cccr.modify(|w| w.set_csr(true));
        for _ in 0..100_000 {
            if cccr.read().csa() {
                break;
            }
        }
        pac::SYSCON.presetctrlset1().write(|w| match n {
            0 => w.set_mcan0_rst(true),
            _ => w.set_mcan1_rst(true),
        });
        pac::SYSCON.ahbclkctrlclr1().write(|w| match n {
            0 => w.set_mcan0(true),
            _ => w.set_mcan1(true),
        });
        let reg = match n {
            0 => pac::SYSCON.can0clkdiv(),
            _ => pac::SYSCON.can1clkdiv(),
        };
        reg.write(|w| w.set_halt(true));
    }
}

/// A CAN instance (`CAN0`, `CAN1`).
#[allow(private_bounds)]
pub trait Instance: SealedInstance + PeripheralType + mcan::core::CanId + 'static {
    /// Interrupt line 0.
    type Interrupt0: crate::interrupt::typelevel::Interrupt;
    /// Interrupt line 1.
    type Interrupt1: crate::interrupt::typelevel::Interrupt;
}

pub(crate) trait SealedTxPin<T: Instance>: Pin {
    fn func(&self) -> Func;
}

pub(crate) trait SealedRxPin<T: Instance>: Pin {
    fn func(&self) -> Func;
}

/// A pin that can be instance `T`'s transmit output (`CANn_TD`).
#[allow(private_bounds)]
pub trait TxPin<T: Instance>: SealedTxPin<T> {}

/// A pin that can be instance `T`'s receive input (`CANn_RD`).
#[allow(private_bounds)]
pub trait RxPin<T: Instance>: SealedRxPin<T> {}

/// `impl_can!(CAN0, 0, CAN0_IRQ0, CAN0_IRQ1)`, invoked from `chip.rs`.
macro_rules! impl_can {
    ($inst:ident, $n:expr, $irq0:ident, $irq1:ident) => {
        impl crate::can::SealedInstance for crate::peripherals::$inst {
            const N: usize = $n;

            #[inline(always)]
            fn regs() -> crate::pac::can::Can {
                crate::pac::$inst
            }

            fn state() -> &'static crate::can::State {
                static STATE: crate::can::State = crate::can::State::new();
                &STATE
            }
        }

        impl crate::can::Instance for crate::peripherals::$inst {
            type Interrupt0 = crate::interrupt::typelevel::$irq0;
            type Interrupt1 = crate::interrupt::typelevel::$irq1;
        }

        // SAFETY: the instance's register block.
        unsafe impl crate::can::mcan::core::CanId for crate::peripherals::$inst {
            const ADDRESS: *const () = crate::pac::$inst.as_ptr() as *const ();
        }
    };
}

/// `impl_can_pin!(PIO1_2, CAN0, Tx, Alt1)`, invoked from `chip.rs`.
macro_rules! impl_can_pin {
    ($pin:ident, $inst:ident, Tx, $func:ident) => {
        impl crate::can::SealedTxPin<crate::peripherals::$inst> for crate::peripherals::$pin {
            #[inline(always)]
            fn func(&self) -> crate::pac::iocon::vals::Func {
                crate::pac::iocon::vals::Func::$func
            }
        }
        impl crate::can::TxPin<crate::peripherals::$inst> for crate::peripherals::$pin {}
    };
    ($pin:ident, $inst:ident, Rx, $func:ident) => {
        impl crate::can::SealedRxPin<crate::peripherals::$inst> for crate::peripherals::$pin {
            #[inline(always)]
            fn func(&self) -> crate::pac::iocon::vals::Func {
                crate::pac::iocon::vals::Func::$func
            }
        }
        impl crate::can::RxPin<crate::peripherals::$inst> for crate::peripherals::$pin {}
    };
}
