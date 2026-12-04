//! USB device: the high-speed controller USB1 (NXP IP3511 with on-chip HS PHY), as an [`embassy_usb_driver`]
//! driver for `embassy-usb`.
//!
//! Async only (feature `embassy`): `embassy-usb` needs no executor, so a program without one can run the device
//! and its classes with `embassy_futures::block_on(join(...))`.
//!
//! ```rust,ignore
//! use lpc54616_hal::{bind_interrupts, peripherals, usb};
//!
//! bind_interrupts!(struct Irqs {
//!     USB1 => usb::InterruptHandler<peripherals::USB1>;
//! });
//!
//! // The clocks must run from the 12 MHz crystal at >= 90 MHz (see "Clocks").
//! let driver = usb::Driver::new(p.USB1, p.USBHSH, Irqs, usb::Config::default());
//! let mut builder = embassy_usb::Builder::new(driver, config, &mut config_desc, &mut bos_desc, &mut [], &mut ctrl_buf);
//! ```
//!
//! # Clocks
//!
//! [`Driver::new`] powers the PHY (VD5), starts the USB PLL at 48 MHz from the crystal (M = 64, N = 4, P = 2, as the
//! SDK and Zephyr do), routes the port to the device controller (`USBHSH` PORTMODE.DEV_ENABLE: that's why it takes
//! the `USBHSH` singleton) and clocks the controller and its RAM. It panics unless [`crate::init`] started a
//! **12 MHz crystal** ([`ClkIn::Crystal`](crate::clocks::ClkIn::Crystal), i.e. the system PLL runs from it) and the
//! system clock is at least **90 MHz** (data sheet: minimum CPU clock for high speed; UM10912 says 60 MHz). The FRO
//! can't clock USB1.
//!
//! # Endpoints and memory
//!
//! Five endpoint pairs besides EP0 (logical 1..=5, each with an OUT and an IN), bulk or interrupt, max packet size up
//! to 512 bytes; isochronous isn't supported. The endpoint list and buffers live in the 8 KB USB RAM at `0x4010_0000`,
//! which the driver owns (it zeroes it): keep it out of `memory.x`. Every packet is copied between the caller's buffer
//! and the USB RAM, since the controller can't reach the main SRAM. One buffer per endpoint (no double buffering):
//! an OUT endpoint only accepts a packet while a `read` waits for it (the host gets NAKs otherwise), which gives
//! natural backpressure.
//!
//! # Errata (ES_LPC546XX)
//!
//! - **USB.1/USB.2** (NBytes miscounted): OUT buffers are always armed with the max packet size and the received
//!   length is taken as armed − remaining; for IN, NBytes after the transfer is ignored. As in the SDK.
//! - **USB.15** (the first byte of an IN is zeroed after an OUT of 4 + 16·N bytes; 4 + 8·N on the Waveshare board):
//!   see [`Usb15Workaround`].
//! - **USB.3/USB.4** (L2 remote wake-up makes the host see a disconnect): remote wake-up is unsupported.
//! - **USB.13** (interrupt endpoints reset their toggle to DATA1): interrupt IN endpoints are run as generic (bulk)
//!   endpoints in the controller, which behaves the same on the wire up to 512 bytes and resets the toggle right.
//!   Interrupt OUT endpoints are periodic and keep the bug: the first packet after a configuration or a halt clear
//!   may be dropped as a duplicate.
//! - **USB.6** (HS chirp detection may fail, so the link comes up at full speed): not handled. The driver logs the
//!   speed after each bus reset; with full-speed links, bulk endpoints of 512 bytes are invalid.
//!
//! Not supported: remote wake-up, LPM (L1), double buffering, isochronous endpoints, VBUS detection (the driver
//! reports power once, at start: the board is bus-powered).

#![macro_use]

mod driver;
mod ram;

use embassy_hal_internal::PeripheralType;

pub(crate) use driver::State;
pub use driver::{Bus, ControlPipe, Driver, Endpoint, In, InterruptHandler, Out};

use crate::interrupt::typelevel::Interrupt;
use crate::{clocks, pac};

/// The crystal frequency the USB PLL settings are made for.
pub const CRYSTAL_HZ: u32 = 12_000_000;

/// Lowest system clock for high-speed operation (data sheet table 9).
pub const MIN_SYSTEM_CLOCK_HZ: u32 = 90_000_000;

/// Driver configuration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub struct Config {
    /// Erratum USB.15 handling.
    pub usb15: Usb15Workaround,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            usb15: Usb15Workaround::HoldAndSkip,
        }
    }
}

/// How the driver deals with erratum USB.15: after an OUT transfer of 4 + 16·N bytes (4 + 8·N on the Waveshare
/// board), the first byte of the next IN transfer the controller sends, on any endpoint, is zeroed. The erratum's
/// workaround is a NAKed IN in between.
///
/// The driver triggers on any OUT packet of 4 + 8·N bytes (EP0 data stages included).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Usb15Workaround {
    /// Nothing: for tests that show the bug.
    Off,
    /// After such an OUT, no IN endpoint is armed with data until the controller has NAKed an IN token (the driver
    /// turns interrupt-on-NAK on for IN endpoints until then). An IN that was already armed when the OUT arrived
    /// isn't protected.
    Hold,
    /// [`Hold`](Self::Hold), and the interrupt handler also takes back (EPSKIP) the IN endpoints that were already
    /// armed with data, re-arming them after the NAK. This races the host: an IN token right after the OUT can come
    /// before the handler. [`usb15_stats`] counts how often the skip was too late.
    HoldAndSkip,
}

/// USB.15 counters, from [`usb15_stats`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Usb15Stats {
    /// OUT packets of 4 + 8·N bytes (holds started).
    pub holds: u32,
    /// Armed IN endpoints taken back in time (`HoldAndSkip`).
    pub skips: u32,
    /// Armed IN endpoints whose packet went out before the skip (possibly corrupted).
    pub skips_too_late: u32,
}

/// The USB.15 counters of instance `T` since start.
pub fn usb15_stats<T: Instance>() -> Usb15Stats {
    T::state().usb15_stats()
}

pub(crate) trait SealedInstance {
    fn regs() -> pac::usbhsd::Usbhsd;
    fn state() -> &'static State;
}

/// A USB device controller instance (`USB1`).
#[allow(private_bounds)]
pub trait Instance: SealedInstance + PeripheralType + 'static {
    /// The controller's interrupt.
    type Interrupt: Interrupt;
    /// The host controller that shares the port (its PORTMODE routes the port to the device controller).
    type Host: PeripheralType;
}

/// Waits about `us` microseconds at the current system clock.
fn delay_us(us: u32) {
    cortex_m::asm::delay(us * (clocks::ahb_clk() / 1_000_000));
}

/// Powers and clocks USB1: Zephyr's board code for this board, which calls the SDK's
/// `CLOCK_EnableUsbhs0DeviceClock(kCLOCK_UsbSrcUsbPll, 0)`, written out with the PAC.
fn power_up() {
    let sys = pac::SYSCON;
    let power = pac::POWER;

    assert!(
        clocks::clk_in() == CRYSTAL_HZ,
        "USB1 needs the 12 MHz crystal running (clocks from ClkIn::Crystal(12_000_000))"
    );
    assert!(
        clocks::ahb_clk() >= MIN_SYSTEM_CLOCK_HZ,
        "USB1 high speed needs a system clock of at least 90 MHz"
    );

    // Supplies: VD3 (PLLs; on already when the system PLL runs), VD5 (USB PHYs, SDK `POWER_SetUsbPhy`).
    sys.pdruncfgclr0().write(|w| w.set_pden_vd3(true));
    while !power.mreg_vdok().read().vd_ok_load(2) {}
    sys.pdruncfgclr0().write(|w| w.set_pden_vd5(true));
    while !power.mreg_vdok().read().vd_ok_load(4) {}

    // USB RAM powered (it is out of reset).
    sys.pdruncfgclr0().write(|w| w.set_pden_usb_ram(true));
    while !power.pwrswack().read().usb_ram() {}

    // PHY on, port routed to the device controller (through the host controller's PORTMODE, with its clock on only
    // for that).
    sys.pdruncfgclr1().write(|w| w.set_pden_usb1_phy(true));
    sys.ahbclkctrlset2().write(|w| w.set_usb1h(true));
    pac::USBHSH.portmode().modify(|w| w.set_dev_enable(true));
    sys.ahbclkctrlclr2().write(|w| w.set_usb1h(true));

    // SDK order from here: device clock off, 50 us, USB PLL, divider and source, 50 us, clocks on.
    sys.ahbclkctrlclr2().write(|w| w.set_usb1d(true));
    delay_us(50);

    // USB PLL: 12 MHz / N 4 * M 64 = 192 MHz CCO, / (2 * P 2) = 48 MHz (non-integer mode, SDK `CLOCK_SetUsbPLLFreq`
    // with {msel 0x3F, psel 1, nsel 3}). Its input is clk_in. Powered down while it changes.
    sys.pdruncfgset1().write(|w| w.set_pden_usb1_pll(true));
    sys.usbpllctrl().write(|w| {
        w.set_msel(63);
        w.set_psel(1);
        w.set_nsel(3);
    });
    sys.pdruncfgclr1().write(|w| w.set_pden_usb1_pll(true));
    delay_us(72);
    while !sys.usbpllstat().read().lock() {}

    // USB1 clock = USB PLL / 1. Source first: the divider only completes a change (REQFLAG back to 0) with an input
    // clock, and USB1CLKSEL is "none" out of reset (board, 4 Dec 2026: REQFLAG stuck at 1 the other way round).
    sys.usb1clksel()
        .write(|w| w.set_sel(pac::syscon::vals::Usb1clksel::UsbPllOutput));
    sys.usb1clkdiv().write(|w| w.set_div(0));
    while sys.usb1clkdiv().read().reqflag() {}
    delay_us(50);

    sys.ahbclkctrlset2().write(|w| {
        w.set_usb1d(true);
        w.set_usb1ram(true);
    });
    // A clean controller (also after a previous driver).
    sys.presetctrlset2().write(|w| w.set_usb1d_rst(true));
    sys.presetctrlclr2().write(|w| w.set_usb1d_rst(true));

    ram::zero();
}

/// `impl_usb!(USB1, USBHSD, USBHSH, USB1)`, invoked from `chip.rs`.
macro_rules! impl_usb {
    ($inst:ident, $regs:ident, $host:ident, $irq:ident) => {
        impl crate::usb::SealedInstance for crate::peripherals::$inst {
            #[inline(always)]
            fn regs() -> crate::pac::usbhsd::Usbhsd {
                crate::pac::$regs
            }

            fn state() -> &'static crate::usb::State {
                static STATE: crate::usb::State = crate::usb::State::new();
                &STATE
            }
        }

        impl crate::usb::Instance for crate::peripherals::$inst {
            type Interrupt = crate::interrupt::typelevel::$irq;
            type Host = crate::peripherals::$host;
        }
    };
}
