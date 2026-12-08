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
//! [`Driver::new`] powers the PHY (VD5), routes the port to the device controller (`USBHSH` PORTMODE.DEV_ENABLE:
//! that's why it takes the `USBHSH` singleton), sets up USB1's **48 MHz** clock and clocks the controller and its
//! RAM. With [`ClockSelect::Auto`] (the default; [`Config::clock_source`] can force either source), the 48 MHz
//! comes from, in this order of preference ([`check_clocks`] tells which):
//! 1. the **USB PLL** from `clk_in`, when it can make exactly 48 MHz from it: 12 MHz (N = 4, M = 64, P = 2, the
//!    SDK's setting and the one tested on an LPC54616J512BD100), 16, 24, 8 or 19.2 MHz for example, not 10, 20 or 25 MHz
//!    (only a 192 MHz CCO works, and N is at most 4);
//! 2. else the **system PLL** output divided down, when it is a multiple of 48 MHz and runs from `clk_in`: in
//!    practice **144 MHz** (/ 3), since 96 MHz needs a post-divider the system PLL avoids (erratum PLL.1, see
//!    [`ClockConfig::validate`](crate::clocks::ClockConfig::validate)). Not tested on hardware (the 12 MHz crystal
//!    it was tested with takes the first path).
//!
//! The FRO can't clock USB1 (UM10912 39.4.5; the 12 MHz FRO isn't precise enough), so [`crate::init`] must have
//! started `clk_in` ([`ClkIn`](crate::clocks::ClkIn), i.e. the system PLL runs from it), and the system clock must
//! be at least **90 MHz** (data sheet: minimum CPU clock for high speed; UM10912 says 60 MHz). `Driver::new` panics
//! otherwise; check a configuration at compile time with
//! `const _: () = assert!(usb::check_clocks(&CLOCKS, usb::ClockSelect::Auto).is_ok());`.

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
//! - **USB.15** (the first byte of an IN is zeroed after an OUT of 4 + 16·N bytes; 4 + 8·N seen on an LPC54616J512BD100):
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
//! reports power once, at start, as for a bus-powered device).

#![macro_use]

mod driver;
mod pll;
mod ram;

use embassy_hal_internal::PeripheralType;

pub(crate) use driver::State;
pub use driver::{Bus, ControlPipe, Driver, Endpoint, In, InterruptHandler, Out};

use crate::interrupt::typelevel::Interrupt;
use crate::{clocks, pac};

/// USB1 clock frequency (the PHY's reference, UM10912 39.4.5).
pub const USB_CLOCK_HZ: u32 = pll::USB_CLK_HZ;

/// Lowest system clock for high-speed operation (data sheet table 9).
pub const MIN_SYSTEM_CLOCK_HZ: u32 = 90_000_000;

/// Which 48 MHz source [`Driver::new`] may use ([`Config::clock_source`]).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ClockSelect {
    /// The USB PLL if it can make 48 MHz from `clk_in`, else the system PLL.
    #[default]
    Auto,
    /// Only the USB PLL (the system PLL's frequency then doesn't matter to USB).
    UsbPll,
    /// Only the system PLL output, divided down: it must be a multiple of 48 MHz, i.e. 144 MHz (96 MHz isn't
    /// reachable, see the module docs). Leaves the USB PLL powered down.
    SystemPll,
}

/// Where [`Driver::new`] takes USB1's 48 MHz clock from, as [`check_clocks`] decides.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ClockSource {
    /// The USB PLL, from `clk_in`.
    UsbPll,
    /// The system PLL output (from `clk_in`) divided by `div`.
    SystemPll {
        /// USB1CLKDIV divider: 3 (144 MHz), or 2 (96 MHz, not reachable today).
        div: u16,
    },
}

/// Why a clock configuration can't run USB1.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ClockError {
    /// The clock configuration itself is invalid.
    Clocks(clocks::ClockError),
    /// The system clock is below [`MIN_SYSTEM_CLOCK_HZ`].
    SystemClockTooLow,
    /// `clk_in` isn't running: the main clock is the FRO, or the system PLL runs from it. USB1 needs a crystal or
    /// an external clock.
    NoClkIn,
    /// [`ClockSelect::UsbPll`]: the USB PLL can't make exactly 48 MHz from `clk_in` (10, 20 or 25 MHz, for
    /// example).
    UsbPllNo48MHz,
    /// [`ClockSelect::SystemPll`]: the system PLL output isn't a multiple of 48 MHz (144 MHz).
    SystemPllNot48MHzMultiple,
    /// [`ClockSelect::Auto`]: neither of the above works. Run the system PLL at 144 MHz, or use another
    /// crystal.
    No48MHz,
}

/// Checks that `config` can run USB1 with `select` ([`Config::clock_source`]) and tells where its 48 MHz would come
/// from (see the module docs). A `const fn`:
/// `const _: () = assert!(usb::check_clocks(&CLOCKS, usb::ClockSelect::Auto).is_ok());`.
pub const fn check_clocks(config: &clocks::ClockConfig, select: ClockSelect) -> Result<ClockSource, ClockError> {
    match config.validate() {
        Ok(freqs) => clock_source(&freqs, select),
        Err(e) => Err(ClockError::Clocks(e)),
    }
}

/// [`check_clocks`] on the frequencies `init` set up.
const fn clock_source(freqs: &clocks::Frequencies, select: ClockSelect) -> Result<ClockSource, ClockError> {
    if freqs.ahb_clk < MIN_SYSTEM_CLOCK_HZ {
        return Err(ClockError::SystemClockTooLow);
    }
    // `init` only starts clk_in for the system PLL, so clk_in != 0 also means the system PLL runs from it.
    if freqs.clk_in == 0 {
        return Err(ClockError::NoClkIn);
    }
    let usb_pll = pll::find(freqs.clk_in).is_some();
    // sys_pll <= 180 MHz, so div <= 3 (and 1 = 48 MHz is below the 90 MHz minimum).
    let system_pll = if freqs.sys_pll != 0 && freqs.sys_pll.is_multiple_of(USB_CLOCK_HZ) {
        Some(ClockSource::SystemPll {
            div: (freqs.sys_pll / USB_CLOCK_HZ) as u16,
        })
    } else {
        None
    };
    match select {
        ClockSelect::UsbPll if usb_pll => Ok(ClockSource::UsbPll),
        ClockSelect::UsbPll => Err(ClockError::UsbPllNo48MHz),
        ClockSelect::SystemPll => match system_pll {
            Some(s) => Ok(s),
            None => Err(ClockError::SystemPllNot48MHzMultiple),
        },
        ClockSelect::Auto if usb_pll => Ok(ClockSource::UsbPll),
        ClockSelect::Auto => match system_pll {
            Some(s) => Ok(s),
            None => Err(ClockError::No48MHz),
        },
    }
}

// The selection rules, checked at compile time.
const _: () = {
    use ClockSelect::*;
    use clocks::{ClkIn, ClockConfig, PllSource};
    const fn check(xtal: u32, sys_pll: u32, select: ClockSelect) -> Result<ClockSource, ClockError> {
        check_clocks(
            &ClockConfig::pll(PllSource::ClkIn(ClkIn::Crystal(xtal)), sys_pll),
            select,
        )
    }
    const fn is(r: Result<ClockSource, ClockError>, want: Result<ClockSource, ClockError>) -> bool {
        match (r, want) {
            (Ok(ClockSource::UsbPll), Ok(ClockSource::UsbPll)) => true,
            (Ok(ClockSource::SystemPll { div: a }), Ok(ClockSource::SystemPll { div: b })) => a == b,
            (Err(ClockError::UsbPllNo48MHz), Err(ClockError::UsbPllNo48MHz))
            | (Err(ClockError::SystemPllNot48MHzMultiple), Err(ClockError::SystemPllNot48MHzMultiple))
            | (Err(ClockError::No48MHz), Err(ClockError::No48MHz))
            | (Err(ClockError::NoClkIn), Err(ClockError::NoClkIn))
            | (Err(ClockError::SystemClockTooLow), Err(ClockError::SystemClockTooLow))
            | (
                Err(ClockError::Clocks(clocks::ClockError::PllNoExactSetting)),
                Err(ClockError::Clocks(clocks::ClockError::PllNoExactSetting)),
            ) => true,
            _ => false,
        }
    }
    const MHZ: u32 = 1_000_000;
    // The board: 12 MHz crystal, 180 MHz.
    core::assert!(is(check(12 * MHZ, 180 * MHZ, Auto), Ok(ClockSource::UsbPll)));
    core::assert!(is(check(12 * MHZ, 180 * MHZ, UsbPll), Ok(ClockSource::UsbPll)));
    core::assert!(is(
        check(12 * MHZ, 180 * MHZ, SystemPll),
        Err(ClockError::SystemPllNot48MHzMultiple)
    ));
    core::assert!(is(
        check(12 * MHZ, 144 * MHZ, SystemPll),
        Ok(ClockSource::SystemPll { div: 3 })
    ));
    // 25 MHz: no USB PLL setting.
    core::assert!(is(
        check(25 * MHZ, 144 * MHZ, Auto),
        Ok(ClockSource::SystemPll { div: 3 })
    ));
    // 96 MHz needs post-divider P = 2, which the system PLL avoids (erratum PLL.1): not a valid clock config.
    core::assert!(is(
        check(25 * MHZ, 96 * MHZ, Auto),
        Err(ClockError::Clocks(clocks::ClockError::PllNoExactSetting))
    ));
    core::assert!(is(check(25 * MHZ, 144 * MHZ, UsbPll), Err(ClockError::UsbPllNo48MHz)));
    core::assert!(is(check(25 * MHZ, 180 * MHZ, Auto), Err(ClockError::No48MHz)));
    core::assert!(is(check(25 * MHZ, 48 * MHZ, Auto), Err(ClockError::SystemClockTooLow)));
    core::assert!(is(
        check_clocks(&ClockConfig::pll(PllSource::Fro12M, 144 * MHZ), Auto),
        Err(ClockError::NoClkIn)
    ));
};

/// Driver configuration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub struct Config {
    /// Erratum USB.15 handling.
    pub usb15: Usb15Workaround,
    /// Where the 48 MHz USB1 clock comes from (default [`ClockSelect::Auto`]).
    pub clock_source: ClockSelect,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            usb15: Usb15Workaround::HoldAndSkip,
            clock_source: ClockSelect::Auto,
        }
    }
}

/// How the driver deals with erratum USB.15: after an OUT transfer of 4 + 16·N bytes (4 + 8·N seen on an
/// LPC54616J512BD100), the first byte of the next IN transfer the controller sends, on any endpoint, is zeroed. The erratum's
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

/// Powers and clocks USB1: the SDK's `CLOCK_EnableUsbhs0DeviceClock(kCLOCK_UsbSrcUsbPll, 0)` and the power-up steps
/// before it, written out with the PAC.
fn power_up(select: ClockSelect) {
    let sys = pac::SYSCON;
    let power = pac::POWER;

    let source = match clock_source(&clocks::frequencies(), select) {
        Ok(source) => source,
        Err(e) => panic!("USB1 can't run with these clocks: {:?}", e),
    };
    debug!("usb: 48 MHz from {:?}", source);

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

    let (sel, div) = match source {
        ClockSource::UsbPll => {
            start_usb_pll();
            (pac::syscon::vals::Usb1clksel::UsbPllOutput, 1)
        }
        ClockSource::SystemPll { div } => (pac::syscon::vals::Usb1clksel::SystemPllOutput, div),
    };

    // USB1 clock = source / div. Source first: the divider only completes a change (REQFLAG back to 0) with an input
    // clock, and USB1CLKSEL is "none" out of reset (board, 4 Dec 2026: REQFLAG stuck at 1 the other way round).
    sys.usb1clksel().write(|w| w.set_sel(sel));
    sys.usb1clkdiv().write(|w| w.set_div((div - 1) as u8));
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

/// USB PLL at 48 MHz from clk_in (SDK `CLOCK_SetUsbPLLFreq`, non-integer mode; its input is always clk_in).
/// Powered down while it changes. [`clock_source`] has checked that a setting exists.
fn start_usb_pll() {
    let sys = pac::SYSCON;
    let Some(s) = pll::find(clocks::clk_in()) else {
        unreachable!()
    };
    sys.pdruncfgset1().write(|w| w.set_pden_usb1_pll(true));
    sys.usbpllctrl().write(|w| {
        w.set_msel(s.msel());
        w.set_psel(s.psel());
        w.set_nsel(s.nsel());
    });
    sys.pdruncfgclr1().write(|w| w.set_pden_usb1_pll(true));
    delay_us(72);
    while !sys.usbpllstat().read().lock() {}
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
