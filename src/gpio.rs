//! General-purpose input/output.
//!
//! Embassy-style runtime drivers: [`Output`], [`OutputOpenDrain`], [`Input`] and [`Flex`] (any of these, switchable at
//! runtime), all taking a pin singleton or an [`AnyPin`]:
//!
//! ```rust,ignore
//! let p = lpc54616_hal::init(Default::default());
//! let mut led = Output::new(p.PIO1_12, Level::Low);
//! let button = Input::new(p.PIO0_4, Pull::Up);
//! led.set_level(button.get_level());
//! ```
//!
//! A pin is a flat index n = port * 32 + pin, as in the PAC (`IOCON.pin(n)`, `GPIO.b(n)`). Which pins exist depends
//! on the package (the chip feature, data sheet table 4): ports 0 and 1 on the 100-pin packages (64 pins), plus ports
//! 2 and 3 and PIO4_0..16 on the TFBGA180 (145), plus PIO4_17..31 and PIO5_0..10 on the LQFP208 (171).
//!
//! # Pin kinds (UM10912 10.5 calls them types D, A and I)
//!
//! - **Digital** (type D, most pins): everything below applies.
//! - **Analog** (type A: PIO0_10..12, PIO0_15, PIO0_16, PIO0_23, PIO0_31, PIO1_0, and on the larger packages PIO2_0,
//!   PIO2_1, PIO3_21, PIO3_22; they have an ADC input): no slew rate control, [`Flex::set_slew_rate`] does nothing.
//! - **I2C** (type I: PIO0_13, PIO0_14, and on the larger packages PIO3_23, PIO3_24; I2C pads): true open-drain, so
//!   they never drive high, even as an [`Output`]; no pull resistors, [`Flex::set_pull`] does nothing; no slew rate
//!   control.
//!
//! # Debug pins
//!
//! PIO0_11 (SWCLK) and PIO0_12 (SWDIO) reset to their SWD function. Using them as GPIO cuts the debugger off, so
//! their singletons exist only with the `swd-pins-as-gpio` feature.
//!
//! # Dropping a driver
//!
//! Dropping a [`Flex`] (or anything built on it) makes the pin an input and puts its IOCON register back to the
//! reset value: GPIO function, digital, pull-up, glitch filter off.

#![macro_use]

use core::convert::Infallible;

use embassy_hal_internal::{Peri, PeripheralType, impl_peripheral};

use crate::pac;
use crate::pac::iocon::regs::Pio;
use crate::pac::iocon::vals::{Digimode, Func, Mode, Slew};

/// Clocks IOCON and the package's GPIO ports. Called by [`crate::init`].
pub(crate) fn init() {
    pac::SYSCON.ahbclkctrlset0().write(|w| {
        w.set_iocon(true);
        w.set_gpio0(true);
        w.set_gpio1(true);
        #[cfg(pins_180)]
        {
            w.set_gpio2(true);
            w.set_gpio3(true);
        }
    });
    #[cfg(pins_180)]
    pac::SYSCON.ahbclkctrlset2().write(|w| {
        w.set_gpio4(true);
        #[cfg(pins_208)]
        w.set_gpio5(true);
    });
}

/// A digital level.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Level {
    /// Low.
    Low,
    /// High.
    High,
}

impl From<bool> for Level {
    fn from(high: bool) -> Self {
        if high { Level::High } else { Level::Low }
    }
}

impl From<Level> for bool {
    fn from(level: Level) -> Self {
        level == Level::High
    }
}

impl core::ops::Not for Level {
    type Output = Level;

    fn not(self) -> Level {
        match self {
            Level::Low => Level::High,
            Level::High => Level::Low,
        }
    }
}

/// On-chip pull resistor (IOCON MODE). I2C pins have none.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Pull {
    /// No pull resistor.
    None,
    /// Pull-up (the reset state).
    Up,
    /// Pull-down.
    Down,
    /// Repeater (bus keeper): pull-up while the pin is high, pull-down while it is low.
    Repeater,
}

/// Output slew rate (IOCON SLEW). Digital pins only.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum SlewRate {
    /// Slower edges, so more outputs can switch at once (the reset state).
    Standard,
    /// Faster edges (data sheet for figures).
    Fast,
}

/// IOCON pin kind (UM10912 10.5 "pin type"), see the module docs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum PinKind {
    /// Type D: digital pin with every IOCON field.
    Digital,
    /// Type A: digital pin with an analog (ADC) input; no slew rate control.
    Analog,
    /// Type I: I2C pad, true open-drain; no pulls, no slew rate control, bits 10/11 are I2CDRIVE/I2CFILTEROFF.
    I2c,
}

impl PinKind {
    /// The kind of pin n (data sheet table 4 notes [3] and [4]; UM10912 tables 252, 253, 255). Pins the package
    /// lacks never get here.
    const fn of(n: u8) -> PinKind {
        match n {
            // PIO0_13, PIO0_14, PIO3_23, PIO3_24.
            13 | 14 | 119 | 120 => PinKind::I2c,
            // PIO0_10..12, PIO0_15, PIO0_16, PIO0_23, PIO0_31, PIO1_0, PIO2_0, PIO2_1, PIO3_21, PIO3_22.
            10..=12 | 15 | 16 | 23 | 31 | 32 | 64 | 65 | 117 | 118 => PinKind::Analog,
            _ => PinKind::Digital,
        }
    }
}

/// A GPIO pin in any mode, switchable at runtime.
pub struct Flex<'d> {
    pin: Peri<'d, AnyPin>,
}

impl<'d> Flex<'d> {
    /// Takes the pin as a GPIO input (GPIO function, digital, input buffer on; pull resistor, slew rate and glitch
    /// filter unchanged).
    #[inline]
    pub fn new(pin: Peri<'d, impl Pin>) -> Self {
        let pin: Peri<'d, AnyPin> = pin.into();
        gpio().dirclr(pin.port()).write_value(pin.bit());
        pin.iocon().modify(|w| {
            w.set_func(Func::Alt0);
            w.set_digimode(Digimode::Digital);
            w.set_invert(false);
            if pin.pin_kind() != PinKind::I2c {
                w.set_od(false);
            }
        });
        Self { pin }
    }

    /// The pin's flat index, port * 32 + pin.
    #[inline]
    pub fn pin_index(&self) -> u8 {
        self.pin.n
    }

    /// Makes the pin an input.
    #[inline]
    pub fn set_as_input(&mut self) {
        gpio().dirclr(self.pin.port()).write_value(self.pin.bit());
    }

    /// Makes the pin a push-pull output, driving its output level (see [`Flex::set_level`]). Set the level first to
    /// avoid a glitch.
    #[inline]
    pub fn set_as_output(&mut self) {
        self.set_open_drain(false);
        gpio().dirset(self.pin.port()).write_value(self.pin.bit());
    }

    /// Makes the pin an open-drain output: low drives low, high lets go (the pull resistor, if any, or an external
    /// one pulls it up). The input still reads the pin.
    #[inline]
    pub fn set_as_open_drain(&mut self) {
        self.set_open_drain(true);
        gpio().dirset(self.pin.port()).write_value(self.pin.bit());
    }

    /// IOCON OD ("simulated open-drain" on digital and analog pins). I2C pins are open-drain anyway, and their bit 11
    /// is I2CFILTEROFF instead.
    fn set_open_drain(&mut self, od: bool) {
        if self.pin.pin_kind() != PinKind::I2c {
            self.pin.iocon().modify(|w| w.set_od(od));
        }
    }

    /// Sets the pull resistor. Does nothing on I2C pins (PIO0_13, PIO0_14, PIO3_23, PIO3_24).
    #[inline]
    pub fn set_pull(&mut self, pull: Pull) {
        if self.pin.pin_kind() != PinKind::I2c {
            self.pin.iocon().modify(|w| {
                w.set_mode(match pull {
                    Pull::None => Mode::Inactive,
                    Pull::Up => Mode::PullUp,
                    Pull::Down => Mode::PullDown,
                    Pull::Repeater => Mode::Repeater,
                })
            });
        }
    }

    /// Sets the output slew rate. Digital pins only; does nothing on the others.
    #[inline]
    pub fn set_slew_rate(&mut self, slew: SlewRate) {
        if self.pin.pin_kind() == PinKind::Digital {
            self.pin.iocon().modify(|w| {
                w.set_slew(match slew {
                    SlewRate::Standard => Slew::Standard,
                    SlewRate::Fast => Slew::Fast,
                })
            });
        }
    }

    /// Turns the input glitch filter (pulses below about 10 ns) on or off. It is off at reset.
    #[inline]
    pub fn set_glitch_filter(&mut self, on: bool) {
        self.pin.iocon().modify(|w| w.set_filteroff(!on));
    }

    /// Whether the pin is high (its level, whatever the direction).
    #[inline]
    pub fn is_high(&self) -> bool {
        gpio().b(self.pin.n as usize).read().pbyte()
    }

    /// Whether the pin is low.
    #[inline]
    pub fn is_low(&self) -> bool {
        !self.is_high()
    }

    /// The pin level.
    #[inline]
    pub fn get_level(&self) -> Level {
        self.is_high().into()
    }

    /// Sets the output level to high.
    #[inline]
    pub fn set_high(&mut self) {
        gpio().set(self.pin.port()).write_value(self.pin.bit());
    }

    /// Sets the output level to low.
    #[inline]
    pub fn set_low(&mut self) {
        gpio().clr(self.pin.port()).write_value(self.pin.bit());
    }

    /// Sets the output level.
    #[inline]
    pub fn set_level(&mut self, level: Level) {
        match level {
            Level::Low => self.set_low(),
            Level::High => self.set_high(),
        }
    }

    /// Inverts the output level.
    #[inline]
    pub fn toggle(&mut self) {
        gpio().not(self.pin.port()).write_value(self.pin.bit());
    }

    /// Whether the output level is high (what the pin drives, or would drive as an output).
    #[inline]
    pub fn is_set_high(&self) -> bool {
        gpio().set(self.pin.port()).read() & self.pin.bit() != 0
    }

    /// Whether the output level is low.
    #[inline]
    pub fn is_set_low(&self) -> bool {
        !self.is_set_high()
    }

    /// The output level.
    #[inline]
    pub fn get_output_level(&self) -> Level {
        self.is_set_high().into()
    }
}

impl Drop for Flex<'_> {
    #[inline]
    fn drop(&mut self) {
        self.pin.set_as_disconnected();
    }
}

/// How a peripheral function uses its pin: the IOCON settings besides FUNC, for [`SealedPin::set_as_af`].
///
/// Start from [`AfConfig::DEFAULT`] and change what the signal needs, e.g. a USART RX with a pull-up:
/// `AfConfig { pull: Pull::Up, ..AfConfig::DEFAULT }`. Fields a pin kind lacks are skipped (see the module docs).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct AfConfig {
    /// Pull resistor. Digital and analog pins.
    pub pull: Pull,
    /// Output slew rate. Digital pins only.
    pub slew: SlewRate,
    /// Simulated open-drain output. Digital and analog pins (I2C pads are open-drain anyway).
    pub open_drain: bool,
    /// Invert the input.
    pub invert: bool,
    /// The ~10 ns input glitch filter.
    pub glitch_filter: bool,
}

impl AfConfig {
    /// No pull resistor, standard slew rate, push-pull, not inverted, glitch filter off.
    pub const DEFAULT: Self = Self {
        pull: Pull::None,
        slew: SlewRate::Standard,
        open_drain: false,
        invert: false,
        glitch_filter: false,
    };
}

/// The whole IOCON value for function `func` with `cfg` on a pin of kind `k`.
///
/// I2C pads stay in GPIO mode (I2CSLEW = 1, 4 mA, I2C filter off): the I2C driver will set I2C mode itself.
const fn af_value(k: PinKind, func: Func, cfg: AfConfig) -> Pio {
    let mut v = Pio(0);
    v.set_func(func);
    v.set_digimode(Digimode::Digital);
    v.set_invert(cfg.invert);
    v.set_filteroff(!cfg.glitch_filter);
    match k {
        PinKind::I2c => {
            v.set_i2cslew(true);
            // Bit 11 (`od`) is I2CFILTEROFF on I2C pads.
            v.set_od(true);
        }
        PinKind::Digital | PinKind::Analog => {
            v.set_mode(match cfg.pull {
                Pull::None => Mode::Inactive,
                Pull::Up => Mode::PullUp,
                Pull::Down => Mode::PullDown,
                Pull::Repeater => Mode::Repeater,
            });
            v.set_od(cfg.open_drain);
            if let (PinKind::Digital, SlewRate::Fast) = (k, cfg.slew) {
                v.set_slew(Slew::Fast);
            }
        }
    }
    v
}

// Bit layout (UM10912 tables 252, 253, 255): FUNC 3:0, MODE 5:4, I2CSLEW 6, INVERT 7, DIGIMODE 8, FILTEROFF 9,
// SLEW/I2CDRIVE 10, OD/I2CFILTEROFF 11. Analog pins ignore Fast slew; I2C pins ignore the pull.
const _: () = {
    const PULL_UP: AfConfig = AfConfig {
        pull: Pull::Up,
        ..AfConfig::DEFAULT
    };
    const FAST: AfConfig = AfConfig {
        slew: SlewRate::Fast,
        ..AfConfig::DEFAULT
    };
    core::assert!(af_value(PinKind::Digital, Func::Alt1, PULL_UP).0 == 0x0321);
    core::assert!(af_value(PinKind::Analog, Func::Alt6, FAST).0 == 0x0306);
    core::assert!(af_value(PinKind::I2c, Func::Alt1, PULL_UP).0 == 0x0b41);
    core::assert!(reset_value(PinKind::Digital).0 == 0x0320 && reset_value(PinKind::I2c).0 == 0x0340);
};

/// IOCON reset value (UM10912 table 251): GPIO function, pull-up, digital, filter off; I2C pins have no pull and
/// I2CSLEW = 1 (GPIO mode). The SWD pins reset to FUNC 6, but once a driver had them they stay GPIO.
const fn reset_value(k: PinKind) -> Pio {
    let mut v = Pio(0);
    v.set_func(Func::Alt0);
    v.set_digimode(Digimode::Digital);
    v.set_filteroff(true);
    if matches!(k, PinKind::I2c) {
        v.set_i2cslew(true);
    } else {
        v.set_mode(Mode::PullUp);
    }
    v
}

/// A GPIO input.
pub struct Input<'d> {
    pin: Flex<'d>,
}

impl<'d> Input<'d> {
    /// Takes the pin as an input with the given pull resistor.
    #[inline]
    pub fn new(pin: Peri<'d, impl Pin>, pull: Pull) -> Self {
        let mut pin = Flex::new(pin);
        pin.set_pull(pull);
        Self { pin }
    }

    /// Whether the pin is high.
    #[inline]
    pub fn is_high(&self) -> bool {
        self.pin.is_high()
    }

    /// Whether the pin is low.
    #[inline]
    pub fn is_low(&self) -> bool {
        self.pin.is_low()
    }

    /// The pin level.
    #[inline]
    pub fn get_level(&self) -> Level {
        self.pin.get_level()
    }

    /// Sets the pull resistor.
    #[inline]
    pub fn set_pull(&mut self, pull: Pull) {
        self.pin.set_pull(pull)
    }

    /// Turns the input glitch filter on or off.
    #[inline]
    pub fn set_glitch_filter(&mut self, on: bool) {
        self.pin.set_glitch_filter(on)
    }
}

/// A push-pull GPIO output.
pub struct Output<'d> {
    pin: Flex<'d>,
}

impl<'d> Output<'d> {
    /// Takes the pin as an output, driving `initial` from the start.
    #[inline]
    pub fn new(pin: Peri<'d, impl Pin>, initial: Level) -> Self {
        let mut pin = Flex::new(pin);
        pin.set_level(initial);
        pin.set_as_output();
        Self { pin }
    }

    /// Sets the output high.
    #[inline]
    pub fn set_high(&mut self) {
        self.pin.set_high()
    }

    /// Sets the output low.
    #[inline]
    pub fn set_low(&mut self) {
        self.pin.set_low()
    }

    /// Sets the output level.
    #[inline]
    pub fn set_level(&mut self, level: Level) {
        self.pin.set_level(level)
    }

    /// Inverts the output.
    #[inline]
    pub fn toggle(&mut self) {
        self.pin.toggle()
    }

    /// Whether the output is set high.
    #[inline]
    pub fn is_set_high(&self) -> bool {
        self.pin.is_set_high()
    }

    /// Whether the output is set low.
    #[inline]
    pub fn is_set_low(&self) -> bool {
        self.pin.is_set_low()
    }

    /// The output level.
    #[inline]
    pub fn get_output_level(&self) -> Level {
        self.pin.get_output_level()
    }

    /// Sets the slew rate (digital pins only).
    #[inline]
    pub fn set_slew_rate(&mut self, slew: SlewRate) {
        self.pin.set_slew_rate(slew)
    }
}

/// An open-drain GPIO output: low drives low, high lets go. The pull resistor stays as it was (pull-up at reset).
pub struct OutputOpenDrain<'d> {
    pin: Flex<'d>,
}

impl<'d> OutputOpenDrain<'d> {
    /// Takes the pin as an open-drain output, at `initial` from the start.
    #[inline]
    pub fn new(pin: Peri<'d, impl Pin>, initial: Level) -> Self {
        let mut pin = Flex::new(pin);
        pin.set_level(initial);
        pin.set_as_open_drain();
        Self { pin }
    }

    /// Lets go of the pin.
    #[inline]
    pub fn set_high(&mut self) {
        self.pin.set_high()
    }

    /// Drives the pin low.
    #[inline]
    pub fn set_low(&mut self) {
        self.pin.set_low()
    }

    /// Sets the output level.
    #[inline]
    pub fn set_level(&mut self, level: Level) {
        self.pin.set_level(level)
    }

    /// Inverts the output.
    #[inline]
    pub fn toggle(&mut self) {
        self.pin.toggle()
    }

    /// Whether the output is set high (let go).
    #[inline]
    pub fn is_set_high(&self) -> bool {
        self.pin.is_set_high()
    }

    /// Whether the output is set low.
    #[inline]
    pub fn is_set_low(&self) -> bool {
        self.pin.is_set_low()
    }

    /// The output level.
    #[inline]
    pub fn get_output_level(&self) -> Level {
        self.pin.get_output_level()
    }

    /// Whether the pin is high (something else may hold it low).
    #[inline]
    pub fn is_high(&self) -> bool {
        self.pin.is_high()
    }

    /// Whether the pin is low.
    #[inline]
    pub fn is_low(&self) -> bool {
        self.pin.is_low()
    }

    /// The pin level.
    #[inline]
    pub fn get_level(&self) -> Level {
        self.pin.get_level()
    }

    /// Sets the pull resistor.
    #[inline]
    pub fn set_pull(&mut self, pull: Pull) {
        self.pin.set_pull(pull)
    }
}

/// Whether the chip's package has pin n (see the module docs).
const fn exists(n: u8) -> bool {
    n < 64 || (cfg!(pins_180) && n < 145) || (cfg!(pins_208) && n < 171)
}

#[inline(always)]
fn gpio() -> pac::gpio::Gpio {
    pac::GPIO
}

pub(crate) trait SealedPin {
    /// Flat index, port * 32 + pin.
    fn n(&self) -> u8;

    #[inline]
    fn port(&self) -> usize {
        (self.n() / 32) as usize
    }

    #[inline]
    fn bit(&self) -> u32 {
        1 << (self.n() % 32)
    }

    #[inline]
    fn pin_kind(&self) -> PinKind {
        PinKind::of(self.n())
    }

    #[inline]
    fn iocon(&self) -> pac::common::Reg<Pio, pac::common::RW> {
        pac::IOCON.pin(self.n() as usize)
    }

    /// Hands the pin to peripheral function `func` (UM10912 tables 256 to 258, or the data sheet's pin table),
    /// writing its whole IOCON register: digital mode, plus `cfg`.
    ///
    /// The GPIO direction doesn't matter while FUNC isn't 0; drivers undo this with
    /// [`set_as_disconnected`](SealedPin::set_as_disconnected) when they drop.
    #[inline]
    #[allow(dead_code)] // first user: the USART driver
    fn set_as_af(&self, func: Func, cfg: AfConfig) {
        self.iocon().write_value(af_value(self.pin_kind(), func, cfg));
    }

    /// Puts the pin back to its reset state: GPIO input, IOCON at its reset value (see the module docs).
    #[inline]
    fn set_as_disconnected(&self) {
        gpio().dirclr(self.port()).write_value(self.bit());
        self.iocon().write_value(reset_value(self.pin_kind()));
    }
}

/// A GPIO pin (sealed).
#[allow(private_bounds)]
pub trait Pin: PeripheralType + Into<AnyPin> + SealedPin + Sized + 'static {
    /// Port number.
    #[inline]
    fn pin_port(&self) -> u8 {
        self.n() / 32
    }

    /// Pin number within the port.
    #[inline]
    fn pin_number(&self) -> u8 {
        self.n() % 32
    }
}

/// Any GPIO pin, type-erased: `p.PIO1_12.into()`.
pub struct AnyPin {
    n: u8,
}

impl AnyPin {
    /// Makes a pin out of thin air.
    ///
    /// # Safety
    ///
    /// Nothing else may use pin `port * 32 + pin` meanwhile. Panics if the chip's package doesn't have that pin.
    #[inline]
    pub unsafe fn steal(port: u8, pin: u8) -> Peri<'static, Self> {
        assert!(pin < 32 && exists(port * 32 + pin));
        // SAFETY: the caller's.
        unsafe { Peri::new_unchecked(Self { n: port * 32 + pin }) }
    }
}

impl_peripheral!(AnyPin);

impl SealedPin for AnyPin {
    #[inline]
    fn n(&self) -> u8 {
        self.n
    }
}

impl Pin for AnyPin {}

/// `impl_pin!(PIO1_12, 1, 12)`, invoked from `chip.rs`.
macro_rules! impl_pin {
    ($name:ident, $port:expr, $pin:expr) => {
        impl crate::gpio::SealedPin for crate::peripherals::$name {
            #[inline]
            fn n(&self) -> u8 {
                $port * 32 + $pin
            }
        }

        impl crate::gpio::Pin for crate::peripherals::$name {}

        impl From<crate::peripherals::$name> for crate::gpio::AnyPin {
            #[inline]
            fn from(pin: crate::peripherals::$name) -> Self {
                use crate::gpio::SealedPin;
                crate::gpio::AnyPin::from_n(pin.n())
            }
        }
    };
}

impl AnyPin {
    #[inline]
    pub(crate) const fn from_n(n: u8) -> Self {
        Self { n }
    }
}

// ==== embedded-hal 1.0 =================================================================================================

impl embedded_hal::digital::ErrorType for Flex<'_> {
    type Error = Infallible;
}

impl embedded_hal::digital::InputPin for Flex<'_> {
    #[inline]
    fn is_high(&mut self) -> Result<bool, Infallible> {
        Ok(Flex::is_high(self))
    }

    #[inline]
    fn is_low(&mut self) -> Result<bool, Infallible> {
        Ok(Flex::is_low(self))
    }
}

impl embedded_hal::digital::OutputPin for Flex<'_> {
    #[inline]
    fn set_high(&mut self) -> Result<(), Infallible> {
        Flex::set_high(self);
        Ok(())
    }

    #[inline]
    fn set_low(&mut self) -> Result<(), Infallible> {
        Flex::set_low(self);
        Ok(())
    }
}

impl embedded_hal::digital::StatefulOutputPin for Flex<'_> {
    #[inline]
    fn is_set_high(&mut self) -> Result<bool, Infallible> {
        Ok(Flex::is_set_high(self))
    }

    #[inline]
    fn is_set_low(&mut self) -> Result<bool, Infallible> {
        Ok(Flex::is_set_low(self))
    }

    #[inline]
    fn toggle(&mut self) -> Result<(), Infallible> {
        Flex::toggle(self);
        Ok(())
    }
}

impl embedded_hal::digital::ErrorType for Input<'_> {
    type Error = Infallible;
}

impl embedded_hal::digital::InputPin for Input<'_> {
    #[inline]
    fn is_high(&mut self) -> Result<bool, Infallible> {
        Ok(Input::is_high(self))
    }

    #[inline]
    fn is_low(&mut self) -> Result<bool, Infallible> {
        Ok(Input::is_low(self))
    }
}

macro_rules! impl_eh_output {
    ($ty:ident) => {
        impl embedded_hal::digital::ErrorType for $ty<'_> {
            type Error = Infallible;
        }

        impl embedded_hal::digital::OutputPin for $ty<'_> {
            #[inline]
            fn set_high(&mut self) -> Result<(), Infallible> {
                $ty::set_high(self);
                Ok(())
            }

            #[inline]
            fn set_low(&mut self) -> Result<(), Infallible> {
                $ty::set_low(self);
                Ok(())
            }
        }

        impl embedded_hal::digital::StatefulOutputPin for $ty<'_> {
            #[inline]
            fn is_set_high(&mut self) -> Result<bool, Infallible> {
                Ok($ty::is_set_high(self))
            }

            #[inline]
            fn is_set_low(&mut self) -> Result<bool, Infallible> {
                Ok($ty::is_set_low(self))
            }

            #[inline]
            fn toggle(&mut self) -> Result<(), Infallible> {
                $ty::toggle(self);
                Ok(())
            }
        }
    };
}

impl_eh_output!(Output);
impl_eh_output!(OutputOpenDrain);

impl embedded_hal::digital::InputPin for OutputOpenDrain<'_> {
    #[inline]
    fn is_high(&mut self) -> Result<bool, Infallible> {
        Ok(OutputOpenDrain::is_high(self))
    }

    #[inline]
    fn is_low(&mut self) -> Result<bool, Infallible> {
        Ok(OutputOpenDrain::is_low(self))
    }
}
