//! PWM on the SCTimer/PWM (`SCT0`): one period for every output, a duty cycle per output.
//!
//! ```rust,ignore
//! use lpc54616_hal::pwm::{self, Pwm};
//!
//! // 180 MHz AHB clock / (8 + 1) = 20 MHz counter, / 1000 ticks = 20 kHz PWM, duty in 0..=1000.
//! let pwm = Pwm::new_blocking(p.SCT0, pwm::Config { prescaler: 8, period: 1000 });
//! let mut led = pwm.channel(p.PIO1_26, 0);
//! led.set_duty(250); // high 25 % of the time
//! ```
//!
//! # How it works
//!
//! The SCTimer runs as one 32-bit counter in system clock mode: it counts the AHB clock divided by
//! `Config::prescaler + 1`, from 0 to `period - 1` (match 0 is the counter's limit), then starts again. Match 1 = 0
//! marks each period's first count. Each [`Channel`] drives one SCT output through one of match registers 2..=9 (so
//! at most 8 channels at a time): the period's first count sets the output, the channel's match (= the duty) clears
//! it. A duty of 0 puts the clear on the same count as the set, where the output's conflict resolution makes it a
//! clear (always low); a duty of `period` moves the clear past the limit (always high).
//!
//! [`Channel::set_duty`] writes the match's reload register, which the SCT loads as the counter wraps to 0: the new
//! duty takes over at the next period's first count, so a period is never cut short or stretched, and 0 % and
//! 100 % hold from that count on (also when switching between them). The CPU isn't involved otherwise: no
//! interrupts, no DMA.
//!
//! Because of that delay, a GPIO changed together with a duty cycle changes up to one period earlier. Where the two
//! must switch together (an LED in anti-parallel between a GPIO and a PWM pin, whose colour the GPIO picks), set the
//! duty, wait for the next period, then change the GPIO: [`Pwm::blocking_wait_for_period`] spins, and with the
//! `embassy` feature, an [`Pwm`] made with [`new`](Pwm::new) also has the async
//! [`wait_for_period`](Pwm::wait_for_period), woken by the `SCT0` interrupt (bind it to [`InterruptHandler`]).
//!
//! Duty cycles of several channels set one after the other may straddle a period start, so that one changes a period
//! before the others. [`Pwm::update_together`] holds back the reloads while it runs: everything set in it starts
//! with the same period.
//!
//! Creating or dropping a channel halts the counter for a few cycles (the SCT only accepts writes to its match and
//! output registers while halted), stretching the other channels' current period by that much.

#![macro_use]

use core::marker::PhantomData;
use core::sync::atomic::{AtomicU16, AtomicU32, Ordering::Relaxed};

use embassy_hal_internal::Peri;

use crate::gpio::{AfConfig, AnyPin, Pin, SealedPin as _};
use crate::pac::iocon::vals::Func;
use crate::pac::sct::vals::{Bidir, Clkmode, Combmode, Conflict, Hevent, Stateld, Unify};
use crate::pac::sct::{Sct, regs};
use crate::pac::{SCT0, SYSCON};
use crate::{Blocking, Mode, clocks, peripherals};

/// Match register (and event) marking the period's first count.
const START: usize = 1;
/// Match registers (and events) 2..=9 are the channels'; 0 is the counter's limit, 1 the period start.
const CHANNEL_MATCHES: u16 = 0b11_1111_1100;

/// Counter setup.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Config {
    /// The counter counts the AHB clock divided by `prescaler + 1`.
    pub prescaler: u8,
    /// Counter ticks per PWM period, at least 1: duty cycles go from 0 to `period`.
    pub period: u32,
}

impl Config {
    /// No prescaler and the period for a PWM frequency of `hz` from the current AHB clock: the finest duty steps
    /// (e.g. 9000 at 20 kHz from 180 MHz). `None` if `hz` is 0 or above the AHB clock.
    ///
    /// The frequency is exact only if `hz` divides the AHB clock; otherwise it comes out a little higher.
    pub fn for_frequency(hz: u32) -> Option<Self> {
        let ahb = clocks::ahb_clk();
        if hz == 0 || hz > ahb {
            return None;
        }
        Some(Self {
            prescaler: 0,
            period: ahb / hz,
        })
    }

    /// The PWM frequency with this setup and the current AHB clock, in Hz.
    pub fn frequency(&self) -> u32 {
        clocks::ahb_clk() / (self.prescaler as u32 + 1) / self.period
    }
}

/// The SCTimer as a PWM generator, in blocking ([`Blocking`]) or async ([`Async`](crate::Async)) mode: owns `SCT0`
/// and its counter; hands out [`Channel`]s.
///
/// The mode only matters for waiting for a period start: async mode adds
/// [`wait_for_period`](Self::wait_for_period).
///
/// Dropping it halts the counter and gates the SCT's clock (its channels, which borrow it, are gone by then).
pub struct Pwm<'d, M: Mode> {
    _sct: Peri<'d, peripherals::SCT0>,
    shared: Shared,
    _mode: PhantomData<M>,
}

/// What the channels share with their [`Pwm`].
struct Shared {
    period: u32,
    /// Match registers in use by channels (bit i = match i).
    matches: AtomicU16,
    /// Outputs in use by channels (bit n = output n).
    outputs: AtomicU16,
}

/// Period starts seen while someone waited for one (wraps): a wait ends when it changes. See [`arm_period`].
static PERIODS: AtomicU32 = AtomicU32::new(0);

/// Tasks waiting in [`Pwm::wait_for_period`]. More than 4 at once is fine: registering a fifth wakes the others,
/// which register again.
#[cfg(feature = "embassy")]
static WAKERS: critical_section::Mutex<core::cell::RefCell<embassy_sync::waitqueue::MultiWakerRegistration<4>>> =
    critical_section::Mutex::new(core::cell::RefCell::new(
        embassy_sync::waitqueue::MultiWakerRegistration::new(),
    ));

impl<'d> Pwm<'d, Blocking> {
    /// Clocks and resets the SCT, sets up the counter (see the module docs) and starts it, with no outputs yet. No
    /// interrupts: [`blocking_wait_for_period`](Self::blocking_wait_for_period) polls the SCT.
    ///
    /// Panics if `config.period` is 0.
    pub fn new_blocking(sct: Peri<'d, peripherals::SCT0>, config: Config) -> Self {
        Self::new_inner(sct, config)
    }
}

#[cfg(feature = "embassy")]
impl<'d> Pwm<'d, crate::Async> {
    /// As [`new_blocking`](Pwm::new_blocking), plus the async [`wait_for_period`](Self::wait_for_period), woken by
    /// the `SCT0` interrupt, which `_irq` proves bound to [`InterruptHandler`].
    ///
    /// Panics if `config.period` is 0.
    pub fn new(
        sct: Peri<'d, peripherals::SCT0>,
        _irq: impl crate::interrupt::typelevel::Binding<crate::interrupt::typelevel::SCT0, InterruptHandler> + 'd,
        config: Config,
    ) -> Self {
        use crate::interrupt::typelevel::{Interrupt as _, SCT0};
        let pwm = Self::new_inner(sct, config);
        SCT0::unpend();
        // SAFETY: the handler only touches the SCT's EVEN/EVFLAG and this module's statics; the drop disables the
        // interrupt before the SCT's clock goes off.
        unsafe { SCT0::enable() };
        pwm
    }

    /// Waits until the next period starts: duty cycles set before then are in effect afterwards. The async
    /// [`blocking_wait_for_period`](Self::blocking_wait_for_period), which ends sooner after the period start: the
    /// interrupt and the task wake-up take a few microseconds (up to 643 CPU cycles at 180 MHz, tested on an
    /// LPC54616J512BD100, against 165 for the blocking wait).
    ///
    /// Any number of tasks may wait at once; cancel-safe.
    pub async fn wait_for_period(&self) {
        let mut start = None;
        core::future::poll_fn(|cx| {
            let start = *start.get_or_insert_with(arm_period);
            critical_section::with(|cs| WAKERS.borrow_ref_mut(cs).register(cx.waker()));
            if PERIODS.load(Relaxed) != start {
                core::task::Poll::Ready(())
            } else {
                core::task::Poll::Pending
            }
        })
        .await
    }
}

impl<'d, M: Mode> Pwm<'d, M> {
    fn new_inner(sct: Peri<'d, peripherals::SCT0>, config: Config) -> Self {
        assert!(config.period > 0, "PWM period must be at least 1 tick");
        SYSCON.ahbclkctrlset1().write(|w| w.set_sct0(true));
        SYSCON.presetctrlset1().write(|w| w.set_sct0_rst(true));
        SYSCON.presetctrlclr1().write(|w| w.set_sct0_rst(true));

        let r = regs();
        // CONFIG first (PAC WARNING); the reset value keeps the inputs synchronized.
        r.config().modify(|w| {
            w.set_unify(Unify::UnifiedCounter);
            w.set_clkmode(Clkmode::System);
            w.set_autolimit_l(true);
            w.set_noreload_l(false);
        });
        // Halted since the reset; the prescaler only with the counter cleared.
        r.ctrl().modify(|w| {
            w.set_halt_l(true);
            w.set_clrctr_l(true);
            w.set_bidir_l(Bidir::Up);
            w.set_pre_l(config.prescaler);
        });
        let top = config.period - 1;
        r.match_(0).write_value(regs::Match(top));
        r.matchrel(0).write_value(regs::Matchrel(top));
        // The period start: count 0, in state 0 (the state never changes).
        r.match_(START).write_value(regs::Match(0));
        r.matchrel(START).write_value(regs::Matchrel(0));
        r.ev(START).ctrl().write(|w| match_event(w, START as u8));
        r.ev(START).state().write(|w| w.set_statemsk(0, true));
        r.state().write(|w| w.set_state_l(0));
        // All outputs low until a channel takes one.
        r.output().write_value(regs::Output(0));
        r.ctrl().modify(|w| w.set_halt_l(false));

        Self {
            _sct: sct,
            shared: Shared {
                period: config.period,
                matches: AtomicU16::new(0),
                outputs: AtomicU16::new(0),
            },
            _mode: PhantomData,
        }
    }

    /// Counter ticks per period: the largest duty cycle (always high).
    pub fn max_duty(&self) -> u32 {
        self.shared.period
    }

    /// Blocks until the next period starts: duty cycles set before then are in effect afterwards. For changing
    /// something else in step with a duty cycle, e.g. a GPIO that, with the PWM pin, picks an LED's colour.
    ///
    /// Returns within about 1 us of the period's start (up to 165 CPU cycles at 180 MHz, tested on an
    /// LPC54616J512BD100); waits up to one full period. Works in both modes, alongside async waits, and in critical
    /// sections and interrupt handlers: it polls the SCT, no interrupt needed.
    ///
    /// It spins for up to one full period, though, which can be long (up to hours with a large period and
    /// prescaler). In async code that blocks the executor for that long: use
    /// [`wait_for_period`](Self::wait_for_period) there unless periods are short. In a critical section or an
    /// interrupt handler it also holds off other interrupts that long, so keep it to short periods there.
    pub fn blocking_wait_for_period(&self) {
        let start = arm_period();
        while PERIODS.load(Relaxed) == start {
            service_period();
        }
    }

    /// Runs `f` with the match reloads held back (`CONFIG.NORELOAD_L`), so that every duty cycle set in it starts
    /// with the same period: the first that begins after `f` returns. Without it, duty cycles set one after the
    /// other can straddle a period start.
    ///
    /// Keep `f` short: while it runs, no duty cycle changes (a period start during `f` keeps the old duty cycles for
    /// one more period). Nests.
    pub fn update_together<R>(&self, f: impl FnOnce() -> R) -> R {
        let r = regs();
        let held = critical_section::with(|_| {
            let held = r.config().read().noreload_l();
            r.config().modify(|w| w.set_noreload_l(true));
            held
        });
        let result = f();
        if !held {
            critical_section::with(|_| r.config().modify(|w| w.set_noreload_l(false)));
        }
        result
    }

    /// A channel on `pin`'s SCT output, starting at `duty` (0..=[`max_duty`](Self::max_duty), clamped).
    ///
    /// Panics if `pin`'s output is already in use by another channel, or if 8 channels exist.
    pub fn channel<'a>(&'a self, pin: Peri<'a, impl OutputPin>, duty: u32) -> Channel<'a> {
        let shared = &self.shared;
        let output = pin.output();
        let func = pin.func();
        let pin: Peri<'a, AnyPin> = pin.into();

        let slot = critical_section::with(|_| {
            let outputs = shared.outputs.load(Relaxed);
            assert!(outputs & (1 << output) == 0, "SCT output already in use");
            let free = CHANNEL_MATCHES & !shared.matches.load(Relaxed);
            assert!(free != 0, "all 8 SCT PWM channels in use");
            let slot = free.trailing_zeros() as usize;
            shared.matches.fetch_or(1 << slot, Relaxed);
            shared.outputs.fetch_or(1 << output, Relaxed);

            let r = regs();
            let clear = clear_match(shared.period, duty);
            halted(r, || {
                r.match_(slot).write_value(regs::Match(clear));
                r.matchrel(slot).write_value(regs::Matchrel(clear));
                r.ev(slot).ctrl().write(|w| match_event(w, slot as u8));
                r.ev(slot).state().write(|w| w.set_statemsk(0, true));
                r.out(output).set().write(|w| w.set_set(START, true));
                r.out(output).clr().write(|w| w.set_clr(slot, true));
                // Duty 0: the set and the clear come on the same count; the clear wins.
                r.res().modify(|w| w.set_ores(output, Conflict::Clear));
                r.output().modify(|w| w.set_out(output, false));
            });
            slot
        });
        pin.set_as_af(func, AfConfig::DEFAULT);

        Channel {
            pwm: shared,
            pin,
            output,
            slot,
            duty: duty.min(shared.period),
        }
    }
}

impl<M: Mode> Drop for Pwm<'_, M> {
    fn drop(&mut self) {
        // Async mode's interrupt, before the clock goes off (no-op in blocking mode, where nothing enabled it).
        {
            use crate::interrupt::typelevel::{Interrupt as _, SCT0};
            SCT0::disable();
            SCT0::unpend();
        }
        regs().ctrl().modify(|w| w.set_halt_l(true));
        SYSCON.presetctrlset1().write(|w| w.set_sct0_rst(true));
        SYSCON.ahbclkctrlclr1().write(|w| w.set_sct0(true));
    }
}

/// One PWM output of an [`Pwm`]: high for `duty` of every `max_duty` counter ticks.
///
/// Dropping it stops the output, drives it low and puts the pin back to its reset state.
pub struct Channel<'a> {
    pwm: &'a Shared,
    pin: Peri<'a, AnyPin>,
    output: usize,
    slot: usize,
    duty: u32,
}

impl Channel<'_> {
    /// Counter ticks per period: the largest duty cycle (always high).
    pub fn max_duty(&self) -> u32 {
        self.pwm.period
    }

    /// The current duty cycle (the last one set).
    pub fn duty(&self) -> u32 {
        self.duty
    }

    /// High for `duty` of every [`max_duty`](Self::max_duty) ticks (clamped), from the next period on: 0 = always
    /// low, `max_duty` = always high.
    pub fn set_duty(&mut self, duty: u32) {
        self.duty = duty.min(self.pwm.period);
        regs()
            .matchrel(self.slot)
            .write_value(regs::Matchrel(clear_match(self.pwm.period, self.duty)));
    }
}

impl Drop for Channel<'_> {
    fn drop(&mut self) {
        let r = regs();
        critical_section::with(|_| {
            halted(r, || {
                r.ev(self.slot).state().write(|w| w.set_statemsk(0, false));
                r.out(self.output).set().write_value(regs::OutSet(0));
                r.out(self.output).clr().write_value(regs::OutClr(0));
                r.output().modify(|w| w.set_out(self.output, false));
            });
            self.pwm.matches.fetch_and(!(1 << self.slot), Relaxed);
            self.pwm.outputs.fetch_and(!(1 << self.output), Relaxed);
        });
        self.pin.set_as_disconnected();
    }
}

impl embedded_hal::pwm::ErrorType for Channel<'_> {
    type Error = core::convert::Infallible;
}

/// Duty cycles in `0..=min(max_duty, u16::MAX)`, scaled to the period when it is longer.
impl embedded_hal::pwm::SetDutyCycle for Channel<'_> {
    fn max_duty_cycle(&self) -> u16 {
        self.pwm.period.min(u16::MAX as u32) as u16
    }

    fn set_duty_cycle(&mut self, duty: u16) -> Result<(), Self::Error> {
        let max = self.max_duty_cycle() as u64;
        let ticks = (duty as u64).min(max) * self.pwm.period as u64 / max;
        self.set_duty(ticks as u32);
        Ok(())
    }
}

/// Interrupt handler for [`Pwm::wait_for_period`]: bind it to `SCT0` with
/// [`bind_interrupts!`](crate::bind_interrupts).
#[cfg(feature = "embassy")]
pub struct InterruptHandler {
    _private: (),
}

#[cfg(feature = "embassy")]
impl crate::interrupt::typelevel::Handler<crate::interrupt::typelevel::SCT0> for InterruptHandler {
    unsafe fn on_interrupt() {
        service_period();
    }
}

/// Arms the period-start event for a wait and returns the [`PERIODS`] count the wait ends after.
///
/// The event's interrupt enable (EVEN) says that someone waits; [`service_period`] counts the next period start
/// and clears it again. Only the first waiter clears the event's flag, which is then left over from an older period;
/// later ones mustn't, or they could clear a period start not yet counted.
fn arm_period() -> u32 {
    critical_section::with(|_| {
        let r = regs();
        if !r.even().read().ien(START) {
            // EVFLAG is write-1-to-clear (PAC WARNING): clear only the start event's flag.
            r.evflag().write(|w| w.set_flag(START, true));
            r.even().modify(|w| w.set_ien(START, true));
        }
        PERIODS.load(Relaxed)
    })
}

/// If a wait is armed and a period has started: counts it, disarms, and wakes the async waiters. Run by the
/// interrupt handler and by blocking waits (which so need no interrupt).
fn service_period() {
    critical_section::with(|_cs| {
        let r = regs();
        if r.even().read().ien(START) && r.evflag().read().flag(START) {
            r.evflag().write(|w| w.set_flag(START, true));
            r.even().modify(|w| w.set_ien(START, false));
            PERIODS.fetch_add(1, Relaxed);
            #[cfg(feature = "embassy")]
            WAKERS.borrow_ref_mut(_cs).wake();
        }
    })
}

#[inline(always)]
fn regs() -> Sct {
    SCT0
}

/// Runs `f` with the counter halted (the SCT's match and output registers only take writes then). Call in a
/// critical section.
fn halted(r: Sct, f: impl FnOnce()) {
    r.ctrl().modify(|w| w.set_halt_l(true));
    f();
    r.ctrl().modify(|w| w.set_halt_l(false));
}

/// Event control for "the counter equals match register `m`", staying in state 0.
fn match_event(w: &mut regs::EvCtrl, m: u8) {
    w.set_matchsel(m);
    w.set_hevent(Hevent::LCounter);
    w.set_combmode(Combmode::Match);
    w.set_stateld(Stateld::Add);
    w.set_statev(0);
}

/// The count at which a channel with `duty` clears its output: the output is set at count 0, so it is high for
/// counts 0..duty. Duty 0 clears on the set's own count (conflict resolution: clear), a full duty never (past the
/// limit, `period - 1`).
const fn clear_match(period: u32, duty: u32) -> u32 {
    if duty < period { duty } else { period }
}

const _: () = {
    core::assert!(clear_match(1000, 0) == 0);
    core::assert!(clear_match(1000, 250) == 250);
    core::assert!(clear_match(1000, 1000) == 1000);
    core::assert!(clear_match(1000, 2000) == 1000);
    core::assert!(CHANNEL_MATCHES & (1 << START) == 0);
};

pub(crate) trait SealedOutputPin: Pin {
    /// The SCT output number (0..=9).
    fn output(&self) -> usize;
    /// The IOCON function that connects it.
    fn func(&self) -> Func;
}

/// A pin that can be an SCT output (`SCT0_OUTn`).
#[allow(private_bounds)]
pub trait OutputPin: SealedOutputPin {}

/// `impl_sct_output_pin!(PIO1_26, 3, Alt2)`: the pin is `SCT0_OUT3` with FUNC 2. Invoked from `chip.rs`.
macro_rules! impl_sct_output_pin {
    ($pin:ident, $output:expr, $func:ident) => {
        impl crate::pwm::SealedOutputPin for crate::peripherals::$pin {
            #[inline(always)]
            fn output(&self) -> usize {
                $output
            }
            #[inline(always)]
            fn func(&self) -> crate::pac::iocon::vals::Func {
                crate::pac::iocon::vals::Func::$func
            }
        }
        impl crate::pwm::OutputPin for crate::peripherals::$pin {}
    };
}
