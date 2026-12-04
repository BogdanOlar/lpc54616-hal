//! `embassy-time` driver on a CTIMER (features `time-driver-ctimer0` … `time-driver-ctimer4`), ticking at 1 MHz.
//!
//! The timer runs free with its prescaler set for 1 MHz, so its 32-bit counter wraps every 71.6 minutes. A 32-bit
//! `period` counts half-laps, as in embassy-stm32's timer driver: MR0 = 0 (the wrap) and MR1 = 0x8000_0000 (half way)
//! interrupt, and the period is even while the counter is in the lower half, odd in the upper half. `now()` reads the
//! period, then the counter, and `calc_now` fixes up a period update it raced with. The period handlers are
//! idempotent (the wrap match only moves an odd period on, the half match only an even one), so the match on
//! MR0 = 0 that may fire as the counter starts can't skew the time. MR2 is the alarm; it is only enabled when the alarm
//! is less than 3/4 of a lap ahead, and re-checked at every half-lap.
//!
//! Clocks: CTIMER0..2 run on the AHB clock (the prescaler is set from [`crate::clocks::ahb_clk`] by `init`); CTIMER3/4
//! sit behind the asynchronous APB bridge, which this driver enables and clocks from the FRO 12 MHz (that clock must
//! stay on). The timer used here is not in [`crate::Peripherals`], and its interrupt handler is defined here: binding
//! it again with `bind_interrupts!` gives a duplicate-symbol link error.

use core::cell::{Cell, RefCell};
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering, compiler_fence};
use core::task::Waker;

use critical_section::{CriticalSection, Mutex};
use embassy_hal_internal::interrupt::InterruptExt;
use embassy_time_driver::Driver;
use embassy_time_queue_utils::Queue;

// Two time drivers would define `instance` twice: say so before rustc does.
#[cfg(any(
    all(feature = "time-driver-ctimer0", feature = "time-driver-ctimer1"),
    all(feature = "time-driver-ctimer0", feature = "time-driver-ctimer2"),
    all(feature = "time-driver-ctimer0", feature = "time-driver-ctimer3"),
    all(feature = "time-driver-ctimer0", feature = "time-driver-ctimer4"),
    all(feature = "time-driver-ctimer1", feature = "time-driver-ctimer2"),
    all(feature = "time-driver-ctimer1", feature = "time-driver-ctimer3"),
    all(feature = "time-driver-ctimer1", feature = "time-driver-ctimer4"),
    all(feature = "time-driver-ctimer2", feature = "time-driver-ctimer3"),
    all(feature = "time-driver-ctimer2", feature = "time-driver-ctimer4"),
    all(feature = "time-driver-ctimer3", feature = "time-driver-ctimer4")
))]
compile_error!("enable only one time-driver-* feature");

const _: () = core::assert!(
    cfg!(feature = "time-driver-ctimer0") as u8
        + cfg!(feature = "time-driver-ctimer1") as u8
        + cfg!(feature = "time-driver-ctimer2") as u8
        + cfg!(feature = "time-driver-ctimer3") as u8
        + cfg!(feature = "time-driver-ctimer4") as u8
        == 1,
    "enable exactly one time-driver-* feature"
);

const TICK_HZ: u32 = 1_000_000;
const _: () = core::assert!(embassy_time_driver::TICK_HZ == TICK_HZ as u64);

/// Match register numbers.
const MR_WRAP: usize = 0;
const MR_HALF: usize = 1;
const MR_ALARM: usize = 2;

const HALF_COUNTER: u32 = 1 << 31;
const PERIOD_TICKS: u64 = 1 << 31;
/// Enable the alarm match only when the alarm is less than this far ahead, so it can't match a lap early.
const ARM_AHEAD: u64 = 3 << 30;

/// The timer instance chosen by the feature: its registers, its interrupt, and how to clock and reset it.
macro_rules! instance {
    ($feature:literal, $regs:ident, $irq:ident, sync, $clk:ident, $rst:ident) => {
        #[cfg(feature = $feature)]
        mod instance {
            use crate::pac;

            pub(super) const REGS: pac::ctimer::Ctimer = pac::$regs;
            pub(super) const IRQ: pac::Interrupt = pac::Interrupt::$irq;

            /// Clock the timer and pulse its reset. Returns its clock in Hz.
            pub(super) fn enable_and_reset() -> u32 {
                pac::SYSCON.ahbclkctrlset1().write(|w| w.$clk(true));
                pac::SYSCON.presetctrlset1().write(|w| w.$rst(true));
                pac::SYSCON.presetctrlclr1().write(|w| w.$rst(true));
                crate::clocks::ahb_clk()
            }

            #[unsafe(no_mangle)]
            unsafe extern "C" fn $irq() {
                super::DRIVER.on_interrupt();
            }
        }
    };
    ($feature:literal, $regs:ident, $irq:ident, async, $bit:ident) => {
        #[cfg(feature = $feature)]
        mod instance {
            use crate::pac;

            pub(super) const REGS: pac::ctimer::Ctimer = pac::$regs;
            pub(super) const IRQ: pac::Interrupt = pac::Interrupt::$irq;

            /// Enable the asynchronous APB bridge (every ASYNC_SYSCON access stalls the bus until then), clock it from
            /// the FRO 12 MHz, clock the timer and pulse its reset. Returns its clock in Hz.
            pub(super) fn enable_and_reset() -> u32 {
                pac::SYSCON.asyncapbctrl().write(|w| w.set_enable(true));
                pac::ASYNC_SYSCON
                    .asyncapbclksela()
                    .write(|w| w.set_sel(pac::async_syscon::vals::Asyncapbclksela::Fro12Mhz));
                pac::ASYNC_SYSCON.asyncapbclkctrlset().write(|w| w.$bit(true));
                pac::ASYNC_SYSCON.asyncpresetctrlset().write(|w| w.$bit(true));
                pac::ASYNC_SYSCON.asyncpresetctrlclr().write(|w| w.$bit(true));
                crate::clocks::FRO_12M_HZ
            }

            #[unsafe(no_mangle)]
            unsafe extern "C" fn $irq() {
                super::DRIVER.on_interrupt();
            }
        }
    };
}

instance!(
    "time-driver-ctimer0",
    CTIMER0,
    CTIMER0,
    sync,
    set_ctimer0,
    set_ctimer0_rst
);
instance!(
    "time-driver-ctimer1",
    CTIMER1,
    CTIMER1,
    sync,
    set_ctimer1,
    set_ctimer1_rst
);
instance!(
    "time-driver-ctimer2",
    CTIMER2,
    CTIMER2,
    sync,
    set_ctimer2,
    set_ctimer2_rst
);
instance!("time-driver-ctimer3", CTIMER3, CTIMER3, async, set_ctimer3);
instance!("time-driver-ctimer4", CTIMER4, CTIMER4, async, set_ctimer4);

/// Time in ticks from the half-lap count and the counter (see the module docs).
fn calc_now(period: u32, counter: u32) -> u64 {
    ((period as u64) << 31) + ((counter ^ ((period & 1) << 31)) as u64)
}

struct CtimerDriver {
    /// Half-laps of the counter since `init`. Only the interrupt handler writes it.
    period: AtomicU32,
    /// `init` has run: before that the timer may be unclocked (CTIMER3/4: async APB bridge off, where a read stalls
    /// the bus), so `now()` must not read it. A `defmt` timestamp calls `now()` from the first log line on, and
    /// `clocks::init` logs before the time driver starts.
    running: AtomicBool,
    /// The armed alarm (`u64::MAX`: none).
    alarm: Mutex<Cell<u64>>,
    queue: Mutex<RefCell<Queue>>,
}

embassy_time_driver::time_driver_impl!(static DRIVER: CtimerDriver = CtimerDriver {
    period: AtomicU32::new(0),
    running: AtomicBool::new(false),
    alarm: Mutex::new(Cell::new(u64::MAX)),
    queue: Mutex::new(RefCell::new(Queue::new())),
});

impl CtimerDriver {
    fn init(&'static self) {
        let r = instance::REGS;
        let clk = instance::enable_and_reset();
        assert!(
            clk >= TICK_HZ && clk.is_multiple_of(TICK_HZ),
            "time driver: the timer clock must be a multiple of 1 MHz"
        );

        // Held in reset (and stopped) while it is set up.
        r.tcr().write(|w| w.set_crst(true));
        r.pr().write_value(clk / TICK_HZ - 1);
        r.mr(MR_WRAP).write_value(0);
        r.mr(MR_HALF).write_value(HALF_COUNTER);
        r.mcr().write(|w| {
            w.set_mri(MR_WRAP, true);
            w.set_mri(MR_HALF, true);
        });
        r.ir().write_value(r.ir().read());

        instance::IRQ.unpend();
        // SAFETY: the handler is defined in `instance`; the driver state is ready.
        unsafe { instance::IRQ.enable() };

        r.tcr().write(|w| w.set_cen(true));
        self.running.store(true, Ordering::Release);
    }

    fn on_interrupt(&self) {
        let r = instance::REGS;
        critical_section::with(|cs| {
            // W1C: clear exactly the flags handled here.
            let ir = r.ir().read();
            r.ir().write_value(ir);

            let period = self.period.load(Ordering::Relaxed);
            if ir.mrint(MR_WRAP) && period & 1 == 1 {
                self.next_period(cs, period + 1);
            }
            let period = self.period.load(Ordering::Relaxed);
            if ir.mrint(MR_HALF) && period & 1 == 0 {
                self.next_period(cs, period + 1);
            }
            if ir.mrint(MR_ALARM) && r.mcr().read().mri(MR_ALARM) {
                self.trigger_alarm(cs);
            }
        })
    }

    fn next_period(&self, cs: CriticalSection, period: u32) {
        self.period.store(period, Ordering::Relaxed);
        let t = (period as u64) * PERIOD_TICKS;
        if self.alarm.borrow(cs).get() < t + ARM_AHEAD {
            // `set_alarm` already wrote MR2.
            instance::REGS.mcr().modify(|w| w.set_mri(MR_ALARM, true));
        }
    }

    fn trigger_alarm(&self, cs: CriticalSection) {
        let mut next = self.queue.borrow(cs).borrow_mut().next_expiration(self.now());
        while !self.set_alarm(cs, next) {
            next = self.queue.borrow(cs).borrow_mut().next_expiration(self.now());
        }
    }

    /// Arm the alarm for `timestamp`. Returns false if it has already passed (then nothing is armed).
    fn set_alarm(&self, cs: CriticalSection, timestamp: u64) -> bool {
        let r = instance::REGS;
        let alarm = self.alarm.borrow(cs);
        alarm.set(timestamp);

        let t = self.now();
        if timestamp <= t {
            r.mcr().modify(|w| w.set_mri(MR_ALARM, false));
            alarm.set(u64::MAX);
            return false;
        }

        r.mr(MR_ALARM).write_value(timestamp as u32);
        // Drop a stale match flag, then enable the match only if it can't hit a lap early (`next_period` enables it
        // otherwise).
        r.ir().write(|w| w.set_mrint(MR_ALARM, true));
        r.mcr().modify(|w| w.set_mri(MR_ALARM, timestamp - t < ARM_AHEAD));

        // The counter may have passed the match value while it was being set.
        if timestamp <= self.now() {
            r.mcr().modify(|w| w.set_mri(MR_ALARM, false));
            alarm.set(u64::MAX);
            return false;
        }
        true
    }
}

impl Driver for CtimerDriver {
    fn now(&self) -> u64 {
        if !self.running.load(Ordering::Acquire) {
            return 0;
        }
        let period = self.period.load(Ordering::Relaxed);
        compiler_fence(Ordering::Acquire);
        let counter = instance::REGS.tc().read();
        calc_now(period, counter)
    }

    fn schedule_wake(&self, at: u64, waker: &Waker) {
        critical_section::with(|cs| {
            let mut queue = self.queue.borrow(cs).borrow_mut();
            if queue.schedule_wake(at, waker) {
                let mut next = queue.next_expiration(self.now());
                while !self.set_alarm(cs, next) {
                    next = queue.next_expiration(self.now());
                }
            }
        })
    }
}

/// Start the timer. Called by [`crate::init`] after the clocks are set up.
pub(crate) fn init() {
    DRIVER.init();
}
