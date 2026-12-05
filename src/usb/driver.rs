//! The `embassy-usb-driver` implementation for the IP3511 high-speed device controller.
//!
//! The interrupt handler ([`on_interrupt`]) does the bookkeeping: it reads and clears INTSTAT, records completed
//! transfers in [`State`] (`armed` -> `done`), handles bus resets, starts and ends the USB.15 hold, and wakes the
//! futures. The futures arm endpoints and consume completions. Every write to an endpoint's command/status word that
//! can race the handler happens in a critical section.
//!
//! Physical endpoint numbers: n = 2 * logical + 1 for IN (UM10912 table 932), as the PAC's field arrays
//! (`intstat.ep_int(n)`); `State`'s bit masks use the same numbering.

use core::future::poll_fn;
use core::marker::PhantomData;
use core::sync::atomic::Ordering::Relaxed;
use core::sync::atomic::{AtomicBool, AtomicU8, AtomicU16, AtomicU32};
use core::task::{Context, Poll};

use embassy_hal_internal::Peri;
use embassy_sync::waitqueue::AtomicWaker;
use embassy_usb_driver::{
    self as driver, Direction, EndpointAddress, EndpointAllocError, EndpointError, EndpointInfo, EndpointType, Event,
    Unsupported,
};

use super::ram::{self, A, D, RF_TV, S, TR};
use super::{Config, Instance, Usb15Stats, Usb15Workaround, power_up};
use crate::interrupt::typelevel::{Binding, Handler, Interrupt as _};
use crate::pac::usbhsd::Usbhsd;
use crate::pac::usbhsd::regs::{Devcmdstat, Epbufcfg, Epinuse, Epskip, Intstat};

/// Logical endpoints (EP0 and 1..=5).
const EP_COUNT: usize = 6;
/// Physical endpoints.
const PHYS_COUNT: usize = 2 * EP_COUNT;
/// Endpoint interrupt bits of INTSTAT/INTEN (physical endpoints).
const EP_INT_MASK: u32 = (1 << PHYS_COUNT) - 1;
/// Max packet size of EP0 (high speed requires 64).
const CONTROL_MPS: u16 = 64;
/// Max packet size the driver accepts for other endpoints (bulk at high speed; buffers are single).
const MAX_MPS: u16 = 512;

const EV_RESET: u32 = 1 << 0;
const EV_SUSPEND: u32 = 1 << 1;
const EV_RESUME: u32 = 1 << 2;

const USB15_OFF: u8 = 0;
const USB15_HOLD: u8 = 1;
const USB15_HOLD_AND_SKIP: u8 = 2;

const fn bit(n: usize) -> u32 {
    1 << n
}

/// Physical endpoint number of an endpoint address.
fn phys(addr: EndpointAddress) -> usize {
    2 * addr.index() + addr.is_in() as usize
}

/// Command/status word index of physical endpoint `n`'s buffer 0.
fn wi(n: usize) -> usize {
    ram::word_index(n)
}

// ==== Shared state ===================================================================================================

/// State shared between the interrupt handler and the futures.
pub(crate) struct State {
    bus_waker: AtomicWaker,
    ep_wakers: [AtomicWaker; PHYS_COUNT],
    /// `EV_*` bus events for `Bus::poll`.
    events: AtomicU32,
    /// Bus resets so far: control transfers in progress end when it changes.
    resets: AtomicU32,
    /// A SETUP packet waits for `ControlPipe::setup`.
    setup: AtomicBool,
    /// Endpoints enabled by `endpoint_set_enabled` (not EP0).
    enabled: AtomicU32,
    /// Endpoints stalled by `endpoint_set_stalled` (not EP0).
    stalled: AtomicU32,
    /// Endpoints the driver armed (Active set) whose transfer hasn't completed.
    armed: AtomicU32,
    /// Endpoints whose transfer completed, not yet taken by the future.
    done: AtomicU32,
    /// Endpoints whose next arming resets the data toggle to DATA0 (after enabling or clearing a halt).
    toggle_reset: AtomicU32,
    /// Per physical endpoint: the fixed part of its command/status word (buffer offset, type bits).
    cfg: [AtomicU32; PHYS_COUNT],
    /// Per physical endpoint: the word it was last armed with.
    armed_word: [AtomicU32; PHYS_COUNT],
    /// Per physical (OUT) endpoint: length of the last packet received.
    rx_len: [AtomicU16; PHYS_COUNT],
    /// `USB15_*` mode.
    usb15: AtomicU8,
    /// USB.15: an OUT of 4 + 8·N bytes came, and no IN token since. IN endpoints aren't armed with data meanwhile.
    hold: AtomicBool,
    /// USB.15: armed IN endpoints the handler asked the controller to skip.
    skipped: AtomicU32,
    /// USB.15: skipped IN endpoints whose packet didn't go out, to re-arm when the hold ends.
    parked: AtomicU32,
    holds: AtomicU32,
    skips: AtomicU32,
    skips_too_late: AtomicU32,
}

impl State {
    pub(crate) const fn new() -> Self {
        Self {
            bus_waker: AtomicWaker::new(),
            ep_wakers: [const { AtomicWaker::new() }; PHYS_COUNT],
            events: AtomicU32::new(0),
            resets: AtomicU32::new(0),
            setup: AtomicBool::new(false),
            enabled: AtomicU32::new(0),
            stalled: AtomicU32::new(0),
            armed: AtomicU32::new(0),
            done: AtomicU32::new(0),
            toggle_reset: AtomicU32::new(0),
            cfg: [const { AtomicU32::new(0) }; PHYS_COUNT],
            armed_word: [const { AtomicU32::new(0) }; PHYS_COUNT],
            rx_len: [const { AtomicU16::new(0) }; PHYS_COUNT],
            usb15: AtomicU8::new(USB15_OFF),
            hold: AtomicBool::new(false),
            skipped: AtomicU32::new(0),
            parked: AtomicU32::new(0),
            holds: AtomicU32::new(0),
            skips: AtomicU32::new(0),
            skips_too_late: AtomicU32::new(0),
        }
    }

    pub(crate) fn usb15_stats(&self) -> Usb15Stats {
        Usb15Stats {
            holds: self.holds.load(Relaxed),
            skips: self.skips.load(Relaxed),
            skips_too_late: self.skips_too_late.load(Relaxed),
        }
    }

    /// Forgets every transfer: bus reset or driver start.
    fn clear_endpoints(&self) {
        self.setup.store(false, Relaxed);
        self.enabled.store(0, Relaxed);
        self.stalled.store(0, Relaxed);
        self.armed.store(0, Relaxed);
        self.done.store(0, Relaxed);
        self.toggle_reset.store(0, Relaxed);
        self.skipped.store(0, Relaxed);
        self.parked.store(0, Relaxed);
    }

    fn wake_all_endpoints(&self) {
        for w in &self.ep_wakers {
            w.wake();
        }
    }
}

/// Writes DEVCMDSTAT with `f` applied to its value, leaving the write-1-to-clear flags alone (PAC WARNING).
fn devcmdstat_modify(r: Usbhsd, f: impl FnOnce(&mut Devcmdstat)) {
    r.devcmdstat().modify(|w| {
        w.set_setup(false);
        w.set_dcon_c(false);
        w.set_dsus_c(false);
        w.set_dres_c(false);
        f(w);
    });
}

/// Endpoint list as after a bus reset (UM10912 table 947: "When a bus reset is received, firmware must set the
/// disable bit of all endpoints"): EP0 inactive with its SETUP buffer, every other endpoint disabled.
fn reset_endpoint_list() {
    ram::write(wi(0), 0);
    ram::write(wi(0) + 1, ram::offset(ram::SETUP_BUF));
    ram::write(wi(1), 0);
    ram::write(wi(1) + 1, 0);
    for idx in wi(2)..wi(PHYS_COUNT) {
        ram::write(idx, D);
    }
}

/// Waits (briefly) for the controller to clear Active after an endpoint interrupt: lpc55-hal saw the interrupt
/// before the Active bit. False if it stays set, i.e. the interrupt was a NAK notification.
fn wait_inactive(n: usize) -> bool {
    for _ in 0..32 {
        if ram::read(wi(n)) & A == 0 {
            return true;
        }
    }
    false
}

/// Takes back an active endpoint's buffer (EPSKIP) and waits until the controller has done it.
fn deactivate(r: Usbhsd, n: usize) {
    if ram::read(wi(n)) & A != 0 {
        r.epskip().write_value(Epskip(bit(n)));
        for _ in 0..10_000 {
            if r.epskip().read().0 & bit(n) == 0 {
                break;
            }
        }
    }
}

// ==== Interrupt handler ==============================================================================================

/// Interrupt handler: bind it to the instance's interrupt (`USB1`) with [`bind_interrupts!`](crate::bind_interrupts).
pub struct InterruptHandler<T: Instance> {
    _instance: PhantomData<T>,
}

impl<T: Instance> Handler<T::Interrupt> for InterruptHandler<T> {
    unsafe fn on_interrupt() {
        on_interrupt::<T>();
    }
}

/// The interrupt handler's work. Also run from the futures, in a critical section, before an IN endpoint is armed
/// (USB.15: an OUT that completed just before must start its hold first).
fn on_interrupt<T: Instance>() {
    let r = T::regs();
    let s = T::state();

    let int = r.intstat().read();
    r.intstat().write_value(int);

    if int.dev_int() {
        device_event(r, s);
    }
    let eps = int.0 & EP_INT_MASK;
    // IN events first: one that comes in the same batch as an OUT of a USB.15 length can't be known to come after
    // it, so it mustn't end that OUT's hold.
    for n in (1..PHYS_COUNT).step_by(2) {
        if eps & bit(n) != 0 {
            in_event(r, s, n);
        }
    }
    for n in (0..PHYS_COUNT).step_by(2) {
        if eps & bit(n) != 0 {
            out_event(r, s, n);
        }
    }
    rearm_parked(r, s);
}

fn device_event(r: Usbhsd, s: &State) {
    let d = r.devcmdstat().read();
    // Write the change flags back as read: clears the ones that are set. SETUP is the control pipe's to clear.
    let mut w = d;
    w.set_setup(false);
    r.devcmdstat().write_value(w);

    if d.dres_c() {
        reset_endpoint_list();
        s.clear_endpoints();
        if s.hold.swap(false, Relaxed) {
            devcmdstat_modify(r, |w| {
                w.set_intonnak_ai(false);
                w.set_intonnak_ci(false);
            });
        }
        r.intstat().write_value(Intstat(EP_INT_MASK));
        s.resets.fetch_add(1, Relaxed);
        s.events.fetch_or(EV_RESET, Relaxed);
        s.wake_all_endpoints();
        debug!("USB: bus reset, speed {:?}", d.speed());
    }
    if d.dsus_c() {
        s.events
            .fetch_or(if d.dsus() { EV_SUSPEND } else { EV_RESUME }, Relaxed);
    }
    if d.dcon_c() {
        debug!("USB: VBUS lost, disconnected");
    }
    s.bus_waker.wake();
}

fn in_event(r: Usbhsd, s: &State, n: usize) {
    let b = bit(n);
    // Whether this event is an IN token from the host (data sent or NAKed), which ends a USB.15 hold.
    let mut token = true;
    if s.skipped.load(Relaxed) & b != 0 {
        // Our USB.15 skip finished, or the packet went out before it.
        s.skipped.fetch_and(!b, Relaxed);
        let w = ram::read(wi(n));
        if w & A == 0 && ram::nbytes(w) == ram::nbytes(s.armed_word[n].load(Relaxed)) {
            s.parked.fetch_or(b, Relaxed);
            s.skips.fetch_add(1, Relaxed);
            token = false;
        } else {
            s.armed.fetch_and(!b, Relaxed);
            s.done.fetch_or(b, Relaxed);
            s.skips_too_late.fetch_add(1, Relaxed);
        }
    } else if s.armed.load(Relaxed) & b != 0 {
        if n == 1 {
            // EP0 IN: the hardware leaves Active set (UM10912 table 947). While SETUP is set it NAKs everything, so
            // an interrupt then is a NAK notification.
            if !r.devcmdstat().read().setup() {
                ram::write(wi(1), 0);
                s.armed.fetch_and(!b, Relaxed);
                s.done.fetch_or(b, Relaxed);
            }
        } else if wait_inactive(n) {
            s.armed.fetch_and(!b, Relaxed);
            s.done.fetch_or(b, Relaxed);
        }
    }
    if token && s.hold.load(Relaxed) {
        release_hold(r, s);
    }
    s.ep_wakers[n].wake();
}

fn out_event(r: Usbhsd, s: &State, n: usize) {
    let b = bit(n);
    if n == 0 && r.devcmdstat().read().setup() {
        s.setup.store(true, Relaxed);
        s.ep_wakers[0].wake();
        s.ep_wakers[1].wake();
        return;
    }
    if s.armed.load(Relaxed) & b != 0 {
        let w = ram::read(wi(n));
        if n == 0 {
            // EP0 OUT keeps Active set too.
            ram::write(wi(0), 0);
        } else if !wait_inactive(n) {
            return;
        }
        // USB.1: armed with the max packet size, the length is what's left of it.
        let len = ram::nbytes(s.armed_word[n].load(Relaxed)).saturating_sub(ram::nbytes(w));
        s.rx_len[n].store(len, Relaxed);
        s.armed.fetch_and(!b, Relaxed);
        s.done.fetch_or(b, Relaxed);
        if s.usb15.load(Relaxed) != USB15_OFF && len % 8 == 4 {
            start_hold(r, s);
        }
    }
    s.ep_wakers[n].wake();
}

/// USB.15: after an OUT of 4 + 8·N bytes, hold back IN data until an IN token has been NAKed.
fn start_hold(r: Usbhsd, s: &State) {
    s.holds.fetch_add(1, Relaxed);
    if !s.hold.swap(true, Relaxed) {
        devcmdstat_modify(r, |w| {
            w.set_intonnak_ai(true);
            w.set_intonnak_ci(true);
        });
    }
    if s.usb15.load(Relaxed) == USB15_HOLD_AND_SKIP {
        let taken = s.skipped.load(Relaxed) | s.parked.load(Relaxed);
        let armed = s.armed.load(Relaxed);
        let mut mask = 0;
        for n in (3..PHYS_COUNT).step_by(2) {
            let b = bit(n);
            if armed & b != 0
                && taken & b == 0
                && ram::nbytes(s.armed_word[n].load(Relaxed)) > 0
                && ram::read(wi(n)) & A != 0
            {
                mask |= b;
            }
        }
        if mask != 0 {
            s.skipped.fetch_or(mask, Relaxed);
            r.epskip().write_value(Epskip(mask));
        }
    }
}

fn release_hold(r: Usbhsd, s: &State) {
    s.hold.store(false, Relaxed);
    devcmdstat_modify(r, |w| {
        w.set_intonnak_ai(false);
        w.set_intonnak_ci(false);
    });
    for n in (1..PHYS_COUNT).step_by(2) {
        s.ep_wakers[n].wake();
    }
}

/// Re-arms the IN endpoints a USB.15 skip parked, once the hold is over.
fn rearm_parked(r: Usbhsd, s: &State) {
    let parked = s.parked.load(Relaxed);
    if parked == 0 || s.hold.load(Relaxed) {
        return;
    }
    let pending = r.epskip().read().0;
    for n in (3..PHYS_COUNT).step_by(2) {
        let b = bit(n);
        if parked & b != 0 && pending & b == 0 {
            s.parked.fetch_and(!b, Relaxed);
            ram::write(wi(n), s.armed_word[n].load(Relaxed));
        }
    }
}

// ==== Arming =========================================================================================================

/// The word that arms physical endpoint `n` with `len` bytes (consumes a pending toggle reset). Call in a critical
/// section.
fn arm_word(s: &State, n: usize, len: u16) -> u32 {
    let b = bit(n);
    let tr = if s.toggle_reset.fetch_and(!b, Relaxed) & b != 0 {
        TR
    } else {
        0
    };
    A | tr | ram::with_nbytes(len) | s.cfg[n].load(Relaxed)
}

fn arm(s: &State, n: usize, word: u32) {
    let b = bit(n);
    s.armed_word[n].store(word, Relaxed);
    s.done.fetch_and(!b, Relaxed);
    s.armed.fetch_or(b, Relaxed);
    ram::write(wi(n), word);
}

/// Arms OUT endpoint `n` to receive up to `len` bytes.
fn arm_out<T: Instance>(n: usize, len: u16) {
    critical_section::with(|_| {
        let s = T::state();
        let word = arm_word(s, n, len);
        arm(s, n, word);
    });
}

/// Arms IN endpoint `n` with `len` bytes (already in its buffer), unless USB.15 holds IN data back. True if armed.
fn arm_in<T: Instance>(n: usize, len: u16) -> bool {
    critical_section::with(|_| {
        let s = T::state();
        if s.usb15.load(Relaxed) != USB15_OFF {
            // An OUT may have completed since the last interrupt: let it start its hold first.
            on_interrupt::<T>();
            if len > 0 && s.hold.load(Relaxed) {
                return false;
            }
        }
        let word = arm_word(s, n, len);
        arm(s, n, word);
        true
    })
}

// ==== Driver =========================================================================================================

/// The USB device driver, for `embassy_usb::Builder::new`.
pub struct Driver<'d, T: Instance> {
    _instance: PhantomData<&'d mut T>,
    /// Logical endpoints allocated, per direction (bit i = endpoint i).
    alloc_in: u8,
    alloc_out: u8,
    /// Next free offset in the USB RAM.
    next_buf: usize,
}

impl<'d, T: Instance> Driver<'d, T> {
    /// Powers and clocks the controller (see the module docs, "Clocks"), zeroes the USB RAM and enables the
    /// controller, still disconnected (`embassy-usb` connects it with `Bus::enable`).
    ///
    /// Panics unless the system clock runs from a 12 MHz crystal at 90 MHz or more.
    pub fn new(
        usb: Peri<'d, T>,
        host: Peri<'d, T::Host>,
        _irq: impl Binding<T::Interrupt, InterruptHandler<T>> + 'd,
        config: Config,
    ) -> Self {
        let _ = (usb, host);
        let r = T::regs();
        let s = T::state();

        T::Interrupt::disable();
        power_up(config.clock_source);

        s.clear_endpoints();
        s.events.store(0, Relaxed);
        s.hold.store(false, Relaxed);
        s.usb15.store(
            match config.usb15 {
                Usb15Workaround::Off => USB15_OFF,
                Usb15Workaround::Hold => USB15_HOLD,
                Usb15Workaround::HoldAndSkip => USB15_HOLD_AND_SKIP,
            },
            Relaxed,
        );
        s.cfg[0].store(ram::offset(ram::EP0_OUT_BUF), Relaxed);
        s.cfg[1].store(ram::offset(ram::EP0_IN_BUF), Relaxed);

        // Fresh out of reset: DEV_EN and DCON are 0. List and buffers in the USB RAM, single buffering.
        r.epliststart()
            .write(|w| w.set_ep_list_prg(((ram::LIST >> 8) & 0xFFF) as u16));
        r.databufstart().write(|w| w.set_da_buf((ram::BASE >> 18) as u16));
        r.epinuse().write_value(Epinuse(0));
        r.epskip().write_value(Epskip(0));
        r.epbufcfg().write_value(Epbufcfg(0));
        reset_endpoint_list();

        r.intstat().write_value(Intstat(0xFFFF_FFFF));
        r.inten().write(|w| {
            w.set_dev_int_en(true);
            for n in 0..PHYS_COUNT {
                w.set_ep_int_en(n, true);
            }
        });
        // Enabled at address 0, no LPM, USB1_NEEDCLK kept high (no clock gating in suspend), as the SDK without its
        // low-power option.
        r.devcmdstat().write(|w| {
            w.set_dev_en(true);
            w.set_force_needclk(true);
            w.set_lpm_sup(false);
        });

        let info = r.info().read();
        debug!("USB: IP3511 {}.{}", info.majrev(), info.minrev());

        T::Interrupt::unpend();
        // SAFETY: the handler is bound (`_irq`) and the state is set up.
        unsafe { T::Interrupt::enable() };

        Self {
            _instance: PhantomData,
            alloc_in: 1,
            alloc_out: 1,
            next_buf: ram::FIRST_FREE,
        }
    }

    fn alloc<Dir>(
        &mut self,
        dir: Direction,
        ep_type: EndpointType,
        ep_addr: Option<EndpointAddress>,
        max_packet_size: u16,
        interval_ms: u8,
    ) -> Result<Endpoint<'d, T, Dir>, EndpointAllocError> {
        if !matches!(ep_type, EndpointType::Bulk | EndpointType::Interrupt)
            || max_packet_size == 0
            || max_packet_size > MAX_MPS
        {
            return Err(EndpointAllocError);
        }
        let used = match dir {
            Direction::In => &mut self.alloc_in,
            Direction::Out => &mut self.alloc_out,
        };
        let index = match ep_addr {
            Some(addr) => {
                let i = addr.index();
                if addr.direction() != dir || i == 0 || i >= EP_COUNT || *used & (1 << i) != 0 {
                    return Err(EndpointAllocError);
                }
                i
            }
            None => (1..EP_COUNT)
                .find(|&i| *used & (1 << i) == 0)
                .ok_or(EndpointAllocError)?,
        };
        let size = (max_packet_size as usize).next_multiple_of(64);
        if self.next_buf + size > ram::SIZE {
            return Err(EndpointAllocError);
        }
        let buf = ram::BASE + self.next_buf;
        self.next_buf += size;
        *used |= 1 << index;

        let addr = EndpointAddress::from_parts(index, dir);
        // Interrupt OUT endpoints are periodic (T, RF/TV = interrupt). Interrupt IN endpoints run as generic ones
        // (USB.13, see the module docs).
        let type_bits = match (ep_type, dir) {
            (EndpointType::Interrupt, Direction::Out) => ram::T | RF_TV,
            _ => 0,
        };
        T::state().cfg[phys(addr)].store(ram::offset(buf) | type_bits, Relaxed);
        trace!(
            "USB: endpoint {:02x} {:?} mps {} at {:04x}",
            u8::from(addr),
            ep_type,
            max_packet_size,
            buf - ram::BASE
        );

        Ok(Endpoint {
            _phantom: PhantomData,
            info: EndpointInfo {
                addr,
                ep_type,
                max_packet_size,
                interval_ms,
            },
            buf,
        })
    }
}

impl<'d, T: Instance> driver::Driver<'d> for Driver<'d, T> {
    type EndpointOut = Endpoint<'d, T, Out>;
    type EndpointIn = Endpoint<'d, T, In>;
    type ControlPipe = ControlPipe<'d, T>;
    type Bus = Bus<'d, T>;

    fn alloc_endpoint_out(
        &mut self,
        ep_type: EndpointType,
        ep_addr: Option<EndpointAddress>,
        max_packet_size: u16,
        interval_ms: u8,
    ) -> Result<Self::EndpointOut, EndpointAllocError> {
        self.alloc(Direction::Out, ep_type, ep_addr, max_packet_size, interval_ms)
    }

    fn alloc_endpoint_in(
        &mut self,
        ep_type: EndpointType,
        ep_addr: Option<EndpointAddress>,
        max_packet_size: u16,
        interval_ms: u8,
    ) -> Result<Self::EndpointIn, EndpointAllocError> {
        self.alloc(Direction::In, ep_type, ep_addr, max_packet_size, interval_ms)
    }

    fn start(self, control_max_packet_size: u16) -> (Self::Bus, Self::ControlPipe) {
        assert!(
            control_max_packet_size <= CONTROL_MPS,
            "EP0 max packet size must be <= 64"
        );
        (
            Bus {
                _instance: PhantomData,
                power_reported: false,
            },
            ControlPipe {
                _instance: PhantomData,
                max_packet_size: control_max_packet_size,
            },
        )
    }
}

// ==== Bus ============================================================================================================

/// Bus control, for `embassy-usb`.
pub struct Bus<'d, T: Instance> {
    _instance: PhantomData<&'d mut T>,
    power_reported: bool,
}

impl<T: Instance> driver::Bus for Bus<'_, T> {
    async fn enable(&mut self) {
        devcmdstat_modify(T::regs(), |w| w.set_dcon(true));
    }

    async fn disable(&mut self) {
        devcmdstat_modify(T::regs(), |w| w.set_dcon(false));
    }

    async fn poll(&mut self) -> Event {
        let s = T::state();
        poll_fn(|cx| {
            s.bus_waker.register(cx.waker());
            // Bus-powered: the power is there as long as the code runs.
            if !self.power_reported {
                self.power_reported = true;
                return Poll::Ready(Event::PowerDetected);
            }
            for (ev, event) in [
                (EV_RESET, Event::Reset),
                (EV_SUSPEND, Event::Suspend),
                (EV_RESUME, Event::Resume),
            ] {
                if s.events.fetch_and(!ev, Relaxed) & ev != 0 {
                    return Poll::Ready(event);
                }
            }
            Poll::Pending
        })
        .await
    }

    fn endpoint_set_enabled(&mut self, ep_addr: EndpointAddress, enabled: bool) {
        if ep_addr.index() == 0 {
            return;
        }
        let r = T::regs();
        let s = T::state();
        let n = phys(ep_addr);
        let b = bit(n);
        critical_section::with(|_| {
            deactivate(r, n);
            s.armed.fetch_and(!b, Relaxed);
            s.done.fetch_and(!b, Relaxed);
            s.skipped.fetch_and(!b, Relaxed);
            s.parked.fetch_and(!b, Relaxed);
            s.stalled.fetch_and(!b, Relaxed);
            if enabled {
                // Toggle reset to DATA0, here and with the first arming (the controller applies it when it next
                // processes the word).
                ram::write(wi(n), s.cfg[n].load(Relaxed) | TR);
                ram::write(wi(n) + 1, D);
                s.toggle_reset.fetch_or(b, Relaxed);
                s.enabled.fetch_or(b, Relaxed);
            } else {
                ram::write(wi(n), D);
                s.enabled.fetch_and(!b, Relaxed);
            }
        });
        trace!("USB: endpoint {:02x} enabled {}", u8::from(ep_addr), enabled);
        s.ep_wakers[n].wake();
    }

    fn endpoint_set_stalled(&mut self, ep_addr: EndpointAddress, stalled: bool) {
        let r = T::regs();
        let s = T::state();
        if ep_addr.index() == 0 {
            if stalled {
                critical_section::with(|_| {
                    ram::write(wi(0), S);
                    ram::write(wi(1), S);
                    s.armed.fetch_and(!0b11, Relaxed);
                });
            }
            return;
        }
        let n = phys(ep_addr);
        let b = bit(n);
        critical_section::with(|_| {
            if stalled {
                deactivate(r, n);
                ram::write(wi(n), s.cfg[n].load(Relaxed) | S);
                s.armed.fetch_and(!b, Relaxed);
                s.skipped.fetch_and(!b, Relaxed);
                s.parked.fetch_and(!b, Relaxed);
                s.stalled.fetch_or(b, Relaxed);
            } else if s.stalled.fetch_and(!b, Relaxed) & b != 0 {
                // Clear Feature (halt): unstall and reset the toggle to DATA0 (UM10912 39.7.5.3).
                ram::write(wi(n), s.cfg[n].load(Relaxed) | TR);
                s.toggle_reset.fetch_or(b, Relaxed);
            }
        });
        s.ep_wakers[n].wake();
    }

    fn endpoint_is_stalled(&mut self, ep_addr: EndpointAddress) -> bool {
        if ep_addr.index() == 0 {
            ram::read(wi(phys(ep_addr))) & S != 0
        } else {
            T::state().stalled.load(Relaxed) & bit(phys(ep_addr)) != 0
        }
    }

    async fn remote_wakeup(&mut self) -> Result<(), Unsupported> {
        // Erratum USB.3: the host sees a disconnect.
        Err(Unsupported)
    }
}

// ==== Endpoints ======================================================================================================

/// Marker for IN endpoints.
pub enum In {}
/// Marker for OUT endpoints.
pub enum Out {}

/// An endpoint other than EP0.
pub struct Endpoint<'d, T: Instance, Dir> {
    _phantom: PhantomData<(&'d mut T, Dir)>,
    info: EndpointInfo,
    /// Its buffer in the USB RAM.
    buf: usize,
}

impl<T: Instance, Dir> Endpoint<'_, T, Dir> {
    fn n(&self) -> usize {
        phys(self.info.addr)
    }

    /// Registers the waker; `Err(Disabled)` if the endpoint is disabled.
    fn check_enabled(&self, cx: &mut Context<'_>) -> Result<(), EndpointError> {
        let s = T::state();
        s.ep_wakers[self.n()].register(cx.waker());
        if s.enabled.load(Relaxed) & bit(self.n()) == 0 {
            Err(EndpointError::Disabled)
        } else {
            Ok(())
        }
    }
}

impl<T: Instance, Dir> driver::Endpoint for Endpoint<'_, T, Dir> {
    fn info(&self) -> &EndpointInfo {
        &self.info
    }

    async fn wait_enabled(&mut self) {
        poll_fn(|cx| match self.check_enabled(cx) {
            Ok(()) => Poll::Ready(()),
            Err(_) => Poll::Pending,
        })
        .await
    }
}

impl<T: Instance> driver::EndpointOut for Endpoint<'_, T, Out> {
    async fn read(&mut self, buf: &mut [u8]) -> Result<usize, EndpointError> {
        let s = T::state();
        let n = self.n();
        let b = bit(n);
        // Arm unless a packet is already in (or on its way, if an earlier read was dropped while armed).
        poll_fn(|cx| {
            self.check_enabled(cx)?;
            // In a critical section: the interrupt handler clears `armed` and sets `done` together, so a completion
            // between the two reads would look like "not armed, nothing in": arming again would lose the packet.
            critical_section::with(|_| {
                if s.done.load(Relaxed) & b != 0 {
                    return Poll::Ready(Ok(()));
                }
                if s.armed.load(Relaxed) & b == 0 && s.stalled.load(Relaxed) & b == 0 {
                    arm_out::<T>(n, self.info.max_packet_size);
                }
                Poll::Pending
            })
        })
        .await?;

        let len = s.rx_len[n].load(Relaxed) as usize;
        s.done.fetch_and(!b, Relaxed);
        if len > buf.len() {
            return Err(EndpointError::BufferOverflow);
        }
        // SAFETY: the endpoint isn't armed (only `read` arms it), so the controller leaves the buffer alone.
        unsafe { ram::copy_from(self.buf, &mut buf[..len]) };
        Ok(len)
    }
}

impl<T: Instance> driver::EndpointIn for Endpoint<'_, T, In> {
    async fn write(&mut self, buf: &[u8]) -> Result<(), EndpointError> {
        if buf.len() > self.info.max_packet_size as usize {
            return Err(EndpointError::BufferOverflow);
        }
        let s = T::state();
        let n = self.n();
        let b = bit(n);

        // A packet from a dropped write may still be armed.
        poll_fn(|cx| {
            self.check_enabled(cx)?;
            if s.armed.load(Relaxed) & b != 0 {
                Poll::Pending
            } else {
                Poll::Ready(Ok(()))
            }
        })
        .await?;

        // SAFETY: not armed, and only `write` arms it.
        unsafe { ram::copy_to(self.buf, buf) };

        poll_fn(|cx| {
            self.check_enabled(cx)?;
            if s.stalled.load(Relaxed) & b == 0 && arm_in::<T>(n, buf.len() as u16) {
                Poll::Ready(Ok(()))
            } else {
                Poll::Pending
            }
        })
        .await?;

        poll_fn(|cx| {
            self.check_enabled(cx)?;
            // In a critical section: the interrupt handler clears `armed` and sets `done` together, so a completion
            // between the two reads would look like "not armed, not done": a stall.
            critical_section::with(|_| {
                if s.done.fetch_and(!b, Relaxed) & b != 0 {
                    Poll::Ready(Ok(()))
                } else if s.armed.load(Relaxed) & b == 0 {
                    // Taken back by a stall.
                    Poll::Ready(Err(EndpointError::Disabled))
                } else {
                    Poll::Pending
                }
            })
        })
        .await
    }
}

// ==== Control pipe ===================================================================================================

/// EP0, for `embassy-usb`. Follows UM10912 figures 174 and 175.
pub struct ControlPipe<'d, T: Instance> {
    _instance: PhantomData<&'d mut T>,
    max_packet_size: u16,
}

impl<T: Instance> ControlPipe<'_, T> {
    /// Registers the waker on both EP0 directions; true if the control transfer was aborted by a new SETUP or a bus
    /// reset since `resets` was read.
    fn aborted(cx: &mut Context<'_>, resets: u32) -> bool {
        let s = T::state();
        s.ep_wakers[0].register(cx.waker());
        s.ep_wakers[1].register(cx.waker());
        s.setup.load(Relaxed) || s.resets.load(Relaxed) != resets
    }
}

impl<T: Instance> driver::ControlPipe for ControlPipe<'_, T> {
    fn max_packet_size(&self) -> usize {
        self.max_packet_size as usize
    }

    async fn setup(&mut self) -> [u8; 8] {
        let r = T::regs();
        let s = T::state();
        poll_fn(|cx| {
            s.ep_wakers[0].register(cx.waker());
            if s.setup.load(Relaxed) {
                Poll::Ready(())
            } else {
                Poll::Pending
            }
        })
        .await;

        let mut buf = [0; 8];
        critical_section::with(|_| {
            // Fig. 174: Active and Stall of both directions cleared, then the EP0 flags, then SETUP.
            ram::write(wi(0), 0);
            ram::write(wi(1), 0);
            s.armed.fetch_and(!0b11, Relaxed);
            s.done.fetch_and(!0b11, Relaxed);
            r.intstat().write(|w| {
                w.set_ep_int(0, true);
                w.set_ep_int(1, true);
            });
            // SAFETY: the controller only writes the SETUP buffer when a SETUP arrives, and NAKs while SETUP is set.
            unsafe { ram::copy_from(ram::SETUP_BUF, &mut buf) };
            s.setup.store(false, Relaxed);
            devcmdstat_modify(r, |w| w.set_setup(true));
            ram::write(wi(0) + 1, ram::offset(ram::SETUP_BUF));
        });
        trace!("USB: SETUP {:?}", buf);
        buf
    }

    async fn data_out(&mut self, buf: &mut [u8], _first: bool, _last: bool) -> Result<usize, EndpointError> {
        let s = T::state();
        let resets = s.resets.load(Relaxed);
        if s.setup.load(Relaxed) {
            return Err(EndpointError::Disabled);
        }
        // USB.1: always armed with the max packet size.
        arm_out::<T>(0, CONTROL_MPS);
        poll_fn(|cx| {
            if Self::aborted(cx, resets) {
                Poll::Ready(Err(EndpointError::Disabled))
            } else if s.done.load(Relaxed) & bit(0) != 0 {
                Poll::Ready(Ok(()))
            } else {
                Poll::Pending
            }
        })
        .await?;

        let len = s.rx_len[0].load(Relaxed) as usize;
        s.done.fetch_and(!bit(0), Relaxed);
        if len > buf.len() {
            return Err(EndpointError::BufferOverflow);
        }
        // SAFETY: EP0 OUT is inactive (the handler cleared it).
        unsafe { ram::copy_from(ram::EP0_OUT_BUF, &mut buf[..len]) };
        Ok(len)
    }

    async fn data_in(&mut self, data: &[u8], _first: bool, last: bool) -> Result<(), EndpointError> {
        if data.len() > self.max_packet_size as usize {
            return Err(EndpointError::BufferOverflow);
        }
        let s = T::state();
        let resets = s.resets.load(Relaxed);

        // The previous packet must be gone.
        poll_fn(|cx| {
            if Self::aborted(cx, resets) {
                Poll::Ready(Err(EndpointError::Disabled))
            } else if s.armed.load(Relaxed) & bit(1) == 0 {
                Poll::Ready(Ok(()))
            } else {
                Poll::Pending
            }
        })
        .await?;

        // SAFETY: EP0 IN isn't armed.
        unsafe { ram::copy_to(ram::EP0_IN_BUF, data) };

        poll_fn(|cx| {
            if Self::aborted(cx, resets) {
                Poll::Ready(Err(EndpointError::Disabled))
            } else if arm_in::<T>(1, data.len() as u16) {
                Poll::Ready(Ok(()))
            } else {
                Poll::Pending
            }
        })
        .await?;

        if last {
            // Status stage: accept the host's zero-length OUT.
            arm_out::<T>(0, 0);
        }
        Ok(())
    }

    async fn accept(&mut self) {
        let s = T::state();
        let resets = s.resets.load(Relaxed);
        // Status stage: a zero-length IN (never held back for USB.15: no data byte to corrupt).
        arm_in::<T>(1, 0);
        // Wait until the host has taken it (`accept_set_address` relies on that too).
        poll_fn(|cx| {
            if Self::aborted(cx, resets) || s.done.fetch_and(!bit(1), Relaxed) & bit(1) != 0 {
                Poll::Ready(())
            } else {
                Poll::Pending
            }
        })
        .await
    }

    async fn reject(&mut self) {
        let s = T::state();
        critical_section::with(|_| {
            ram::write(wi(0), S);
            ram::write(wi(1), S);
            s.armed.fetch_and(!0b11, Relaxed);
        });
    }

    async fn accept_set_address(&mut self, addr: u8) {
        // The address goes in before the status stage; the controller switches to it after (SDK
        // `USB_DeviceLpc3511IpControlPreSetDeviceAddress`).
        devcmdstat_modify(T::regs(), |w| w.set_dev_addr(addr));
        self.accept().await;
        debug!("USB: address {}", addr);
    }
}
