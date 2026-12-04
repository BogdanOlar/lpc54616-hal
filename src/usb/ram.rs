//! USB1's 8 KB RAM (`0x4010_0000`): the endpoint command/status list and every endpoint buffer.
//!
//! The controller reads both only from here (UM10912 39.6.3/39.6.4): EPLISTSTART has its top 12 bits fixed to
//! `0x401`, and the buffer address offsets (bits 16:6) count from DATABUFSTART, which stays at the RAM's start.
//!
//! Layout (offsets from `BASE`):
//!
//! | Offset | Size | What |
//! |---|---|---|
//! | `0x000` | 96 B | Endpoint command/status list (256-byte aligned): 2 words per physical endpoint |
//! | `0x080` | 64 B | SETUP bytes (8 used) |
//! | `0x0C0` | 64 B | EP0 OUT |
//! | `0x100` | 64 B | EP0 IN |
//! | `0x140` | … | Other endpoints, one buffer each, max packet size rounded up to 64 B, in allocation order |
//!
//! Only buffer 0 of each endpoint is used (no double buffering, EPBUFCFG = 0); buffer 1's word holds the Disabled
//! bit.

use core::ptr;
use core::sync::atomic::{Ordering, fence};

/// Start of the USB RAM.
pub(crate) const BASE: usize = 0x4010_0000;
/// Size of the USB RAM.
pub(crate) const SIZE: usize = 0x2000;

/// The endpoint command/status list (EPLISTSTART).
pub(crate) const LIST: usize = BASE;
/// Buffer for the 8 SETUP bytes.
pub(crate) const SETUP_BUF: usize = BASE + 0x080;
/// EP0 OUT buffer (64 bytes, the control endpoint's maximum).
pub(crate) const EP0_OUT_BUF: usize = BASE + 0x0C0;
/// EP0 IN buffer.
pub(crate) const EP0_IN_BUF: usize = BASE + 0x100;
/// Offset of the first buffer for the other endpoints.
pub(crate) const FIRST_FREE: usize = 0x140;

// Command/status word (UM10912 fig. 173, table 947), high-speed layout.
/// Active: the hardware may use the buffer. Software sets it; the hardware clears it (except on EP0).
pub(crate) const A: u32 = 1 << 31;
/// Disabled.
pub(crate) const D: u32 = 1 << 30;
/// Stall (only sent while Active is 0).
pub(crate) const S: u32 = 1 << 29;
/// Toggle reset: the toggle takes the value of TV.
pub(crate) const TR: u32 = 1 << 28;
/// Rate feedback (generic endpoints) / toggle value (EP0) / interrupt (periodic endpoints).
pub(crate) const RF_TV: u32 = 1 << 27;
/// Endpoint type: 0 = generic (bulk), 1 = periodic (interrupt or isochronous).
pub(crate) const T: u32 = 1 << 26;
const NBYTES_SHIFT: u32 = 11;
const NBYTES_MASK: u32 = 0x7FFF;
const OFFSET_MASK: u32 = 0x7FF;

// Each command/status word is one of the list's 24 words.
const _: () = core::assert!(LIST.is_multiple_of(256));
const _: () =
    core::assert!(SETUP_BUF.is_multiple_of(64) && EP0_OUT_BUF.is_multiple_of(64) && EP0_IN_BUF.is_multiple_of(64));
const _: () = core::assert!(SETUP_BUF - LIST >= 24 * 4);
const _: () = core::assert!(FIRST_FREE == EP0_IN_BUF - BASE + 64);

/// Address offset field for a buffer at `addr` (64-byte aligned, in the USB RAM): address bits 16:6.
pub(crate) const fn offset(addr: usize) -> u32 {
    ((addr >> 6) as u32) & OFFSET_MASK
}

/// NBytes field of a command/status word.
pub(crate) const fn nbytes(word: u32) -> u16 {
    ((word >> NBYTES_SHIFT) & NBYTES_MASK) as u16
}

/// A command/status word with NBytes = `n` (the other fields 0).
pub(crate) const fn with_nbytes(n: u16) -> u32 {
    (n as u32 & NBYTES_MASK) << NBYTES_SHIFT
}

/// Index of buffer 0's word of physical endpoint `n` (= 2 * logical + IN). For EP0 OUT the next word holds the
/// SETUP buffer's address offset.
pub(crate) const fn word_index(n: usize) -> usize {
    2 * n
}

/// Reads list word `idx`.
pub(crate) fn read(idx: usize) -> u32 {
    // SAFETY: `idx` < 24, inside the list, which the controller and this driver share; aligned.
    unsafe { ptr::read_volatile((LIST as *const u32).add(idx)) }
}

/// Writes list word `idx`. Everything written to the endpoint's buffer before is visible to the controller first.
pub(crate) fn write(idx: usize, value: u32) {
    fence(Ordering::SeqCst);
    // SAFETY: as in `read`.
    unsafe { ptr::write_volatile((LIST as *mut u32).add(idx), value) }
}

/// Copies `data` into the buffer at `addr`.
///
/// # Safety
///
/// `addr..addr + data.len()` is a buffer of this driver in the USB RAM that the controller doesn't use right now
/// (its endpoint isn't Active).
pub(crate) unsafe fn copy_to(addr: usize, data: &[u8]) {
    unsafe { ptr::copy_nonoverlapping(data.as_ptr(), addr as *mut u8, data.len()) };
    fence(Ordering::SeqCst);
}

/// Copies the start of the buffer at `addr` into `buf`.
///
/// # Safety
///
/// As [`copy_to`].
pub(crate) unsafe fn copy_from(addr: usize, buf: &mut [u8]) {
    fence(Ordering::SeqCst);
    unsafe { ptr::copy_nonoverlapping(addr as *const u8, buf.as_mut_ptr(), buf.len()) };
}

/// Zeroes the whole USB RAM (as Zephyr's board code and the SDK do before use).
pub(crate) fn zero() {
    for i in 0..SIZE / 4 {
        // SAFETY: inside the USB RAM, aligned; called before the controller is enabled.
        unsafe { ptr::write_volatile((BASE as *mut u32).add(i), 0) };
    }
    fence(Ordering::SeqCst);
}
