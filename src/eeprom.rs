//! EEPROM: **read-only** access to the 16 KB on-chip EEPROM (`0x4010_8000`, 128 pages of 128 bytes).
//!
//! The driver has no way to write, erase or program the EEPROM, on purpose: a board or product may keep data there
//! that can't be restored (a serial number or calibration data, for example), and a program command issued by
//! mistake takes effect at once. It only sets up the controller's clock divider and read wait states, and never touches the
//! registers that start a program cycle (`CMD`, `AUTOPROG`) or the write timing (`WSTATE`). Use the PAC for writes,
//! knowing the traps (the PAC's `eeprom` docs: the page that gets programmed is the one of the last AHB access).
//!
//! The NXP SDK's `EEPROM_Init` is **not** read-only: it ends by issuing an erase/program command (to "clear the
//! remaining write operation"). This driver does the read half of it only.
//!
//! ```rust,ignore
//! let eeprom = Eeprom::new(p.EEPROM);
//! let mut buf = [0u8; 20];
//! eeprom.read(0x100, &mut buf)?;
//! ```
//!
//! Reads go through the AHB as 32-bit words (as the reference code that reads this chip's EEPROM does), so any
//! offset and length works: the driver reads the aligned words around them. Bytes come out in memory order (each
//! word little-endian), as a byte-wise copy of the address range would give them.

use core::ptr;

use embassy_hal_internal::Peri;

use crate::{clocks, pac, peripherals};

/// Start of the EEPROM in the address space.
pub const BASE: usize = 0x4010_8000;
/// Size of the EEPROM in bytes.
pub const SIZE: usize = 16 * 1024;
/// Size of one page in bytes. The last page (`SIZE - PAGE_SIZE`) holds the controller's trim data.
pub const PAGE_SIZE: usize = 128;

/// Nominal EEPROM clock (UM10912 47.5.1.5: 800 to 1600 kHz, 1500 kHz nominal).
const EEPROM_CLK_HZ: u32 = 1_500_000;
/// Lowest EEPROM clock (UM10912 47.5.1.5).
const EEPROM_CLK_MIN_HZ: u32 = 800_000;

/// Read phase 1 must last at least 70 ns, read phase 2 at least 35 ns (data sheet table 23, `twait`). RWSTATE
/// counts both in system clock cycles.
const RPHASE1_NS: u32 = 70;
const RPHASE2_NS: u32 = 35;
/// RWSTATE's reset values (UM10912 table 1054), which are also the NXP SDK's defaults: 15 and 8 cycles, enough up
/// to 214 MHz. Never set below these: they are what has run on the board.
const RPHASE1_MIN_CYCLES: u32 = 15;
const RPHASE2_MIN_CYCLES: u32 = 8;

/// Wait after powering the EEPROM up (UM10912 47.5.1.6: 100 us after leaving power-down; twice that for margin).
const POWER_UP_US: u32 = 200;

/// An access outside the EEPROM.
#[derive(Debug, Copy, Clone, Eq, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct OutOfBounds;

/// The EEPROM, read-only.
///
/// While it exists, the EEPROM's clock is on. Dropping it turns the clock off again and leaves the EEPROM powered
/// (as after reset).
pub struct Eeprom<'d> {
    _peri: Peri<'d, peripherals::EEPROM>,
}

impl<'d> Eeprom<'d> {
    /// Turns the EEPROM's clock on, powers it up if it isn't, and sets the read timing for the current system clock
    /// (the clock that [`crate::init`] set up; the driver assumes it doesn't change while the `Eeprom` exists).
    ///
    /// Panics if no divider brings the system clock into the EEPROM's range (800 to 1500 kHz here), which only happens
    /// for system clocks below 3 MHz.
    pub fn new(peri: Peri<'d, peripherals::EEPROM>) -> Self {
        let sys = pac::SYSCON;
        let regs = pac::EEPROM;
        let hz = clocks::ahb_clk();

        // Clock first: the controller's registers don't respond without it.
        sys.ahbclkctrlset0().write(|w| w.set_eeprom(true));

        // Power: PDRUNCFG1 PD_EEPROM (the SDK's kPDRUNCFG_PD_EEPROM) and VD6, the EEPROM's supply (PDRUNCFG0 bit 29),
        // both on after reset; then the controller's own power-down bit (0 after reset).
        let mut powered_up = false;
        if sys.pdruncfg1().read().pden_eeprom() {
            sys.pdruncfgclr1().write(|w| w.set_pden_eeprom(true));
            powered_up = true;
        }
        if sys.pdruncfg0().read().pden_vd6() {
            sys.pdruncfgclr0().write(|w| w.set_pden_vd6(true));
            powered_up = true;
        }
        if regs.pwrdwn().read().pwrdwn() {
            regs.pwrdwn().write(|w| w.set_pwrdwn(false));
            powered_up = true;
        }
        if powered_up {
            cortex_m::asm::delay(hz / 1_000_000 * POWER_UP_US + 1);
        }

        // EEPROM clock = system clock / (CLKDIV + 1), the divider rounded up: at most 1.5 MHz, and at least 1 MHz for
        // any system clock from 3 MHz up (12 MHz -> 1.5 MHz, 180 MHz -> 1.5 MHz). Only a few odd clocks below that
        // land under 800 kHz.
        let div = hz.div_ceil(EEPROM_CLK_HZ);
        assert!(
            hz / div >= EEPROM_CLK_MIN_HZ,
            "EEPROM: no divider gives 800 to 1500 kHz from this system clock"
        );
        regs.clkdiv().write(|w| w.set_clkdiv((div - 1) as u16));

        // Read wait states, -1 encoded.
        let cycles = |ns: u32| (hz as u64 * ns as u64).div_ceil(1_000_000_000) as u32;
        let rphase1 = cycles(RPHASE1_NS).max(RPHASE1_MIN_CYCLES);
        let rphase2 = cycles(RPHASE2_NS).max(RPHASE2_MIN_CYCLES);
        regs.rwstate().write(|w| {
            w.set_rphase1((rphase1 - 1) as u8);
            w.set_rphase2((rphase2 - 1) as u8);
        });

        debug!(
            "EEPROM: clock {} Hz (CLKDIV {}), read wait states {}/{}",
            hz / div,
            div - 1,
            rphase1,
            rphase2
        );
        Self { _peri: peri }
    }

    /// Reads `buf.len()` bytes starting at byte `offset` from the EEPROM's start.
    ///
    /// Returns [`OutOfBounds`] (and reads nothing) if the range doesn't fit in the EEPROM.
    pub fn read(&self, offset: usize, buf: &mut [u8]) -> Result<(), OutOfBounds> {
        let end = offset.checked_add(buf.len()).ok_or(OutOfBounds)?;
        if end > SIZE {
            return Err(OutOfBounds);
        }
        // One word read per word touched; the first and last may be partial.
        let mut i = 0;
        while i < buf.len() {
            let addr = offset + i;
            let bytes = self.read_word_at(addr & !3).to_le_bytes();
            let from = addr & 3;
            let n = (4 - from).min(buf.len() - i);
            buf[i..i + n].copy_from_slice(&bytes[from..from + n]);
            i += n;
        }
        Ok(())
    }

    /// Reads words starting at the word index `word` (byte offset `4 * word`).
    ///
    /// Returns [`OutOfBounds`] (and reads nothing) if the range doesn't fit in the EEPROM.
    pub fn read_words(&self, word: usize, buf: &mut [u32]) -> Result<(), OutOfBounds> {
        let end = word.checked_add(buf.len()).ok_or(OutOfBounds)?;
        if end > SIZE / 4 {
            return Err(OutOfBounds);
        }
        for (i, w) in buf.iter_mut().enumerate() {
            *w = self.read_word_at(4 * (word + i));
        }
        Ok(())
    }

    /// Reads the word at the aligned byte offset `offset` (< `SIZE`).
    fn read_word_at(&self, offset: usize) -> u32 {
        debug_assert!(offset.is_multiple_of(4) && offset < SIZE);
        // SAFETY: an aligned word inside the EEPROM's address range, whose clock and power are on while `self`
        // exists. Reads have no side effects on the EEPROM.
        unsafe { ptr::read_volatile((BASE + offset) as *const u32) }
    }
}

impl Drop for Eeprom<'_> {
    fn drop(&mut self) {
        pac::SYSCON.ahbclkctrlclr0().write(|w| w.set_eeprom(true));
    }
}
