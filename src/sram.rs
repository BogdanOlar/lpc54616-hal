//! `__pre_init` that clocks SRAM2 and SRAM3 (feature `sram-all`).
//!
//! SRAM0 and SRAM1 (96 KB) are clocked out of reset, SRAM2 and SRAM3 (64 KB at `0x2001_8000`) are not (AHBCLKCTRL0
//! resets to `0x18B`: bit 3 = SRAM1 set, bits 4/5 = SRAM2/3 clear). cortex-m-rt calls `__pre_init` from `Reset` after
//! setting the stack pointer and before initialising `.data`/`.bss`. With a 160 KB `memory.x` the stack starts at the
//! top of SRAM3, so this function must not touch the stack before the store that clocks it: it is naked, three
//! instructions and no prologue. Zephyr (`soc_reset_hook`) and NXP's SDK startup code do the same.
//!
//! A firmware with its own `__pre_init` leaves `sram-all` off and starts that function with the same store (also
//! naked, if its stack is in SRAM2/3).

/// Write `SRAM1 | SRAM2 | SRAM3` (bits 3..5) to SYSCON AHBCLKCTRLSET0, then return.
///
/// # Safety
///
/// Only cortex-m-rt's `Reset` may call this, once, before RAM is initialised.
#[unsafe(no_mangle)]
#[unsafe(naked)]
pub unsafe extern "C" fn __pre_init() {
    core::arch::naked_asm!(
        // SYSCON AHBCLKCTRLSET0 (SYSCON base 0x4000_0000 + 0x220): write-only, 1 = set the clock enable.
        "movw r0, #0x0220",
        "movt r0, #0x4000",
        "movs r1, #0x38",
        "str r1, [r0]",
        "bx lr",
    );
}
