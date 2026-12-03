/* LPC546xx boot header, built by the linker. INCLUDE it from memory.x (see this crate's memory.x).
 *
 * The boot ROM (UM10912 ch. 3.3.2) only starts a "legacy" image whose first 8 words sum to 0 (word 7, 0x1C, is the
 * checksum), and reads word 8 (0x20) as the image's ECRP (code read protection) setting. cortex-m-rt's vector
 * table has 0 in both, and its words come from Rust statics the linker can't patch. So the image starts with this
 * 512-byte header instead:
 *
 *   0x00..0x18  initial SP, Reset, NMI, HardFault, MemManage, BusFault, UsageFault (same values as the real table)
 *   0x1C        checksum: 0 - (sum of the 7 words above), computed here by the linker
 *   0x20        ECRP = 0xFFFFFFFF: no restrictions, SWD and ISP stay open. 0 would only be valid with the OTP
 *               "allow zero" bit set, so it is never used.
 *   0x24..      0 (image type 0 = legacy image, UM10912 table 9)
 *
 * cortex-m-rt's real vector table follows at ORIGIN(FLASH) = 0x200 (aligned for VTOR), and its Reset handler
 * points VTOR there first thing (the HAL turns on cortex-m-rt's `set-vtor` and `set-sp`). The boot ROM only uses
 * SP and Reset from the header; the fault vectors are there in case a fault hits before VTOR is set.
 */

SECTIONS
{
  .lpc54616_boot_header ORIGIN(BOOT_HEADER) :
  {
    __lpc54616_boot_header = .;
    LONG(_stack_start & 0xFFFFFFF8);
    LONG(Reset | 1);
    LONG(NonMaskableInt | 1);
    LONG(HardFault | 1);
    LONG(MemoryManagement | 1);
    LONG(BusFault | 1);
    LONG(UsageFault | 1);
    LONG(0 - ((_stack_start & 0xFFFFFFF8) + (Reset | 1) + (NonMaskableInt | 1) + (HardFault | 1)
              + (MemoryManagement | 1) + (BusFault | 1) + (UsageFault | 1)));
    LONG(0xFFFFFFFF);
    FILL(0x00000000);
    . = ORIGIN(BOOT_HEADER) + LENGTH(BOOT_HEADER);
  } > BOOT_HEADER
}
INSERT BEFORE .vector_table;

ASSERT(ORIGIN(BOOT_HEADER) == 0, "lpc54616-boot.x: BOOT_HEADER must start at 0x0, where the boot ROM looks");
ASSERT(LENGTH(BOOT_HEADER) >= 0x24, "lpc54616-boot.x: BOOT_HEADER is too small");
ASSERT(ORIGIN(FLASH) >= ORIGIN(BOOT_HEADER) + LENGTH(BOOT_HEADER),
       "lpc54616-boot.x: FLASH must start after BOOT_HEADER");

/* SRAM2/3 (from 0x20018000) aren't clocked out of reset. RAM reaching into them needs a __pre_init that clocks them
   (the HAL's `sram-all` feature, or the firmware's own) before cortex-m-rt initialises RAM. */
ASSERT(ORIGIN(RAM) + LENGTH(RAM) <= 0x20018000 || __pre_init != DefaultPreInit,
       "lpc54616-boot.x: RAM extends into SRAM2/3 (past 0x20018000), which are not clocked after reset: enable the HAL's `sram-all` feature (or provide a __pre_init that clocks them)");
