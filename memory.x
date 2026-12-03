/* LPC54616 memory map (UM10912 ch. 2, tables 3 and 4). Written for the 512 KB parts: build.rs sets the FLASH length
   for the chip feature (256K for lpc54616j256et180). */
MEMORY
{
  /* Boot header built by lpc54616-boot.x: vector checksum and ECRP = 0xFFFFFFFF. Must be at 0x0, and FLASH must
     start right after it, 512-byte aligned (VTOR alignment for cortex-m-rt's vector table). */
  BOOT_HEADER : ORIGIN = 0x00000000, LENGTH = 0x200
  FLASH       : ORIGIN = 0x00000200, LENGTH = 512K - 0x200

  /* SRAM0 (64 KB) + SRAM1 (32 KB), both clocked out of reset (AHBCLKCTRL0 = 0x18B). SRAM2 and SRAM3 follow
     contiguously (0x20018000, 0x20020000; 32 KB each) but are not clocked: for all 160 KB, set LENGTH = 160K and turn
     on the HAL's `sram-all` feature (its __pre_init clocks them before RAM is used). The link fails if RAM reaches
     past 96 KB with no __pre_init. The 136 KB parts (lpc54616j256et180) have no SRAM2/3: 96K is all there is. */
  RAM         : ORIGIN = 0x20000000, LENGTH = 96K

  /* Not used by this crate (yet):
  SRAMX   : ORIGIN = 0x04000000, LENGTH = 32K   I&D bus, zero wait states: for code copied from flash
  USB_RAM : ORIGIN = 0x40100000, LENGTH = 8K    USB endpoint buffers (USB0 and USB1)
  */
}

/* Required in every memory.x used with this HAL: the link fails without it (undefined __lpc54616_boot_header). */
INCLUDE lpc54616-boot.x
