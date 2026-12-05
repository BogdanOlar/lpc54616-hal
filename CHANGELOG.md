# Changelog

## [Unreleased]

## v0.1.0 - 2026-12-05

First release of `lpc54616-hal`, on [`lpc54616-pac`](https://crates.io/crates/lpc54616-pac) 0.1.

* Chip features for the four LPC54616 parts (`lpc54616j512bd100`, the default, `lpc54616j512et100`,
  `lpc54616j256et180`, `lpc54616j512bd208`): pins, Flexcomm 9 and flash size per package.
* Boot header built by the linker (`lpc54616-boot.x`): vector checksum and ECRP = `0xFFFFFFFF`; `memory.x` with
  SRAM0 + SRAM1, and `sram-all` for SRAM2/3.
* `init(Config)`: FRO 12 MHz, or the system PLL from the FRO or a crystal up to 180 MHz, with core voltages, flash
  wait states and prefetch.
* `bind_interrupts!` and Embassy-style peripheral singletons.
* GPIO: `Input`, `Output`, `OutputOpenDrain`, `Flex`, `AnyPin`, `embedded-hal` 1.0 traits.
* CAN FD (both M_CAN instances, built on `mcan`), blocking and async.
* USB1 high-speed device driver for `embassy-usb` (async only).
* Read-only EEPROM driver.
* `embassy-time` driver on CTIMER0..4 (`time-driver-ctimer*`).
* Features: `rt` (default), `memory-x`, `sram-all`, `swd-pins-as-gpio`, `embassy`, `defmt`, `log`.
