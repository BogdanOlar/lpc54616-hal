# Changelog

## [Unreleased]

## v0.1.2 - 2026-12-08

* PWM on the SCTimer (`pwm` module): `Pwm` (one period, from the AHB clock with a prescaler, or
  `Config::for_frequency`) hands out up to 8 `Channel`s on any of the 10 SCT outputs, with glitch-free 0 % and
  100 %, duty changes at the next period, and `embedded_hal::pwm::SetDutyCycle`. Blocking (`Pwm::new_blocking`)
  or async (`Pwm::new` + `pwm::InterruptHandler` on `SCT0`). To switch a GPIO in step with a duty change, wait
  for the next period: `blocking_wait_for_period`, or `wait_for_period().await` in async mode. `update_together`
  makes several channels' new duty cycles start in the same period. Examples: `pwm_led`, an LED breathes;
  `pwm_leds`, a two-colour LED breathes in both colours, switching its GPIO in step with the PWM
  (`blocking_wait_for_period`).
* Examples: the self-tests are gone (`gpio_test`, `can_crosswire`, `can_async`, `time_driver_wrap`, and the old
  `can_loopback` and `eeprom_read`): they drive pins and the CAN bus of the board they were written for, which could
  damage another board. `can_loopback` (a classic and an FD frame through internal loopback) and `eeprom_read` are
  now short usage examples. Every example says which pins and crystal it assumes: check your board first.
* Examples: `usb_loopback` has a sink (`0x02`) and a source (`0x83`) for throughput, each in its own task;
  `scripts/usb_loopback.py stream` measures them.

## v0.1.1 - 2026-12-07

* CAN: receive a frame where it lies in the message RAM, without copying it first: `CanRx::try_read_with` and
  `read_with` lend it to a closure as `RxFrame` (`data()` borrows the FIFO element); `CanRx::poll_ready` / `ready`
  wait for a frame without taking it. `try_read` and `read` are built on them: they read only the header and the
  received bytes from the message RAM, not the whole element.
* Examples: `blinky` (the GPIO driver) replaces `blinky_pac`.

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
