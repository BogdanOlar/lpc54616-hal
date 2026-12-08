# lpc54616-hal

[![crates.io](https://img.shields.io/crates/v/lpc54616-hal.svg)](https://crates.io/crates/lpc54616-hal)
[![docs.rs](https://img.shields.io/docsrs/lpc54616-hal)](https://docs.rs/lpc54616-hal)
[![downloads](https://img.shields.io/crates/d/lpc54616-hal.svg)](https://crates.io/crates/lpc54616-hal)
[![license](https://img.shields.io/crates/l/lpc54616-hal.svg)](https://github.com/BogdanOlar/lpc54616-hal#license)

Hardware abstraction layer for the NXP LPC54616 (Cortex-M4F, 180 MHz), built on
[`lpc54616-pac`](https://github.com/BogdanOlar/lpc54616-pac).

Drivers:

| Module | What | Blocking | Async (`embassy`) |
|---|---|---|---|
| `clocks` | `init(Config)`: FRO 12 MHz (default) or the system PLL from the FRO or a crystal, up to 180 MHz, with core voltages, flash wait states and prefetch | yes | |
| `gpio` | `Input`, `Output`, `OutputOpenDrain`, `Flex`, `AnyPin`; `embedded-hal` 1.0 digital traits | yes | |
| `can` | CAN FD on both M_CAN instances, built on [`mcan`](https://crates.io/crates/mcan): RX FIFO, TX queue, TX events, filters, bit timings as bit rate or prescaler + segments, one-shot mode, cancellation, error counters and bus-off recovery | yes | yes |
| `usb` | USB1 high-speed device (480 Mbit/s) for [`embassy-usb`](https://crates.io/crates/embassy-usb), with errata workarounds (USB.15 and others) | | yes (only) |
| `eeprom` | the on-chip EEPROM, **read-only** | yes | |
| `pwm` | PWM on the SCTimer: up to 8 channels on any of the 10 SCT outputs, one shared period, glitch-free 0 % and 100 %, duty changes at the next period (several at once with `update_together`), waiting for a period start; `embedded-hal` 1.0 `SetDutyCycle` | yes | yes |
| time driver | `embassy-time` driver on a CTIMER at 1 MHz: pick one of `time-driver-ctimer0` … `time-driver-ctimer4` | | |

- Every driver but USB has a blocking API, usable without any async runtime. The `embassy` feature adds the async
  APIs; they need no particular executor.
- The application binds interrupts with `bind_interrupts!`; the HAL defines no interrupt handlers of its own,
  except the time driver's.
- Drivers take peripheral singletons (`Peri<'d, T>`), in the style of the Embassy HALs.
- The PAC is re-exported as `lpc54616_hal::pac` for everything the drivers don't cover.

```rust,ignore
use lpc54616_hal::clocks::{ClkIn, ClockConfig, PllSource};
use lpc54616_hal::gpio::{Level, Output};

let mut config = lpc54616_hal::Config::default();
config.clocks = ClockConfig::pll(PllSource::ClkIn(ClkIn::Crystal(12_000_000)), 180_000_000);
let p = lpc54616_hal::init(config);
let mut led = Output::new(p.PIO1_12, Level::Low);
led.set_high();
```

Not there yet: USART, SPI, I2C (Flexcomm), DMA, pin interrupts, watchdog.

## Chips

One feature per LPC54616 part, exactly one: `lpc54616j512bd100` (LQFP100, the default), `lpc54616j512et100`
(TFBGA100), `lpc54616j256et180` (TFBGA180, 256 KB flash, 136 KB SRAM) or `lpc54616j512bd208` (LQFP208). It decides
which pins exist (64, 145 or 171), whether `FLEXCOMM9` exists (not on the 100-pin packages) and the flash size in
`memory.x`. For a chip other than the default:

```toml
lpc54616-hal = { version = "0.1", default-features = false, features = ["rt", "lpc54616j512bd208"] }
```

Only the LQFP100 has been tested on hardware.

## Booting on the LPC546xx

The boot ROM only starts an image whose first 8 vector words sum to 0, and reads word 8 (`0x20`) as the code read
protection (ECRP) setting. `cortex-m-rt` leaves both 0, so this crate puts a boot header at `0x0`, built by the
linker (`lpc54616-boot.x`): checksum, and ECRP = `0xFFFFFFFF` (no restrictions). `cortex-m-rt`'s vector table
follows at `0x200`, and its reset handler points VTOR there (`set-vtor`). Every image linked with this HAL is
bootable as is, whatever tool flashes it.

Your `memory.x` must have a `BOOT_HEADER` region at `0x0` and end with `INCLUDE lpc54616-boot.x`, as this crate's
`memory.x` does (or turn on the `memory-x` feature to use that one). Without the header, the link fails.

## RAM

SRAM0 and SRAM1 (96 KB from `0x2000_0000`) are clocked after reset; SRAM2 and SRAM3 (the next 64 KB) are not. This
crate's `memory.x` uses 96 KB (all the LPC54616J256ET180 has: it lacks SRAM2/3). For all 160 KB, set `LENGTH = 160K` and turn on the `sram-all` feature, whose
`__pre_init` clocks SRAM2/3 before RAM is used. A `memory.x` reaching past 96 KB with no `__pre_init` fails to link.

## Examples

The examples are written for the Waveshare USB-CAN-FD-B board (LPC54616J512BD100, 12 MHz crystal) and flash with
[probe-rs](https://probe.rs) (`.cargo/config.toml` in the repository):

```sh
cargo run --release --example blinky
cargo run --release --example embassy_blinky --features embassy,time-driver-ctimer0
cargo run --release --example clocks_pll --features embassy,time-driver-ctimer4
cargo run --release --example can_loopback
cargo run --release --example usb_loopback --features defmt,embassy,time-driver-ctimer4
cargo run --release --example eeprom_read
cargo run --release --example pwm_led
cargo run --release --example pwm_leds
```

**Check your board before running one.** The examples drive that board's LED pins (PIO1_12, PIO1_26) and CAN pins
(PIO1_2, PIO1_3), and assume its 12 MHz crystal. On another board these pins may be wired to something else: check
its schematic and adapt the example (pins, crystal frequency) first. Each example's header says what it uses.

`usb_loopback` comes with a host-side test, `scripts/usb_loopback.py` (pyusb).

## Documentation

- [LPC546xx datasheet](https://www.nxp.com/docs/en/data-sheet/LPC546XX.pdf)
- [UM10912 LPC546xx user manual](https://www.nxp.com/webapp/Download?colCode=UM10912)
- [ES_LPC546XX errata](https://www.nxp.com/docs/en/errata/ES_LPC546XX.pdf)

# License

Licensed under either of

- Apache License, Version 2.0 ([LICENSE-APACHE](LICENSE-APACHE) or http://www.apache.org/licenses/LICENSE-2.0)
- MIT license ([LICENSE-MIT](LICENSE-MIT) or http://opensource.org/licenses/MIT)

at your option.

`src/fmt.rs` and the `bind_interrupts!` macro come from [embassy](https://github.com/embassy-rs/embassy)
(MIT OR Apache-2.0).

## Contribution

Unless you explicitly state otherwise, any contribution intentionally submitted for inclusion in the work by you, as
defined in the Apache-2.0 license, shall be dual licensed as above, without any additional terms or conditions.
