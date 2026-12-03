# lpc54616-hal

Hardware abstraction layer for the NXP LPC54616 (Cortex-M4F, 180 MHz), built on
[`lpc54616-pac`](https://github.com/BogdanOlar/lpc54616-pac).

**Work in progress:** no drivers yet.

- Every driver has a blocking API, usable without any async runtime.
- The `embassy` feature adds async APIs (`embedded-hal-async`), for [Embassy](https://embassy.dev).
- The application binds interrupts with `bind_interrupts!`; the HAL defines no interrupt handlers of its own,
  except the time driver's.
- `embassy-time` driver on a CTIMER at 1 MHz: pick one of `time-driver-ctimer0` … `time-driver-ctimer4`.

```rust,ignore
let p = lpc54616_hal::init(Default::default());
```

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

The examples target the Waveshare USB-CAN-FD-B board (LPC54616J512BD100):

```sh
cargo run --release --example blinky_pac
cargo run --release --example embassy_blinky --features embassy,time-driver-ctimer0
cargo run --release --example time_driver_wrap --features embassy,time-driver-ctimer4
```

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
