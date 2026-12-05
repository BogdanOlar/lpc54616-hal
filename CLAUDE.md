# lpc54616-hal: context for working on this repo

HAL for the **NXP LPC54616** (Cortex-M4F, 180 MHz max) on top of the user's own chiptool PAC,
`~/Workspace/Projects/lpc54616-pac` (crates.io `0.1`, published 5 Dec 2026; to try a PAC fix before it is
released, add a `[patch.crates-io]` pointing at the local checkout, and don't commit it). Created 3 Dec 2026.
Releases: `CHANGELOG.md` (`[Unreleased]` on top), package `include` list in `Cargo.toml` (CLAUDE.md and `.vscode`
stay out of the crate).

## Why this crate exists

- It's step 2 of a **Rust + Embassy firmware** for the Waveshare USB-CAN-FD-B (**LPC54616J512BD100**, LQFP100),
  replacing the Zephyr firmware in `~/Workspace/Projects/zephyr-waveshare-usb-can-fd`.
- Planning notes (ecosystem check, throughput analysis, board traps, driver list):
  **`/home/bogdan/Workspace/Doc/Wavweshare USB-CAN-FD-B/project/rust-embassy.md`**. Keep adding findings there too.
- The PAC's `CLAUDE.md` (and `footguns.md`) explain every PAC naming decision and register trap. Read the PAC
  section of the register you're driving before writing a driver: the WARNINGs in the PAC docs are there for this
  crate.
- No existing HAL covers this chip usefully (`lpc546xx-hal` is dead, `embassy-nxp` has no LPC546xx). If this goes
  well, contributing an LPC546xx chip to `nxp-pac`/`embassy-nxp` is a possible later step, so stay close to
  embassy-nxp's shapes and names where it costs nothing.

## Design decisions (user, 3 Dec 2026)

| Topic | Decision |
|---|---|
| Embassy vs stand-alone | Every driver has a **blocking API, always built** (exception, user 4 Dec 2026: **USB is async-only**, behind `embassy`; no `usb-device` driver, blocking users run `embassy-usb` under `block_on`). Feature **`embassy`** adds the async APIs and `embedded-hal-async` impls (wakers from `embassy-sync`; no executor dependency). Time driver behind **`time-driver-*`** features, independent of `embassy` (blocking code may use `embassy-time` too). |
| Interrupts | **`bind_interrupts!`** (embassy typelevel interrupts, `embassy-hal-internal::interrupt_mod!`). The app owns every vector; drivers take `impl Binding<Irq, InterruptHandler<T>>`. The HAL never defines an `#[interrupt]` itself, except the time driver's when its feature is on. Stand-alone users can write their own handler for any vector. |
| Driver API | **Embassy-style runtime**, not typestate: `Output::new(p.PIO1_12, Level::Low, …)`, `Input`, `Flex`, `AnyPin` holding a `u8` n = port*32 + pin (the PAC's flat `iocon.pin(n)` / `gpio.b(n)` index). Drivers take `Peri<'d, T>`; instance traits sealed; `impl_*!` macros per instance, invoked from `chip.rs`. |
| Clocks | **`init(Config)`** sets up clocks (main clock, PLL, voltage, flash wait states) and stores the resulting frequencies in a global that drivers read. `Config::default()` = leave the boot ROM state (FRO 12 MHz). |
| Flexcomm singletons (3 Dec 2026) | **One `FLEXCOMMn` per interface (n = 0..8), as embassy-imxrt** (same Flexcomm IP; embassy-nrf's `TWISPI0` and embassy-stm32's I2S-on-`SPIx` are the same idea). Every function's driver takes it: `Usart::new(p.FLEXCOMM0, …)`, `usart::Instance for FLEXCOMM0`; `i2s::Instance` only for FLEXCOMM6/7. Using one Flexcomm twice doesn't compile. Deliberately **not** embassy-nxp LPC55's per-function `USARTn`/`SPIn` (those come from its PAC metadata generator, and let two drivers share a Flexcomm). `FLEXCOMM9` only with cfg `flexcomm9` (180/208-pin packages): its pins are all on ports 2..4, so the 100-pin packages have 9 Flexcomms (data sheet table 2). `USB1` = PAC `USBHSD`. |
| Chips (3 Dec 2026) | **One feature per LPC54616 part number, exactly one**: `lpc54616j512bd100` (the board; **in `default`**, so the workflow needs no flags), `lpc54616j512et100`, `lpc54616j256et180`, `lpc54616j512bd208`. Another chip = `default-features = false` + its feature (+ `rt`); `build.rs` panics with that hint on zero or two. Other LPC546xx parts (54605/06/07/08/18/28) are out of scope: the PAC is LPC54616-only. Only the LQFP100 is tested on hardware. |

Not decided yet: see "Open questions".

## Layout

| Path | What |
|---|---|
| `src/lib.rs` | crate docs, `bind_interrupts!` (copied from embassy-nxp), `init(Config)`, re-exports (`pac`, `Peri`, `PeripheralType`, `interrupt`, `peripherals`) |
| `src/chip.rs` | hand-written `peripherals!` singleton list + `interrupt_mod!` (all 53 PAC IRQs). **Must stay the last module** in `lib.rs` (drivers' `impl_*!` macros are invoked there). |
| `src/sram.rs` | feature `sram-all`: naked `__pre_init` clocking SRAM1-3 |
| `src/config.rs` | `Config` (`clocks: ClockConfig`, `#[non_exhaustive]`) |
| `src/gpio.rs` | `Flex`/`Input`/`Output`/`OutputOpenDrain`, `AnyPin` (u8 n = port*32 + pin), sealed `Pin`, `impl_pin!` (invoked in `chip.rs`), embedded-hal 1.0 digital impls; `gpio::init()` clocks IOCON + GPIO0/1 |
| `src/fmt.rs` | `trace!`/`debug!`/…/`unwrap!`/`panic!` macros to defmt/log/nothing, from embassy-nxp. **Must stay the first module.** Use these in drivers, never `defmt::` directly. |
| `memory.x` | `BOOT_HEADER` 0x0..0x200, `FLASH` from 0x200 (512 KB in all; `build.rs` makes it 256 KB for the J256), RAM = SRAM0 + SRAM1 96 KB (see "Boot and memory"); ends with `INCLUDE lpc54616-boot.x` |
| `lpc54616-boot.x` | **the boot header, built by the linker**: vector checksum + ECRP = 0xFFFFFFFF (see "Boot and memory") |
| `build.rs` | **chip selection** (the `CHIPS` table: exactly one chip feature; cfgs `pins_180` = TFBGA180 pins, also on the LQFP208, `pins_208` = the LQFP208's extra pins, `flexcomm9`; `sram-all` refused on the J256); `lpc54616-boot.x` always on the link path (also for dependents); `memory.x` on the **examples'** link path, and on dependents' only with feature `memory-x`. `-Tlink.x -Tdefmt.x --nmagic` for examples only. |
| `.cargo/config.toml` | target thumbv7em-none-eabihf, runner `probe-rs run --chip LPC54616J512BD100` (no post-processing) |
| `examples/blinky_pac.rs` | boot-path check: PWR LED blink with raw PAC writes + defmt-rtt (its own LED code, no drivers). **Runs on the board** (3 Dec 2026). |
| `examples/common/mod.rs` | `pwr_led!(p)`: the PWR LED via `gpio::Output` (keeps the 9 other matrix lines low) |
| `examples/gpio_test.rs` | GPIO self-test on the bare legs PIO0_29/30 (pulls, push-pull, open-drain, Flex, reset on drop); ends "all passed" |
| `src/can/driver.rs`, `src/can/frame.rs` | CAN driver: `Can<'d, T, M, C = DefaultCapacities>` (`new_blocking`, `new` + `InterruptHandler` with `embassy`), `split()` -> `Parts { tx, rx, tx_events, properties }`, `Config`/`BitTiming`/`DataPhase`/`Tdc`/`OperatingMode`, `Errors`/`BusState`; `Frame`/`Envelope`/`TxEvent` (see "CAN") |
| `src/lib.rs` `Mode` | `Blocking`/`Async` markers (embassy-nxp's), sealed `Mode` trait |
| `src/can.rs` | CAN: `Dependencies<'d, T>` (implements `mcan_core::Dependencies`; `mcan` is re-exported as `can::mcan`), sealed `Instance` (= `mcan_core::CanId` on `peripherals::CAN0/1`), `TxPin`/`RxPin`, `impl_can!`/`impl_can_pin!` (invoked in `chip.rs`) |
| `examples/can_loopback.rs` | both instances in internal loopback (TEST.LBCK + CCCR.MON: nothing on the bus), classic + FD + BRS frames; ends "all passed" |
| `examples/can_async.rs` | the driver: blocking internal loopback, async 48-frame bursts both ways with TX events, ACK errors to error passive against a bus-monitoring node, drop + rebuild, refused timings, prescaler timings with non-integer bit rates, one-shot, cancellation, bus-off and recovery; needs `defmt,embassy,time-driver-ctimer4`; ends "all passed" (board, 5 Dec 2026) |
| `src/usb.rs`, `src/usb/driver.rs`, `src/usb/ram.rs`, `src/usb/pll.rs` | USB1 HS device (`embassy` only): `Driver::new(p.USB1, p.USBHSH, Irqs, usb::Config)` implements `embassy_usb_driver::Driver`; PHY/PLL bring-up, 48 MHz source (`usb::check_clocks`), USB RAM layout, errata (see "USB") |
| `examples/usb_loopback.rs` + `scripts/usb_loopback.py` | c0de:cafe vendor bulk loopback (0x01 -> 0x81, 0x82 always armed with a pattern; logs embassy-usb's bus events); host script: info, echo, usb15, prearmed, speed; `USB15=off/hold/skip` env at build time picks the workaround mode |
| `examples/can_crosswire.rs` | CAN0 <-> CAN1 over the board's two ports wired together, both directions, TX events, no bus errors; ends "all passed" |
| `src/eeprom.rs` | **read-only** EEPROM driver: `Eeprom::new(p.EEPROM)`, `read(offset, &mut [u8])`, `read_words(word, &mut [u32])`, `OutOfBounds` (see "EEPROM") |
| `examples/eeprom_read.rs` | the whole EEPROM as words, as bytes at odd offsets, and after drop + rebuild, all equal; bounds; which pages hold data (not all 0x00/0xFF) and the first one's start, no board-specific layout (5 Dec 2026); ends "all passed" |

Planned (efm32xg-hal style): `testsuite/` workspace member with `embedded-test` on-device tests
(`~/Workspace/Projects/efm32xg-hal/testsuite` is the template).

## Workflow

- `cargo build` (lib), `cargo build --features defmt,embassy`, `cargo build --no-default-features`,
  `cargo clippy --features defmt,embassy`, `cargo build --release --example <x>`: all must stay warning-free
  (they are now). Docs: `cargo doc --features defmt,embassy` (the only warnings come from the PAC's README URLs).
  Other chips: `cargo clippy --no-default-features --features rt,<chip>,defmt,embassy,swd-pins-as-gpio` for
  `lpc54616j256et180` and `lpc54616j512bd208` (the ET100 has the BD100's cfgs) must stay clean too.
- `cargo run --release --example <x>` flashes with probe-rs. Running examples is pre-approved
  (`.claude/settings.local.json`, see "Conventions" at the end); ask before flashing anything else.
- Reading registers on the running board is fine (`probe-rs read --chip LPC54616J512BD100 --protocol swd b32
  <addr> <words>`); writing needs the user's OK. Never touch the EEPROM (`0x40108000`) or the ECRP word.
- PAC problems are fixed **in the PAC** (`svd/LPC54616.yaml` + `./update.sh`, see its CLAUDE.md), never worked
  around with raw pointers here. Blocks the SVD lacks get added there too, as `POWER` was.
- One topic per change; commit only when the user asks. Messages like efm32xg-hal's: short, imperative,
  often prefixed with the driver (`GPIO: Add Flex pin`).
- Keep this file current (State, Open questions).

## Boot and memory (board traps)

- **Boot header (decided with the user, 3 Dec 2026: Rust/linker only, no post-build script; kept after learning this board's OTP makes a 0 ECRP harmless, since an OTP lock-up is irreversible).** The boot ROM
  checks the vector checksum (word 7, 0x1C) and reads word 8 (0x20) as ECRP. cortex-m-rt has 0 in both, inside
  its `__EXCEPTIONS` Rust static, which no linker script can patch. A 0 ECRP is only valid with an OTP bit set:
  it may lock SWD. Solution:
  - `lpc54616-boot.x` builds a 512-byte header at 0x0 from linker expressions: SP, `Reset|1`, NMI, HardFault,
    MemManage, BusFault, UsageFault (`|1`: `llvm-nm` shows `Reset` without the Thumb bit, the table has it),
    `0 - sum` as checksum, ECRP `0xFFFFFFFF`, zeros to 0x200 (0x24 = 0 = legacy image).
  - cortex-m-rt's real vector table goes at `ORIGIN(FLASH)` = 0x200 (512-aligned for VTOR: 73 entries); the HAL
    turns on cortex-m-rt's **`set-vtor`** and **`set-sp`**, so `Reset` points VTOR there first.
  - Guard: with `rt`, the HAL has a `#[used]` static pointing at `__lpc54616_boot_header`, so a `memory.x` without
    `INCLUDE lpc54616-boot.x` fails to link (`undefined symbol: __lpc54616_boot_header`; tested).
  - Checked on `blinky_pac`: header words 0..6 equal the real table's, words 0..7 sum to 0, ECRP 0xFFFFFFFF, rest 0;
    `Reset` sets MSP = 0x20010000 and VTOR = 0x200.
  - For reference: probe-rs's `lpc5460x_512` flash algorithm computes the checksum itself when it programs page 0
    (disassembled: `ProgramPage` sums words 0..6 and stores the negation at 0x1C), as the UM says "tool vendors" do.
    Neither the algorithm nor probe-rs's host code touches ECRP (no CRP handling anywhere in probe-rs 0.32): 0x20 gets
    whatever the ELF has. A firmware's `memory.x` must keep the same layout.
  - What a 0 ECRP does (UM10912 table 1022 note, table 1048): with OTP `CRP_ALLOW_ZERO` (bank 3 word 0 bit 9)
    clear, 0 = least restrictive; with it set, 0 = most restrictive (SWD, ISP, IAP, erase all blocked). **This
    board's OTP ECRP word reads `0x8000_0001`: bit 9 clear**, so cortex-m-rt's 0 would be harmless here; the header
    protects chips where that bit is set, and makes images bootable with tools that don't write the checksum.
- **RAM banks:** SRAM0 64 KB at `0x20000000`, then SRAM1/2/3 (32 KB each, contiguous up to `0x20028000`). Clocks in
  AHBCLKCTRL0 bits 3..5. **Board after reset (blinky, 3 Dec 2026): AHBCLKCTRL0 = `0xE18B`** (`0x18B` + blinky's
  IOCON/GPIO0/GPIO1): SRAM1 is clocked out of reset, SRAM2/3 are not. UM10912 table 139 says bit 3 resets to 0, but
  its register reset value 0x18B and the board agree: **SRAM0 + SRAM1 = 96 KB usable with no setup**; only SRAM2/3
  need enabling. Zephyr does that in `soc_reset_hook()` (its `__pre_init`; upstream commit `963f948286a`) as a
  naked asm store to AHBCLKCTRLSET0 before tail-calling the SDK's `SystemInit()` (which sets the same bits, at
  `system_LPC54616.c:279`). **Trap:** if the stack is in SRAM2/3, `__pre_init` itself must not touch the stack
  (cortex-m-rt calls it after `set-sp`), so it has to be a `#[unsafe(naked)]` function, as in Zephyr. Only one
  `__pre_init` can exist.
- **Decided (user, 3 Dec 2026):** `memory.x` uses 96 KB (SRAM0+1) by default; feature **`sram-all`** (implies `rt`)
  adds `src/sram.rs`, a naked `__pre_init` (`movw/movt r0, 0x4000_0220; movs r1, #0x38; str; bx lr`) so a `memory.x`
  can use 160 KB. `lpc54616-boot.x` asserts `RAM end <= 0x20018000 || __pre_init != DefaultPreInit`, so a 160 KB
  `memory.x` without any `__pre_init` fails to link (tested both ways). A firmware's own `__pre_init` also satisfies
  the check: it must then clock the banks itself.
  **Board test (3 Dec 2026):** default 96 KB (initial SP `0x2001_8000`) and a temporary 160 KB `memory.x` with
  `sram-all` (SP `0x2002_8000`) both run through a plain reset; with 160 KB, AHBCLKCTRL0 = `0xE1BB` (SRAM2/3 on) and
  the top of SRAM3 holds live stack frames.
- **LPC54616J256ET180** (136 KB SRAM, 256 KB flash): no document says which banks it has. 136 = 200 − 64, so assumed
  SRAMX + SRAM0 + SRAM1 + USB RAM, **no SRAM2/3** (inferred, not verified): `memory.x`'s 96 KB fits, `build.rs`
  refuses `sram-all`. The SDK's `LPC54616_features.h` only gives the flash size (262144).
- **SRAMX** (32 KB, `0x04000000`, I&D bus, zero wait states) for hot code later; **USB RAM** (8 KB, `0x40100000`)
  for endpoint buffers. Neither in `memory.x` yet.
- **SWD pins:** PIO0_11 = SWCLK, PIO0_12 = SWDIO. A GPIO driver must not let them be repurposed by accident
  (efm32xg-hal had a `use_debug_pins` feature for the same thing).
- **Boot pins:** PIO0_4/5/6 select the boot source at reset.

## The board (Waveshare USB-CAN-FD-B)

From the Zephyr repo (`boards/waveshare/usb_can_fd_b/`, traced by continuity):

| Function | Pins / facts |
|---|---|
| Crystal | 12 MHz on XTALIN/XTALOUT (SYSOSC, FREQRANGE 1–20 MHz) |
| LEDs | a matrix, not fully understood. Known-good: **PIO1_12 high** with PIO1_22, PIO1_24, PIO0_8, PIO0_7, PIO1_5, PIO1_6, PIO1_23, PIO1_26, PIO1_29 all driven low = PWR red (`blinky_pac` does this) |
| Debug UART | FLEXCOMM0 USART: RXD PIO0_29, TXD PIO0_30 (bare legs), FC0 clock FRO 12 MHz, 115200 |
| CAN "CAN1" | M_CAN0: TD PIO1_2, RD PIO1_3 (TJA1042, STB tied low) |
| CAN "CAN2" | M_CAN1: TD PIO0_1, RD PIO0_0 |
| USB | USB1 high-speed device on the USB-B socket (dedicated pins) |
| SWD | J1 header, J-Link |

## Clocks: what `init` must do for the board (port of Zephyr `board.c`)

Zephyr `board.c` (in the repo above) uses the NXP SDK; the same sequence with registers:

1. FRO on (PDRUNCFG), main clock = FRO 12 MHz while changing things.
2. SYSOSC on (PDRUNCFG1 `PD_SYS_OSC`), SYSOSCCTRL FREQRANGE = 0.
3. **Core voltage for the target frequency**: the SDK's `POWER_SetVoltageForFreq()`
   (`~/Workspace/Projects/zephyrproject/modules/hal/nxp/mcux/mcux-sdk-ng/devices/LPC/LPC54000/LPC54628/drivers/fsl_power.c`)
   writes an **undocumented POWER block at `0x40020000`**, now in the PAC as `pac::POWER` (from the SDK's
   `fsl_power.c`; see the PAC's CLAUDE.md): `POWER.vdctrl(n)` (VD1..VD6, `VoltageLevel` enum), `mreg_vdok`
   (`vd_ok_load(2)` = VD3/PLL ready, `vd_ok_load(4)` = VD5/USB PHY ready), `pwrswack`, `lpctrl`.
   ≤ 100 MHz: VD1..6 = 1.20/1.25/1.20/1.20/1.20/1.20 V; ≤ 180 MHz: **1.30/1.25/1.20/1.30/1.20/1.20 V**.
   **Board read under Zephyr at 180 MHz:** VDCTRL = `0xD 0xC 0xB 0xD 0xB 0xB`, MREG_VDOK = `0xFFF`: matches.
   After reset (FRO 12 MHz): `0xB 0xC 0xB 0xB 0xB 0xB` (the ≤ 100 MHz table), MREG_VDOK = `0xCCF`.
   Raise the voltage before raising the clock; lower it after lowering.
4. **Flash wait states** (SYSCON FLASHCFG FLASHTIM) for the target frequency, before raising the clock.
   Board at 180 MHz: FLASHCFG = `0x0000801A` (FLASHTIM = 8, i.e. 9 cycles). SDK: `CLOCK_SetFLASHAccessCyclesForFreq`.
5. System PLL from the 12 MHz crystal to 180 MHz (SDK computes M/N/P; erratum PLL.1: avoid P = 4, see ES_LPC546XX),
   wait for lock. Power the PLL (PDRUNCFG `PD_SYS_PLL`, and VD3 per `POWER_SetPLL`).
6. AHBCLKDIV = 1, main clock = PLL.
7. CAN0/1 clock dividers = 3 (**60 MHz**: the protocol's timing words assume it; M_CAN limit 80 MHz).
8. USB1: power the HS PHY (PDRUNCFG1 `PD_USB1_PHY`), USBHSH PORTMODE.DEV_ENABLE (USBHSH clock on just for that),
   USB PLL from the crystal, USB1 device clock; zero the USB RAM. Copy Zephyr's sequence exactly: it enumerated
   at 480M first time.
9. Watchdog oscillator 1 MHz (FREQSEL 14, DIVSEL 0) if WWDT is used.

The SDK clock code (`fsl_clock.c`, same mcux-sdk-ng tree, LPC54628 drivers) is the reference for PLL math.

**Done (3 Dec 2026): steps 1-6** in `src/clocks.rs` (`ClockConfig` in `Config.clocks`); step 7 is in the CAN driver
(`Dependencies::new`'s `can_clock_hz`, see "CAN"); 8-9 are left to the USB and WWDT drivers.
- `MainClock::{Fro12M, Pll { source: PllSource::{Fro12M, ClkIn(ClkIn::{Crystal, External}(hz))}, hz }}`, `ahb_div`.
  `ClockConfig::validate()` is a `const fn` (compile-time check in `examples/clocks_pll.rs`). Not offered yet:
  clk_in or FRO_HF (48/96 MHz) as the main clock (no oscillator ready flag; FRO_HF needs the ROM trim API).
- Sequence: FRO 12 on + main = FRO 12; VDCTRL + FLASHTIM for the target (safe at 12 MHz either way, so it also
  covers lowering); PLL powered down; SYSOSC (VD2_ANA + PDRUNCFG1 SYSOSC, FREQRANGE/BYPASS); PLL: SYSPLLCLKSEL, VD3
  + wait `vd_ok_load(2)`, CTRL/NDEC/PDEC/MDEC each with a REQ latch, power up, wait LOCK; AHBCLKDIV; MAINCLKSELB.
  The SDK's lock speed-up (MDEC = `1<<18 | 0x5dd2` for 72 us) is left out: reserved bit, and lock comes without it.
- **Flash prefetch on** (FLASHCFG.PREFEN, with FLASHTIM in step 2; 5 Dec 2026): off at reset and in Zephyr/SDK
  (`0x801A`), so FLASHCFG at 180 MHz is now `0x803A`. Measured in the usb-can-fd-rs firmware (window 1, CAN echo path):
  about 12 % less time per step, window 1 throughput +4 %. No problems seen in its test suite.
- `src/clocks/pll.rs`: pure PLL math (no deps). Prefers P bypassed, then smallest P, then smallest N; Fref kept in
  100 kHz..20 MHz (LOCK dependable); skips P = 4 **and P = 2** (erratum PLL.1 says "divide by 4 mode", ambiguous
  since the post-divider is 2P). Host tests: `rustc --edition 2021 --test src/clocks/pll.rs -o /tmp/pll && /tmp/pll`.
  **Checked against the SDK's own C** (built with gcc on the host): encodings for every M/N/P, SELP/SELI for every M
  and the 12 -> 180 MHz setting are identical.
- **Board test (3 Dec 2026), `clocks_pll`** (12 MHz crystal -> 180 MHz, time driver on CTIMER4 = FRO 12 MHz, so an
  independent reference): DWT counts 179.82 MHz per time-driver second, steady (the 0.1 % is the FRO's error,
  spec ±1 %). Registers read while running: VDCTRL `D C B D B B`, FLASHCFG `0x801A` (both = Zephyr at 180 MHz),
  MAINCLKSELA/B `0/2`, SYSPLLCLKSEL 1, AHBCLKDIV 0, SYSPLLCTRL `0x82100`, STAT 1 (locked), NDEC `0x702`, PDEC
  `0xE2`, MDEC `0x21FFF` (values + REQ bits), MREG_VDOK `0xCFF` (VD3 up), PDRUNCFG0/1 `0x12B80540`/`0x20000087`,
  SYSOSCCTRL `0xA0` (bits 7/5 not in UM10912; preserved by `modify`).
- Default config (FRO 12 MHz) through `clocks::init`, re-run on the board (3 Dec 2026): `embassy_blinky` on CTIMER0
  logs "CPU 12 MHz" and 500 033 us by both the driver and DWT, identical to before the clock code.

## Driver plan (proposed order, from the planning notes)

| # | Driver | References | Notes |
|---|---|---|---|
| 1 | Boot path | `examples/blinky_pac.rs` | flash it (with the user's OK) to prove the boot header, VTOR relocation and RTT |
| 2 | **clocks** (`init(Config)`) | Zephyr `board.c`, SDK `fsl_clock.c`/`fsl_power.c` | done, 180 MHz tested on the board (see "Clocks") |
| 3 | **gpio** (+ `iocon` pin config) | embassy-nxp `src/gpio/lpc55.rs` | done, tested on the board (see "GPIO"); pin function mux for other drivers still to add |
| 4 | **time driver** (CTIMER done, tested on the board; RIT after clocks) | embassy-nxp `src/time_driver/*.rs`, efm32xg-hal `src/timer_le/efemb.rs` | see "Time driver" |
| 5 | **pint** (`ExtiInput`-style async wait) | embassy-nxp `src/pint.rs` | 8 slots, INPUTMUX.PINTSEL; IST write only in edge mode |
| 6 | **usart** (Flexcomm) blocking + async | embassy-nxp `src/usart/lpc55.rs` | **Deferred (user, 3 Dec 2026):** the adapter firmware doesn't need it (logs go over defmt RTT), and testing it means soldering to the only board's PIO0_29/30. The Flexcomm instance trait comes with whichever Flexcomm driver is first. |
| 7 | **dma** | embassy-nxp `src/dma/lpc55.rs` | same IP; descriptor table 512-byte aligned; channel n<16 = Flexcomm n/2 |
| 8 | **can** (M_CAN) | `mcan` 0.7 crate + `mcan_core::Dependencies`, Bosch manual, PAC `can` | **blocking done, tested on the board** (see "CAN"); async wrapper with embassy-sync still to do |
| 9 | **usb** (USB1 HS, `embassy-usb-driver`) | `lpc55-hal` `drivers/usbd`, `lpc-usbd`, NXP SDK `usb_device_lpcip3511.c` | **done, tested on the board** (see "USB") |
| 10 | **eeprom** (read-only) | UM10912 ch. 47, data sheet table 23, Zephyr repo `fw/src/eeprom_ro.c` | **done, tested on the board** (see "EEPROM") |
| 11 | wwdt, sct pwm, spi/i2c | embassy-nxp lpc55 | as needed |

Local references:
- **embassy repo:** `~/Workspace/Repos/embassy` (rev `1aabf6140`, 7 Nov 2026): `embassy-nxp/src/*/lpc55.rs` drive
  the same IPs (Flexcomm, DMA, PINT, SCT, GPIO). PAC names differ: ours are field arrays, e.g.
  `DMA0.enableset().write(|w| w.set_ena(ch, true))`. Don't copy its SPI CPHA mapping (inverted, see PAC CLAUDE.md).
- `embassy-hal-internal` 0.5 (`peripherals!`, `interrupt_mod!`, `Peri`), `embassy-time-driver` 0.2.2,
  `embassy-sync` 0.8, `embassy-usb-driver` 0.2.2, `embassy-executor` 0.10: all in `~/.cargo/registry`.
- **The user's efm32xg-hal** (`~/Workspace/Projects/efm32xg-hal`): style reference (docs, `document-features`,
  testsuite with `embedded-test`, `.vscode` settings). Its interrupt ownership and typestate GPIO were **not**
  carried over (see decisions).
- NXP SDK headers/drivers: `~/Workspace/Projects/zephyrproject/modules/hal/nxp/mcux/mcux-sdk-ng/devices/LPC/LPC54000/`
  (LPC54616 has only headers; drivers under `LPC54628/drivers/` and `../../drivers/`).
- Manuals (UM10912, datasheet, errata, Bosch M_CAN): paths in the PAC's CLAUDE.md. `pdftotext -layout` + grep.
- **Pin mux tables per part** (for the drivers' signal-to-pin impls): Zephyr's
  `~/Workspace/Projects/zephyrproject/modules/hal/nxp/dts/nxp/lpc/lpc54xxx/pinctrl/LPC54616J512BD100-pinctrl.h`
  (and `…J256ET180`, `…J512BD208`; `…J512ET100` just includes the BD100 one), e.g.
  `#define FC0_TXD_SCL_MISO_PIO0_30 IOCON_MUX(30, IOCON_TYPE_D, 1)` = flat index 30, FUNC 1. Their pin sets match
  the data sheet (64/145/171, contiguous). **Their `IOCON_TYPE_*` is always D: take pin types from the data sheet.**

## GPIO

Written 3 Dec 2026 (`src/gpio.rs`), embassy-rp/stm32-style on embassy-nxp LPC55's shape:
- `Flex::new` sets FUNC 0, digital, invert off, OD off, DIR input; pull/slew/filter untouched. `Output::new` sets the
  latch before DIR (no glitch). `OutputOpenDrain` = IOCON OD ("simulated open-drain") + output. Reads use `GPIO.b(n)`
  (pin level), output state `GPIO.set(port)`; writes SET/CLR/NOT/DIRSET/DIRCLR only (atomic).
- **Drop** = DIR input + IOCON written to its reset value `0x320` (type I: `0x340`, I2CSLEW = 1). Board read of every
  port 0/1 IOCON: `0x360` (bit 6 reserved reads 1), PIO0_11/12 `0x366` (FUNC 6 = SWD).
- **Packages:** pins by chip feature (data sheet table 4): 100-pin = ports 0..1 (64); TFBGA180 adds ports 2..3 and
  PIO4_0..16 (`pins_180`, 145); LQFP208 adds PIO4_17..31, PIO5_0..10 (`pins_208`, 171). `gpio::init` clocks
  GPIO2/3 (AHBCLKCTRL0) and GPIO4/5 (AHBCLKCTRL2) when present; `AnyPin::steal` panics on a missing pin (`exists`).
- Pin kinds, `PinKind::{Digital, Analog, I2c}` = UM10912 10.5's types D/A/I (data sheet table 4 notes [3] = I,
  [4] = A), by flat index: I = PIO0_13/14, PIO3_23/24
  (no pulls, true open-drain, bit 11 is I2CFILTEROFF so OD is never written); A = PIO0_10..12, 15, 16, 23, 31,
  PIO1_0, PIO2_0/1, PIO3_21/22 (no slew). `set_pull`/`set_slew_rate`
  do nothing where the field doesn't exist.
- **SWD pins:** PIO0_11/12 singletons exist only with feature `swd-pins-as-gpio` (my choice of name, after
  efm32xg-hal's `use_debug_pins`).
- `Pull::{None, Up, Down, Repeater}`, `SlewRate::{Standard, Fast}`, `set_glitch_filter(on)` (filter is **off** at
  reset: FILTEROFF = 1).
- **Board test (3 Dec 2026):** `gpio_test` ends "all passed" (PIO0_29 IOCON reads `0x360` at reset; pulls incl.
  repeater, push-pull against a pull-down, open-drain both ways, Flex latch vs direction, filter bit, reset on drop,
  AnyPin). `embassy_blinky` through `pwr_led!`: DIR0 = `0x180`, DIR1 = `0x25C01060` (exactly the 10 LED-matrix pins),
  timing unchanged.
- **Pin functions for drivers** (`pub(crate)`, on `SealedPin`): `set_as_af(Func::AltN, AfConfig { pull, slew,
  open_drain, invert, glitch_filter })` writes the whole IOCON word (digital mode; fields the pin type lacks are
  skipped; type I pads stay in GPIO pad mode, I2CSLEW = 1, until the I2C driver needs I2C mode).
  `set_as_disconnected()` = DIR input + reset value (also what `Flex` does on drop). `af_value`/`reset_value` are
  `const fn`s with compile-time checks of the bit layout. Signal-to-pin tables (`impl_usart_txd_pin!(PIO0_30,
  FLEXCOMM0, Alt1)` style, from the data sheet's pin table) come with each driver.
- Not done yet: async waits (PINT).

## CAN

Written 4 Dec 2026 (`src/can.rs`) on the **`mcan` 0.7** crate, which does all the M_CAN logic; the HAL only supplies
`mcan_core::Dependencies`:
- `Dependencies::new(p.CAN0, tx, rx, can_clock_hz, &memory)`: checks `can_clock_hz` divides the main clock (1..=256)
  and is <= 80 MHz (`MAX_CAN_CLOCK_HZ`: no limit in UM10912/data sheet; SDK/Zephyr stay at or below 80 MHz, CiA 1301),
  writes `CANnCLKDIV` (one write, HALT = 0, as Zephyr's board code; waits for REQFLAG), clock gate on, reset pulse,
  pins via `set_as_af(…, AfConfig::DEFAULT)`, then **MRBA = message RAM address & 0xFFFF_0000** (Zephyr does the same).
  `mcan` takes each section's 16-bit offset from the low half of its address, so the `SharedMemory` must not cross a
  64 KB boundary (`CanConfigurable::new` returns `MemoryNotAddressableError` then). The PAC's MRBA field `ba` is
  bits 31:16 (UM10912 says 31:0).
- Drop: reset asserted, clock gate off, divider halted, pins back to reset IOCON. Don't touch the instance's registers
  after that (clock-gated block).
- `mcan` checked against M_CAN 3.2.1 (CREL `0x32150320`): same register layout (DBTP 3.1+ format, NBTP, CCCR.NISO
  bit 15), its bit-timing ranges match except data seg2 (see "CAN driver": Bosch's minimum is 2). Its `loopback` config is **external** loopback (TEST.LBCK only: TX drives the
  bus); internal loopback also needs CCCR.MON, which is only writable while `CanConfigurable` (CCE = INIT = 1).
  `mcan` sets GFC to reject non-matching frames: push an accept-all filter. NISO/TDC aren't in its config: set them
  through the PAC before `finalize` if needed.
- Pins (Zephyr pinctrl headers, checked against UM10912 tables 256 to 258): CAN0 TD/RD PIO0_5/PIO0_4, PIO1_2/PIO1_3
  (FUNC 1), PIO3_18/19 (FUNC 4, `pins_180`); CAN1 TD/RD PIO0_1/PIO0_0 (1), PIO1_17/18 (5), PIO4_17/18 (2, `pins_208`).
- **Board test (4 Dec 2026)**, 180 MHz, CAN clock 60 MHz, 500 kbit/s nominal (6 x 20 tq), 2 Mbit/s data
  (2 x 15 tq), both 80 % sample point, no TDC:
  - `can_loopback`: both instances, classic/FD/BRS, standard/extended IDs; CANnCLKDIV = /3, MRBA `0x2000_0000`,
    CREL/ENDN as expected, clock gate off after drop. A 64-byte BRS frame takes about as long as a 12-byte FD frame
    without BRS (the data phase really runs at 2 Mbit/s).
  - `can_crosswire` (ports wired together): both directions, all frames and TX events, ECR 0, DLEC 0 on BRS frames.
  - **Trap found:** the first frame after the other node leaves init mode can go unacknowledged (sender TEC 8, sent
    again): a node only joins after 11 recessive bits (bus integration). The test waits 1 ms after setup.

### CAN driver (`can::Can`, 4 Dec 2026)

Option A of the async-layer discussion (user, 4 Dec 2026): our own embassy-style driver shaped like embassy-stm32's
FDCAN, `mcan` inside. Choices:
- `Can<'d, T, M: Mode, C: Capacities = DefaultCapacities>`; `MessageRam<C = DefaultCapacities>` = `mcan`'s
  `SharedMemory` (default: RX FIFO 0 x 32, TX queue x 16, TX events x 16, 8 + 8 filters, 64-byte elements, ~3.7 KB).
  Only RX FIFO 0, the TX queue and the TX event FIFO are used.
- Setup in `new_inner`: `CanConfigurable` (INIT = CCE = 1), `mcan` config + filters (`Config.standard_filters` /
  `extended_filters`: `&'static [mcan Filter]`), `finalize_initialized()` (still INIT = CCE = 1), then what `mcan`
  doesn't do or overwrites: CCCR NISO/MON/ASM, GFC (non-matching -> FIFO 0 or reject), TDCR + DBTP.TDC, IE/ILS/ILE,
  TXBTIE/TXBCIE all ones; `aux.operational_mode()`. Timestamp counter = nominal bit times (TSCC INC, prescaler 1).
- Async: one handler on line 0 (`CANn_IRQ0`): clears the enabled IR flags it read and wakes rx (RF0N), tx (TC/TCF:
  a queue slot freed), tx-event (TEFN) and error wakers. Futures register, then poll the hardware (cancel-safe).
- **Errors go through one place:** every PSR read (`read_psr`) records LEC/DLEC into `State.errors` (reading PSR
  clears them, so whoever reads first records them); `service_flags` (handler, and `take_errors` with the error mask so
  blocking mode works too) clears only the IR flags it read. `Properties::{take_errors, wait_errors, bus_state,
  error_counters, protocol_status, recover}` (`protocol_status`: the raw PSR through `read_psr`, added 4 Dec 2026 for
  the firmware's GetStatus). Bus-off recovery is manual (`recover()` clears CCCR.INIT). `has_errors()` (5 Dec 2026):
  one atomic load, true if the handler recorded errors not taken yet; the firmware uses it to report the errors
  behind a transmit outcome before the outcome itself, so the host sees them in bus order.
- **Bit timing as prescaler + segments** (5 Dec 2026, for the firmware's `gs_usb`, where the kernel picks timings
  for any bit rate): `BitTiming { prescaler, phase_seg_1, phase_seg_2, sjw }`, `BitTiming::from_bitrate(clock,
  bitrate, …) -> Option` for the old style. Limits `NOMINAL_LIMITS` / `DATA_LIMITS` / `DATA_PRESCALER_MAX_TDC`, from
  **Bosch's M_CAN manual** (v3.3.1): nominal BRP 1..512, seg1 2..255, seg2 **2**..128, SJW 1..128; data BRP 1..32
  (1..2 with TDC), seg1 1..32, seg2 **2**..16, SJW 1..16. Bosch forbids 0 in NTSEG1/NTSEG2/DTSEG2; UM10912 Rev. 2.4
  allows 0 everywhere and gives DTSEG1 as 0..15 (contradicting its own 5-bit field and 49-tq bit time); `mcan` allows
  data seg2 1 and holds seg1 in a `u8` (hence 255, not the register's 256). `new_inner` checks them before clocking
  anything (`ConfigError::BitTiming`). **`mcan` only takes bit rates** and divides its `can_clock` by them (its only
  use of `can_clock`): the driver tells it (`Dependencies::set_timing_clock`, crate-private) a clock = lcm of the two
  phases' clock periods per bit (<= 512 x 384 x 32 x 48, fits u32) and bit rates that divide it, so `mcan` writes
  exactly the prescalers given; CANnCLKDIV keeps the real clock. Direct `mcan` users of `Dependencies` are unaffected.
- **One-shot:** `Config.automatic_retransmission` (default `true`; `false` = CCCR.DAR). In DAR mode a successful
  frame's TX event has event type "transmission in spite of cancellation" (the driver doesn't look at it); a failed
  frame leaves the queue with no event (TXBCF set, TXBTO not) and **raises no TCF** (seen on the board).
- **Outcomes of marked frames** (5 Dec 2026, for the firmware's dropped-frame reports): `CanTxEvents::read_outcome`
  / `try_read_outcome` give `TxOutcome::Sent(TxEvent)` or `TxOutcome::Unsent { marker }` (cancelled, or failed in
  one-shot mode); `CanTx::cancel_all` (TXBCR = TXBRP). `State.marked` has a bit per queue buffer holding a marked
  frame without a known outcome, `State.markers` its marker (set in `try_write_inner` at the put index).
  `take_unsent` (every poll): returns at once if nothing is marked; finished = marked & !TXBRP; TXBTO bits are sent
  (their TX events come through the FIFO); TXBCF without TXBTO is unsent. Woken through `unsent_waker` on TCF, TFE,
  PEA, PED; not on TC (that was a second wake per frame), since `read_outcome` also registers the TX event waker.
  Seen on the board: unsent frames don't come back in age order after a `cancel_all` (the put index no longer tells
  which buffer is older), so they're reported "in no particular order"; a frame being retransmitted finishes its
  current attempt after `cancel_all`; in bus-off `cancel_all` takes effect at once; recovery after `recover()` took
  2847 us at 500 kbit/s (129 x 11 bits).
- **Board test (5 Dec 2026), `can_async` steps 5-7:** refused timings (seg2 1, data BRP 3 with TDC, BRP 0); a
  timing with non-integer bit rates (7 x 17 tq, 3 x 13 tq): NBTP `0x06060B03`, DBTP `0x00020731` on both, burst
  passes; one-shot against a monitor: TEC 8 (one attempt), no TX event, not sent again, `Unsent` reported; one-shot
  burst: all 48 TX events. Steps 8-9: `cancel_all` while 3 frames are retransmitted gives each `Unsent` once;
  bus-off (CAN1 at a different bit rate), `cancel_all` in bus-off gives both `Unsent`, recovery, then a burst.
- `split(&mut self)` -> `Parts` (borrowed, two lifetimes: `CanTx<'a, 'd, …>`), so the M_CAN can't be clock-gated
  while a part lives. Reconfigure = drop + `Can::new` again with `reborrow()`ed singletons. Drop disables the NVIC line
  before `Dependencies` gates the clock.
- `Frame`: own type (id, raw DLC, FDF/BRS/ESI/RTR, 64-byte buffer), `new`/`new_remote`/`new_fd` (pads to the next FD
  length), `embedded_can::Frame` impl. `TxEvent` carries marker/id/DLC/FD/BRS; no TX timestamp (`mcan` keeps the
  element header private).

## USB

Written 4 Dec 2026 (`src/usb.rs`, `src/usb/{driver,ram}.rs`), embassy-stm32-USB-shaped. Decisions (user, 4 Dec 2026):
async-only (above); **single buffering** (embassy-usb-driver 0.2.2 on crates.io has no double-buffer alloc hooks;
the layout leaves room); USB.15 handled in the driver, mode in `usb::Config.usb15`; **high-speed descriptors only**
(embassy-usb 0.6 has no other-speed config; the driver logs the speed at each bus reset); test IDs **c0de:cafe**
(udev rule `/etc/udev/rules.d/71-embassy-testusb.rules`, pyusb in `~/Workspace/Projects/waveshare-usb-can-fd-linux/.venv`).
- **Any crystal (user, 5 Dec 2026: a HAL must not bake in the board's 12 MHz).** `usb::Config.clock_source:
  ClockSelect::{Auto (default), UsbPll, SystemPll}` (user: users can force one); `usb::check_clocks(&ClockConfig,
  ClockSelect)` (`const fn`) / `power_up` pick the 48 MHz source. Auto: (1) the **USB PLL** from clk_in if
  `src/usb/pll.rs` finds an exact setting (only Fcco = 192 MHz, 2P = 4, works: M * Fin / N = 192 MHz, N <= 4,
  M <= 256; largest N with Fref >= 1 MHz, which gives the SDK's N 4 / M 64 for 12 MHz; 16/24/8/19.2/9 MHz work,
  **10/20/25 MHz don't**); (2) else the **system PLL output / div** if it is a multiple of 48 MHz and runs from clk_in
  (UM10912 lists pll_clk as a USB1 PHY clock; **not tested on hardware**). **In practice only 144 MHz (/ 3):** 96 MHz
  needs system PLL P = 2, which `clocks/pll.rs` skips for erratum PLL.1 (`ClockError::PllNoExactSetting`). Errors
  `SystemClockTooLow`, `NoClkIn` (FRO can't clock USB1), `UsbPllNo48MHz`, `SystemPllNot48MHzMultiple`, `No48MHz`,
  `Clocks(_)`; the rules are compile-time asserts in `usb.rs`. Host tests:
  `rustc --edition 2021 --test src/usb/pll.rs -o /tmp/usb_pll && /tmp/usb_pll`. Board (5 Dec 2026, 12 MHz, Auto):
  logs `48 MHz from UsbPll`, USBPLLCTRL `0xD3F` as before, USB1CLKSEL (`0x4000_02AC`; **UM10912 table 156's heading
  says 0x2A8, a typo: that's USB0CLKSEL**) = 2, `usb_loopback.py` info + echo pass.
- **Bring-up** (`power_up`, Zephyr board.c + SDK `CLOCK_EnableUsbhs0DeviceClock`): checks the clocks (above) and
  AHB >= 90 MHz (data sheet; UM says 60); VD3, VD5 (`vd_ok_load(4)`), USB RAM power, PHY (PDRUNCFG1), USBHSH clock on
  for PORTMODE.DEV_ENABLE then off, USB PLL (12 MHz: M 64 / N 4 / P 2 = 48 MHz, USBPLLCTRL `0xD3F`), **USB1CLKSEL before
  USB1CLKDIV** (trap: the divider's REQFLAG stays 1 without an input clock, and USB1CLKSEL is "none" at reset), USB1D +
  USB1RAM clocks, USB1D reset pulse, USB RAM zeroed. DEVCMDSTAT = DEV_EN + FORCE_NEEDCLK, LPM_SUP off. INFO reads 2.0.
- **USB RAM** (`ram.rs`, driver-owned, keep it out of `memory.x`): list at 0x000 (EPLISTSTART), SETUP 0x080, EP0 OUT
  0x0C0, EP0 IN 0x100, then one buffer per endpoint (mps rounded to 64) from 0x140. Every packet is copied.
- **State machine**: `State` bit masks per physical endpoint n = 2*ep + IN: `armed` (driver set Active) -> `done` (the
  handler saw the interrupt with Active clear; EP0 keeps Active set, the handler clears it), `enabled`, `stalled`,
  `toggle_reset` (TR with the next arming). OUT always armed with mps (USB.1), length = armed - remaining. `read` arms
  only while waiting (NAK backpressure); `write` waits until the host took the packet. Futures are cancel-safe (an
  armed endpoint stays armed and is picked up by the next call). The futures read `done` and `armed` together in a
  critical section: the handler clears one and sets the other, and a completion between two separate reads looked
  like "neither" (fixed 5 Dec 2026: `write` returned `Disabled` for a packet the host had taken, hundreds of times
  per second under CAN traffic; `read` could re-arm over a packet just received). Bus reset (DRES_C): list reset (D on all), state
  cleared, `resets` counter aborts control transfers in progress.
- **USB.15** (`Usb15Workaround::{Off, Hold, HoldAndSkip}`, default `HoldAndSkip`): an OUT of len % 8 == 4 starts a
  hold (INTONNAK_AI/CI on); IN arming with data waits; any IN event (NAK or data) ends it; IN events are processed
  before OUT events in one handler run (an IN in the same batch can't be known to follow the OUT). `arm_in` runs the
  handler body in a critical section first (closes the race with a just-completed OUT). `HoldAndSkip` also EPSKIPs
  armed INs and re-arms them after the NAK (skip vs sent told apart by NBytes unchanged); `usb::usb15_stats` counts.
- Interrupt IN endpoints run as generic (bulk) entries (USB.13); interrupt OUT periodic (keeps USB.13). Isochronous
  refused. Remote wake-up `Unsupported` (USB.3). VBUS: `PowerDetected` once at start (bus-powered).
- **Board test (4 Dec 2026)**, 180 MHz, `usb_loopback` + `scripts/usb_loopback.py`: enumerates at **480M** first
  time; echo 1..1100 B all correct; **USB.15: with `Off`, 100 % of OUTs of 4 or 12 mod 16 zero the next IN's first
  byte (both IN armed after the OUT and pre-armed); `Hold` fixes the after-OUT case only; `HoldAndSkip` fixes both
  (holds 288, skips 288, too late 0)**; 511-byte ping-pong 11.5k round trips/s (87 us), 4095-byte echoes 7.0 MB/s
  each way; 3 x `usbreset` + pyusb `reset()` mid-run re-enumerate at high speed and keep working.
- **Suspend/resume (board, 4 Dec 2026):** with `power/control` = `auto` (root) and a 1 s delay, the idle device
  suspends (`event: suspended` from embassy-usb's handler); opening it with pyusb resumes it without a bus reset; full
  `usb_loopback.py` passes after each of 3 resumes, speed unchanged. Each power-up also logs suspended -> resumed
  (~360 ms) before the first bus reset: the bus idles until the host resets the device.
- **Unplug/replug (board, 4 Dec 2026):** the board is bus-powered (the J-Link doesn't power it), so unplugging is a
  power cycle (probe-rs loses the target) and the driver's VBUS-lost (DCON_C) path can't happen. Cold boot from flash
  without the debugger: enumerates at 480M, full `usb_loopback.py` passes.
- **The `loopback: disabled`/`configured` pairs were the `done`/`armed` race** (checked 5 Dec 2026, same board, same
  script, the commit before the fix built from a worktree):
  - before the fix: full `usb_loopback.py` plus 10 more `echo` runs (~12 000 transfers) logged 41 `loopback: disabled`;
    the first full run **failed with 1 wrong echo out of 1098** (likely a multi-packet echo cut short when `write`
    returned the spurious `Disabled`; not reproduced in the next 10 runs);
  - after the fix: full `usb_loopback.py` twice plus 8 `echo` runs: **0 `disabled`, 0 wrong**, USB.15 969 holds /
    969 skips / 0 too late; 511-byte ping-pong 11 965-12 134 round trips/s (83 us), 4095-byte echoes 7.1-7.2 MB/s.
- Not tested yet: Windows hosts, full-speed hubs (USB.6).

## EEPROM

Written 4 Dec 2026 (`src/eeprom.rs`), **read-only by design**: no write, erase or program API, and the driver never
touches `CMD`, `AUTOPROG` or `WSTATE`. The NXP SDK's `EEPROM_Init` is not read-only (it ends with an erase/program
command): don't port it.
- `new`: clock on (AHBCLKCTRL0), power up only if off (PDRUNCFG1 `PD_EEPROM`, PDRUNCFG0 VD6, the controller's
  PWRDWN; all on after reset), 200 us wait only then; CLKDIV = `ceil(ahb_clk / 1.5 MHz) - 1` (panics if that falls
  under 800 kHz, only possible below 3 MHz); RWSTATE from the data sheet's minimums (RPHASE1 >= 70 ns, RPHASE2 >= 35 ns,
  table 23; UM10912's formula is garbled) but never below the reset/SDK values 15/8 cycles, which cover up to 214 MHz.
  No reset pulse (the reference code that read this board didn't need one). Drop: clock off, power left on.
- Reads are volatile 32-bit word reads (as the reference code); `read` takes any offset/length and reads the words
  around it, bytes in memory order.
- **Board test (4 Dec 2026)**, `eeprom_read` at 180 MHz: CLKDIV `0x77` (1.5 MHz), RWSTATE `0xE07`, PWRDWN 0; 16 KB as
  words in 135k cycles (~33 cycles per word); bytes at odd offsets and a re-read after drop + rebuild match; bounds
  OK; page 2 reads the serial number (words byte-reversed); no word of the EEPROM reads `0xFFFFFFFF`.

## Time driver

**Decided (user, 3 Dec 2026):** user-selectable by feature, one per CTIMER instance: `time-driver-ctimer0` …
`-ctimer4` (internal `_time-driver` implies `rt`, enables `embassy-time-driver/tick-hz-1_000_000`). Two at once is a
`compile_error!`. A RIT driver (`time-driver-rit`, tick = main clock, user picks the matching `tick-hz-*`, `init`
checks it) comes after the clock code; MRT/UTICK/RTC maybe later.

`src/time_driver.rs` (CTIMER, 1 MHz):
- Free-running 32-bit counter, prescaler `clk / 1 MHz - 1` (asserts the clock is a multiple of 1 MHz).
- Half-lap `period` scheme from embassy-stm32 (`calc_now`): MR0 = 0 (wrap) and MR1 = 0x8000_0000 interrupt. The
  updates are **idempotent** (wrap only moves an odd period on, half only an even one), so the possible MR0 match as
  the counter starts at 0 can't skew time. MR2 = alarm, enabled only when < 3/4 lap ahead (`ARM_AHEAD`), re-checked
  at every half-lap.
- CTIMER0..2: clock/reset via SYSCON AHBCLKCTRL1/PRESETCTRL1, clocked by the AHB clock (`clocks::ahb_clk()`).
  CTIMER3/4: the driver enables the async APB bridge (`SYSCON.asyncapbctrl`), sets `ASYNCAPBCLKSELA = Fro12Mhz`
  (so their tick doesn't depend on the main clock; FRO 12 MHz must stay on), then ASYNC clock/reset.
- The chosen CTIMER leaves `Peripherals` (cfg in `chip.rs`); its IRQ handler is a `#[no_mangle] extern "C" fn
  CTIMERn` in the driver (binding it again is a duplicate-symbol link error).
- `src/clocks.rs`: `ahb_clk()` (set by `init` from the clock config) and `FRO_12M_HZ`.
- Examples: `embassy_blinky` (any `time-driver-*`; logs a 500 ms timer measured by the driver and by the DWT cycle
  counter), `time_driver_wrap` (`time-driver-ctimer4`; jumps CTIMER4's counter to 50 ms before the half-lap, the
  wrap, and the next half-lap, checks timers fire on time and `now()` stays monotonic).
- **Trap found (3 Dec 2026):** reading ASYNC_SYSCON (`0x4004_0000`) while `SYSCON.asyncapbctrl.enable` = 0 (reset)
  stalls the bus: the probe got WAIT/FAULT and couldn't connect until the stall cleared. Enable the bridge first.

## Open questions

- (Decided 4 Dec 2026: the firmware lives in `~/Workspace/Projects/waveshare-usb-can-fd-rs`, own repo, HAL by path.)

## State (3 Dec 2026)

- Scaffold: compiles clean for all feature combos above.
- **Boot header verified on the board (3 Dec 2026)** with `cargo run --release --example blinky_pac`: probe-rs
  flashes and runs it, defmt over RTT works. Flash reads back the linker's header (checksum word depends on the build, e.g. `0xDFFE3CAA`; ECRP
  `0xFFFFFFFF`); after a plain `probe-rs reset` (boot ROM path, no debugger setting PC) VTOR = `0x200` and PIO1_12
  keeps toggling. The board no longer runs the Zephyr firmware (reflash it from the Zephyr repo when needed).
- Features: chip (`lpc54616j512bd100` default, `…j512et100`, `…j256et180`, `…j512bd208`), `rt` (default), `memory-x`, `sram-all`, `swd-pins-as-gpio`, `embassy`, `defmt`, `log`, `time-driver-ctimer0..4` (+ internal `_time-driver`).
- **Time driver tested on the board (3 Dec 2026)**, FRO 12 MHz boot clocks:
  - `embassy_blinky` on CTIMER0 (AHB path): 500 ms timer = 500 033 us by the driver and by DWT, every period.
  - `embassy_blinky` on CTIMER4 (async bridge, FRO 12 MHz): 500 036 us by both.
  - `time_driver_wrap` on CTIMER4: timers across 2^31, 2^32 and 3*2^31 fire 43 us late, `now()` stays monotonic
    (~4286 reads / 10 ms), spin-only wrap to `0x2_0000_1f46` OK; ends "all passed".
- **Clocks done**, 180 MHz from the crystal tested on the board (see "Clocks").
- **GPIO done**, tested on the board (see "GPIO").
- **CAN blocking done**, tested on the board (see "CAN").
- **EEPROM (read-only) done**, tested on the board (4 Dec 2026, see "EEPROM").
- **USB1 driver done, tested on the board (4 Dec 2026)**: see "USB".
- **CAN driver (`can::Can`, blocking + async) tested on the board (4 Dec 2026):** `can_async` ends "all passed":
  48-frame bursts both ways in ~10.9 ms each (500k/2M, 64-byte FD frames among them), TX events in order, no errors;
  ACK errors against a bus-monitoring node, error passive (TEC 128) after 4.6 ms, `state_changed` at warning and
  passive; drop + rebuild (CAN0 dropped mid-retransmission) and traffic again. `can_loopback`/`can_crosswire` still
  pass with the new `disable()` (INIT + clock stop request before reset and clock gate).
- **Trap found (4 Dec 2026): the HAL's `defmt` feature + a CTIMER3/4 time driver wedged the bus at boot.**
  `clocks::init` logs (`debug!`) before `time_driver::init`; the examples' `defmt::timestamp!` calls `Instant::now()`,
  which read CTIMER4 with the async APB bridge still off (the ASYNC_SYSCON trap). Fixed: the driver's `now()` returns
  0 until `init` has run (`running` flag). Every earlier example ran without the HAL's `defmt`, so it never showed.
- **Recovering a board whose firmware wedges the bus** (probe-rs can't halt; DAP WAIT/FAULT, AP faults): SEGGER
  `~/Programs/JLink/JLinkExe -device LPC54616J512 -if SWD -speed 4000 -autoconnect 1 -NoGui 1 -CommandFile f` with
  `connect`, `r`, `loadfile <copy of an example ELF named *.elf>`, `r`, `g`, `exit`. J-Link's reset (VC_CORERESET +
  SYSRESETREQ, "halt after bootloader") halts before user code; probe-rs's `--connect-under-reset` timed out.

## Next steps (for the next session)

1. The adapter firmware: `~/Workspace/Projects/waveshare-usb-can-fd-rs` (scaffold 4 Dec 2026; its `CLAUDE.md` has
   the plan). HAL work now comes from its needs (the read-only EEPROM driver is done). USART is deferred.
2. The RIT time driver (`time-driver-rit`, tick = system clock; see "Time driver"); the rest of the driver plan.

Conventions that came up while scaffolding:
- In `const` contexts use `core::assert!`: the crate-wide `assert!` from `fmt.rs` is defmt's, which isn't const.
- Flashing: `.claude/settings.local.json` (gitignored) allows `probe-rs run`, `timeout … probe-rs run` and
  `cargo run --release --example` (user, 3 Dec 2026). Run them as single commands (log to a file, read it after),
  so the allow rules match.
- Peripheral reads on the board: never touch a block whose bus bridge or clock is off (ASYNC_SYSCON trap above;
  clock-gated blocks read as faults or 0).
