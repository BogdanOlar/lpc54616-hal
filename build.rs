//! Chip selection and linker setup.
//!
//! - Exactly one chip feature (`lpc54616j512bd100` …) must be on. It sets the cfgs the sources use:
//!   - `pins_180`: the TFBGA180's pins (ports 0..3 and PIO4_0..16; LQFP208 too);
//!   - `pins_208`: the LQFP208's extra pins (PIO4_17..31, PIO5_0..10);
//!   - `flexcomm9`: Flexcomm 9 has pins (both 180/208-pin packages; its signals are all on ports 2..4).
//!
//!   Neither 100-pin package has any of these: they share one pin set, ports 0 and 1 (data sheet table 4).
//! - `lpc54616-boot.x` (the boot header: vector checksum and ECRP) always goes to `$OUT_DIR`, which cargo puts on
//!   the linker search path of every crate that depends on this one, so any `memory.x` can `INCLUDE` it.
//! - `memory.x`, with the chip's flash size, always goes to `$OUT_DIR/examples`, which is on the search path of this
//!   crate's examples only. With the `memory-x` feature it also goes to `$OUT_DIR`, for dependents.
//! - The examples (and only they) link with `link.x` and `defmt.x`. A firmware crate passes these itself
//!   (`.cargo/config.toml` or its own `build.rs`).

use std::env;
use std::fs;
use std::path::PathBuf;

/// A chip feature and what it selects.
struct Chip {
    feature: &'static str,
    pins: Pins,
    flash_kb: u32,
    /// SRAM2/3 exist (all 200 KB parts). The 136 KB parts lack them: see the `sram-all` check below.
    sram23: bool,
}

#[derive(Clone, Copy, PartialEq)]
enum Pins {
    /// LQFP100 and TFBGA100: ports 0 and 1, 64 pins.
    P100,
    /// TFBGA180: ports 0..3 and PIO4_0..16, 145 pins.
    P180,
    /// LQFP208: ports 0..4 and PIO5_0..10, 171 pins.
    P208,
}

/// Data sheet table 2 (ordering options): every LPC54616.
const CHIPS: &[Chip] = &[
    Chip {
        feature: "lpc54616j512bd100",
        pins: Pins::P100,
        flash_kb: 512,
        sram23: true,
    },
    Chip {
        feature: "lpc54616j512et100",
        pins: Pins::P100,
        flash_kb: 512,
        sram23: true,
    },
    Chip {
        feature: "lpc54616j256et180",
        pins: Pins::P180,
        flash_kb: 256,
        sram23: false,
    },
    Chip {
        feature: "lpc54616j512bd208",
        pins: Pins::P208,
        flash_kb: 512,
        sram23: true,
    },
];

fn feature(name: &str) -> bool {
    env::var_os(format!("CARGO_FEATURE_{}", name.to_uppercase().replace('-', "_"))).is_some()
}

fn main() {
    for cfg in ["pins_180", "pins_208", "flexcomm9"] {
        println!("cargo::rustc-check-cfg=cfg({cfg})");
    }

    let chosen: Vec<&Chip> = CHIPS.iter().filter(|c| feature(c.feature)).collect();
    let all = CHIPS.iter().map(|c| c.feature).collect::<Vec<_>>().join(", ");
    let chip = match chosen.as_slice() {
        [chip] => chip,
        [] => panic!("\n\nlpc54616-hal: enable one chip feature: {all}\n\n"),
        _ => panic!(
            "\n\nlpc54616-hal: more than one chip feature is on ({}). `lpc54616j512bd100` is a default feature: \
             to pick another chip, use `default-features = false` (and add `rt` back if you need it).\n\n",
            chosen.iter().map(|c| c.feature).collect::<Vec<_>>().join(", ")
        ),
    };

    if chip.pins != Pins::P100 {
        println!("cargo::rustc-cfg=pins_180");
        println!("cargo::rustc-cfg=flexcomm9");
    }
    if chip.pins == Pins::P208 {
        println!("cargo::rustc-cfg=pins_208");
    }

    if feature("sram-all") && !chip.sram23 {
        panic!(
            "\n\nlpc54616-hal: `sram-all` clocks SRAM2/3, which the {} doesn't have (136 KB SRAM: SRAMX 32 KB + \
             SRAM0 64 KB + SRAM1 32 KB + USB 8 KB; its `memory.x` RAM is SRAM0 + SRAM1, 96 KB, needing no setup).\n\n",
            chip.feature
        );
    }

    let out = PathBuf::from(env::var_os("OUT_DIR").unwrap());

    fs::write(out.join("lpc54616-boot.x"), include_bytes!("lpc54616-boot.x")).unwrap();
    println!("cargo:rustc-link-search={}", out.display());

    // memory.x is written for 512 KB of flash; only the flash length depends on the chip.
    let memory_x = include_str!("memory.x");
    let flash_512 = "LENGTH = 512K - 0x200";
    assert_eq!(
        memory_x.matches(flash_512).count(),
        1,
        "memory.x: FLASH length not found"
    );
    let memory_x = memory_x.replace(flash_512, &format!("LENGTH = {}K - 0x200", chip.flash_kb));

    let examples = out.join("examples");
    fs::create_dir_all(&examples).unwrap();
    fs::write(examples.join("memory.x"), &memory_x).unwrap();
    println!("cargo:rustc-link-arg-examples=-L{}", examples.display());

    if feature("memory-x") {
        fs::write(out.join("memory.x"), &memory_x).unwrap();
    }
    println!("cargo:rerun-if-changed=memory.x");
    println!("cargo:rerun-if-changed=lpc54616-boot.x");

    // `--nmagic`: the memory regions aren't 64 KB aligned (cortex-m-quickstart#95).
    println!("cargo:rustc-link-arg-examples=--nmagic");
    println!("cargo:rustc-link-arg-examples=-Tlink.x");
    // defmt is a dev-dependency, so the examples always need its linker script.
    println!("cargo:rustc-link-arg-examples=-Tdefmt.x");
}
