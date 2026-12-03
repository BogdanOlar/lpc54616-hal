//! Linker setup.
//!
//! - `lpc54616-boot.x` (the boot header: vector checksum and ECRP) always goes to `$OUT_DIR`, which cargo puts on
//!   the linker search path of every crate that depends on this one, so any `memory.x` can `INCLUDE` it.
//! - `memory.x` always goes to `$OUT_DIR/examples`, which is on the search path of this crate's examples only.
//!   With the `memory-x` feature it also goes to `$OUT_DIR`, for dependents.
//! - The examples (and only they) link with `link.x` and `defmt.x`. A firmware crate passes these itself
//!   (`.cargo/config.toml` or its own `build.rs`).

use std::env;
use std::fs;
use std::path::PathBuf;

fn main() {
    let out = PathBuf::from(env::var_os("OUT_DIR").unwrap());
    let memory_x = include_bytes!("memory.x");

    fs::write(out.join("lpc54616-boot.x"), include_bytes!("lpc54616-boot.x")).unwrap();
    println!("cargo:rustc-link-search={}", out.display());

    let examples = out.join("examples");
    fs::create_dir_all(&examples).unwrap();
    fs::write(examples.join("memory.x"), memory_x).unwrap();
    println!("cargo:rustc-link-arg-examples=-L{}", examples.display());

    if env::var_os("CARGO_FEATURE_MEMORY_X").is_some() {
        fs::write(out.join("memory.x"), memory_x).unwrap();
    }
    println!("cargo:rerun-if-changed=memory.x");
    println!("cargo:rerun-if-changed=lpc54616-boot.x");

    // `--nmagic`: the memory regions aren't 64 KB aligned (cortex-m-quickstart#95).
    println!("cargo:rustc-link-arg-examples=--nmagic");
    println!("cargo:rustc-link-arg-examples=-Tlink.x");
    // defmt is a dev-dependency, so the examples always need its linker script.
    println!("cargo:rustc-link-arg-examples=-Tdefmt.x");
}
