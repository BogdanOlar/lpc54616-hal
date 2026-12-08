//! Read the on-chip EEPROM with the read-only driver: bytes at any offset, or whole words.
//!
//! `cargo run --release --example eeprom_read`
//!
//! Uses no pins, so it runs on any LPC54616 board. The driver can't write the EEPROM, so neither can this example.

#![no_std]
#![no_main]

use cortex_m_rt::entry;
use defmt::info;
use lpc54616_hal::eeprom::{self, Eeprom};
use {defmt_rtt as _, panic_probe as _};

#[entry]
fn main() -> ! {
    // Default clocks: the FRO at 12 MHz.
    let p = lpc54616_hal::init(Default::default());
    let eeprom = Eeprom::new(p.EEPROM);

    // Bytes: any offset and length within the EEPROM.
    let mut bytes = [0u8; 16];
    eeprom.read(0, &mut bytes).unwrap();
    info!("bytes 0..16: {=[u8]:02x}", bytes);

    // Whole 32-bit words, by word index.
    let mut words = [0u32; 4];
    eeprom.read_words(0, &mut words).unwrap();
    info!("words 0..4: {=[?]:08x}", words);

    // Past the end: an error, not a bus fault.
    info!(
        "read at the end: {}",
        eeprom.read(eeprom::SIZE - 2, &mut bytes).is_err()
    );

    info!("eeprom_read: done");
    loop {
        cortex_m::asm::wfi();
    }
}
