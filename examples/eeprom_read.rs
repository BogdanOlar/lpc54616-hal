//! Reads the EEPROM through the read-only driver, at 180 MHz from the crystal (the adapter firmware's clock): the
//! whole 16 KB as words, then again as bytes at odd offsets and lengths, then once more after dropping and rebuilding
//! the driver; all three must agree. Checks out-of-bounds reads, logs the controller's timing registers and the
//! first 20 bytes of page 2 (where the Waveshare USB-CAN-FD-B keeps its serial number). Ends with "all passed".
//!
//! Nothing here writes the EEPROM: the driver can't.
//!
//! `cargo run --release --example eeprom_read`

#![no_std]
#![no_main]

use cortex_m_rt::entry;
use defmt::{assert, assert_eq, info};
use lpc54616_hal::clocks::{ClkIn, ClockConfig, PllSource};
use lpc54616_hal::eeprom::{self, Eeprom, OutOfBounds};
use lpc54616_hal::pac;
use {defmt_rtt as _, panic_probe as _};

const WORDS: usize = eeprom::SIZE / 4;

static mut WORDS_BUF: [u32; WORDS] = [0; WORDS];
static mut BYTES_BUF: [u8; eeprom::SIZE] = [0; eeprom::SIZE];

#[entry]
fn main() -> ! {
    let mut config = lpc54616_hal::Config::default();
    config.clocks = ClockConfig::pll(PllSource::ClkIn(ClkIn::Crystal(12_000_000)), 180_000_000);
    let mut p = lpc54616_hal::init(config);
    info!("eeprom_read: up");
    let mut cp = cortex_m::Peripherals::take().unwrap();
    cp.DCB.enable_trace();
    cp.DWT.enable_cycle_counter();

    // SAFETY: only `main` uses these, once.
    let (words, bytes) = unsafe {
        (
            (&raw mut WORDS_BUF).as_mut().unwrap(),
            (&raw mut BYTES_BUF).as_mut().unwrap(),
        )
    };

    let ee = Eeprom::new(p.EEPROM.reborrow());
    info!(
        "CLKDIV {=u32:#x}, RWSTATE {=u32:#x}, PWRDWN {=u32}",
        pac::EEPROM.clkdiv().read().0,
        pac::EEPROM.rwstate().read().0,
        pac::EEPROM.pwrdwn().read().0
    );
    assert_eq!(pac::EEPROM.clkdiv().read().clkdiv(), 119, "180 MHz / 120 = 1.5 MHz");

    // 1. Everything, as words.
    let t0 = cortex_m::peripheral::DWT::cycle_count();
    ee.read_words(0, words).unwrap();
    let t1 = cortex_m::peripheral::DWT::cycle_count();
    info!("16 KB as words: {} cycles", t1.wrapping_sub(t0));

    // 2. Everything again, as bytes, in odd-sized pieces at odd offsets (1, 2, 3, ... 13 bytes, then again).
    let mut off = 0;
    let mut len = 1;
    while off < eeprom::SIZE {
        let n = len.min(eeprom::SIZE - off);
        ee.read(off, &mut bytes[off..off + n]).unwrap();
        off += n;
        len = len % 13 + 1;
    }
    for (i, w) in words.iter().enumerate() {
        assert_eq!(
            *w,
            u32::from_le_bytes(bytes[4 * i..4 * i + 4].try_into().unwrap()),
            "word {}",
            i
        );
    }
    info!("bytes at odd offsets match the words");

    // 3. Bounds.
    let mut b = [0u8; 4];
    // (`OutOfBounds` is only `defmt::Format` with the HAL's `defmt` feature, which the examples don't turn on.)
    assert!(
        ee.read(eeprom::SIZE - 3, &mut b) == Err(OutOfBounds),
        "read past the end"
    );
    assert!(
        ee.read(usize::MAX, &mut b) == Err(OutOfBounds),
        "offset + len overflows"
    );
    assert!(ee.read(eeprom::SIZE - 4, &mut b).is_ok(), "last 4 bytes");
    assert!(ee.read(eeprom::SIZE, &mut []).is_ok(), "empty read at the end");
    let mut w = [0u32; 2];
    assert!(
        ee.read_words(WORDS - 1, &mut w) == Err(OutOfBounds),
        "words past the end"
    );
    assert!(ee.read_words(WORDS - 2, &mut w).is_ok(), "last 2 words");

    // 4. Drop (clock off) and rebuild: same contents.
    drop(ee);
    assert!(!pac::SYSCON.ahbclkctrl0().read().eeprom(), "clock off after drop");
    let ee = Eeprom::new(p.EEPROM.reborrow());
    let mut again = [0u32; 64];
    for chunk in 0..WORDS / again.len() {
        ee.read_words(chunk * again.len(), &mut again).unwrap();
        assert_eq!(
            &again[..],
            &words[chunk * again.len()..(chunk + 1) * again.len()],
            "after rebuild"
        );
    }
    info!("same contents after drop + rebuild");

    // Page 2's first 20 bytes, as stored, and with each word's bytes reversed.
    let mut page2 = [0u8; 20];
    ee.read(2 * eeprom::PAGE_SIZE, &mut page2).unwrap();
    info!("page 2: {=[u8]:02x}", page2);
    for word in page2.chunks_mut(4) {
        word.reverse();
    }
    for c in page2.iter_mut() {
        if !(0x20..0x7f).contains(c) {
            *c = b'.';
        }
    }
    info!("page 2, words reversed: {=[u8]:a}", page2);

    let blank = words.iter().filter(|w| **w == 0xFFFF_FFFF).count();
    info!("{} of {} words read 0xFFFFFFFF", blank, WORDS);

    info!("all passed");
    loop {
        cortex_m::asm::wfi();
    }
}
