//! GPIO self-test on the board's bare legs PIO0_29 and PIO0_30 (the debug UART's RXD/TXD; nothing is connected to
//! them): pull resistors, push-pull and open-drain outputs, `Flex` switching, the reset on drop. Ends with "all
//! passed", or panics at the first failed check.
//!
//! `cargo run --release --example gpio_test`

#![no_std]
#![no_main]

use cortex_m_rt::entry;
use defmt::{assert, assert_eq, info};
use lpc54616_hal::gpio::{Flex, Input, Level, Output, OutputOpenDrain, Pull};
use lpc54616_hal::pac;
use {defmt_rtt as _, panic_probe as _};

/// Let a floating pin follow its pull resistor (~50 kΩ against a few pF: microseconds; 1 ms is plenty).
fn settle() {
    cortex_m::asm::delay(12_000); // 1 ms at 12 MHz
}

#[entry]
fn main() -> ! {
    let mut p = lpc54616_hal::init(Default::default());
    info!("gpio_test: up");

    // The IOCON fields this driver sets: FUNC, MODE, INVERT, DIGIMODE, FILTEROFF, SLEW, OD (bit 6 is reserved on
    // type D pins and reads 1).
    let iocon = |n: usize| pac::IOCON.pin(n).read().0 & 0xFBF;
    let reset = iocon(29);
    info!("PIO0_29 IOCON at reset: {=u32:#x}", pac::IOCON.pin(29).read().0);
    assert_eq!(reset, 0x320, "IOCON reset value");

    // Input with each pull.
    {
        let mut pin = Input::new(p.PIO0_29.reborrow(), Pull::Up);
        settle();
        assert!(pin.is_high(), "pull-up");
        pin.set_pull(Pull::Down);
        settle();
        assert!(pin.is_low(), "pull-down");
        pin.set_pull(Pull::Repeater);
        settle();
        assert!(pin.is_low(), "repeater keeps low");
        pin.set_pull(Pull::Up);
        settle();
        pin.set_pull(Pull::Repeater);
        settle();
        assert!(pin.is_high(), "repeater keeps high");
        info!("input pulls: ok");
    }
    assert_eq!(iocon(29), 0x320, "IOCON after Input drop");
    assert_eq!(pac::GPIO.dir(0).read() & (1 << 29), 0, "DIR after Input drop");

    // Push-pull output, read back through the pin and through the output register.
    {
        let mut pin = Output::new(p.PIO0_29.reborrow(), Level::High);
        assert!(pin.is_set_high());
        settle();
        assert!(pac::GPIO.b(29).read().pbyte(), "drives high");
        pin.set_low();
        settle();
        assert!(!pac::GPIO.b(29).read().pbyte(), "drives low");
        pin.toggle();
        settle();
        assert!(pin.get_output_level() == Level::High);
        assert!(pac::GPIO.b(29).read().pbyte(), "toggle");
        // Against the pull-down: a push-pull high must win.
        pac::IOCON
            .pin(29)
            .modify(|w| w.set_mode(pac::iocon::vals::Mode::PullDown));
        settle();
        assert!(pac::GPIO.b(29).read().pbyte(), "drives high against pull-down");
        info!("push-pull output: ok");
    }
    assert_eq!(iocon(29), 0x320, "IOCON after Output drop");

    // Open-drain: high lets go, so the pull decides.
    {
        let mut pin = OutputOpenDrain::new(p.PIO0_29.reborrow(), Level::High);
        assert!(pac::IOCON.pin(29).read().od(), "OD set");
        pin.set_pull(Pull::Down);
        settle();
        assert!(pin.is_low(), "released, pulled down");
        pin.set_pull(Pull::Up);
        settle();
        assert!(pin.is_high(), "released, pulled up");
        pin.set_low();
        settle();
        assert!(pin.is_low(), "drives low against pull-up");
        info!("open-drain output: ok");
    }
    assert_eq!(iocon(29), 0x320, "IOCON after OutputOpenDrain drop");

    // Flex: one pin switched between input and output.
    {
        let mut pin = Flex::new(p.PIO0_30.reborrow());
        pin.set_pull(Pull::Down);
        pin.set_high(); // output latch only: still an input
        settle();
        assert!(pin.is_low(), "input ignores the output latch");
        assert!(pin.is_set_high());
        pin.set_as_output();
        settle();
        assert!(pin.is_high(), "now drives the latch");
        pin.set_as_input();
        settle();
        assert!(pin.is_low(), "input again");
        pin.set_glitch_filter(true);
        assert!(!pac::IOCON.pin(30).read().filteroff(), "filter on");
        info!("flex: ok");
    }
    assert_eq!(iocon(30), 0x320, "IOCON after Flex drop");

    // Type-erased pin.
    {
        let any: lpc54616_hal::Peri<'_, lpc54616_hal::gpio::AnyPin> = p.PIO0_29.reborrow().into();
        let pin = Input::new(any, Pull::Up);
        settle();
        assert!(pin.is_high(), "AnyPin input");
    }

    info!("gpio_test: all passed");
    loop {
        cortex_m::asm::wfi();
    }
}
