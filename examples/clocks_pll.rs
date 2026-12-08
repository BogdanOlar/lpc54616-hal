//! Run the core at 180 MHz from the 12 MHz crystal through the system PLL, and check the CPU clock against the time
//! driver.
//!
//! `cargo run --release --example clocks_pll --features embassy,time-driver-ctimer4`
//!
//! CTIMER4 sits on the async APB bridge, clocked by the FRO 12 MHz, so it is independent of the PLL: if the PLL
//! runs at 180 MHz, the CPU cycle counter (DWT) counts 180 cycles per time-driver microsecond, to within the FRO's
//! accuracy (±1 %).
//!
//! **Check your board first.** Written for the Waveshare USB-CAN-FD-B (LPC54616J512BD100), with a 12 MHz crystal and
//! its PWR LED between PIO1_12 and PIO1_26. On another board, check its schematic: set `ClkIn::Crystal` to your
//! crystal's frequency, and change the pins to an LED of yours (or remove them) before running this, since driving
//! a pin that something else also drives can damage the board.

#![no_std]
#![no_main]

use cortex_m::peripheral::DWT;
use defmt::info;
use embassy_executor::Spawner;
use embassy_time::{Instant, Timer};
use lpc54616_hal::clocks::{self, ClkIn, ClockConfig, PllSource};
use lpc54616_hal::gpio::{Level, Output};
use {defmt_rtt as _, panic_probe as _};

defmt::timestamp!("{=u64:us}", Instant::now().as_micros());

const CLOCKS: ClockConfig = ClockConfig::pll(PllSource::ClkIn(ClkIn::Crystal(12_000_000)), 180_000_000);
const _: () = assert!(CLOCKS.validate().is_ok());

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let mut config = lpc54616_hal::Config::default();
    config.clocks = CLOCKS;
    let p = lpc54616_hal::init(config);
    // PWR LED: a red and a blue LED in anti-parallel between PIO1_12 and PIO1_26; PIO1_12 high with PIO1_26 low = red.
    let mut led = Output::new(p.PIO1_12, Level::Low);
    let _pwr_blue = Output::new(p.PIO1_26, Level::Low);
    let f = clocks::frequencies();
    info!(
        "clocks_pll: up, main {} Hz, AHB {} Hz, PLL {} Hz, clk_in {} Hz",
        f.main_clk, f.ahb_clk, f.sys_pll, f.clk_in
    );

    let mut cp = cortex_m::Peripherals::take().unwrap();
    cp.DCB.enable_trace();
    cp.DWT.enable_cycle_counter();

    loop {
        let t0 = Instant::now();
        let c0 = DWT::cycle_count();
        Timer::after_millis(500).await;
        let dt = t0.elapsed().as_micros();
        let dc = DWT::cycle_count().wrapping_sub(c0) as u64;
        led.toggle();
        // kHz with one decimal: cycles * 10_000 / us = tenths of a kHz.
        let tenth_khz = dc * 10_000 / dt;
        info!(
            "500 ms timer: {} us, {} CPU cycles: CPU at {}.{} kHz",
            dt,
            dc,
            tenth_khz / 10,
            tenth_khz % 10
        );
    }
}
