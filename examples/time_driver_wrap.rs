//! Time driver test: jump the CTIMER4 counter to just before its half-lap and wrap points, and check that `now()`
//! stays monotonic and that timers keep firing across both.
//!
//! `cargo run --release --example time_driver_wrap --features embassy,time-driver-ctimer4`
//!
//! Writing the counter makes time jump forward (allowed: it never goes back). The jump targets keep the counter in
//! the half the driver's period parity expects (lower half while even, upper half while odd).

#![no_std]
#![no_main]

use defmt::{assert, info};
use embassy_executor::Spawner;
use embassy_time::{Duration, Instant, Timer};
use lpc54616_hal::pac;
use {defmt_rtt as _, panic_probe as _};

defmt::timestamp!("{=u64:us}", Instant::now().as_micros());

/// Stop the timer, set its counter, restart it.
fn jump_counter(tc: u32) {
    let r = pac::CTIMER4;
    r.tcr().write(|w| w.set_cen(false));
    r.tc().write_value(tc);
    r.tcr().write(|w| w.set_cen(true));
}

/// Read `now()` in a busy loop for `ms` milliseconds; panic if it ever goes back.
fn spin_monotonic(ms: u64) -> u64 {
    let end = Instant::now() + Duration::from_millis(ms);
    let mut last = Instant::now();
    let mut reads = 0u64;
    while last < end {
        let t = Instant::now();
        assert!(t >= last, "now() went back: {} -> {}", last.as_ticks(), t.as_ticks());
        last = t;
        reads += 1;
    }
    reads
}

/// Await a 100 ms timer that crosses `boundary`; check it fired on time.
async fn cross(name: &str, boundary: u64) {
    let t0 = Instant::now();
    assert!(t0.as_ticks() < boundary);
    Timer::after_millis(100).await;
    let t1 = Instant::now();
    let late = t1.as_ticks() - t0.as_ticks() - 100_000;
    info!(
        "{}: timer across {:#x}: start {:#x}, end {:#x}, {} us late",
        name,
        boundary,
        t0.as_ticks(),
        t1.as_ticks(),
        late
    );
    assert!(t1.as_ticks() >= boundary && late < 1_000);

    let reads = spin_monotonic(10);
    info!("{}: {} monotonic now() reads in 10 ms", name, reads);
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let _p = lpc54616_hal::init(Default::default());
    info!("time_driver_wrap: up at {:#x}", Instant::now().as_ticks());

    // Half-lap: period 0 -> 1 at counter 0x8000_0000 (time 2^31). Jump to 50 ms before it.
    jump_counter(0x8000_0000 - 50_000);
    cross("half", 1 << 31).await;

    // Wrap: period 1 -> 2 at counter 0 (time 2^32). Jump to 50 ms before it.
    jump_counter(0u32.wrapping_sub(50_000));
    cross("wrap", 1 << 32).await;

    // And the next half-lap (period 2 -> 3), to check the parity logic past the first lap.
    jump_counter(0x8000_0000 - 50_000);
    cross("half again", (1 << 32) + (1 << 31)).await;

    // A spin across a boundary without any timer armed: checks the now() race fix-up alone.
    jump_counter(0u32.wrapping_sub(2_000));
    let reads = spin_monotonic(10);
    info!(
        "wrap with spin only: {} monotonic reads, now {:#x}",
        reads,
        Instant::now().as_ticks()
    );
    assert!(Instant::now().as_ticks() >= 2 << 32);

    info!("time_driver_wrap: all passed");
    loop {
        Timer::after_secs(1).await;
    }
}
