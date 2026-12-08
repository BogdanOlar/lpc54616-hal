//! USB1 high-speed device with a vendor-class bulk loopback, for `scripts/usb_loopback.py` on the host.
//!
//! `cargo run --release --example usb_loopback --features defmt,embassy,time-driver-ctimer4`
//!
//! Plug the board's USB-B socket into the host. VID:PID `c0de:cafe` (embassy's test IDs). One interface (class
//! 0xFF), three bulk endpoints of 512 bytes:
//! - `0x01` OUT -> `0x81` IN: every transfer comes back as it was (read up to a short packet, written back with a
//!   zero-length packet when needed);
//! - `0x82` IN: always armed with the same 64 bytes (`0xA5, 1, 2, …, 63`), re-armed as soon as the host takes them.
//!   With an OUT of 4 + 8·N bytes on `0x01` and then a read of `0x82`, that IN was armed before the OUT: the case
//!   USB.15's `HoldAndSkip` covers;
//! - `0x02` OUT: a sink, every packet read and thrown away;
//! - `0x83` IN: a source, full 512-byte packets (`0, 1, 2, …` wrapping) as fast as the host takes them.
//!
//! The sink and the source are for throughput (`usb_loopback.py stream`); the device logs their byte rates.
//!
//! The USB.15 mode is chosen at build time with the `USB15` environment variable: `off`, `hold`, `skip` (default:
//! the driver's default, `HoldAndSkip`). The device logs the driver's USB.15 counters when they change, and the bus
//! events embassy-usb hands to its handlers (reset, address, configured, suspend/resume).
//!
//! **Check your board first.** Written for the Waveshare USB-CAN-FD-B (LPC54616J512BD100) with its 12 MHz crystal.
//! On another board, check its schematic and set `ClkIn::Crystal` to your crystal's frequency (or use
//! `ClkIn::External` or `PllSource::Fro12M`).

#![no_std]
#![no_main]

use core::sync::atomic::{AtomicU32, Ordering::Relaxed};
use defmt::{info, unwrap};
use embassy_executor::Spawner;

use embassy_futures::join::join4;
use embassy_time::{Instant, Timer};
use embassy_usb::driver::{Endpoint as _, EndpointError, EndpointIn as _, EndpointOut as _};
use embassy_usb::{Builder, Handler, UsbDevice};
use lpc54616_hal::clocks::{ClkIn, ClockConfig, PllSource};
use lpc54616_hal::usb::{self, Driver, Usb15Workaround};
use lpc54616_hal::{bind_interrupts, peripherals};
use static_cell::StaticCell;
use {defmt_rtt as _, panic_probe as _};

defmt::timestamp!("{=u64:us}", Instant::now().as_micros());

bind_interrupts!(struct Irqs {
    USB1 => usb::InterruptHandler<peripherals::USB1>;
});

const CLOCKS: ClockConfig = ClockConfig::pll(PllSource::ClkIn(ClkIn::Crystal(12_000_000)), 180_000_000);
const _: () = core::assert!(CLOCKS.validate().is_ok());
const _: () = core::assert!(usb::check_clocks(&CLOCKS, usb::ClockSelect::Auto).is_ok());

const USB15: Usb15Workaround = match option_env!("USB15") {
    Some(s) if const_str_eq(s, "off") => Usb15Workaround::Off,
    Some(s) if const_str_eq(s, "hold") => Usb15Workaround::Hold,
    _ => Usb15Workaround::HoldAndSkip,
};

const fn const_str_eq(a: &str, b: &str) -> bool {
    let (a, b) = (a.as_bytes(), b.as_bytes());
    if a.len() != b.len() {
        return false;
    }
    let mut i = 0;
    while i < a.len() {
        if a[i] != b[i] {
            return false;
        }
        i += 1;
    }
    true
}

/// What `0x82` always offers.
const PATTERN: [u8; 64] = {
    let mut p = [0; 64];
    let mut i = 1;
    while i < 64 {
        p[i] = i as u8;
        i += 1;
    }
    p[0] = 0xA5;
    p
};

/// Bytes through the sink and the source, for the byte-rate log.
static SINK_BYTES: AtomicU32 = AtomicU32::new(0);
static SOURCE_BYTES: AtomicU32 = AtomicU32::new(0);

type UsbDriver<'d> = Driver<'d, peripherals::USB1>;

/// Logs the device state changes embassy-usb reports.
struct Events;

impl Handler for Events {
    fn reset(&mut self) {
        info!("event: bus reset");
    }

    fn addressed(&mut self, addr: u8) {
        info!("event: address {}", addr);
    }

    fn configured(&mut self, configured: bool) {
        info!("event: configured {}", configured);
    }

    fn suspended(&mut self, suspended: bool) {
        if suspended {
            info!("event: suspended");
        } else {
            info!("event: resumed");
        }
    }
}

type UsbEndpoint<Dir> = usb::Endpoint<'static, peripherals::USB1, Dir>;

/// `0x02`: reads every packet and throws it away.
#[embassy_executor::task]
async fn sinking(mut sink: UsbEndpoint<usb::Out>) {
    let mut buf = [0u8; 512];
    loop {
        sink.wait_enabled().await;
        while let Ok(n) = sink.read(&mut buf).await {
            SINK_BYTES.fetch_add(n as u32, Relaxed);
        }
    }
}

/// `0x83`: sends full packets as fast as the host takes them.
#[embassy_executor::task]
async fn sourcing(mut source: UsbEndpoint<usb::In>) {
    let mut buf = [0u8; 512];
    for (i, b) in buf.iter_mut().enumerate() {
        *b = i as u8;
    }
    loop {
        source.wait_enabled().await;
        while source.write(&buf).await.is_ok() {
            SOURCE_BYTES.fetch_add(buf.len() as u32, Relaxed);
        }
    }
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let mut config = lpc54616_hal::Config::default();
    config.clocks = CLOCKS;
    let p = lpc54616_hal::init(config);
    info!("usb_loopback: USB.15 mode {}", USB15);

    let mut usb_config = usb::Config::default();
    usb_config.usb15 = USB15;
    let driver = Driver::new(p.USB1, p.USBHSH, Irqs, usb_config);

    let mut config = embassy_usb::Config::new(0xc0de, 0xcafe);
    config.manufacturer = Some("lpc54616-hal");
    config.product = Some("USB1 loopback");
    config.serial_number = Some("0001");
    config.max_power = 100;
    config.max_packet_size_0 = 64;

    // 'static, so the sink and the source can run as tasks of their own: a `join` polls all its futures whenever
    // one of them is woken, which would add the other futures' polls to every packet.
    static EVENTS: StaticCell<Events> = StaticCell::new();
    static CONFIG_DESC: StaticCell<[u8; 256]> = StaticCell::new();
    static BOS_DESC: StaticCell<[u8; 64]> = StaticCell::new();
    static CONTROL_BUF: StaticCell<[u8; 64]> = StaticCell::new();
    let mut builder = Builder::new(
        driver,
        config,
        CONFIG_DESC.init([0; 256]),
        BOS_DESC.init([0; 64]),
        &mut [],
        CONTROL_BUF.init([0; 64]),
    );

    builder.handler(EVENTS.init(Events));

    let mut function = builder.function(0xFF, 0, 0);
    let mut interface = function.interface();
    let mut alt = interface.alt_setting(0xFF, 0, 0, None);
    let mut out = alt.endpoint_bulk_out(None, 512);
    let mut echo = alt.endpoint_bulk_in(None, 512);
    let mut fixed = alt.endpoint_bulk_in(None, 512);
    let sink = alt.endpoint_bulk_out(None, 512);
    let source = alt.endpoint_bulk_in(None, 512);
    drop(function);
    let mut device: UsbDevice<'static, UsbDriver> = builder.build();
    spawner.spawn(unwrap!(sinking(sink)));
    spawner.spawn(unwrap!(sourcing(source)));

    let loopback = async {
        let mut buf = [0u8; 4096];
        loop {
            out.wait_enabled().await;
            info!("loopback: configured");
            loop {
                let n = match out.read_transfer(&mut buf).await {
                    Ok(n) => n,
                    Err(EndpointError::Disabled) => break,
                    Err(EndpointError::BufferOverflow) => defmt::panic!("transfer longer than 4096 bytes"),
                };
                if echo.write_transfer(&buf[..n], true).await.is_err() {
                    break;
                }
            }
            info!("loopback: disabled");
        }
    };

    let prearmed = async {
        loop {
            fixed.wait_enabled().await;
            while fixed.write(&PATTERN).await.is_ok() {}
        }
    };

    let stats = async {
        let mut last = usb::Usb15Stats::default();
        let mut t = Instant::now();
        loop {
            Timer::after_secs(2).await;
            let now = usb::usb15_stats::<peripherals::USB1>();
            if now != last {
                info!("USB.15: {}", now);
                last = now;
            }
            let (sunk, sourced) = (SINK_BYTES.swap(0, Relaxed), SOURCE_BYTES.swap(0, Relaxed));
            let now_t = Instant::now();
            let us = (now_t - t).as_micros().max(1);
            t = now_t;
            if sunk != 0 || sourced != 0 {
                info!(
                    "stream: sink {} kB/s, source {} kB/s",
                    sunk as u64 * 1000 / us,
                    sourced as u64 * 1000 / us
                );
            }
        }
    };

    join4(device.run(), loopback, prearmed, stats).await;
}
