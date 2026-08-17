//! teensy-bridge: USB host <-> USB device bridge on a Teensy 4.1.
//!
//! Device side (USB1): CDC-NCM ethernet + DHCP server + mDNS/DNS-SD, so the
//! attached host sees `teensy-bridge.local`.
//! Host side (USB2): CDC-ACM and RTL-SDR (RTL2832U/R828D), bridged out as
//! TCP services on the same link.
//!
//! This file is currently the boot/sanity milestone: clocks up, embassy
//! executor running on the GPT2 time driver, LED heartbeat over defmt.

#![no_std]
#![no_main]

use defmt_rtt as _;
use panic_probe as _;

use embassy_executor::{Executor, Spawner};
use embassy_time::{Duration, Instant, Timer};
use static_cell::StaticCell;
use teensy4_bsp as bsp;

static EXECUTOR: StaticCell<Executor> = StaticCell::new();

#[cortex_m_rt::entry]
fn main() -> ! {
    let mut board = bsp::board::t41(bsp::board::instances());

    // GPT2 becomes the embassy-time monotonic clock. Everything after this
    // point may use `embassy_time`.
    embassy_time_imxrt::init(board.gpt2);

    defmt::info!("teensy-bridge booting ({} MHz)", bsp::board::ARM_FREQUENCY / 1_000_000);

    let led = bsp::board::led(&mut board.gpio2, board.pins.p13);

    let executor = EXECUTOR.init(Executor::new());
    executor.run(|spawner| {
        spawner.spawn(heartbeat(led).unwrap());
        spawner.spawn(clock_check(spawner).unwrap());
    })
}

#[embassy_executor::task]
async fn heartbeat(led: bsp::board::Led) {
    loop {
        led.toggle();
        Timer::after(Duration::from_millis(500)).await;
    }
}

/// Sanity check for the GPT2 time driver: reports drift between the tick
/// count and the number of one-second sleeps actually taken.
#[embassy_executor::task]
async fn clock_check(_spawner: Spawner) {
    let start = Instant::now();
    let mut seconds = 0u32;
    loop {
        Timer::after(Duration::from_secs(1)).await;
        seconds += 1;
        let elapsed_ms = start.elapsed().as_millis();
        defmt::info!(
            "alive {=u32}s | monotonic {=u64}ms | drift {=i64}ms",
            seconds,
            elapsed_ms,
            elapsed_ms as i64 - (seconds as i64 * 1000),
        );
    }
}
