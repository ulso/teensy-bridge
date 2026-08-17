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

mod services;
mod usb_net;

static EXECUTOR: StaticCell<Executor> = StaticCell::new();

#[cortex_m_rt::entry]
fn main() -> ! {
    let mut board = bsp::board::t41(bsp::board::instances());

    // GPT2 becomes the embassy-time monotonic clock. Everything after this
    // point may use `embassy_time`.
    embassy_time_imxrt::init(board.gpt2);

    defmt::info!("teensy-bridge booting ({} MHz)", bsp::board::ARM_FREQUENCY / 1_000_000);

    let led = bsp::board::led(&mut board.gpio2, board.pins.p13);

    // teensy4-bsp hands out the USB1 instances in imxrt-usbd's shape; the
    // fields are the same RAL instances our driver wants.
    let bsp::usbd::Instances { usb, usbnc, usbphy } = board.usb;
    let instances = embassy_usb_imxrt::Instances { usb, usbnc, usbphy };

    // smoltcp wants a random seed for TCP sequence numbers and port choice.
    let seed = random_seed(&mut board.trng);

    let executor = EXECUTOR.init(Executor::new());
    executor.run(|spawner| {
        spawner.spawn(heartbeat(led).unwrap());
        spawner.spawn(clock_check(spawner).unwrap());

        let stack = usb_net::init(spawner, instances, seed);
        spawner.spawn(link_watch(stack).unwrap());
        spawner.spawn(services::dhcp_server(stack).unwrap());
        spawner.spawn(services::mdns_responder(stack, seed).unwrap());
    })
}

#[embassy_executor::task]
async fn heartbeat(led: bsp::board::Led) {
    loop {
        led.toggle();
        Timer::after(Duration::from_millis(500)).await;
    }
}

/// Draws a seed from the hardware RNG.
///
/// The TRNG needs time to gather entropy, so `next_u32` returns `Pending`
/// until a word is ready. This runs before the executor starts, so spinning is
/// the only option; it is a handful of milliseconds at boot.
fn random_seed(trng: &mut bsp::hal::trng::Trng) -> u64 {
    let mut word = || loop {
        if let core::task::Poll::Ready(result) = trng.next_u32() {
            return result.expect("TRNG entropy failure");
        }
    };
    ((word() as u64) << 32) | word() as u64
}

/// Reports when the host brings the bridge link up.
#[embassy_executor::task]
async fn link_watch(stack: embassy_net::Stack<'static>) {
    stack.wait_link_up().await;
    defmt::info!("bridge link up, board at {}", defmt::Debug2Format(&usb_net::BOARD_IP));
    stack.wait_config_up().await;
    defmt::info!("bridge network configured");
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
