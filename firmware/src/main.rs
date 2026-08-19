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

/// Logs the panic over the UART, then blinks, so the cause is visible whether
/// or not the FTDI dongle is connected.
#[panic_handler]
fn panic(info: &core::panic::PanicInfo) -> ! {
    defmt::error!("PANIC: {}", defmt::Display2Format(info));
    diag::panic_blink()
}

/// Same idea for faults: the default handler spins silently, which looks
/// exactly like a hang. The stacked PC is the single most useful number here.
#[cortex_m_rt::exception]
unsafe fn HardFault(frame: &cortex_m_rt::ExceptionFrame) -> ! {
    defmt::error!(
        "HARD FAULT: pc={=u32:#010x} lr={=u32:#010x} sp-ish",
        frame.pc(),
        frame.lr()
    );
    diag::hardfault_blink()
}

/// Host controller completion interrupts.
///
/// `usb_host` unmasks this; without the vector the unmask would land in the
/// default handler, which spins silently and looks exactly like a hang.
#[unsafe(no_mangle)]
extern "C" fn USB_OTG2() {
    imxrt_usbh::on_interrupt::<2>();
}

// Linked for its side effects: boot code, `__pre_init` and the FlexRAM
// configuration. Nothing calls into it, so without this reference the linker
// discards it and the reset vector has nothing to jump through.
use imxrt_rt as _;

use embassy_executor::{Executor, Spawner};
use embassy_time::{Duration, Instant, Timer};
use static_cell::StaticCell;
use teensy4_bsp as bsp;

mod adsb_rx;
mod audio;
mod cycles;
mod diag;
mod http;
mod rtl_tcp;
mod rtlsdr;
mod spectrum_feed;
mod serial_bridge;
mod serial_cmd;
mod services;
mod usb_host;
mod usb_net;

/// Baud for the defmt log UART.
///
/// Writes are blocking, so the baud rate is a direct executor cost: at 115200
/// a single defmt frame measured ~1 ms, which showed up as 1 ms/s of drift in
/// the liveness task. 1 Mbaud cuts that by roughly a factor of eight and is
/// well within an FT232R's range. Match it with `defmt-print --baud`.
const LOG_BAUD: u32 = 1_000_000;

/// Reboot if the bridge link never comes up.
///
/// A debugging harness, not a feature: the CDC-NCM link fails to establish
/// intermittently, and rebooting on failure turns a rare, hand-triggered event
/// into a repeating one that a protocol analyzer can capture unattended. It
/// also yields successful and failed attempts from the same board in one
/// trace, which is the comparison that matters.
///
/// The Teensy 4.x has no reset pin, so this is done in software via SCB_AIRCR.
const AUTO_RESET_ON_LINK_FAILURE: bool = true;


/// How long to wait for the link before rebooting.
const LINK_DEADLINE: Duration = Duration::from_secs(12);

static EXECUTOR: StaticCell<Executor> = StaticCell::new();

#[cortex_m_rt::entry]
fn main() -> ! {
    let mut board = bsp::board::t41(bsp::board::instances());

    // Logging first, so anything that fails below actually says so. LPUART6 is
    // the Teensy's Serial1: pin 1 is TX, pin 0 is RX. Wire pin 1 and GND to an
    // FTDI dongle set to 3.3 V logic.
    static UART: StaticCell<bsp::hal::lpuart::Lpuart> = StaticCell::new();
    let uart = bsp::board::lpuart(board.lpuart6, board.pins.p1, board.pins.p0, LOG_BAUD);
    defmt_serial::defmt_serial(UART.init(uart));

    // Configures the pad and direction; diag drives the pin raw from here on,
    // so blink codes work even where nothing else does.
    let led = bsp::board::led(&mut board.gpio2, board.pins.p13);
    diag::stage(1);

    // GPT2 becomes the embassy-time monotonic clock. Everything after this
    // point may use `embassy_time`.
    cycles::init();
    embassy_time_imxrt::init(board.gpt2);
    diag::stage(2);

    defmt::info!("teensy-bridge booting ({} MHz)", bsp::board::ARM_FREQUENCY / 1_000_000);

    // teensy4-bsp hands out the USB1 instances in imxrt-usbd's shape; the
    // fields are the same RAL instances our driver wants.
    let bsp::usbd::Instances { usb, usbnc, usbphy } = board.usb;
    let instances = embassy_usb_imxrt::Instances { usb, usbnc, usbphy };

    // smoltcp wants a random seed for TCP sequence numbers and port choice.
    defmt::info!("boot: drawing TRNG seed");
    let seed = random_seed(&mut board.trng);
    diag::stage(3);

    // The host side needs this to start PLL7; teensy4-bsp only restarts PLL3.
    let ccm_analog = board.ccm_analog;

    // Built before the executor starts: none of this needs a spawner, and
    // keeping it out of the run() closure makes the boot sequence linear and
    // so the blink codes unambiguous.
    defmt::info!("boot: building USB device and network stack");
    let net = usb_net::build(instances, seed);
    defmt::info!("boot: starting executor");
    diag::stage(8);

    let executor = EXECUTOR.init(Executor::new());
    executor.run(move |spawner| {
        let stack = net.spawn(spawner);
        spawner.spawn(heartbeat(led).unwrap());
        spawner.spawn(clock_check(spawner).unwrap());
        spawner.spawn(link_watch(stack).unwrap());
        spawner.spawn(services::dhcp_server(stack).unwrap());
        spawner.spawn(services::mdns_responder(stack, seed).unwrap());
        spawner.spawn(usb_host::run(ccm_analog, stack).unwrap());
        // Several listeners: see http::LISTENERS.
        for _ in 0..http::LISTENERS {
            spawner.spawn(http::run(stack).unwrap());
        }
        spawner.spawn(serial_cmd::run().unwrap());
    })
}

#[embassy_executor::task]
async fn heartbeat(led: bsp::board::Led) {
    // Brief blips rather than a 50% duty cycle, so a healthy board cannot be
    // confused with the hard-fault pattern. The count reports host port state
    // -- see usb_host::status -- because defmt is invisible without a probe.
    loop {
        for _ in 0..usb_host::blip_count() {
            led.set();
            Timer::after(Duration::from_millis(60)).await;
            led.clear();
            Timer::after(Duration::from_millis(240)).await;
        }
        Timer::after(Duration::from_millis(1700)).await;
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

/// Tracks the bridge link and the device controller's own counters.
///
/// The link going down is the symptom we are chasing; the controller counters
/// say whether the device side is still being driven at all when it happens.
#[embassy_executor::task]
async fn link_watch(stack: embassy_net::Stack<'static>) {
    if AUTO_RESET_ON_LINK_FAILURE {
        match embassy_time::with_timeout(LINK_DEADLINE, stack.wait_link_up()).await {
            Ok(()) => defmt::info!("link came up within deadline"),
            Err(_) => {
                defmt::error!(
                    "LINK FAILED to come up in {=u64}s -- rebooting to retry",
                    LINK_DEADLINE.as_secs()
                );
                // Let the UART drain before the core resets, or the message
                // that explains the reboot is lost with it.
                Timer::after(Duration::from_millis(50)).await;
                cortex_m::peripheral::SCB::sys_reset();
            }
        }
    }

    stack.wait_link_up().await;
    defmt::info!("bridge link up, board at {}", defmt::Debug2Format(&usb_net::BOARD_IP));
    stack.wait_config_up().await;
    defmt::info!("bridge network configured");

    // Report continuously, not only on transitions: the interesting window is
    // around host enumeration, and a transition-only log tells us nothing if
    // the capture starts afterwards.
    let mut was_up = true;
    let mut tick = 0u32;
    loop {
        Timer::after(Duration::from_millis(500)).await;
        tick += 1;

        let up = stack.is_link_up();
        let changed = up != was_up;

        // Every transition, plus a periodic sample every 5 s.
        if changed || tick % 10 == 0 {
            let dev = embassy_usb_imxrt::diagnostics::<1>();
            let msg = if changed { "CHANGED" } else { "sample" };
            // The host port registers come along because a device swap
            // produced no events at all, and the question is whether PORTSC1
            // reflects the cable. CCS is bit 0, PE bit 2, SUSP bit 7, PHCD
            // bit 23.
            let (portsc, usbcmd, usbsts) = imxrt_usbh::port_diagnostics::<2>();
            defmt::info!(
                "link {} {} | resets={=u32} setups={=u32} run_stop={=bool} conn={=bool} cfg={=bool} | host portsc={=u32:#010x} ccs={=bool} pe={=bool} susp={=bool} phcd={=bool} usbcmd={=u32:#06x} usbsts={=u32:#06x}",
                msg,
                if up { "UP" } else { "DOWN" },
                dev.resets,
                dev.setups,
                dev.run_stop,
                dev.connected,
                stack.is_config_up(),
                portsc,
                portsc & 1 != 0,
                portsc & (1 << 2) != 0,
                portsc & (1 << 7) != 0,
                portsc & (1 << 23) != 0,
                usbcmd,
                usbsts,
            );
            was_up = up;
        }
    }
}

/// Liveness heartbeat, and a genuine check on the GPT2 time driver.
///
/// Deadlines are absolute rather than `Timer::after` from "now". A relative
/// sleep accumulates every iteration's wakeup latency and blocking log write,
/// which previously read as ~1 ms/s of "drift" that had nothing to do with the
/// clock. Against a fixed schedule, any remaining drift is real.
#[embassy_executor::task]
async fn clock_check(_spawner: Spawner) {
    const PERIOD: Duration = Duration::from_secs(10);

    let start = Instant::now();
    let mut tick = 0u32;
    loop {
        tick += 1;
        Timer::at(start + PERIOD * tick).await;

        let expected_ms = (PERIOD * tick).as_millis();
        let elapsed_ms = start.elapsed().as_millis();

        let window_ms = PERIOD.as_millis();
        let (fft_cycles, fft_calls) = cycles::FFT.take();
        let (path_cycles, path_calls) = cycles::SAMPLE_PATH.take();

        defmt::info!(
            "alive {=u64}s | drift {=i64}ms | cpu: fft {=u64}/1000 ({=u32} frames, {=u64}us each), samples {=u64}/1000 ({=u32} buffers), total {=u64}/1000",
            expected_ms / 1000,
            elapsed_ms as i64 - expected_ms as i64,
            cycles::permille(fft_cycles, window_ms),
            fft_calls,
            if fft_calls > 0 { cycles::micros(fft_cycles / fft_calls as u64) } else { 0 },
            cycles::permille(path_cycles, window_ms),
            path_calls,
            cycles::permille(fft_cycles + path_cycles, window_ms),
        );

        let (adsb_cycles, adsb_calls) = cycles::ADSB.take();
        if adsb_calls > 0 {
            let (accepted, rejected) = adsb_rx::counters();
            defmt::info!(
                "adsb cpu: {=u64}/1000 ({=u32} buffers, {=u64}us each) | {=u32} frames, {=u32} candidates",
                cycles::permille(adsb_cycles, window_ms),
                adsb_calls,
                cycles::micros(adsb_cycles / adsb_calls as u64),
                accepted,
                rejected,
            );
            let (peak, mean) = adsb_rx::power_levels();
            defmt::info!(
                "adsb signal: peak {=u32}, mean {=u32}, ratio {=u32}x",
                peak,
                mean,
                if mean > 0 { peak / mean } else { 0 },
            );
        }

        let (audio_cycles, audio_calls) = cycles::AUDIO.take();
        if audio_calls > 0 {
            defmt::info!(
                "audio cpu: {=u64}/1000 ({=u32} buffers, {=u64}us each)",
                cycles::permille(audio_cycles, window_ms),
                audio_calls,
                cycles::micros(audio_cycles / audio_calls as u64),
            );
        }

    }
}
