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

/// Whether [`embassy_time`] can be read yet, for the log timestamp below.
static CLOCK_READY: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);

// Board time on every log line.
//
// Host-side timestamps cannot measure anything finer than seconds here: the
// log crosses a UART, an FTDI latency timer and a pipe, so lines arrive in
// bursts and an interval measured on the host is mostly buffering. Several
// wrong conclusions in this file's history came from reading those gaps as if
// they were board time. This is the clock the firmware itself schedules
// against, and it reads zero until the time driver is up -- which covers only
// the first two lines of the boot.
defmt::timestamp!("{=u32:07}ms", {
    if CLOCK_READY.load(core::sync::atomic::Ordering::Relaxed) {
        embassy_time::Instant::now().as_millis() as u32
    } else {
        0
    }
});

/// Reboots, giving the host time to see the device go away first.
///
/// A bare `sys_reset` is back and re-attached within a few tens of
/// milliseconds, which is inside the window a host debounces disconnects
/// over: it can keep the stale device state and never re-enumerate. Dropping
/// the D+ pull-up first, and staying detached long enough to be noticed,
/// turns the reset into something the host will act on.
///
/// Everything that reboots goes through here. The serial `r` command used to
/// call `sys_reset` directly, and a test that cycled the board through it
/// measured a third of re-enumerations failing to link on the first attempt.
///
/// The delay also lets the UART drain, or the message explaining the reboot
/// is lost with it.
pub async fn reboot() -> ! {
    embassy_usb_imxrt::detach::<1>();
    Timer::after(Duration::from_millis(400)).await;
    cortex_m::peripheral::SCB::sys_reset()
}

/// Reports what reset the chip, and clears it for next time.
///
/// A silent restart is otherwise indistinguishable from a hang or a fault that
/// took the fault handler with it. `SRSR` is latched by hardware across the
/// reset and answers the question directly. Note that a software reset and a
/// core lockup share one bit -- the chip does not separate them.
fn report_reset_cause() {
    // SAFETY: SRC's register block is static; SRSR is write-1-to-clear and
    // nothing else in this firmware touches it.
    let src = unsafe { &*imxrt_ral::src::SRC };
    let srsr = src.SRSR.read();
    src.SRSR.write(srsr);

    defmt::info!(
        "reset cause: {=u32:#06x}{=str}{=str}{=str}{=str}{=str}{=str}",
        srsr,
        if srsr & (1 << 0) != 0 { " power-on" } else { "" },
        if srsr & (1 << 1) != 0 { " software-or-lockup" } else { "" },
        if srsr & (1 << 3) != 0 { " user-reset" } else { "" },
        if srsr & (1 << 4) != 0 { " WATCHDOG1" } else { "" },
        if srsr & (1 << 7) != 0 { " WATCHDOG3" } else { "" },
        if srsr & (1 << 8) != 0 { " overtemperature" } else { "" },
    );
}

unsafe extern "C" {
    /// End of `.rodata`, which shares the OCRAM region with the buffers the
    /// probe below writes to. Everything under it is live and must not be
    /// touched.
    static __erodata: u32;
}

/// Checks that the OCRAM the linker was told about is really there.
///
/// The linker script is told OCRAM is 512 KiB at `0x2020_0000`. If the part
/// backs less than that, the shortfall is silent: writes to the missing part
/// are buffered and fail later as an imprecise bus fault, attributed to
/// whatever code happens to be running when the write drains. The large
/// `.uninit` buffers live at the top of this region and are zeroed the moment
/// the radio starts, which is where such a fault would surface.
///
/// Runs after the fault record has been reported, because the probe writes
/// over `.uninit` -- which is safe only before any task claims its buffers.
fn probe_ocram() {
    const START: usize = 0x2020_0000;
    const LEN: usize = 0x8_0000;
    // Everything below this is `.rodata`, which is live and must not be
    // touched. Probing starts above it.
    let rodata_end = core::ptr::addr_of!(__erodata) as usize;
    const PATTERN: u32 = 0x5A5A_A5A5;

    let mut highest = rodata_end;
    let mut addr = (rodata_end + 0xfff) & !0xfff;
    while addr < START + LEN {
        // SAFETY: within the region the linker script claims is RAM. If it is
        // not, that is exactly what this is measuring -- and a write that
        // fails here faults on the barrier below rather than much later.
        unsafe {
            core::ptr::write_volatile(addr as *mut u32, PATTERN);
            cortex_m::asm::dsb();
            if core::ptr::read_volatile(addr as *const u32) == PATTERN {
                highest = addr;
            }
        }
        addr += 0x1000;
    }

    defmt::info!(
        "ocram probe: readable up to {=usize:#010x}, linker claims {=usize:#010x} ({=usize} KiB of {=usize} usable)",
        highest,
        START + LEN,
        (highest + 0x1000 - START) / 1024,
        LEN / 1024,
    );
}

/// Logs the FlexRAM configuration and the TCM address windows.
///
/// The bank assignment in `GPR17` and the window sizes in `GPR14` are set
/// independently -- the runtime's pre-init writes the banks and leaves the
/// windows at their reset value. A window smaller than the banks assigned to
/// it makes the top of that TCM unreachable, and writes there raise an
/// imprecise bus fault a long way from the code that caused them.
fn report_flexram() {
    // SAFETY: reads of IOMUXC_GPR, which nothing else here writes.
    let gpr = unsafe { &*imxrt_ral::iomuxc_gpr::IOMUXC_GPR };
    let gpr14 = gpr.GPR14.read();
    // Encoding: 0 is none, otherwise 4 KiB shifted left by (n - 1).
    let window = |field: u32| -> u32 {
        if field == 0 { 0 } else { 4 << (field - 1) }
    };
    let itcm_kb = window((gpr14 >> 16) & 0xf);
    let dtcm_kb = window((gpr14 >> 20) & 0xf);

    defmt::info!(
        "flexram: gpr14={=u32:#010x} gpr16={=u32:#010x} gpr17={=u32:#010x} | ITCM window {=u32} KiB, DTCM window {=u32} KiB",
        gpr14,
        gpr.GPR16.read(),
        gpr.GPR17.read(),
        itcm_kb,
        dtcm_kb,
    );
}

/// Logs the panic over the UART, then blinks, so the cause is visible whether
/// or not the FTDI dongle is connected.
/// Records the panic and reboots, rather than logging it and halting.
///
/// Halting was worse than useless on a board with no screen: the network goes
/// with it, so the board simply vanishes and needs the button pressed to come
/// back. Worse, the logging came first, and `defmt` takes a lock -- so a panic
/// raised while that lock was held deadlocked the handler and printed nothing
/// at all, which is exactly what enabling ADS-B looked like: no message, no
/// reset, no serial, nothing.
///
/// So the record is written first, with no locks and no logging, and the board
/// resets. The next boot prints it. The panic's source line goes in the `pc`
/// field, since a panic has no faulting address and the line is what locates
/// it.
#[panic_handler]
fn panic(info: &core::panic::PanicInfo) -> ! {
    let line = info.location().map_or(0, |l| l.line());
    faultlog::record(faultlog::PANIC, line, 0);
    cortex_m::peripheral::SCB::sys_reset()
}

/// Same idea for faults: the default handler spins silently, which looks
/// exactly like a hang. The stacked PC is the single most useful number here.
#[cortex_m_rt::exception]
unsafe fn HardFault(frame: &cortex_m_rt::ExceptionFrame) -> ! {
    // Recorded before anything else is attempted: if the logger is what broke,
    // this is the only account that will survive.
    faultlog::record(0, frame.pc(), frame.lr());
    defmt::error!(
        "HARD FAULT: pc={=u32:#010x} lr={=u32:#010x}",
        frame.pc(),
        frame.lr()
    );
    diag::hardfault_blink()
}

/// Bus, usage and memory-management faults, caught at their own priority.
///
/// These would otherwise escalate into `HardFault`, and a fault taken while
/// already in `HardFault` is a lockup that reports nothing. Each records what
/// it saw and resets, so the next boot can say what happened.
macro_rules! configurable_fault {
    ($name:ident, $kind:expr) => {
        #[cortex_m_rt::exception]
        unsafe fn $name() -> ! {
            // No stacked frame here: `cortex-m-rt` passes one only to
            // `HardFault`. CFSR says which fault and BFAR the address it could
            // not reach, which between them identify the access.
            faultlog::record($kind, 0, 0);
            defmt::error!("{=str}", faultlog::KIND[$kind as usize]);
            // Long enough for the message to clear the UART, then start over
            // rather than sitting in a blink loop with the radio still primed.
            cortex_m::asm::delay(600_000_000 / 10);
            cortex_m::peripheral::SCB::sys_reset()
        }
    };
}

configurable_fault!(BusFault, 1);
configurable_fault!(UsageFault, 2);
configurable_fault!(MemoryManagement, 3);

/// Host controller completion interrupts.
///
/// `usb_host` unmasks this; without the vector the unmask would land in the
/// default handler, which spins silently and looks exactly like a hang.
#[unsafe(no_mangle)]
extern "C" fn USB_OTG2() {
    faultlog::phase(2);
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
mod ais_rx;
mod audio;
mod cycles;
mod diag;
mod funcube;
mod faultlog;
mod ft8_rx;
mod http;
mod json;
mod rtl_tcp;
mod rtlsdr;
mod spectrum_feed;
mod stack;
mod tci;
mod watchdog;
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

/// Switches on the instruction cache, which nothing else here does.
///
/// Almost all code runs from ITCM, which is not cached and needs no cache.
/// What does not fit there runs straight from the QSPI flash -- FT8's decoder,
/// in `.xip` -- and uncached, every instruction of that would be a read over
/// the flash bus. Only the instruction cache: code is never written at run
/// time, so it has nothing to keep coherent. The data cache is another matter,
/// with DMA into OCRAM, and stays off.
fn enable_icache() {
    // SAFETY: only the SCB is touched, before anything else uses it, and
    // `enable_icache` invalidates the cache before switching it on.
    let mut core = unsafe { cortex_m::Peripherals::steal() };
    let was_on = cortex_m::peripheral::SCB::icache_enabled();
    core.SCB.enable_icache();
    defmt::info!("boot: instruction cache on (was {=bool})", was_on);
}

#[cortex_m_rt::entry]
fn main() -> ! {
    stack::paint();

    // The two boards differ in pin count and in what is brought out, but not
    // in the parts this firmware uses: the same processor, the same 512 KiB of
    // FlexRAM, the same OCRAM, and the log UART on the same two pins. A 4.0
    // has no Ethernet or SD, neither of which is touched here, and its USB
    // host lines come out on pads underneath rather than on a header.
    #[cfg(feature = "board-t40")]
    let mut board = bsp::board::t40(bsp::board::instances());
    #[cfg(not(feature = "board-t40"))]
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
    enable_icache();
    embassy_time_imxrt::init(board.gpt2);
    CLOCK_READY.store(true, core::sync::atomic::Ordering::Relaxed);
    diag::stage(2);

    defmt::info!("teensy-bridge booting ({} MHz)", bsp::board::ARM_FREQUENCY / 1_000_000);
    report_reset_cause();
    report_flexram();
    faultlog::report();
    faultlog::enable_configurable_faults();
    probe_ocram();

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
    // Armed here, after everything that could legitimately take seconds --
    // clock setup, USB device construction -- and immediately before the
    // executor, whose stalling is the thing being guarded against.
    //
    // SAFETY: called once, and `watchdog_feed` is spawned below.
    unsafe { watchdog::start() };
    // SAFETY: the handler only records to `.uninit` and clears its own status.
    unsafe { cortex_m::peripheral::NVIC::unmask(imxrt_ral::Interrupt::WDOG1) };

    defmt::info!("boot: starting executor");
    diag::stage(8);

    let executor = EXECUTOR.init(Executor::new());
    executor.run(move |spawner| {
        let stack = net.spawn(spawner);
        spawner.spawn(heartbeat(led).unwrap());
        spawner.spawn(clock_check(spawner).unwrap());
        spawner.spawn(stack_watch().unwrap());
        spawner.spawn(link_watch(stack).unwrap());
        spawner.spawn(services::dhcp_server(stack).unwrap());
        spawner.spawn(services::mdns_responder(stack, seed).unwrap());
        spawner.spawn(usb_host::run(ccm_analog, stack).unwrap());
        // Several listeners: see http::LISTENERS.
        for _ in 0..http::LISTENERS {
            spawner.spawn(http::run(stack).unwrap());
        }
        spawner.spawn(tci::run(stack).unwrap());
        spawner.spawn(serial_cmd::run().unwrap());
        spawner.spawn(watchdog_feed().unwrap());
    })
}

/// Restarts the watchdog, and does nothing else.
///
/// Its own task on purpose. Folding this into any task that does real work
/// would mean the watchdog is fed by a task that could itself be the one
/// stuck, and a watchdog fed from inside the stall is no watchdog at all.
/// Half a second against a four-second timeout leaves room for the executor to
/// be merely busy without being stalled.
#[embassy_executor::task]
async fn watchdog_feed() {
    loop {
        Timer::after(Duration::from_millis(500)).await;
        watchdog::feed();
    }
}

/// Reports how deep the stack has ever been.
///
/// Every two seconds rather than with the ten-second heartbeat: a board that
/// overflows does so within a few seconds of the radio starting, and a report
/// that arrives after the reset says nothing.
#[embassy_executor::task]
async fn stack_watch() {
    let mut worst = 0;
    loop {
        Timer::after(Duration::from_secs(2)).await;
        let (used, total) = stack::high_water();
        if used > worst {
            worst = used;
            defmt::info!(
                "stack high water: {=usize} of {=usize} bytes ({=usize}% used)",
                used,
                total,
                used * 100 / total,
            );
        }
    }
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
                reboot().await;
            }
        }
    }

    stack.wait_link_up().await;
    defmt::info!("bridge link up, board at {}", defmt::Debug2Format(&usb_net::BOARD_IP));
    stack.wait_config_up().await;
    defmt::info!("bridge network configured");

    // The deadline above only guards the *first* link-up, which turned out to
    // be a real gap rather than a tidy simplification. The host can activate
    // the data interface and drop it again moments later, and once
    // `wait_link_up` has returned the harness is disarmed -- the board then
    // sits with the link down indefinitely, alive and streaming and
    // unreachable. Observed directly: 100 s of uptime at `link sample DOWN`
    // with nothing left to recover it.
    //
    // Watching for the link going down and staying down covers that. It is
    // still a harness and not an explanation -- see the known issue -- but it
    // is the same harness, applied to the whole life of the link rather than
    // only its beginning.


    // Report continuously, not only on transitions: the interesting window is
    // around host enumeration, and a transition-only log tells us nothing if
    // the capture starts afterwards.
    let mut was_up = true;
    let mut tick = 0u32;
    let mut down_since: Option<Instant> = None;
    loop {
        Timer::after(Duration::from_millis(500)).await;
        tick += 1;

        let up = stack.is_link_up();
        let changed = up != was_up;

        // A link that comes up and drops again needs the same treatment as one
        // that never came up. The grace period is the same, so a brief
        // renegotiation is not mistaken for a lost link.
        if up {
            down_since = None;
        } else if AUTO_RESET_ON_LINK_FAILURE {
            let since = *down_since.get_or_insert_with(Instant::now);
            if Instant::now() - since > LINK_DEADLINE {
                defmt::error!(
                    "LINK DOWN for {=u64}s after being up -- rebooting to retry",
                    LINK_DEADLINE.as_secs()
                );
                reboot().await;
            }
        }

        // Every transition, plus a periodic sample every 5 s.
        if changed || tick % 10 == 0 {
            let dev = embassy_usb_imxrt::diagnostics::<1>();
            let msg = if changed { "CHANGED" } else { "sample" };
            // The host port registers come along because a device swap
            // produced no events at all, and the question is whether PORTSC1
            // reflects the cable. CCS is bit 0, PE bit 2, SUSP bit 7, PHCD
            // bit 23.
            let (portsc, usbcmd, usbsts) = imxrt_usbh::port_diagnostics::<2>();
            let host_sys_errors = imxrt_usbh::system_errors::<2>();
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
            if host_sys_errors != 0 {
                defmt::error!(
                    "host controller refused {=u32} memory accesses (SEI)",
                    host_sys_errors
                );
            }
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

        let (ais_cycles, ais_calls) = cycles::AIS.take();
        if ais_calls > 0 {
            let (frames, rejected) = ais_rx::counters();
            let (flags, candidates, peak) = ais_rx::diagnostics();
            defmt::info!(
                "ais cpu: {=u64}/1000 ({=u32} buffers, {=u64}us each) | {=u32} frames, {=u32} rejected",
                cycles::permille(ais_cycles, window_ms),
                ais_calls,
                cycles::micros(ais_cycles / ais_calls as u64),
                frames,
                rejected,
            );
            // Flags at roughly 75 a second is what noise gives: two channels
            // at 9600 baud is 19200 bits/s and 0x7E falls at one bit position
            // in 256. Well above that means real structure is being found.
            defmt::info!(
                "ais signal: {=u32} flags, {=u32} candidates, peak level {=u32}",
                flags,
                candidates,
                peak,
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
