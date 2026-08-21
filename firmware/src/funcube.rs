//! Talking to a FUNcube Dongle Pro+ over its HID control interface.
//!
//! The dongle is a USB Audio Class capture device with a separate HID
//! interface for tuning: I/Q on an isochronous IN endpoint, commands on an
//! interrupt IN/OUT pair.
//!
//! # Why this does not use endpoint zero
//!
//! It used to try, and the attempt is worth recording. The HID specification
//! requires devices to accept `GET_REPORT` and `SET_REPORT` on the control
//! pipe, which would have avoided needing the periodic schedule at all. This
//! dongle does not: every such request times out, at 64 bytes and at 8, in
//! both directions, against a device that enumerates perfectly and answers
//! multi-packet control INs during enumeration.
//!
//! So it answers reports only on its interrupt endpoints, which is what
//! `hidapi` uses on the desktop and what the specification permits a host to
//! rely on. Both halves of FUNcube support therefore needed the periodic
//! schedule, and now that it exists, this uses it.
//!
//! # Protocol
//!
//! In `fcd`, with tests, because the failure mode is silent: reading the
//! frequency one byte early yields a number that is still valid, still in
//! band, and wrong.

use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use imxrt_usbh::{Endpoint, EndpointDescriptor, InterruptPipe};
use portable_atomic::{AtomicU32, Ordering};

/// Microchip's vendor ID, which the dongle's PIC uses.
pub const VENDOR_ID: u16 = 0x04d8;
pub const PRODUCT_ID: u16 = 0xfb31;

/// How long to wait for a reply.
///
/// The dongle answers in well under a millisecond. This is a bound that keeps
/// a device which has stopped answering from wedging the caller, not a tuned
/// value.
const REPLY_TIMEOUT: embassy_time::Duration = embassy_time::Duration::from_millis(500);

pub fn is_funcube(vendor: u16, product: u16) -> bool {
    vendor == VENDOR_ID && product == PRODUCT_ID
}

/// One command out, one reply in.
async fn exchange<const N: u8>(
    interrupt: &mut InterruptPipe<N>,
    report: &[u8; fcd::REPORT_LEN],
    reply: &mut [u8; fcd::REPORT_LEN],
) -> Result<usize, imxrt_usbh::Error> {
    interrupt.write(report).await?;
    interrupt.read(reply, REPLY_TIMEOUT).await
}

/// Identifies the dongle and reads its current frequency.
///
/// The identity check is not decoration: a dongle sitting in its bootloader
/// answers `BL_QUERY` perfectly well and silently ignores every tuning
/// command, so "it responded" is not the same as "it is ready".
pub async fn query<const N: u8>(
    interrupt: &mut InterruptPipe<N>,
    device: Endpoint,
    int_in: Option<EndpointDescriptor>,
    int_out: Option<EndpointDescriptor>,
) {
    interrupt.configure(device, int_in, int_out);

    let mut reply = [0u8; fcd::REPORT_LEN];
    match exchange(interrupt, &fcd::query(fcd::command::BL_QUERY), &mut reply).await {
        Ok(n) => match fcd::version(&reply[..n]) {
            Ok(text) => {
                defmt::info!("funcube: identifies as \"{=str}\"", text);
                if !fcd::is_application(text) {
                    defmt::warn!("funcube: in its bootloader, not the application");
                    return;
                }
            }
            Err(_) => {
                defmt::warn!(
                    "funcube: unreadable identity, {=usize} bytes: {=[u8]:#04x}",
                    n,
                    &reply[..n.min(12)]
                );
                return;
            }
        },
        Err(e) => {
            defmt::warn!("funcube: identify failed: {}", e);
            return;
        }
    }

    match exchange(interrupt, &fcd::query(fcd::command::GET_FREQ_HZ), &mut reply).await {
        Ok(n) => match fcd::frequency_hz(&reply[..n]) {
            Ok(hz) => {
                CURRENT_HZ.store(hz, Ordering::Relaxed);
                defmt::info!("funcube: tuned to {=u32} Hz", hz);
            }
            Err(_) => defmt::warn!("funcube: frequency unreadable"),
        },
        Err(e) => defmt::warn!("funcube: frequency read failed: {}", e),
    }
}

/// Tunes the dongle, returning the frequency it reports afterwards.
///
/// Reads back rather than assuming: the synthesiser rounds to what it can
/// actually produce, so echoing the request back would claim an accuracy the
/// hardware does not have.
pub async fn tune<const N: u8>(
    interrupt: &mut InterruptPipe<N>,
    hz: u32,
) -> Result<u32, imxrt_usbh::Error> {
    let mut reply = [0u8; fcd::REPORT_LEN];
    let n = exchange(interrupt, &fcd::set_frequency_hz(hz), &mut reply).await?;
    fcd::check(&reply[..n], fcd::command::SET_FREQ_HZ)
        .map_err(|_| imxrt_usbh::Error::TransferTimeout)?;

    let n = exchange(interrupt, &fcd::query(fcd::command::GET_FREQ_HZ), &mut reply).await?;
    fcd::frequency_hz(&reply[..n]).map_err(|_| imxrt_usbh::Error::TransferTimeout)
}

// ── Driving the tuner from elsewhere ────────────────────────────────────────
//
// The interrupt pipe lives on the USB host task's stack, so nothing else can
// touch it directly. Requests are handed over instead, one at a time: there is
// a single endpoint pair and a strict request/reply protocol on it, so
// serialising is not a limitation but a description of the hardware.

/// A tuning request, in hertz.
static REQUEST: Signal<CriticalSectionRawMutex, u32> = Signal::new();
/// The frequency the dongle reported afterwards, or zero for a failure.
static RESPONSE: Signal<CriticalSectionRawMutex, u32> = Signal::new();

/// The last frequency the dongle reported, for status.
static CURRENT_HZ: AtomicU32 = AtomicU32::new(0);
/// Whether a dongle is attached and answering.
static READY: AtomicU32 = AtomicU32::new(0);

pub fn current_hz() -> u32 {
    CURRENT_HZ.load(Ordering::Relaxed)
}

pub fn is_ready() -> bool {
    READY.load(Ordering::Relaxed) != 0
}

/// Asks for a retune and waits for the dongle's own answer.
pub async fn request_tune(hz: u32) -> Option<u32> {
    if !is_ready() {
        return None;
    }
    // Clear any answer left by a request that timed out on this side after the
    // USB task had already signalled it; otherwise this call would collect the
    // previous exchange's result and report it as its own.
    RESPONSE.reset();
    REQUEST.signal(hz);
    match embassy_time::with_timeout(
        embassy_time::Duration::from_secs(2),
        RESPONSE.wait(),
    )
    .await
    {
        Ok(0) | Err(_) => None,
        Ok(hz) => Some(hz),
    }
}

/// Serves tuning requests for as long as the dongle is present.
///
/// Never returns; the caller races it against device removal.
pub async fn serve<const N: u8>(interrupt: &mut InterruptPipe<N>) -> ! {
    READY.store(1, Ordering::Relaxed);
    loop {
        let hz = REQUEST.wait().await;
        match tune(interrupt, hz).await {
            Ok(actual) => {
                CURRENT_HZ.store(actual, Ordering::Relaxed);
                defmt::info!("funcube: tuned to {=u32} Hz", actual);
                RESPONSE.signal(actual);
            }
            Err(e) => {
                defmt::warn!("funcube: tune to {=u32} Hz failed: {}", hz, e);
                RESPONSE.signal(0);
            }
        }
    }
}

/// Marks the dongle gone, so requests fail fast rather than timing out.
pub fn detached() {
    READY.store(0, Ordering::Relaxed);
    CURRENT_HZ.store(0, Ordering::Relaxed);
}

/// Finds out whether this controller can drive the dongle's I/Q endpoint.
///
/// The streaming endpoint lives on alternate 1 of interface 1; alternate 0 has
/// no endpoints at all, so the alternate has to be selected before anything
/// will be sent. Selecting the wrong one gives a device that is configured,
/// reports no error, and never sends a sample.
pub async fn probe_iq<const N: u8>(
    host: &mut imxrt_usbh::HostController<N>,
    pipe: &mut imxrt_usbh::ControlPipe<N>,
    interrupt: &mut InterruptPipe<N>,
    endpoint: Endpoint,
    iso_in: imxrt_usbh::EndpointDescriptor,
    interface: u8,
    alternate: u8,
) {
    if let Err(e) = host.set_interface(pipe, endpoint, interface, alternate).await {
        defmt::warn!("funcube: SET_INTERFACE {=u8}/{=u8} failed: {}", interface, alternate, e);
        return;
    }
    defmt::info!(
        "funcube: selected interface {=u8} alternate {=u8}, probing ep {=u8:#04x} for {=u16} bytes",
        interface,
        alternate,
        iso_in.address,
        iso_in.max_packet_size
    );

    // Several attempts: the first frame after selecting an alternate is often
    // empty while the device starts its converter, and one timeout would be
    // read as "this cannot work" when it means "not yet".
    for attempt in 1..=5u32 {
        match interrupt
            .iso_probe(endpoint, iso_in, embassy_time::Duration::from_millis(200))
            .await
        {
            Ok(0) => defmt::info!("funcube: iso probe {=u32}: zero-length packet", attempt),
            Ok(n) => {
                let mut head = [0u8; 16];
                interrupt.iso_bytes(&mut head);
                defmt::info!(
                    "funcube: iso probe {=u32}: {=usize} bytes: {=[u8]:#04x}",
                    attempt,
                    n,
                    &head[..12]
                );
                return;
            }
            Err(e) => defmt::warn!("funcube: iso probe {=u32} failed: {}", attempt, e),
        }
        embassy_time::Timer::after(embassy_time::Duration::from_millis(20)).await;
    }
    defmt::warn!("funcube: no isochronous data through a queue head; iTDs are needed");
}
