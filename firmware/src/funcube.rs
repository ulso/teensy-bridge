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
// Only the tuning calls below take these, and they are all gated: an
// RTL-SDR build keeps the status and request helpers in this module -- the
// web interface asks for them either way -- but none of the USB plumbing.
#[cfg(feature = "funcube")]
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
#[cfg(feature = "funcube")]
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
#[cfg(feature = "funcube")]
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

    // Switch the front end on.
    //
    // The dongle keeps these across a tune but not across power, and this
    // firmware never set them -- so after a cold start the LNA and mixer gain
    // were whatever the last host left them at, which for a freshly powered
    // dongle is off. That is a receiver that works and is deaf, which looks
    // like a bad antenna or an empty band rather than a setting.
    for (name, set, get, value) in [
        ("lna", fcd::command::SET_LNA_GAIN, fcd::command::GET_LNA_GAIN, 1u8),
        ("mixer", fcd::command::SET_MIXER_GAIN, fcd::command::GET_MIXER_GAIN, 1u8),
    ] {
        if exchange(interrupt, &fcd::set_u8(set, value), &mut reply).await.is_ok() {
            if let Ok(n) = exchange(interrupt, &fcd::query(get), &mut reply).await {
                match fcd::value_u8(&reply[..n], get) {
                    Ok(read) => {
                        if set == fcd::command::SET_LNA_GAIN {
                            LNA_ON.store(read as u32, Ordering::Relaxed);
                        }
                        defmt::info!("funcube: {=str} gain {=u8}", name, read);
                    }
                    Err(_) => defmt::warn!("funcube: {=str} readback failed", name),
                }
            }
        } else {
            defmt::warn!("funcube: could not set {=str}", name);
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

/// Reads the RF pre-filter the dongle has selected.
///
/// The Pro+ switches a band filter ahead of its mixer. It normally follows
/// the tuned frequency, but if it does not, the wanted signal sits outside
/// the passband and arrives attenuated -- a receiver that tunes correctly and
/// hears less than it should, with nothing in its behaviour to say why.
#[cfg(feature = "funcube")]
pub async fn rf_filter<const N: u8>(interrupt: &mut InterruptPipe<N>) -> Option<u8> {
    let mut reply = [0u8; fcd::REPORT_LEN];
    let n = exchange(interrupt, &fcd::query(fcd::command::GET_RF_FILTER), &mut reply)
        .await
        .ok()?;
    fcd::value_u8(&reply[..n], fcd::command::GET_RF_FILTER).ok()
}

/// Tunes the dongle, returning the frequency it reports afterwards.
///
/// Reads back rather than assuming: the synthesiser rounds to what it can
/// actually produce, so echoing the request back would claim an accuracy the
/// hardware does not have.
#[cfg(feature = "funcube")]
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

/// A request for the dongle.
#[derive(Clone, Copy)]
pub enum Request {
    Tune(u32),
    Lna(bool),
}

static REQUEST: Signal<CriticalSectionRawMutex, Request> = Signal::new();
/// The frequency the dongle reported afterwards, or zero for a failure.
static RESPONSE: Signal<CriticalSectionRawMutex, u32> = Signal::new();

/// The last frequency the dongle reported, for status.
static CURRENT_HZ: AtomicU32 = AtomicU32::new(0);
/// Whether a dongle is attached and answering.
static READY: AtomicU32 = AtomicU32::new(0);
/// Whether the low-noise amplifier is on, as last read back from the dongle.
///
/// Read back rather than remembered: the setting lives in the dongle, and a
/// host that assumes what it set is a host that shows the wrong state after
/// anything else has touched it.
static LNA_ON: AtomicU32 = AtomicU32::new(0);

pub fn lna_on() -> bool {
    LNA_ON.load(Ordering::Relaxed) != 0
}

pub fn current_hz() -> u32 {
    CURRENT_HZ.load(Ordering::Relaxed)
}

/// What this dongle can actually tune, in hertz.
///
/// Two ranges, not one. The Pro+ has a real hole between them: its tuner
/// covers up to 240 MHz and picks up again at 420 MHz, and asking for
/// anything in between gives a receiver that reports success and hears
/// nothing -- which is a far more confusing failure than a refusal.
pub const COVERAGE: [(u32, u32); 2] = [(150_000, 240_000_000), (420_000_000, 1_900_000_000)];

pub fn is_ready() -> bool {
    READY.load(Ordering::Relaxed) != 0
}

/// Asks for a retune and waits for the dongle's own answer.
pub async fn request_tune(hz: u32) -> Option<u32> {
    request(Request::Tune(hz)).await
}

/// Switches the low-noise amplifier.
///
/// Switchable rather than forced on, because whether it helps depends
/// entirely on the band. Above about 30 MHz it does: the receiver's own noise
/// sets the floor. On HF it usually does not -- atmospheric and man-made
/// noise arriving on the antenna is far louder than anything the receiver
/// adds, so gain lifts signal and noise together and buys nothing, while
/// costing dynamic range in a band full of very strong broadcast signals,
/// where the price is intermodulation that looks like signals which are not
/// there.
pub async fn request_lna(on: bool) -> Option<u32> {
    request(Request::Lna(on)).await
}

async fn request(what: Request) -> Option<u32> {
    if !is_ready() {
        return None;
    }
    // Clear any answer left by a request that timed out on this side after the
    // USB task had already signalled it; otherwise this call would collect the
    // previous exchange's result and report it as its own.
    RESPONSE.reset();
    REQUEST.signal(what);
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
#[cfg(feature = "funcube")]
pub async fn serve<const N: u8>(interrupt: &mut InterruptPipe<N>) -> ! {
    READY.store(1, Ordering::Relaxed);
    loop {
        // Two ways in: the FUNcube's own HTTP endpoint, and the spectrum
        // page's tuning command -- the same one an RTL-SDR would answer.
        //
        // Whichever radio is attached should answer it. Before this, the page
        // could only tune an RTL-SDR, so with a FUNcube plugged in the
        // frequency box and every preset were silently inert and tuning meant
        // knowing about a separate URL.
        let what = match embassy_futures::select::select(
            REQUEST.wait(),
            wait_for_page_tune(),
        )
        .await
        {
            embassy_futures::select::Either::First(request) => request,
            embassy_futures::select::Either::Second(hz) => Request::Tune(hz),
        };

        let hz = match what {
            Request::Tune(hz) => hz,
            Request::Lna(on) => {
                let mut reply = [0u8; fcd::REPORT_LEN];
                let ok = exchange(
                    interrupt,
                    &fcd::set_u8(fcd::command::SET_LNA_GAIN, on as u8),
                    &mut reply,
                )
                .await
                .is_ok();
                // Read back rather than trusting the write.
                let confirmed = match exchange(
                    interrupt,
                    &fcd::query(fcd::command::GET_LNA_GAIN),
                    &mut reply,
                )
                .await
                {
                    Ok(n) => fcd::value_u8(&reply[..n], fcd::command::GET_LNA_GAIN).ok(),
                    Err(_) => None,
                };
                if let Some(value) = confirmed {
                    LNA_ON.store(value as u32, Ordering::Relaxed);
                }
                defmt::info!(
                    "funcube: lna {=bool} ({=str}), reads {=u8}",
                    on,
                    if ok { "ok" } else { "failed" },
                    confirmed.unwrap_or(255)
                );
                RESPONSE.signal(if ok { 1 } else { 0 });
                continue;
            }
        };
        match tune(interrupt, hz).await {
            Ok(actual) => {
                CURRENT_HZ.store(actual, Ordering::Relaxed);
                // Read after every tune, so the filter's behaviour can be seen
                // against frequency rather than inferred.
                match rf_filter(interrupt).await {
                    Some(f) => defmt::info!(
                        "funcube: tuned to {=u32} Hz, rf filter {=u8}",
                        actual,
                        f
                    ),
                    None => defmt::info!("funcube: tuned to {=u32} Hz", actual),
                }
                RESPONSE.signal(actual);
            }
            Err(e) => {
                defmt::warn!("funcube: tune to {=u32} Hz failed: {}", hz, e);
                RESPONSE.signal(0);
            }
        }
    }
}

/// Waits for the spectrum page to ask for a frequency.
///
/// Polled rather than signalled because the request is left in a slot by
/// whichever client set it, and an RTL-SDR consumes it the same way.
async fn wait_for_page_tune() -> u32 {
    loop {
        if let Some(hz) = crate::spectrum_feed::take_tune_request() {
            return hz;
        }
        embassy_time::Timer::after(embassy_time::Duration::from_millis(50)).await;
    }
}

/// Marks the dongle gone, so requests fail fast rather than timing out.
pub fn detached() {
    READY.store(0, Ordering::Relaxed);
    CURRENT_HZ.store(0, Ordering::Relaxed);
}

/// Accumulator for one transform's worth of samples.
///
/// In OCRAM: four kilobytes is more than DTCM has to spare, and this is
/// written by the sample loop rather than by the controller so it needs no
/// particular alignment.
#[unsafe(link_section = ".uninit")]
static mut FFT_BUF: [u8; spectrum::IQ16_BYTES] = [0; spectrum::IQ16_BYTES];

/// Statistics for the I/Q stream.
static PACKETS: AtomicU32 = AtomicU32::new(0);
static BYTES_PER_SECOND: AtomicU32 = AtomicU32::new(0);
/// Smallest and largest packet seen.
///
/// Not a count of packets below `max_packet_size`: this device nominally sends
/// 780 bytes against a maximum of 792, so that comparison flags every packet
/// and says nothing. An earlier version did exactly that and made a stream
/// running at full rate look entirely broken.
static SHORTEST: AtomicU32 = AtomicU32::new(u32::MAX);
static LONGEST: AtomicU32 = AtomicU32::new(0);
static EMPTY_READS: AtomicU32 = AtomicU32::new(0);
/// Times the stream went quiet with the dongle still attached and came back
/// after [`restart_quiet_stream`].
static RESTARTS: AtomicU32 = AtomicU32::new(0);

/// Times the ring ran dry because this loop came back too late, each of them
/// samples lost.
static OVERRUNS: AtomicU32 = AtomicU32::new(0);
/// Longest time between taking one packet and asking for the next, in
/// microseconds, since last read.
static LONGEST_US: AtomicU32 = AtomicU32::new(0);

/// Overruns since boot, and the longest pass of the loop since last asked.
pub fn stream_pressure() -> (u32, u32) {
    (OVERRUNS.load(Ordering::Relaxed), LONGEST_US.swap(0, Ordering::Relaxed))
}

pub fn stream_restarts() -> u32 {
    RESTARTS.load(Ordering::Relaxed)
}

pub fn stream_stats() -> (u32, u32, u32, u32) {
    (
        PACKETS.load(Ordering::Relaxed),
        BYTES_PER_SECOND.load(Ordering::Relaxed),
        {
            let v = SHORTEST.load(Ordering::Relaxed);
            if v == u32::MAX { 0 } else { v }
        },
        EMPTY_READS.load(Ordering::Relaxed),
    )
}

/// How long the stream may go without a sample before it is restarted. The
/// dongle sends every millisecond, so a second is a stall, not a gap.
#[cfg(feature = "funcube")]
const QUIET_LIMIT: embassy_time::Duration = embassy_time::Duration::from_secs(1);

/// Logs the state of a stream that has gone quiet and tries to restart it,
/// returning the number of attempts made so far.
///
/// First the queue head is pointed back at the ring, which is all a ring that
/// ran dry needs. Then the ring is re-armed from scratch. Then the dongle is
/// asked to select its streaming alternate again, in case it is the one that
/// stopped. Which step brings the samples back says which side stopped.
#[cfg(feature = "funcube")]
async fn restart_quiet_stream<const N: u8>(
    host: &mut imxrt_usbh::HostController<N>,
    pipe: &mut imxrt_usbh::ControlPipe<N>,
    stream: &mut crate::usb_host::IsoStream<N>,
    endpoint: Endpoint,
    iso: &imxrt_usbh::IsoEndpoint,
    attempts: u8,
    quiet_ms: u64,
) -> u8 {
    let (portsc, usbcmd, usbsts) = imxrt_usbh::port_diagnostics::<N>();
    defmt::warn!(
        "funcube: no samples for {=u64} ms, attempt {=u8}: {} portsc {=u32:#x} usbcmd {=u32:#x} usbsts {=u32:#x}",
        quiet_ms,
        attempts + 1,
        stream.snapshot(),
        portsc,
        usbcmd,
        usbsts
    );
    let restart = |stream: &mut crate::usb_host::IsoStream<N>| {
        stream.stop();
        stream.start_periodic(
            endpoint,
            iso.endpoint.number(),
            iso.endpoint.max_packet_size,
            imxrt_usbh::periodic::S_MASK_FRAME_START,
        );
    };
    match attempts {
        0 => stream.requeue(),
        1 => restart(stream),
        _ => {
            stream.stop();
            for alternate in [0, iso.alternate] {
                if let Err(e) = host
                    .set_interface(pipe, endpoint, iso.interface, alternate)
                    .await
                {
                    defmt::warn!("funcube: SET_INTERFACE {=u8} failed: {}", alternate, e);
                }
            }
            restart(stream);
        }
    }
    attempts.saturating_add(1)
}

/// Streams I/Q until the dongle is unplugged.
///
/// The streaming endpoint lives on alternate 1 of interface 1; alternate 0 has
/// no endpoints at all, so the alternate has to be selected before anything is
/// sent. Selecting the wrong one gives a device that is configured, reports no
/// error, and never sends a sample.
///
/// Counters rather than a verdict. Whether a host sustains 768 KB/s is a
/// quantitative question, and "it seemed to work" is not an answer to it --
/// on the previous attempt at this, on other hardware, a stream that looked
/// healthy was losing 5% of its frames and the audio was unusable because of
/// it.
#[cfg(feature = "funcube")]
pub async fn stream_iq<const N: u8>(
    host: &mut imxrt_usbh::HostController<N>,
    pipe: &mut imxrt_usbh::ControlPipe<N>,
    stream: &mut crate::usb_host::IsoStream<N>,
    endpoint: Endpoint,
    iso: imxrt_usbh::IsoEndpoint,
) {
    if let Err(e) = host
        .set_interface(pipe, endpoint, iso.interface, iso.alternate)
        .await
    {
        defmt::warn!("funcube: SET_INTERFACE failed: {}", e);
        return;
    }

    stream.start_periodic(
        endpoint,
        iso.endpoint.number(),
        iso.endpoint.max_packet_size,
        imxrt_usbh::periodic::S_MASK_FRAME_START,
    );
    defmt::info!(
        "funcube: streaming ep {=u8:#04x}, {=u16} bytes per frame",
        iso.endpoint.address,
        iso.endpoint.max_packet_size
    );

    // 192 kHz of 16-bit I/Q. The chain decimates from here.
    const SAMPLE_RATE_HZ: u32 = 192_000;
    let mut chain = crate::audio::Chain::new(SAMPLE_RATE_HZ);
    // 192 kHz divides by 2 to the 96 kHz the AIS demodulator wants, so both
    // channels fit with no resampling. Unlike ADS-B, which needs a megabit a
    // second of pulse timing and cannot be done in this bandwidth at all.
    let mut ais = crate::ais_rx::Receiver::at_rate(SAMPLE_RATE_HZ);
    // 192 kHz is fifteen times FT8's 12.8 kHz. No `rtl_tcp` server runs for
    // a FUNcube, so the buffer FT8 borrows from it is free.
    let mut ft8 = crate::ft8_rx::Receiver::new();

    let mut buf = [0u8; crate::usb_host::ISO_SLOT_LEN];
    let mut overruns = stream.overruns();
    let mut window = embassy_time::Instant::now();
    let mut window_bytes = 0u32;

    // One transform needs 1024 samples, which is four kilobytes of 16-bit
    // I/Q and about five USB frames. Accumulated here rather than transformed
    // per frame.
    let mut fft_fill = 0usize;
    let mut last_frame = embassy_time::Instant::now();

    // The stream has twice gone quiet for good with the dongle still attached
    // and nothing logged: every read times out and the port looks fine. When
    // no sample has arrived for a second, say what the ring looked like and
    // restart it, more firmly each time.
    let mut last_data = embassy_time::Instant::now();
    let mut next_attempt = last_data + QUIET_LIMIT;
    let mut attempts = 0u8;

    loop {
        let asked = crate::cycles::now();
        let read = stream
            .read(&mut buf, embassy_time::Duration::from_millis(100))
            .await;
        crate::cycles::IQ_READ.record(asked);
        match read {
            Ok(0) => {
                EMPTY_READS.fetch_add(1, Ordering::Relaxed);
                let now = embassy_time::Instant::now();
                if now >= next_attempt {
                    attempts = restart_quiet_stream(
                        host,
                        pipe,
                        stream,
                        endpoint,
                        &iso,
                        attempts,
                        (now - last_data).as_millis(),
                    )
                    .await;
                    // Every second while the gentler steps are tried, then
                    // every ten so a dead dongle does not fill the log.
                    next_attempt = embassy_time::Instant::now()
                        + if attempts < 3 { QUIET_LIMIT } else { QUIET_LIMIT * 10 };
                }
            }
            Ok(n) => {
                if attempts > 0 {
                    RESTARTS.fetch_add(1, Ordering::Relaxed);
                    defmt::warn!(
                        "funcube: samples again after {=u64} ms quiet, at attempt {=u8}",
                        last_data.elapsed().as_millis(),
                        attempts
                    );
                    attempts = 0;
                }
                last_data = embassy_time::Instant::now();
                next_attempt = last_data + QUIET_LIMIT;
                PACKETS.fetch_add(1, Ordering::Relaxed);
                window_bytes = window_bytes.wrapping_add(n as u32);
                let ran_dry = stream.overruns();
                OVERRUNS.fetch_add(ran_dry.wrapping_sub(overruns), Ordering::Relaxed);
                overruns = ran_dry;
                SHORTEST.fetch_min(n as u32, Ordering::Relaxed);
                LONGEST.fetch_max(n as u32, Ordering::Relaxed);
                // Only when someone is listening. The chain is not free, and
                // running it for nobody would spend a fifth of the core on
                // audio that is thrown away.
                if crate::ais_rx::is_enabled() {
                    ais.process_iq16(&buf[..n], embassy_time::Instant::now().as_millis())
                        .await;
                }
                if ft8.is_active() {
                    let behind = stream.is_waiting();
                    ft8.process_iq16(&buf[..n], SAMPLE_RATE_HZ, current_hz(), behind).await;
                }
                if crate::audio::is_listening() {
                    // Timed, because this chain has now overrun the processor
                    // twice -- once when a filter ran for a mode that did not
                    // need it, once when two all-pass stages ran at the full
                    // input rate. Both were found after the board hung rather
                    // than before, which is a poor way to learn it.
                    let started = crate::cycles::now();
                    chain.process_iq16(&buf[..n]);
                    crate::cycles::AUDIO.record(started);
                }

                // Feed the spectrum. Throttled to something a display can
                // use: at 768 KB/s the samples would fill a transform 187
                // times a second, and drawing more than about twenty-five is
                // work nobody sees.
                // Take as much as fits, not all-or-nothing. Packets are about
                // 780 bytes and the transform wants 4096, so after five
                // packets 3,900 bytes are held and the sixth does not fit --
                // an all-or-nothing copy stalls there for ever and the
                // spectrum never updates at all.
                let take = n.min(spectrum::IQ16_BYTES - fft_fill);
                if take > 0 {
                    // SAFETY: single-threaded access from this task only.
                    unsafe {
                        let dst = core::ptr::addr_of_mut!(FFT_BUF) as *mut u8;
                        core::ptr::copy_nonoverlapping(buf.as_ptr(), dst.add(fft_fill), take);
                    }
                    fft_fill += take;
                }
                if fft_fill >= spectrum::IQ16_BYTES
                    && last_frame.elapsed() >= embassy_time::Duration::from_millis(40)
                {
                    // SAFETY: as above; the slice is not held across the await
                    // in any way that lets the copy above run concurrently,
                    // because this task is the only writer.
                    let frame = unsafe {
                        core::slice::from_raw_parts(
                            core::ptr::addr_of!(FFT_BUF) as *const u8,
                            fft_fill,
                        )
                    };
                    crate::spectrum_feed::publish_iq16(
                        frame,
                        current_hz(),
                        SAMPLE_RATE_HZ,
                        false,
                    )
                    .await;
                    last_frame = embassy_time::Instant::now();
                    fft_fill = 0;
                } else if fft_fill >= spectrum::IQ16_BYTES {
                    fft_fill = 0;
                }
                LONGEST_US.fetch_max(last_data.elapsed().as_micros() as u32, Ordering::Relaxed);
            }
            Err(e) => {
                defmt::warn!("funcube: stream read failed: {}", e);
                return;
            }
        }

        // A closed one-second window rather than a running average: an average
        // over the whole session hides a stall that has already happened,
        // which is exactly the failure worth catching.
        if window.elapsed() >= embassy_time::Duration::from_secs(1) {
            BYTES_PER_SECOND.store(window_bytes, Ordering::Relaxed);
            window_bytes = 0;
            window = embassy_time::Instant::now();
        }
    }
}
