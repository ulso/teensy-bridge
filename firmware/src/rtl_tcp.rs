//! `rtl_tcp` server, so desktop SDR software can use the dongle over the
//! bridge.
//!
//! A client connects to port 1234, reads a twelve-byte greeting, then reads
//! raw interleaved 8-bit I/Q for as long as it stays connected, sending
//! five-byte commands the other way.
//!
//! # Falling behind
//!
//! The dongle does not wait. If TCP cannot absorb samples as fast as the radio
//! produces them the ring runs dry and samples are lost, so the server tracks
//! that explicitly and reports it rather than quietly dropping data -- a gap in
//! the stream is invisible to an SDR application except as a glitch it cannot
//! explain.

use embassy_futures::select::{select, Either};
use embassy_net::tcp::TcpSocket;
use embassy_net::Stack;
use embassy_time::{Duration, Instant, Timer};
use embedded_io_async::Write;
use imxrt_usbh::{ControlPipe, Endpoint};
use rtl2832::rtl_tcp as proto;

use crate::rtlsdr::{self, Tuner};

/// Port advertised over DNS-SD since the first day of this project.
pub const PORT: u16 = 1234;

/// Transmit buffer, in OCRAM.
///
/// This is the only thing standing between a client that pauses and a gap in
/// the stream, so it wants to be large -- 256 KB is about 53 ms at 2.4 Msps.
///
/// It lives in OCRAM because DTCM is 320 KB shared with the stack, `.data` and
/// all of `.bss`, and a quarter of a megabyte of streaming buffer does not
/// belong in the region holding everything latency-sensitive. OCRAM is a
/// little slower per access and entirely adequate for a buffer smoltcp
/// memcpys through.
///
/// Lent to FT8 while that is switched on -- see [`borrow_tx_buffer`].
pub const TX_LEN: usize = 256 * 1024;
/// Receive buffer. Commands are five bytes; this only needs to absorb a burst.
const RX_LEN: usize = 2048;

/// A buffer placed in OCRAM rather than DTCM.
///
/// `.uninit` is NOLOAD, so nothing is copied at boot and the contents are
/// whatever was in RAM. The claim below zeroes it in place -- writing an array
/// through `MaybeUninit::write` would materialise 256 KB on the stack first,
/// which is exactly the mistake that overflowed the stack earlier in this
/// project.
#[repr(C, align(32))]
struct Ocram<const N: usize>(core::cell::UnsafeCell<core::mem::MaybeUninit<[u8; N]>>);

// SAFETY: access is serialised by the claim flag below.
unsafe impl<const N: usize> Sync for Ocram<N> {}

#[unsafe(link_section = ".uninit")]
static TX: Ocram<TX_LEN> = Ocram(core::cell::UnsafeCell::new(core::mem::MaybeUninit::uninit()));
#[unsafe(link_section = ".uninit")]
static RX: Ocram<RX_LEN> = Ocram(core::cell::UnsafeCell::new(core::mem::MaybeUninit::uninit()));

/// Whether the buffers are currently lent out.
static CLAIMED: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);

/// Hands out the socket buffers.
///
/// `run` is called again each time a dongle is attached, so this must be
/// reusable -- but only sequentially. The flag turns an accidental second
/// concurrent caller into a panic rather than two aliasing `&mut` slices.
fn claim_buffers() -> (&'static mut [u8], &'static mut [u8]) {
    use core::sync::atomic::Ordering;
    assert!(
        !CLAIMED.swap(true, Ordering::AcqRel),
        "rtl_tcp socket buffers claimed twice"
    );
    // SAFETY: exclusive by the flag above; zeroed in place without a
    // stack-sized temporary.
    unsafe {
        let tx = TX.0.get() as *mut u8;
        let rx = RX.0.get() as *mut u8;
        core::ptr::write_bytes(tx, 0, TX_LEN);
        core::ptr::write_bytes(rx, 0, RX_LEN);
        (
            core::slice::from_raw_parts_mut(tx, TX_LEN),
            core::slice::from_raw_parts_mut(rx, RX_LEN),
        )
    }
}

fn release_buffers() {
    CLAIMED.store(false, core::sync::atomic::Ordering::Release);
}

/// Lends the transmit buffer out, if the server is not using it.
///
/// FT8 needs a slot's waterfall, about 215 KB, and there is nowhere else on
/// the board to put it. This buffer is idle whenever the server is closed,
/// which [`run`] arranges for as long as FT8 is switched on. The same flag
/// guards both uses, so a borrower and the server can never both hold it:
/// whichever asks second is refused -- the server by a panic, since its loop
/// never asks while FT8 is on, and a borrower by `None`.
pub fn borrow_tx_buffer() -> Option<&'static mut [u8; TX_LEN]> {
    use core::sync::atomic::Ordering;
    CLAIMED
        .compare_exchange(false, true, Ordering::AcqRel, Ordering::Acquire)
        .ok()?;
    // SAFETY: exclusive by the flag above, until `return_tx_buffer`.
    Some(unsafe { &mut *(TX.0.get() as *mut [u8; TX_LEN]) })
}

/// Gives back what [`borrow_tx_buffer`] lent. The borrower must hold no
/// reference into it any more.
pub fn return_tx_buffer() {
    release_buffers();
}

/// How long to wait for samples before checking the client again.
const SAMPLE_TIMEOUT: Duration = Duration::from_millis(20);

/// How often to compute a spectrum frame, in milliseconds.
///
/// The display refreshes at this rate; the sample stream runs at over a
/// thousand buffers a second and transforming every one would be pure waste.
///
/// Settable at run time, for measuring headroom. Raising the frame rate is the cleanest load we can add on demand: each
/// frame is a known, fixed amount of arithmetic. Pushing it until buffers
/// start dropping shows how far the normal operating point is from the limit.
pub static SPECTRUM_PERIOD_MS: core::sync::atomic::AtomicU32 =
    core::sync::atomic::AtomicU32::new(40);

fn spectrum_period() -> Duration {
    Duration::from_millis(
        SPECTRUM_PERIOD_MS.load(core::sync::atomic::Ordering::Relaxed) as u64,
    )
}

/// Silence from the dongle that means it has stopped rather than gone quiet.
///
/// At any supported rate samples arrive every millisecond or so, and the radio
/// never genuinely pauses -- it has no idea whether anyone is listening. This
/// much silence means the chip has stopped, which it does when its FIFO
/// overflows.
const STALL_TIMEOUT: Duration = Duration::from_millis(250);

/// The last value seen for each setting in one batch of commands.
///
/// A slider drag sends a command per pixel of travel. Applying each one costs
/// about nine control transfers, and doing that hundreds of times starves the
/// sample reader badly enough that the dongle's FIFO overflows and it stops
/// sending -- which is how a gain adjustment killed a working session. Only
/// the final value of each setting is worth applying; the intermediate ones
/// are already stale by the time they are read.
#[derive(Default)]
struct Batch {
    freq: Option<u32>,
    sample_rate: Option<u32>,
    gain_mode_manual: Option<bool>,
    gain_tenth_db: Option<i16>,
    gain_index: Option<u32>,
}

impl Batch {
    fn fold(&mut self, cmd: proto::Command) {
        use proto::Command::*;
        match cmd {
            SetCenterFreq(hz) => self.freq = Some(hz),
            SetSampleRate(hz) => self.sample_rate = Some(hz),
            SetGainMode(manual) => self.gain_mode_manual = Some(manual),
            SetGain(tenth) => self.gain_tenth_db = Some(tenth as i16),
            SetGainByIndex(i) => self.gain_index = Some(i),
            other => defmt::info!("rtl_tcp: ignoring {}", other),
        }
    }

    fn is_empty(&self) -> bool {
        self.freq.is_none()
            && self.sample_rate.is_none()
            && self.gain_mode_manual.is_none()
            && self.gain_tenth_db.is_none()
            && self.gain_index.is_none()
    }
}

/// Serves one client at a time until the dongle is unplugged.
///
/// Except while FT8 is switched on: FT8 borrows the transmit buffer, so the
/// server is closed for that time -- a connected client is disconnected --
/// and the samples go only to the board's own receivers. It opens again when
/// FT8 is switched off.
#[allow(clippy::too_many_arguments)]
pub async fn run(
    stack: Stack<'static>,
    pipe: &mut ControlPipe<2>,
    ep: Endpoint,
    stream: &mut crate::usb_host::BulkStream,
    tuner: &mut Option<Tuner>,
    max_packet_size: u16,
    is_attached: impl Fn() -> bool,
) {
    while is_attached() {
        if crate::ft8_rx::is_enabled() {
            defmt::info!("rtl_tcp: closed while FT8 has the buffer");
            // The receiver inside `idle_pump` holds the buffer, and gives it
            // back when the pump returns -- before the server below claims it
            // again.
            let keep_going = || is_attached() && crate::ft8_rx::is_enabled();
            idle_pump(stream, pipe, ep, tuner, max_packet_size, &keep_going).await;
            continue;
        }
        serve_clients(stack, pipe, ep, stream, tuner, max_packet_size, &is_attached).await;
    }
}

/// The server proper, until the dongle goes or FT8 wants the buffer.
#[allow(clippy::too_many_arguments)]
async fn serve_clients(
    stack: Stack<'static>,
    pipe: &mut ControlPipe<2>,
    ep: Endpoint,
    stream: &mut crate::usb_host::BulkStream,
    tuner: &mut Option<Tuner>,
    max_packet_size: u16,
    is_attached: &impl Fn() -> bool,
) {
    let (tx, rx) = claim_buffers();

    // One socket, reused for every client while the server is open. Building
    // a fresh one per connection takes another handle from the stack's pool
    // each time and eventually starves every other service on the board.
    let mut socket = TcpSocket::new(stack, rx, tx);
    socket.set_timeout(None);

    defmt::info!("rtl_tcp: listening on port {=u16}", PORT);

    let open = || is_attached() && !crate::ft8_rx::is_enabled();
    while open() {
        // While waiting for a client, keep draining the dongle and feeding the
        // spectrum display. Two reasons: the browser view should work with no
        // SDR client at all, and an undrained dongle overflows its FIFO and
        // stops -- which is the same fault that needed a per-session reset.
        //
        // The pump is told to stop and then awaited, never dropped where it
        // happens to be. It may be halfway through the control transfers that
        // set a rate or a frequency, and cutting it off there leaves the
        // radio and `CURRENT_RATE` disagreeing with the request already
        // taken. Switching FT8 on asks for 256 kHz and closes this server in
        // the same breath, and did exactly that: samples at 256 kHz, a
        // receiver told 2.048 MHz, and nothing to try again.
        let accepted = {
            let client = core::cell::Cell::new(false);
            let keep_going = || open() && !client.get();
            let mut pump = core::pin::pin!(idle_pump(
                stream,
                pipe,
                ep,
                tuner,
                max_packet_size,
                &keep_going,
            ));
            match select(socket.accept(PORT), &mut pump).await {
                Either::First(result) => {
                    client.set(true);
                    pump.await;
                    result
                }
                Either::Second(()) => break,
            }
        };

        match accepted {
            Ok(()) => {
                defmt::info!("rtl_tcp: client connected");
                serve(&mut socket, pipe, ep, stream, tuner, max_packet_size, is_attached).await;
                defmt::info!("rtl_tcp: client disconnected");
                if socket.may_send() || socket.may_recv() {
                    socket.abort();
                    Timer::after(Duration::from_millis(20)).await;
                }
            }
            Err(e) => {
                defmt::warn!("rtl_tcp: accept failed: {}", defmt::Debug2Format(&e));
                Timer::after(Duration::from_millis(500)).await;
            }
        }
    }

    if !is_attached() {
        defmt::info!("rtl_tcp: dongle removed, stopping");
    }
    // The socket refers into the buffers, so it goes first: aborted, given a
    // moment for the reset to leave, and dropped, which takes it out of the
    // stack. Only then are the buffers free for FT8 to borrow.
    socket.abort();
    Timer::after(Duration::from_millis(20)).await;
    drop(socket);
    release_buffers();
}

/// Keeps the dongle drained and the spectrum updating with no client attached.
///
/// Runs until `keep_going` says no, which it checks between buffers -- never
/// in the middle of reprogramming the radio. Do not drop it early instead;
/// see [`serve_clients`].
async fn idle_pump(
    stream: &mut crate::usb_host::BulkStream,
    pipe: &mut ControlPipe<2>,
    ep: Endpoint,
    tuner: &mut Option<Tuner>,
    max_packet_size: u16,
    // `dyn`, so that the two callers share one copy of this function: it is
    // the largest on the board, and two do not fit in instruction memory.
    keep_going: &dyn Fn() -> bool,
) {
    let mut buf = [0u8; imxrt_usbh::SLOT_LEN];
    let mut last = Instant::now();
    let mut chain = crate::audio::Chain::new(
        rtlsdr::CURRENT_RATE.load(core::sync::atomic::Ordering::Relaxed),
    );
    let mut quiet_since = Instant::now();
    let mut stalls = 0u32;
    let mut ais = crate::ais_rx::Receiver::new();
    let mut adsb = crate::adsb_rx::Receiver::new(
        rtlsdr::CURRENT_RATE.load(core::sync::atomic::Ordering::Relaxed),
    );
    let mut last_expiry = Instant::now();
    let mut last_ais_expiry = Instant::now();
    let mut ft8 = crate::ft8_rx::Receiver::new();

    while keep_going() {
        apply_tune_request(pipe, ep, tuner).await;
        apply_gain_request(pipe, ep, tuner).await;
        if apply_rate_request(pipe, ep).await {
            // Changing the rate resets the demodulator and the endpoint FIFO,
            // so the ring and everything derived from the rate is rebuilt.
            //
            // The ADS-B receiver above all: its chip offsets are computed from
            // the sample rate, so one left configured for the old rate reads
            // every bit from the wrong place and decodes nothing. Enabling
            // ADS-B asks for 2.4 Msps, so this path runs on the way in.
            let rate = rtlsdr::CURRENT_RATE.load(core::sync::atomic::Ordering::Relaxed);
            stream.start(ep, 1, max_packet_size);
            // Reconfigured in place, never rebuilt. `Chain` is seventeen
            // kilobytes, and `chain = Chain::new(rate)` has to construct the
            // replacement before it can drop the old one, so the assignment
            // briefly costs thirty-five kilobytes of a forty-eight kilobyte
            // stack. That fit until a 128-tap channel filter was added, and
            // then it silently stopped fitting: the overflow took out the
            // fault handler's own working space, so the board reset with no
            // fault message, no network, and nothing in the log -- which read
            // as a USB host failure and cost a day of bisecting the wrong
            // thing. `reconfigure` also keeps the selected mode, which
            // rebuilding would have reset to NFM.
            chain.reconfigure(rate);
            adsb.reconfigure(rate);
            ais.reconfigure(rate);
        }

        let inverted = tuner.as_ref().is_some_and(|t| t.spectrum_inverted());
        match rtlsdr::read_samples(stream, &mut buf, SAMPLE_TIMEOUT, inverted).await {
            Ok(n) if n >= spectrum::IQ_BYTES => {
                quiet_since = Instant::now();
                // Audio takes every sample -- a skipped buffer is an audible
                // gap -- while the spectrum is rate-limited.
                crate::faultlog::phase(5);
                // Not while ADS-B is decoding. ADS-B alone measures 832 parts
                // per thousand of the processor at 2.4 Msps -- 710 us for
                // every 2048-byte buffer -- and the audio chain on top of that
                // exceeds what there is. The sample loop then never waits for
                // a buffer that has not already arrived, and an await that is
                // always ready never yields, so the executor starves: no
                // network, no serial console, no fault and no reset. That is
                // precisely what pressing the ADS-B button used to do.
                //
                // AIS is not in that list any more. It used to be, when it
                // was fed 2.4 Msps and could not keep up either; at 288 kHz it
                // costs 306 parts per thousand and leaves room to listen to
                // the marine channel while decoding it, which is worth having.
                //
                // Nothing much is lost when ADS-B does take the audio: it
                // retunes to 1090 MHz, where there is nothing to listen to.
                if crate::audio::is_listening() && !crate::adsb_rx::is_enabled() {
                    let started = crate::cycles::now();
                    chain.process(&buf[..n]);
                    crate::cycles::AUDIO.record(started);
                }
                crate::faultlog::phase(3);
                if crate::adsb_rx::is_enabled() {
                    // Every buffer, not a sample of them: a frame lasts
                    // 120 microseconds, so a skipped buffer is a missed
                    // aircraft rather than a slower update.
                    let started = crate::cycles::now();
                    crate::faultlog::phase(8);
                    adsb.process(&buf[..n], Instant::now().as_millis()).await;
                    crate::cycles::ADSB.record(started);
                    if last_expiry.elapsed() >= Duration::from_secs(5) {
                        crate::adsb_rx::expire(Instant::now().as_millis()).await;
                        last_expiry = Instant::now();
                    }
                }
                if crate::ais_rx::is_enabled() {
                    // Every buffer, for the same reason as ADS-B: a burst is
                    // 26.7 ms and skipping one loses a vessel's report rather
                    // than delaying it.
                    let started = crate::cycles::now();
                    crate::faultlog::phase(9);
                    ais.process(&buf[..n], Instant::now().as_millis()).await;
                    crate::cycles::AIS.record(started);
                    if last_ais_expiry.elapsed() >= Duration::from_secs(30) {
                        crate::ais_rx::expire(Instant::now().as_millis()).await;
                        last_ais_expiry = Instant::now();
                    }
                }
                if ft8.is_active() {
                    // Every buffer, like the others: the waterfall must hold
                    // the whole slot.
                    crate::faultlog::phase(10);
                    let center = tuner.as_ref().map(|t| t.frequency_hz()).unwrap_or(0);
                    let rate = rtlsdr::CURRENT_RATE.load(core::sync::atomic::Ordering::Relaxed);
                    ft8.process(&buf[..n], rate, center).await;
                }
                if last.elapsed() >= spectrum_period() {
                    publish_frame(&buf[..n], tuner, inverted).await;
                    last = Instant::now();
                }
            }
            Ok(_) => {
                if recover_if_stalled(stream, pipe, ep, &quiet_since, max_packet_size).await {
                    stalls += 1;
                    quiet_since = Instant::now();
                    defmt::info!("idle pump: restarted after stall ({=u32} total)", stalls);
                }
            }
            Err(_) => Timer::after(Duration::from_millis(50)).await,
        }
    }
}

/// Restarts a dongle that has stopped sending.
///
/// Returns true if it acted. The chip halts when its FIFO overflows, which
/// happens whenever the sample reader is kept away for longer than the ring
/// covers -- a burst of retunes will do it, since each is about thirty control
/// transfers on the same bus.
///
/// Shared by both loops on purpose. This logic existed only in the serving
/// path, so a stall with just a browser attached was never recovered: the
/// display simply froze and stayed frozen.
async fn recover_if_stalled(
    stream: &mut crate::usb_host::BulkStream,
    pipe: &mut ControlPipe<2>,
    ep: Endpoint,
    quiet_since: &Instant,
    max_packet_size: u16,
) -> bool {
    if quiet_since.elapsed() <= STALL_TIMEOUT {
        return false;
    }
    defmt::warn!(
        "dongle silent for {=u64} ms, restarting",
        quiet_since.elapsed().as_millis()
    );
    log_stall(stream);
    if rtlsdr::reset_buffer(pipe, ep).await.is_err() {
        return false;
    }
    stream.start(ep, 1, max_packet_size);
    true
}

/// What the controller and the ring look like when the dongle has gone
/// quiet: descriptors still active mean the controller is waiting on the
/// device; inactive ones it has not been given back mean software fell
/// behind; a halted queue head means the controller gave up.
#[inline(never)]
#[unsafe(link_section = ".xip.stall")]
fn log_stall(stream: &crate::usb_host::BulkStream) {
    let (portsc, usbcmd, usbsts) = imxrt_usbh::port_diagnostics::<2>();
    defmt::warn!(
        "stall: overruns {=u32}, {} portsc {=u32:#x} usbcmd {=u32:#x} usbsts {=u32:#x}",
        stream.overruns(),
        stream.snapshot(),
        portsc,
        usbcmd,
        usbsts
    );
}

/// Applies a sample-rate change asked for by a browser client.
///
/// Returns true when the rate changed, since everything downstream -- the
/// audio chain, the ADS-B receiver, the ring itself -- is built around it.
async fn apply_rate_request(pipe: &mut ControlPipe<2>, ep: Endpoint) -> bool {
    let Some(hz) = crate::spectrum_feed::take_rate_request() else {
        return false;
    };
    match rtlsdr::set_sample_rate(pipe, ep, hz).await {
        Ok(actual) => {
            defmt::info!("web: sample rate {=u32} Hz", actual);
            true
        }
        Err(e) => {
            defmt::warn!("web: sample rate {=u32} rejected: {}", hz, e);
            false
        }
    }
}

/// Applies a gain change asked for by a browser client, if one is pending.
async fn apply_gain_request(
    pipe: &mut ControlPipe<2>,
    ep: Endpoint,
    tuner: &mut Option<Tuner>,
) {
    let Some(tenth) = crate::spectrum_feed::take_gain_request() else {
        return;
    };
    let Some(t) = tuner.as_mut() else { return };
    let result = if tenth < 0 {
        t.set_gain_auto(pipe, ep).await.map(|_| 0)
    } else {
        t.set_gain_manual(pipe, ep, tenth).await
    };
    if let Err(e) = result {
        defmt::warn!("web: gain change failed: {}", e);
    }
}

/// Applies a retune asked for by a browser client, if one is pending.
///
/// Called between buffers rather than from the web task, so the control pipe
/// is only ever used by the loop that owns it and no transfer is in flight
/// when the tuner registers change.
async fn apply_tune_request(
    pipe: &mut ControlPipe<2>,
    ep: Endpoint,
    tuner: &mut Option<Tuner>,
) {
    let Some(hz) = crate::spectrum_feed::take_tune_request() else {
        return;
    };
    let Some(t) = tuner.as_mut() else { return };
    match t.set_frequency(pipe, ep, hz).await {
        Ok(true) => defmt::info!("web: tuned to {=u32} Hz", hz),
        Ok(false) => defmt::warn!("web: PLL did not lock at {=u32} Hz", hz),
        Err(e) => defmt::warn!("web: tuning failed: {}", e),
    }
}

/// Hands one buffer to the spectrum display.
async fn publish_frame(iq: &[u8], tuner: &Option<Tuner>, inverted: bool) {
    let center = tuner.as_ref().map(|t| t.frequency_hz()).unwrap_or(0);
    let rate = rtlsdr::CURRENT_RATE.load(core::sync::atomic::Ordering::Relaxed);
    crate::spectrum_feed::publish(iq, center, rate, inverted).await;
}

async fn serve(
    socket: &mut TcpSocket<'_>,
    pipe: &mut ControlPipe<2>,
    ep: Endpoint,
    stream: &mut crate::usb_host::BulkStream,
    tuner: &mut Option<Tuner>,
    max_packet_size: u16,
    is_attached: &impl Fn() -> bool,
) {
    // Start from a clean FIFO and a freshly armed ring. While no client was
    // connected the dongle kept sampling with nobody reading, so both hold
    // stale data -- and the chip stops sending altogether once its FIFO has
    // overflowed.
    if let Err(e) = rtlsdr::reset_buffer(pipe, ep).await {
        defmt::warn!("rtl_tcp: could not reset the sample FIFO: {}", e);
        return;
    }
    stream.start(ep, 1, max_packet_size);

    let tuner_id = if tuner.is_some() {
        proto::tuner_type::R828D
    } else {
        proto::tuner_type::UNKNOWN
    };
    let greeting = proto::greeting(tuner_id, rtl2832::r82xx::SUPPORTED_GAINS.len() as u32);
    if socket.write_all(&greeting).await.is_err() {
        return;
    }

    let mut samples = [0u8; imxrt_usbh::SLOT_LEN];
    let mut pending = [0u8; proto::COMMAND_LEN];
    let mut pending_len = 0usize;

    let start = Instant::now();
    let mut sent = 0u64;
    let mut reported = Instant::now();
    let mut sent_at_report = 0u64;
    let overruns_at_start = stream.overruns();
    let mut quiet_since = Instant::now();
    let mut last_spectrum = Instant::now();
    let mut chain = crate::audio::Chain::new(
        rtlsdr::CURRENT_RATE.load(core::sync::atomic::Ordering::Relaxed),
    );
    let mut stalls = 0u32;
    // Buffers discarded because the client could not take them in time.
    let mut dropped_buffers = 0u32;
    // How long the client has been unable to take data, and the worst such
    // episode. This is what sizes the buffer: a pause the buffer can cover
    // costs nothing, and one it cannot costs a gap in the signal.
    let mut backpressure_since: Option<Instant> = None;
    let mut worst_pause_ms = 0u64;
    let mut peak_queue = 0usize;

    loop {
        if !is_attached() || !socket.may_send() {
            break;
        }
        if crate::ft8_rx::is_enabled() {
            defmt::info!("rtl_tcp: disconnecting the client, FT8 needs the buffer");
            break;
        }

        // Every command that is waiting, collapsed to the last value of each
        // setting before any of it touches the tuner.
        let mut batch = Batch::default();
        while socket.may_recv() {
            let ready =
                select(socket.wait_read_ready(), Timer::after(Duration::from_micros(1))).await;
            if !matches!(ready, Either::First(())) {
                break;
            }
            match socket.read(&mut pending[pending_len..]).await {
                Ok(0) => break,
                Ok(n) => {
                    pending_len += n;
                    // TCP splits wherever it likes, so a command may arrive in
                    // pieces; act only on a whole one.
                    if pending_len >= proto::COMMAND_LEN {
                        if let Some(cmd) = proto::parse_command(&pending) {
                            batch.fold(cmd);
                        }
                        pending_len = 0;
                    }
                }
                Err(_) => return,
            }
        }
        if !batch.is_empty() {
            apply(&batch, pipe, ep, tuner).await;
        }
        apply_tune_request(pipe, ep, tuner).await;
        apply_gain_request(pipe, ep, tuner).await;
        if apply_rate_request(pipe, ep).await {
            // Changing the rate resets the demodulator and the endpoint FIFO,
            // so the ring and everything derived from the rate is rebuilt.
            let rate = rtlsdr::CURRENT_RATE.load(core::sync::atomic::Ordering::Relaxed);
            stream.start(ep, 1, max_packet_size);
            // Reconfigured in place, never rebuilt. `Chain` is seventeen
            // kilobytes, and `chain = Chain::new(rate)` has to construct the
            // replacement before it can drop the old one, so the assignment
            // briefly costs thirty-five kilobytes of a forty-eight kilobyte
            // stack. That fit until a 128-tap channel filter was added, and
            // then it silently stopped fitting: the overflow took out the
            // fault handler's own working space, so the board reset with no
            // fault message, no network, and nothing in the log -- which read
            // as a USB host failure and cost a day of bisecting the wrong
            // thing. `reconfigure` also keeps the selected mode, which
            // rebuilding would have reset to NFM.
            chain.reconfigure(rate);
        }

        let inverted = tuner.as_ref().is_some_and(|t| t.spectrum_inverted());
        match rtlsdr::read_samples(stream, &mut samples, SAMPLE_TIMEOUT, inverted).await {
            Ok(0) => {
                if recover_if_stalled(stream, pipe, ep, &quiet_since, max_packet_size).await {
                    stalls += 1;
                    quiet_since = Instant::now();
                }
            }
            Ok(n) => {
                quiet_since = Instant::now();

                if crate::audio::is_listening() && n >= spectrum::IQ_BYTES {
                    let started = crate::cycles::now();
                    chain.process(&samples[..n]);
                    crate::cycles::AUDIO.record(started);
                }
                if last_spectrum.elapsed() >= spectrum_period() && n >= spectrum::IQ_BYTES {
                    publish_frame(&samples[..n], tuner, inverted).await;
                    last_spectrum = Instant::now();
                }

                // Never block the reader on the network. `write_all` waits for
                // room, and while it waits nothing drains the ring, so the
                // dongle's FIFO overflows and the chip stops -- costing a
                // quarter-second gap and a restart. Dropping one buffer costs
                // a millisecond. For a live radio the choice is easy, and it
                // is the difference between a client that glitches and a
                // client that goes silent.
                peak_queue = peak_queue.max(socket.send_queue());
                if socket.send_capacity() - socket.send_queue() < n {
                    dropped_buffers += 1;
                    backpressure_since.get_or_insert_with(Instant::now);
                    continue;
                }
                if let Some(since) = backpressure_since.take() {
                    worst_pause_ms = worst_pause_ms.max(since.elapsed().as_millis());
                }
                if socket.write_all(&samples[..n]).await.is_err() {
                    break;
                }
                sent += n as u64;
            }
            Err(e) => {
                defmt::warn!("rtl_tcp: sample read failed: {}", e);
                break;
            }
        }

        // Periodic throughput, because whether this keeps up is the open
        // question and a client cannot tell a gap from quiet radio.
        // Measured over the window, not since the session began. An average
        // since the start makes a dead stream look like a gently declining
        // rate instead of zero, which is how the FIFO stall first read.
        if reported.elapsed() >= Duration::from_secs(5) {
            let window_ms = reported.elapsed().as_millis().max(1);
            defmt::info!(
                "rtl_tcp: {=u64} kB/s, {=u32} overruns, {=u32} stalls, {=u32} dropped, worst client pause {=u64} ms, peak queue {=usize}/{=usize}",
                (sent - sent_at_report) / window_ms,
                stream.overruns() - overruns_at_start,
                stalls,
                dropped_buffers,
                worst_pause_ms,
                peak_queue,
                socket.send_capacity()
            );
            reported = Instant::now();
            sent_at_report = sent;
        }
    }

    let ms = start.elapsed().as_millis().max(1);
    let dropped = stream.overruns() - overruns_at_start;
    defmt::info!(
        "rtl_tcp: session ended, {=u64} bytes in {=u64} ms ({=u64} kB/s), {=u32} overruns, {=u32} stalls, {=u32} dropped, worst pause {=u64} ms",
        sent,
        ms,
        sent / ms,
        dropped,
        stalls,
        dropped_buffers,
        worst_pause_ms
    );
    if dropped > 0 {
        defmt::warn!(
            "rtl_tcp: {=u32} ring overruns -- the client saw gaps in the stream",
            dropped
        );
    }
}

/// Applies one batch of settings.
///
/// Ordering is deliberate: rate before frequency, because changing the rate
/// resets the demodulator, and gain last so it survives both.
async fn apply(
    batch: &Batch,
    pipe: &mut ControlPipe<2>,
    ep: Endpoint,
    tuner: &mut Option<Tuner>,
) {
    if let Some(hz) = batch.sample_rate {
        match rtlsdr::set_sample_rate(pipe, ep, hz).await {
            Ok(actual) => defmt::info!("rtl_tcp: sample rate {=u32} Hz", actual),
            Err(e) => defmt::warn!("rtl_tcp: sample rate {=u32} rejected: {}", hz, e),
        }
    }

    if let Some(hz) = batch.freq {
        if let Some(t) = tuner.as_mut() {
            match t.set_frequency(pipe, ep, hz).await {
                Ok(true) => {}
                Ok(false) => defmt::warn!("rtl_tcp: PLL did not lock at {=u32} Hz", hz),
                Err(e) => defmt::warn!("rtl_tcp: tuning failed: {}", e),
            }
        }
    }

    let Some(t) = tuner.as_mut() else { return };

    // A mode change on its own only decides who controls gain. When an
    // explicit gain came in the same batch, that value settles it -- switching
    // to manual mode by itself must not jam the gain to minimum, which is what
    // silenced the receiver when a client toggled the mode.
    let explicit_gain = batch.gain_tenth_db.or_else(|| {
        batch.gain_index.map(|i| {
            let gains = &rtl2832::r82xx::SUPPORTED_GAINS;
            gains[(i as usize).min(gains.len() - 1)]
        })
    });

    match (batch.gain_mode_manual, explicit_gain) {
        (Some(false), _) => {
            if let Err(e) = t.set_gain_auto(pipe, ep).await {
                defmt::warn!("rtl_tcp: gain mode failed: {}", e);
            }
        }
        (_, Some(tenth)) => {
            if let Err(e) = t.set_gain_manual(pipe, ep, tenth).await {
                defmt::warn!("rtl_tcp: gain failed: {}", e);
            }
        }
        (Some(true), None) => {
            // Manual requested with no value yet. Hold the current gain rather
            // than dropping to zero; the client's gain command follows.
            defmt::info!("rtl_tcp: manual gain mode, holding current gain");
        }
        (None, None) => {}
    }
}
