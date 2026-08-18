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
use imxrt_usbh::{ControlPipe, Endpoint, StreamPipe};
use rtl2832::rtl_tcp as proto;

use crate::rtlsdr::{self, Tuner};

/// Port advertised over DNS-SD since the first day of this project.
pub const PORT: u16 = 1234;

/// How long to wait for samples before checking the client again.
const SAMPLE_TIMEOUT: Duration = Duration::from_millis(20);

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
#[allow(clippy::too_many_arguments)]
pub async fn run(
    stack: Stack<'static>,
    pipe: &mut ControlPipe<2>,
    ep: Endpoint,
    stream: &mut StreamPipe<2>,
    tuner: &mut Option<Tuner>,
    max_packet_size: u16,
    is_attached: impl Fn() -> bool,
) {
    let mut rx = [0u8; 512];
    // A generous transmit buffer: this is the only thing absorbing a stall on
    // the client's side, and the ring behind it holds just a few milliseconds.
    // A slow client -- an older iPad, say -- can pause for longer than the
    // ring covers, and every millisecond of buffer here is a millisecond the
    // radio does not have to be stopped for.
    let mut tx = [0u8; 32768];

    // One socket, reused. Building a fresh one per connection takes another
    // handle from the stack's pool each time and eventually starves every
    // other service on the board.
    let mut socket = TcpSocket::new(stack, &mut rx, &mut tx);
    socket.set_timeout(None);

    defmt::info!("rtl_tcp: listening on port {=u16}", PORT);

    while is_attached() {
        // Raced against removal: accept waits for a client and never returns
        // by itself, which would hold an unplugged dongle indefinitely.
        let accepted = select(socket.accept(PORT), wait_detached(&is_attached)).await;
        let accepted = match accepted {
            Either::First(result) => result,
            Either::Second(()) => {
                defmt::info!("rtl_tcp: dongle removed, stopping");
                return;
            }
        };

        match accepted {
            Ok(()) => {
                defmt::info!("rtl_tcp: client connected");
                serve(&mut socket, pipe, ep, stream, tuner, max_packet_size, &is_attached).await;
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
}

async fn wait_detached(is_attached: &impl Fn() -> bool) {
    while is_attached() {
        Timer::after(Duration::from_millis(100)).await;
    }
}

async fn serve(
    socket: &mut TcpSocket<'_>,
    pipe: &mut ControlPipe<2>,
    ep: Endpoint,
    stream: &mut StreamPipe<2>,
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
    let mut stalls = 0u32;
    // Buffers discarded because the client could not take them in time.
    let mut dropped_buffers = 0u32;

    loop {
        if !is_attached() || !socket.may_send() {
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

        let inverted = tuner.as_ref().is_some_and(|t| t.spectrum_inverted());
        match rtlsdr::read_samples(stream, &mut samples, SAMPLE_TIMEOUT, inverted).await {
            Ok(0) => {
                // The dongle has stopped, not paused. Flushing its FIFO and
                // re-arming the ring is what restarts it; without this a single
                // hiccup ends the session permanently, with the client still
                // connected and receiving nothing.
                if quiet_since.elapsed() > STALL_TIMEOUT {
                    defmt::warn!("rtl_tcp: no samples for {=u64} ms, restarting the dongle",
                        quiet_since.elapsed().as_millis());
                    if rtlsdr::reset_buffer(pipe, ep).await.is_err() {
                        break;
                    }
                    stream.start(ep, 1, max_packet_size);
                    stalls += 1;
                    quiet_since = Instant::now();
                }
            }
            Ok(n) => {
                quiet_since = Instant::now();

                // Never block the reader on the network. `write_all` waits for
                // room, and while it waits nothing drains the ring, so the
                // dongle's FIFO overflows and the chip stops -- costing a
                // quarter-second gap and a restart. Dropping one buffer costs
                // a millisecond. For a live radio the choice is easy, and it
                // is the difference between a client that glitches and a
                // client that goes silent.
                if socket.send_capacity() - socket.send_queue() < n {
                    dropped_buffers += 1;
                    continue;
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
                "rtl_tcp: {=u64} kB/s now, {=u64} bytes, {=u32} ring overruns, {=u32} stalls, {=u32} dropped to client, margin {=u32}/10",
                (sent - sent_at_report) / window_ms,
                sent,
                stream.overruns() - overruns_at_start,
                stalls,
                dropped_buffers,
                stream.margin_tenths()
            );
            reported = Instant::now();
            sent_at_report = sent;
        }
    }

    let ms = start.elapsed().as_millis().max(1);
    let dropped = stream.overruns() - overruns_at_start;
    defmt::info!(
        "rtl_tcp: session ended, {=u64} bytes in {=u64} ms ({=u64} kB/s), {=u32} overruns, {=u32} stalls, {=u32} dropped to client",
        sent,
        ms,
        sent / ms,
        dropped,
        stalls,
        dropped_buffers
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
