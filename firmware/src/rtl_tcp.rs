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
    let mut tx = [0u8; 8192];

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

    loop {
        if !is_attached() || !socket.may_send() {
            break;
        }

        // Commands, if any are waiting. Checked without blocking: the sample
        // stream must not stall behind a client that sends nothing.
        if socket.may_recv() {
            let ready = select(socket.wait_read_ready(), Timer::after(Duration::from_micros(1))).await;
            if matches!(ready, Either::First(())) {
                match socket.read(&mut pending[pending_len..]).await {
                    Ok(0) => {}
                    Ok(n) => {
                        pending_len += n;
                        // TCP splits wherever it likes, so a command may arrive
                        // in pieces; act only on a whole one.
                        if pending_len >= proto::COMMAND_LEN {
                            if let Some(cmd) = proto::parse_command(&pending) {
                                apply(cmd, pipe, ep, tuner).await;
                            }
                            pending_len = 0;
                        }
                    }
                    Err(_) => break,
                }
            }
        }

        let inverted = tuner.as_ref().is_some_and(|t| t.spectrum_inverted());
        match rtlsdr::read_samples(stream, &mut samples, SAMPLE_TIMEOUT, inverted).await {
            Ok(0) => {}
            Ok(n) => {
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
                "rtl_tcp: {=u64} kB/s now, {=u64} bytes total, {=u32} ring overruns, margin {=u32}/10",
                (sent - sent_at_report) / window_ms,
                sent,
                stream.overruns() - overruns_at_start,
                stream.margin_tenths()
            );
            reported = Instant::now();
            sent_at_report = sent;
        }
    }

    let ms = start.elapsed().as_millis().max(1);
    let dropped = stream.overruns() - overruns_at_start;
    defmt::info!(
        "rtl_tcp: session ended, {=u64} bytes in {=u64} ms ({=u64} kB/s), {=u32} overruns",
        sent,
        ms,
        sent / ms,
        dropped
    );
    if dropped > 0 {
        defmt::warn!(
            "rtl_tcp: {=u32} ring overruns -- the client saw gaps in the stream",
            dropped
        );
    }
}

/// Acts on one command.
async fn apply(
    cmd: proto::Command,
    pipe: &mut ControlPipe<2>,
    ep: Endpoint,
    tuner: &mut Option<Tuner>,
) {
    use proto::Command::*;

    match cmd {
        SetCenterFreq(hz) => {
            if let Some(t) = tuner.as_mut() {
                match t.set_frequency(pipe, ep, hz).await {
                    Ok(true) => {}
                    Ok(false) => defmt::warn!("rtl_tcp: PLL did not lock at {=u32} Hz", hz),
                    Err(e) => defmt::warn!("rtl_tcp: tuning failed: {}", e),
                }
            }
        }
        SetSampleRate(hz) => match rtlsdr::set_sample_rate(pipe, ep, hz).await {
            Ok(actual) => defmt::info!("rtl_tcp: sample rate {=u32} Hz", actual),
            Err(e) => defmt::warn!("rtl_tcp: sample rate {=u32} rejected: {}", hz, e),
        },
        SetGainMode(manual) => {
            if let Some(t) = tuner.as_mut() {
                let r = if manual {
                    // The client will follow with an explicit gain; this only
                    // takes the AGC out of the loop.
                    t.set_gain_manual(pipe, ep, 0).await.map(|_| ())
                } else {
                    t.set_gain_auto(pipe, ep).await
                };
                if let Err(e) = r {
                    defmt::warn!("rtl_tcp: gain mode failed: {}", e);
                }
            }
        }
        SetGain(tenth_db) => {
            if let Some(t) = tuner.as_mut() {
                if let Err(e) = t.set_gain_manual(pipe, ep, tenth_db as i16).await {
                    defmt::warn!("rtl_tcp: gain failed: {}", e);
                }
            }
        }
        SetGainByIndex(index) => {
            if let Some(t) = tuner.as_mut() {
                let gains = &rtl2832::r82xx::SUPPORTED_GAINS;
                let tenth = gains[(index as usize).min(gains.len() - 1)];
                if let Err(e) = t.set_gain_manual(pipe, ep, tenth).await {
                    defmt::warn!("rtl_tcp: gain by index failed: {}", e);
                }
            }
        }
        // Accepted and ignored: acting on some of these would need code that
        // does not exist yet, and dropping the connection over them would be
        // worse than carrying on at the current setting.
        other => defmt::info!("rtl_tcp: ignoring {}", other),
    }
}
