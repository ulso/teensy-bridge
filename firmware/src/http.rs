//! HTTP server and WebSocket, serving the spectrum display.
//!
//! Follows the shape of the sibling pico-io-bridge boards: plain HTTP/1.1 with
//! `Connection: close`, pages compiled in with `include_str!`, an
//! `/api/status` document describing what the board offers, and a WebSocket
//! upgrade for live data.
//!
//! Deliberately minimal. This serves a handful of fixed routes to one client
//! at a time; it is not a general web server and does not pretend to be.

use embassy_net::tcp::TcpSocket;
use embassy_net::Stack;
use embassy_time::{Duration, Timer};
use embedded_io_async::Write;

use crate::spectrum_feed;

pub const PORT: u16 = 80;

/// The page, kept in flash: at over 50 KB it would otherwise take that much
/// of OCRAM as read-only data, and it is only ever copied out a piece at a
/// time into a socket.
#[unsafe(link_section = ".xip.page")]
static INDEX_HTML: [u8; include_bytes!("spectrum.html").len()] = *include_bytes!("spectrum.html");

/// Describes the board's interfaces, in the shape the sibling boards use.
const CAPABILITIES: &str = concat!(
    r#""interfaces":["usb-host","usb-serial","rtl-sdr","spectrum"],"#,
    r#""usbSerial":{"protocol":"RAW","port":7000,"service":"_usbserial._tcp"},"#,
    r#""rtlTcp":{"protocol":"RTL-TCP","port":1234,"service":"_rtl_tcp._tcp"},"#,
    r#""tci":{"protocol":"TCI","port":40001,"receiveOnly":true},"#,
    r#""spectrum":{"websocket":"/spectrum","bins":1024,"format":"u8-db"},"#,
    r#""audio":{"websocket":"/audio","format":"PCM_S16LE","channels":2,"modes":["nfm","wfm","am","usb","lsb","cw"]},"#,
    r#""adsb":{"api":"/api/aircraft","frequencyHz":1090000000},"#,
    r#""ais":{"api":"/api/ships","frequencyHz":162000000},"#,
    r#""ft8":{"api":"/api/ft8","dialOffsetHz":20000},"#,
    r#""pages":{"spectrum":"/"}"#
);

/// Concurrent listeners.
///
/// A WebSocket holds its socket for the life of the connection, so listeners
/// are consumed by streams rather than by requests. One browser tab already
/// wants three -- the page, the spectrum socket and the audio socket -- and a
/// reload leaves the previous sockets lingering until they time out, so three
/// means a reload is refused and the page sits waiting to connect.
///
/// Six leaves room for a tab, a reload in flight, and a second viewer.
pub const LISTENERS: usize = 6;

const RX_LEN: usize = 1024;
/// Room for several audio blocks: each is about a kilobyte and they arrive a
/// hundred times a second, so a buffer that holds only one makes the writer
/// wait on the peer for every single block.
const TX_LEN: usize = 8192;

/// Socket buffers for the whole listener pool, in OCRAM.
///
/// Nine kilobytes times six listeners is more than the tightly-coupled DTCM
/// can spare, and socket scratch has no business there: it is touched at
/// network rates, not at DSP rates. Uninitialised because the TCP stack fills
/// these before it reads them.
#[repr(C, align(32))]
struct Ocram<const N: usize>(core::cell::UnsafeCell<core::mem::MaybeUninit<[[u8; N]; LISTENERS]>>);

// SAFETY: each task claims a distinct index, see `claim_buffers`.
unsafe impl<const N: usize> Sync for Ocram<N> {}

#[unsafe(link_section = ".uninit")]
static RX: Ocram<RX_LEN> = Ocram(core::cell::UnsafeCell::new(core::mem::MaybeUninit::uninit()));
#[unsafe(link_section = ".uninit")]
static TX: Ocram<TX_LEN> = Ocram(core::cell::UnsafeCell::new(core::mem::MaybeUninit::uninit()));

/// Next unclaimed slot.
static NEXT: core::sync::atomic::AtomicUsize = core::sync::atomic::AtomicUsize::new(0);

/// Hands one listener its own buffer pair.
///
/// The listener tasks never return, so a slot is claimed once and held
/// forever; the counter only has to guarantee that no two tasks get the same
/// index.
fn claim_buffers() -> (&'static mut [u8], &'static mut [u8]) {
    let slot = NEXT.fetch_add(1, core::sync::atomic::Ordering::Relaxed);
    assert!(slot < LISTENERS, "more http listeners than socket buffers");
    // SAFETY: `slot` is unique to this task and the arrays outlive it. The
    // memory is zeroed first: `.uninit` is not initialised by startup, and
    // handing out a `&mut [u8]` over uninitialised bytes is undefined
    // behaviour even though the socket writes before it reads. Zeroed in
    // place rather than through a temporary, which would want a stack frame
    // the size of the buffer.
    unsafe {
        let rx = (RX.0.get() as *mut [u8; RX_LEN]).add(slot) as *mut u8;
        let tx = (TX.0.get() as *mut [u8; TX_LEN]).add(slot) as *mut u8;
        core::ptr::write_bytes(rx, 0, RX_LEN);
        core::ptr::write_bytes(tx, 0, TX_LEN);
        (
            core::slice::from_raw_parts_mut(rx, RX_LEN),
            core::slice::from_raw_parts_mut(tx, TX_LEN),
        )
    }
}

#[embassy_executor::task(pool_size = LISTENERS)]
pub async fn run(stack: Stack<'static>) -> ! {
    let (rx, tx) = claim_buffers();

    stack.wait_config_up().await;

    // One socket, reused: taking a fresh one per connection drains the stack's
    // socket pool and takes every other service down with it.
    let mut socket = TcpSocket::new(stack, rx, tx);
    socket.set_timeout(Some(Duration::from_secs(20)));

    defmt::info!("http: listening on port {=u16}", PORT);

    loop {
        if socket.accept(PORT).await.is_err() {
            Timer::after(Duration::from_millis(200)).await;
            socket.abort();
            continue;
        }

        let _ = serve(&mut socket).await;

        socket.close();
        // Let the close handshake finish before reusing the socket, or the
        // next client meets a socket still tearing the last one down.
        Timer::after(Duration::from_millis(20)).await;
        socket.abort();
        Timer::after(Duration::from_millis(20)).await;
    }
}

/// Awaits a future whose code is to run from flash: see
/// [`crate::services::FromFlash`]. One for each of the larger things `serve`
/// can turn into, which together were most of ten kilobytes of instruction
/// memory, for work counted in requests and frames a second. All of `serve` at
/// once is too large for the compiler to inline, and then it stays put.
macro_rules! from_flash {
    ($future:expr) => {
        crate::services::FromFlash(core::pin::pin!($future)).await
    };
}

async fn serve(socket: &mut TcpSocket<'_>) -> Result<(), embassy_net::tcp::Error> {
    crate::faultlog::phase(6);
    let mut buf = [0u8; 1024];
    let mut len = 0;

    // Read until the headers are complete. A request split across segments is
    // normal, and parsing whatever arrived first would reject valid clients.
    loop {
        //
        // Bounded, because a client that connects and then goes quiet would
        // otherwise hold one of the few listeners for good.
        let read = socket.read(&mut buf[len..]);
        let Ok(n) = embassy_time::with_timeout(Duration::from_secs(10), read).await else {
            return Ok(());
        };
        let n = n?;
        if n == 0 {
            return Ok(());
        }
        len += n;
        if buf[..len].windows(4).any(|w| w == b"\r\n\r\n") || len == buf.len() {
            break;
        }
    }

    let request = core::str::from_utf8(&buf[..len]).unwrap_or("");
    let target = request_target(request).unwrap_or("/");

    if target == "/audio" {
        if let Some(key) = header_value(request, "sec-websocket-key") {
            let mut accept = [0u8; 28];
            websocket_accept(key, &mut accept);
            return from_flash!(stream_audio(socket, &accept));
        }
    }

    if target == "/spectrum" {
        if let Some(key) = header_value(request, "sec-websocket-accept-probe")
            .or_else(|| header_value(request, "sec-websocket-key"))
        {
            let mut accept = [0u8; 28];
            websocket_accept(key, &mut accept);
            return from_flash!(stream_spectrum(socket, &accept));
        }
    }

    match target {
        "/" | "/index.html" => {
            write_response(socket, "text/html; charset=utf-8", &INDEX_HTML).await
        }
        "/api/status" => from_flash!(write_status(socket)),
        "/api/tuner" => {
            use core::fmt::Write as _;
            let mut body = heapless::String::<256>::new();
            // What the attached radio can reach, so the page can refuse a
            // frequency before sending it rather than leaving the user
            // wondering why a tuned receiver hears nothing.
            if crate::funcube::is_ready() {
                let _ = body.push_str(r#"{"device":"funcube","ranges":["#);
                for (i, (lo, hi)) in crate::funcube::COVERAGE.iter().enumerate() {
                    let _ = write!(body, "{}[{},{}]", if i == 0 { "" } else { "," }, lo, hi);
                }
                let _ = body.push_str("]}");
            } else {
                // An RTL-SDR Blog V4, short wave included through its
                // upconverter.
                let _ = write!(
                    body,
                    r#"{{"device":"rtl-sdr","ranges":[[{},{}]]}}"#,
                    RTL_LOWEST_HZ, RTL_HIGHEST_HZ
                );
            }
            write_response(socket, "application/json", body.as_bytes()).await
        }
        _ if target.starts_with("/api/funcube") => from_flash!(funcube_api(socket, target)),
        "/api/iq" => {
            use core::fmt::Write as _;
            let (packets, rate, shortest, empty) = crate::funcube::stream_stats();
            let (overruns, longest_us) = crate::funcube::stream_pressure();
            // Audio load as parts per thousand of wall time, over whatever
            // window has elapsed since this was last read.
            let (cycles, window_ms) = crate::cycles::AUDIO.take();
            let load = crate::cycles::permille(cycles, window_ms.max(1) as u64);
            let mut body = heapless::String::<256>::new();
            let _ = write!(
                body,
                r#"{{"packets":{},"bytesPerSecond":{},"nominal":768000,"percent":{},"shortest":{},"empty":{},"restarts":{},"overruns":{},"longestUs":{},"audioLoadPermille":{}}}"#,
                packets,
                rate,
                rate / 7680,
                shortest,
                empty,
                crate::funcube::stream_restarts(),
                overruns,
                longest_us,
                load
            );
            write_response(socket, "application/json", body.as_bytes()).await
        }
        // One arm and one body for the three JSON lists, deliberately. Each
        // arm with its own four-kilobyte body made every listener task's
        // future four kilobytes larger -- times six listeners, in the
        // tightly-coupled memory, which had no twenty-four kilobytes to give.
        _ if target == "/api/ships"
            || target == "/api/aircraft"
            || target.starts_with("/api/ft8") =>
        {
            let mut body = heapless::String::<4096>::new();
            if target == "/api/ships" {
                crate::ais_rx::to_json(&mut body).await;
            } else if target == "/api/aircraft" {
                crate::adsb_rx::to_json(&mut body).await;
            } else {
                // The page sends its clock with every poll, `?now=` in Unix
                // milliseconds: the board has no other way to know where the
                // quarter minutes fall.
                //
                // Split on characters rather than searched for as a string:
                // a substring search brings in over a kilobyte and a half of
                // instruction memory, which is the scarcest thing here.
                if let Some(ms) = target
                    .split(['?', '&'])
                    .find_map(|p| p.strip_prefix("now="))
                    .and_then(|v| v.parse::<u64>().ok())
                {
                    crate::ft8_rx::set_time(ms);
                }
                crate::ft8_rx::to_json(&mut body).await;
            }
            write_response(socket, "application/json", body.as_bytes()).await
        }
        _ => {
            socket
                .write_all(b"HTTP/1.1 404 Not Found\r\nContent-Length: 0\r\nConnection: close\r\n\r\n")
                .await
        }
    }
}

fn request_target(request: &str) -> Option<&str> {
    let mut parts = request.split_whitespace();
    let _method = parts.next()?;
    parts.next()
}

/// Case-insensitive header lookup. Header names are not case-sensitive and
/// browsers do not agree on capitalisation.
pub(crate) fn header_value<'a>(request: &'a str, name: &str) -> Option<&'a str> {
    for line in request.split("\r\n").skip(1) {
        let (key, value) = line.split_once(':')?;
        if key.trim().len() == name.len() && key.trim().eq_ignore_ascii_case(name) {
            return Some(value.trim());
        }
    }
    None
}

async fn write_response(
    socket: &mut TcpSocket<'_>,
    content_type: &str,
    body: &[u8],
) -> Result<(), embassy_net::tcp::Error> {
    let mut header = heapless::String::<192>::new();
    use core::fmt::Write as _;
    let _ = write!(
        header,
        "HTTP/1.1 200 OK\r\nContent-Type: {}\r\nContent-Length: {}\r\nConnection: close\r\n\r\n",
        content_type,
        body.len()
    );
    socket.write_all(header.as_bytes()).await?;
    socket.write_all(body).await
}

/// Reads and sets the FUNcube's frequency.
///
/// `?hz=` tunes; with no parameter it reports what the dongle last said. The
/// reply carries the frequency the dongle settled on rather than the one that
/// was asked for -- its synthesiser cannot produce every hertz, and echoing
/// the request back would claim an accuracy the hardware does not have.
async fn funcube_api(
    socket: &mut TcpSocket<'_>,
    target: &str,
) -> Result<(), embassy_net::tcp::Error> {
    use core::fmt::Write as _;
    let mut body = heapless::String::<192>::new();

    if !crate::funcube::is_ready() {
        let _ = body.push_str(r#"{"ok":false,"error":"no dongle attached"}"#);
        return write_response(socket, "application/json", body.as_bytes()).await;
    }

    let query = target.split_once('?').map(|(_, q)| q).unwrap_or("");
    if let Some(value) = query_number(query, "lna") {
        let body = match value {
            Ok(v) => match crate::funcube::request_lna(v != 0).await {
                Some(1) => r#"{"ok":true}"#,
                _ => r#"{"ok":false,"error":"lna request failed"}"#,
            },
            Err(()) => r#"{"ok":false,"error":"bad value","parameter":"lna"}"#,
        };
        return write_response(socket, "application/json", body.as_bytes()).await;
    }
    let requested = query_number(query, "hz");

    match requested {
        Some(Err(())) => {
            let _ = body.push_str(r#"{"ok":false,"error":"bad value","parameter":"hz"}"#);
        }
        Some(Ok(hz)) => match crate::funcube::request_tune(hz).await {
            Some(actual) => {
                let _ = write!(body, r#"{{"ok":true,"frequencyHz":{}}}"#, actual);
            }
            None => {
                let _ = body.push_str(r#"{"ok":false,"error":"tune failed"}"#);
            }
        },
        None => {
            let _ = write!(
                body,
                r#"{{"ok":true,"frequencyHz":{},"lna":{}}}"#,
                crate::funcube::current_hz(),
                crate::funcube::lna_on()
            );
        }
    }
    write_response(socket, "application/json", body.as_bytes()).await
}

/// Reads one unsigned decimal parameter from a query string.
///
/// Three outcomes, not two: absent, present but unreadable, or a value.
/// Collapsing the first two makes a bad value look like a missing key and
/// sends the caller looking in the wrong place.
fn query_number(query: &str, key: &str) -> Option<Result<u32, ()>> {
    for field in query.split('&') {
        let (name, value) = field.split_once('=')?;
        if name != key {
            continue;
        }
        if value.is_empty() {
            return Some(Err(()));
        }
        let mut number: u32 = 0;
        for byte in value.bytes() {
            let Some(digit) = byte.checked_sub(b'0').filter(|&d| d < 10) else {
                return Some(Err(()));
            };
            let Some(next) = number.checked_mul(10).and_then(|n| n.checked_add(digit as u32)) else {
                return Some(Err(()));
            };
            number = next;
        }
        return Some(Ok(number));
    }
    None
}

async fn write_status(socket: &mut TcpSocket<'_>) -> Result<(), embassy_net::tcp::Error> {
    use core::fmt::Write as _;
    let mut body = heapless::String::<768>::new();
    let mut frame = spectrum_feed::Frame {
        sequence: 0,
        center_hz: 0,
        sample_rate_hz: 0,
        inverted: false,
        bins: [0; spectrum::FFT_LEN],
    };
    spectrum_feed::latest(&mut frame).await;

    let _ = write!(
        body,
        r#"{{"product":"teensy-bridge","uptimeMs":{},"tunedHz":{},"sampleRateHz":{},"spectrumInverted":{},{}}}"#,
        embassy_time::Instant::now().as_millis(),
        frame.center_hz,
        frame.sample_rate_hz,
        frame.inverted,
        CAPABILITIES
    );
    write_response(socket, "application/json", body.as_bytes()).await
}

// ── WebSocket ───────────────────────────────────────────────────────────────

/// Computes the `Sec-WebSocket-Accept` value: SHA-1 of the client key plus the
/// protocol's fixed GUID, base64 encoded.
///
/// In flash with the hash beneath it: it runs once per WebSocket opened, and
/// instruction memory is full.
#[inline(never)]
#[unsafe(link_section = ".xip.http")]
pub(crate) fn websocket_accept(key: &str, out: &mut [u8; 28]) {
    const GUID: &[u8] = b"258EAFA5-E914-47DA-95CA-C5AB0DC85B11";
    let mut input = heapless::Vec::<u8, 96>::new();
    let _ = input.extend_from_slice(key.as_bytes());
    let _ = input.extend_from_slice(GUID);
    let digest = sha1(&input);
    base64_20(&digest, out);
}

#[inline(never)]
#[unsafe(link_section = ".xip.http")]
fn sha1(data: &[u8]) -> [u8; 20] {
    let mut h: [u32; 5] = [0x67452301, 0xEFCDAB89, 0x98BADCFE, 0x10325476, 0xC3D2E1F0];
    let bit_len = (data.len() as u64) * 8;

    let mut block = [0u8; 64];
    let mut offset = 0;

    while offset + 64 <= data.len() {
        block.copy_from_slice(&data[offset..offset + 64]);
        sha1_block(&block, &mut h);
        offset += 64;
    }

    let remainder = data.len() - offset;
    block = [0u8; 64];
    block[..remainder].copy_from_slice(&data[offset..]);
    block[remainder] = 0x80;

    // The length must land in the final block; if it does not fit, an extra
    // block is needed.
    if remainder + 1 > 56 {
        sha1_block(&block, &mut h);
        block = [0u8; 64];
    }
    block[56..].copy_from_slice(&bit_len.to_be_bytes());
    sha1_block(&block, &mut h);

    let mut out = [0u8; 20];
    for (i, word) in h.iter().enumerate() {
        out[i * 4..i * 4 + 4].copy_from_slice(&word.to_be_bytes());
    }
    out
}

#[inline(never)]
#[unsafe(link_section = ".xip.http")]
fn sha1_block(block: &[u8; 64], h: &mut [u32; 5]) {
    let mut w = [0u32; 80];
    for i in 0..16 {
        w[i] = u32::from_be_bytes([block[i * 4], block[i * 4 + 1], block[i * 4 + 2], block[i * 4 + 3]]);
    }
    for i in 16..80 {
        w[i] = (w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16]).rotate_left(1);
    }

    let (mut a, mut b, mut c, mut d, mut e) = (h[0], h[1], h[2], h[3], h[4]);
    for (i, word) in w.iter().enumerate() {
        let (f, k) = match i {
            0..=19 => ((b & c) | ((!b) & d), 0x5A827999),
            20..=39 => (b ^ c ^ d, 0x6ED9EBA1),
            40..=59 => ((b & c) | (b & d) | (c & d), 0x8F1BBCDC),
            _ => (b ^ c ^ d, 0xCA62C1D6),
        };
        let temp = a
            .rotate_left(5)
            .wrapping_add(f)
            .wrapping_add(e)
            .wrapping_add(k)
            .wrapping_add(*word);
        e = d;
        d = c;
        c = b.rotate_left(30);
        b = a;
        a = temp;
    }
    h[0] = h[0].wrapping_add(a);
    h[1] = h[1].wrapping_add(b);
    h[2] = h[2].wrapping_add(c);
    h[3] = h[3].wrapping_add(d);
    h[4] = h[4].wrapping_add(e);
}

/// Base64 of exactly 20 bytes, which is 28 characters with one pad.
#[inline(never)]
#[unsafe(link_section = ".xip.http")]
fn base64_20(input: &[u8; 20], out: &mut [u8; 28]) {
    const ALPHABET: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut o = 0;
    let mut i = 0;
    while i + 3 <= 20 {
        let n = ((input[i] as u32) << 16) | ((input[i + 1] as u32) << 8) | input[i + 2] as u32;
        out[o] = ALPHABET[(n >> 18) as usize & 63];
        out[o + 1] = ALPHABET[(n >> 12) as usize & 63];
        out[o + 2] = ALPHABET[(n >> 6) as usize & 63];
        out[o + 3] = ALPHABET[n as usize & 63];
        i += 3;
        o += 4;
    }
    // 20 is not a multiple of 3: two bytes remain, giving three characters
    // and one pad.
    let n = ((input[18] as u32) << 16) | ((input[19] as u32) << 8);
    out[o] = ALPHABET[(n >> 18) as usize & 63];
    out[o + 1] = ALPHABET[(n >> 12) as usize & 63];
    out[o + 2] = ALPHABET[(n >> 6) as usize & 63];
    out[o + 3] = b'=';
}

/// Completes the upgrade and streams spectrum frames until the client leaves.
async fn stream_spectrum(
    socket: &mut TcpSocket<'_>,
    accept: &[u8; 28],
) -> Result<(), embassy_net::tcp::Error> {
    upgrade(socket, accept).await?;
    defmt::info!("http: spectrum client connected");

    let mut seen = u32::MAX;
    let mut inbox = [0u8; 128];

    loop {
        // As in `stream_audio`: a connection that has died does not wake
        // `wait_read_ready`. Normally the next frame fails to write and ends
        // it, but when the radio has stopped there is no next frame, and the
        // page reconnecting once a second used up every listener.
        if !socket.may_recv() || !socket.may_send() {
            break;
        }

        match send_frame_or_hear(socket, &mut seen).await {
            Ok(false) => continue,
            Ok(true) => {}
            Err(_) => break,
        }
        match read_client_frame(socket, &mut inbox).await {
            Ok(Heard::Command) => {}
            Ok(Heard::Ft8Poll) => {
                if send_ft8_list(socket).await.is_err() {
                    break;
                }
            }
            Ok(Heard::Leaving) | Err(_) => break,
        }
    }

    defmt::info!("http: spectrum client disconnected");
    Ok(())
}

/// Sends the next spectrum frame, unless the client speaks first.
///
/// Returns `true` when the client has something to say. A function of its own
/// so that the frame is gone by the time the FT8 list is written: six of these
/// futures sit in the tightly-coupled memory, and they share the space.
async fn send_frame_or_hear(
    socket: &mut TcpSocket<'_>,
    seen: &mut u32,
) -> Result<bool, embassy_net::tcp::Error> {
    let mut frame = spectrum_feed::Frame {
        sequence: 0,
        center_hz: 0,
        sample_rate_hz: 0,
        inverted: false,
        bins: [0; spectrum::FFT_LEN],
    };

    // Either a new frame to send, or a command from the client. Racing the
    // two means a retune is acted on immediately rather than waiting for the
    // next frame boundary.
    let event = embassy_futures::select::select3(
        spectrum_feed::next_after(*seen, &mut frame),
        socket.wait_read_ready(),
        Timer::after(Duration::from_secs(1)),
    )
    .await;
    match event {
        embassy_futures::select::Either3::First(()) => {}
        embassy_futures::select::Either3::Second(()) => return Ok(true),
        embassy_futures::select::Either3::Third(()) => return Ok(false),
    }
    *seen = frame.sequence;

    // Header: centre frequency, sample rate and a flag, so the page can label
    // its axes without a second request and stays correct when the user
    // retunes from an SDR client.
    let mut header = [0u8; 12];
    header[0..4].copy_from_slice(&frame.center_hz.to_le_bytes());
    header[4..8].copy_from_slice(&frame.sample_rate_hz.to_le_bytes());
    header[8..12].copy_from_slice(&(frame.inverted as u32).to_le_bytes());

    let payload_len = header.len() + frame.bins.len();
    // Binary frame, unmasked (servers never mask), with a 16-bit length.
    let ws_header = [0x82u8, 126, (payload_len >> 8) as u8, payload_len as u8];

    socket.write_all(&ws_header).await?;
    socket.write_all(&header).await?;
    socket.write_all(&frame.bins).await?;
    Ok(false)
}

/// Answers an FT8 poll with the same JSON as `/api/ft8`, as a text frame.
///
/// The spectrum frames beside it are binary, which is how the page tells them
/// apart.
async fn send_ft8_list(socket: &mut TcpSocket<'_>) -> Result<(), embassy_net::tcp::Error> {
    let mut body = heapless::String::<4096>::new();
    crate::ft8_rx::to_json(&mut body).await;
    // The 16-bit length form is only for 126 bytes and up; the figures alone
    // are several hundred.
    let len = body.len();
    socket.write_all(&[0x81, 126, (len >> 8) as u8, len as u8]).await?;
    socket.write_all(body.as_bytes()).await
}

/// Streams demodulated audio until the client leaves.
async fn stream_audio(
    socket: &mut TcpSocket<'_>,
    accept: &[u8; 28],
) -> Result<(), embassy_net::tcp::Error> {
    upgrade(socket, accept).await?;
    defmt::info!("http: audio client connected");

    // Anything already queued belongs to a previous listener.
    crate::audio::flush();
    crate::audio::listener_joined();

    let mut inbox = [0u8; 128];
    let result = loop {
        // A WebSocket client never half-closes, so a peer that has stopped
        // sending has gone. `wait_read_ready` does not wake for that -- it
        // waits for data, and a FIN carries none -- so without this check a
        // client that vanished without a Close frame (a tab killed, a phone
        // asleep, a script) held its listener slot until the next audio block
        // happened to fail to write. With audio idle that is never, and enough
        // of them leave a page sitting at "connecting".
        if !socket.may_recv() || !socket.may_send() {
            break Ok(());
        }

        let event = embassy_futures::select::select3(
            crate::audio::next_block(),
            socket.wait_read_ready(),
            Timer::after(Duration::from_millis(250)),
        )
        .await;

        let block = match event {
            embassy_futures::select::Either3::First(block) => block,
            embassy_futures::select::Either3::Second(()) => {
                match read_client_frame(socket, &mut inbox).await {
                    // The FT8 list goes with the spectrum, not here.
                    Ok(Heard::Command | Heard::Ft8Poll) => continue,
                    Ok(Heard::Leaving) | Err(_) => break Ok(()),
                }
            }
            embassy_futures::select::Either3::Third(()) => continue,
        };

        // Assembled and written as one segment.
        //
        // Writing the header, rate and samples separately produced three small
        // segments per block, which met the peer's delayed acknowledgement and
        // throttled the stream to about 40% of the rate the demodulator was
        // producing -- most blocks were then dropped for want of queue space.
        // The DSP was keeping up the whole time; only the writing was wrong.
        //
        // The rate is carried per block because it follows the dongle's sample
        // rate through the decimation and rarely lands on exactly 48 kHz.
        // Header carries the rate and whether the pilot is locked, so the
        // page can say "stereo" truthfully rather than reporting what was
        // asked for -- plus the squelch state, which rides in the three bytes
        // the stereo flag was wasting as a `u32`. Read as bytes on both sides
        // now, so adding the next flag costs nothing.
        let payload = 8 + block.samples.len() * 2;
        let mut out = [0u8; 12 + crate::audio::BLOCK * 4];
        out[0] = 0x82;
        out[1] = 126;
        out[2] = (payload >> 8) as u8;
        out[3] = payload as u8;
        out[4..8].copy_from_slice(&block.rate_hz.to_le_bytes());
        out[8] = block.stereo as u8;
        // Sampled here rather than carried in the block: this drives a meter,
        // and a meter wants the current value, not the one from whenever this
        // block happened to be demodulated.
        out[9] = crate::audio::squelch_open() as u8;
        out[10] = crate::audio::squelch_level();
        out[11] = 0;
        for (i, sample) in block.samples.iter().enumerate() {
            let at = 12 + i * 2;
            out[at..at + 2].copy_from_slice(&sample.to_le_bytes());
        }
        if socket.write_all(&out).await.is_err() {
            break Ok(());
        }
    };

    crate::audio::listener_left();
    defmt::info!("http: audio client disconnected");
    result
}

pub(crate) async fn upgrade(
    socket: &mut TcpSocket<'_>,
    accept: &[u8; 28],
) -> Result<(), embassy_net::tcp::Error> {
    socket
        .write_all(b"HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Accept: ")
        .await?;
    socket.write_all(accept).await?;
    socket.write_all(b"\r\n\r\n").await
}

/// What a frame from the client amounted to.
enum Heard {
    /// Dealt with; nothing to send.
    Command,
    /// The page wants the FT8 list.
    Ft8Poll,
    /// The client has gone away.
    Leaving,
}

/// Reads and acts on one frame from the client.
///
/// Client frames are always masked -- the protocol requires it, to stop a
/// hostile page from steering intermediaries into misreading the stream as
/// HTTP. Skipping the unmask makes every command arrive as noise.
async fn read_client_frame(
    socket: &mut TcpSocket<'_>,
    buf: &mut [u8; 128],
) -> Result<Heard, embassy_net::tcp::Error> {
    let mut header = [0u8; 2];
    if !read_exact(socket, &mut header).await? {
        return Ok(Heard::Leaving);
    }

    let opcode = header[0] & 0x0f;
    let masked = header[1] & 0x80 != 0;
    let mut len = (header[1] & 0x7f) as usize;

    if len == 126 {
        let mut extended = [0u8; 2];
        if !read_exact(socket, &mut extended).await? {
            return Ok(Heard::Leaving);
        }
        len = u16::from_be_bytes(extended) as usize;
    } else if len == 127 {
        // A command this large is not something this server sends or expects,
        // and reading it would need a buffer it does not have.
        return Ok(Heard::Leaving);
    }

    let mut mask = [0u8; 4];
    if masked && !read_exact(socket, &mut mask).await? {
        return Ok(Heard::Leaving);
    }

    if len > buf.len() {
        return Ok(Heard::Leaving);
    }
    if !read_exact(socket, &mut buf[..len]).await? {
        return Ok(Heard::Leaving);
    }
    if masked {
        for (i, byte) in buf[..len].iter_mut().enumerate() {
            *byte ^= mask[i % 4];
        }
    }

    match opcode {
        // Close.
        0x8 => return Ok(Heard::Leaving),
        // Ping: answer with a pong carrying the same payload, or browsers
        // eventually decide the connection is dead.
        0x9 => {
            let pong = [0x8Au8, len as u8];
            socket.write_all(&pong).await?;
            socket.write_all(&buf[..len]).await?;
        }
        // Text: a command.
        0x1 => {
            if handle_command(&buf[..len]) {
                return Ok(Heard::Ft8Poll);
            }
        }
        _ => {}
    }
    Ok(Heard::Command)
}

/// Whether the attached radio can reach a frequency.
///
/// A FUNcube Dongle Pro+ has a real hole between its two ranges: it covers up
/// to 240 MHz and picks up again at 420. Tuning into the gap gives a receiver
/// that reports success and hears nothing, which is a worse failure than a
/// refusal.
pub(crate) fn tuner_covers(hz: u32) -> bool {
    if crate::funcube::is_ready() {
        return crate::funcube::COVERAGE
            .iter()
            .any(|&(lo, hi)| (lo..=hi).contains(&hz));
    }
    (RTL_LOWEST_HZ..=RTL_HIGHEST_HZ).contains(&hz)
}

/// What the RTL-SDR Blog V4 reaches -- the only RTL-SDR this firmware
/// drives, since it assumes the V4's 28.8 MHz tuner crystal. Below 28.8 MHz
/// it receives through its upconverter; the Blog states 500 kHz as the floor.
const RTL_LOWEST_HZ: u32 = 500_000;
const RTL_HIGHEST_HZ: u32 = 1_766_000_000;

/// Acts on one text frame. Returns `true` when it asks for the FT8 list.
///
/// Deliberately a tiny text format rather than JSON: the only thing a browser
/// needs to send is a number, and a JSON parser would be more code than the
/// feature.
///
/// Runs from flash rather than instruction memory, which is full: a command
/// arrives when someone clicks, or once every two seconds while FT8 is on.
#[inline(never)]
#[unsafe(link_section = ".xip.http")]
fn handle_command(payload: &[u8]) -> bool {
    let Ok(text) = core::str::from_utf8(payload) else {
        return false;
    };
    let text = text.trim();
    if let Some(value) = text.strip_prefix('n') {
        // The FT8 list, asked for with the page's clock in Unix milliseconds
        // -- `/api/ft8?now=` over the socket that is already open. A request
        // of its own every two seconds was 1800 new TCP connections an hour.
        if let Ok(ms) = value.trim().parse::<u64>() {
            crate::ft8_rx::set_time(ms);
        }
        return true;
    }
    run_command(text);
    false
}

/// The commands that want no answer.
#[inline(never)]
#[unsafe(link_section = ".xip.http")]
fn run_command(text: &str) {
    if let Some(value) = text.strip_prefix('v') {
        // Vessels: AIS on or off. Like ADS-B, tuning is left to the caller so
        // the channels can be watched before decoding is switched on.
        let on = value.trim() != "0";
        crate::ais_rx::set_enabled(on);
        if on {
            // Deliberately low. The decoder needs ten samples per 9600-baud
            // symbol, which the 96 kHz channel rate gives; the input rate only
            // has to be a whole multiple of that. Asking for 2.4 Msps, as this
            // used to, bought thirty times more spectrum than AIS occupies and
            // cost enough per sample to starve the executor.
            crate::spectrum_feed::request_rate(crate::ais_rx::SAMPLE_RATE_HZ);
            // Ships are distant and the signal narrow, so sensitivity wins
            // over headroom, as with ADS-B.
            crate::spectrum_feed::request_gain(rtl2832::r82xx::MAX_GAIN_TENTH_DB);
        }
        defmt::info!("web: ais {=bool}", on);
        return;
    }
    if let Some(value) = text.strip_prefix('a') {
        // ADS-B on or off. Tuning is left to the caller so the spectrum can be
        // watched at 1090 MHz before decoding is switched on.
        let on = value.trim() != "0";
        crate::adsb_rx::set_enabled(on);
        if on {
            // 2.4 Msps rather than the usual 2.048. Each half-chip is half a
            // microsecond, so 2.048 gives barely one sample per chip and half
            // a sample of timing error flips bits; 2.4 gives 1.2 and is what
            // established decoders ask for.
            crate::spectrum_feed::request_rate(2_400_000);
            // Maximum gain. ADS-B is a short burst from a distant aircraft
            // with no error correction beyond a parity check, so sensitivity
            // matters more than avoiding overload -- which is why dedicated
            // receivers run flat out. Automatic gain backs off for the
            // strongest thing in a two-megahertz window, which is rarely the
            // aeroplane.
            crate::spectrum_feed::request_gain(rtl2832::r82xx::MAX_GAIN_TENTH_DB);
        }
        defmt::info!("web: adsb {=bool}", on);
        return;
    }
    if let Some(value) = text.strip_prefix('8') {
        // FT8: `8` and a dial frequency in hertz to switch it on there, `80`
        // to switch it off. Tuning is the caller's, as for AIS: the page puts
        // the dial `ft8_rx::DIAL_OFFSET_HZ` above the centre.
        let Ok(dial) = value.trim().parse::<u32>() else {
            return;
        };
        if dial == 0 {
            crate::ft8_rx::set_enabled(false, 0);
            defmt::info!("web: ft8 off");
            return;
        }
        if !tuner_covers(dial) {
            defmt::warn!("web: ft8 dial {=u32} Hz is outside the attached radio's range", dial);
            return;
        }
        crate::ft8_rx::set_enabled(true, dial);
        // An RTL-SDR is asked for 256 kHz. A FUNcube's rate is fixed, and
        // its 192 kHz suits FT8 as it is.
        if !crate::funcube::is_ready() {
            crate::spectrum_feed::request_rate(crate::ft8_rx::SAMPLE_RATE_HZ);
        }
        defmt::info!("web: ft8 on at {=u32} Hz", dial);
        return;
    }
    if let Some(value) = text.strip_prefix('4') {
        // FT4: `4` and its dial frequency in hertz, `40` to switch it off.
        // Heard from the same samples as FT8, so the radio must already be
        // tuned near it; the page sends this after `8`.
        let Ok(dial) = value.trim().parse::<u32>() else {
            return;
        };
        if dial == 0 {
            crate::ft8_rx::set_ft4(false, 0);
            defmt::info!("web: ft4 off");
            return;
        }
        if !tuner_covers(dial) {
            defmt::warn!("web: ft4 dial {=u32} Hz is outside the attached radio's range", dial);
            return;
        }
        crate::ft8_rx::set_ft4(true, dial);
        defmt::info!("web: ft4 on at {=u32} Hz", dial);
        return;
    }
    if let Some(value) = text.strip_prefix('g') {
        // Gain in tenths of a dB; negative selects automatic.
        if let Ok(tenth) = value.trim().parse::<i16>() {
            crate::spectrum_feed::request_gain(tenth);
        }
        return;
    }
    if let Some(value) = text.strip_prefix('s') {
        crate::audio::set_stereo(value.trim() != "0");
        return;
    }
    if let Some(value) = text.strip_prefix('q') {
        // Squelch threshold, 0 (open) to 100. Narrow FM only -- see the note
        // on `NoiseSquelch`.
        if let Ok(threshold) = value.trim().parse::<u8>() {
            crate::audio::set_squelch(threshold.min(100));
            defmt::info!("web: squelch {=u8}", threshold.min(100));
        }
        return;
    }
    if let Some(name) = text.strip_prefix('m') {
        if let Some(mode) = crate::audio::Mode::from_name(name.trim()) {
            crate::audio::set_mode(mode);
        }
        return;
    }
    if let Some(value) = text.strip_prefix('o') {
        // Offset within the tuned span, so a station can be listened to
        // without moving the hardware.
        if let Ok(hz) = value.trim().parse::<i32>() {
            if hz.abs() <= 2_000_000 {
                crate::audio::set_offset(hz);
            }
        }
        return;
    }
    if let Some(value) = text.strip_prefix('r') {
        // Frame period in milliseconds, for headroom measurement.
        if let Ok(ms) = value.trim().parse::<u32>() {
            if (1..=1000).contains(&ms) {
                crate::rtl_tcp::SPECTRUM_PERIOD_MS
                    .store(ms, core::sync::atomic::Ordering::Relaxed);
                defmt::info!("web: spectrum period set to {=u32} ms", ms);
            }
        }
        return;
    }
    if let Some(value) = text.strip_prefix('f') {
        if let Ok(hz) = value.trim().parse::<u32>() {
            // Range-checked against the radio that is actually attached, not
            // against a constant. This used to accept 24 MHz to 1.8 GHz --
            // an RTL-SDR's coverage -- and silently drop everything else, so
            // with a FUNcube plugged in the whole of HF was discarded here
            // without a word. The page checks too, but a check in the page is
            // a courtesy and this one is the guard.
            if tuner_covers(hz) {
                spectrum_feed::request_tune(hz);
            } else {
                defmt::warn!("web: {=u32} Hz is outside the attached radio's range", hz);
            }
        }
    }
}

pub(crate) async fn read_exact(
    socket: &mut TcpSocket<'_>,
    mut out: &mut [u8],
) -> Result<bool, embassy_net::tcp::Error> {
    while !out.is_empty() {
        let n = socket.read(out).await?;
        if n == 0 {
            return Ok(false);
        }
        out = &mut out[n..];
    }
    Ok(true)
}
