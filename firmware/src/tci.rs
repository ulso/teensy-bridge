//! TCI server: the radio as WSJT-X, JTDX and their relatives expect one.
//!
//! The protocol itself is in `crates/tci`. This is the socket, the radio and
//! the audio around it. One client at a time, receiving only.
//!
//! It shares the radio with the web page, and the last to turn the dial has
//! it: the client is told when the page moves it. A client's frequency is
//! reached by moving the listening point within what the radio already hears
//! where that is enough, so FT8 decoding on the board carries on beside it.

use core::fmt::{self, Write as _};
use core::pin::pin;

use embassy_futures::select::{select3, Either3};
use embassy_net::tcp::{Error, TcpSocket};
use embassy_net::Stack;
use embassy_time::{Duration, Instant, Timer};
use embedded_io_async::Write as _;
use tci::{Level, Modulation, Resampler, Session, AUDIO_SAMPLES, HEADER_LEN};

use crate::audio::{self, Mode};
use crate::services::FromFlash;
use crate::spectrum_feed;

/// What TCI clients try first.
pub const PORT: u16 = 40_001;

/// Samples handled at a time.
const PIECE: usize = AUDIO_SAMPLES / 8;

/// How long a retune may take before the radio's word is taken over ours.
const SETTLE: Duration = Duration::from_secs(2);

#[embassy_executor::task]
pub async fn run(stack: Stack<'static>) -> ! {
    // The flow is that of `http::run`, whose comments apply.
    let mut rx = [0u8; 512];
    // Two audio frames. With room for only one, a single lost segment or
    // acknowledgement left nothing on its way that would show it, and the
    // audio stood still for the second that a retransmission takes.
    let mut tx = [0u8; 8192];
    let serving = pin!(async move {
        stack.wait_config_up().await;
        let mut socket = TcpSocket::new(stack, &mut rx, &mut tx);
        socket.set_timeout(Some(Duration::from_secs(20)));
        // A client that only sets frequencies is silent for minutes, and one
        // that has vanished is silent for good. This tells them apart.
        socket.set_keep_alive(Some(Duration::from_secs(5)));
        defmt::info!("tci: listening on port {=u16}", PORT);
        loop {
            if socket.accept(PORT).await.is_ok() {
                let _ = serve(&mut socket).await;
                audio::tap(false);
                socket.close();
                Timer::after(Duration::from_millis(20)).await;
            } else {
                Timer::after(Duration::from_millis(200)).await;
            }
            socket.abort();
            Timer::after(Duration::from_millis(20)).await;
        }
    });
    FromFlash(serving).await
}

/// The WebSocket handshake. False if this was something else.
async fn shake_hands(socket: &mut TcpSocket<'_>) -> Result<bool, Error> {
    let mut buf = [0u8; 768];
    let mut len = 0;
    while !buf[..len].ends_with(b"\r\n\r\n") {
        if len == buf.len() {
            return Ok(false);
        }
        let read = socket.read(&mut buf[len..]);
        let Ok(n) = embassy_time::with_timeout(Duration::from_secs(10), read).await else {
            return Ok(false);
        };
        match n? {
            0 => return Ok(false),
            n => len += n,
        }
    }
    let request = core::str::from_utf8(&buf[..len]).unwrap_or("");
    let Some(key) = crate::http::header_value(request, "sec-websocket-key") else {
        socket
            .write_all(b"HTTP/1.1 426 Upgrade Required\r\nUpgrade: websocket\r\nContent-Length: 0\r\nConnection: close\r\n\r\n")
            .await?;
        return Ok(false);
    };
    let mut accept = [0u8; 28];
    crate::http::websocket_accept(key, &mut accept);
    crate::http::upgrade(socket, &accept).await?;
    Ok(true)
}

async fn serve(socket: &mut TcpSocket<'_>) -> Result<(), Error> {
    if !shake_hands(socket).await? {
        return Ok(());
    }
    defmt::info!("tci: client connected");

    let mut radio = Receiver { pending: None };
    let mut session = Session::new(radio.dial_hz().unwrap_or(0), modulation(audio::mode()));
    {
        let mut replies = Replies::new();
        let (device, limits) = if crate::funcube::is_ready() {
            ("FUNcube Dongle Pro+", (150_000, 1_900_000_000))
        } else {
            ("RTL-SDR Blog V4", (500_000, 1_766_000_000))
        };
        let rate = spectrum_feed::tuned().map_or(192_000, |(_, rate)| rate);
        session.greet(device, limits, rate, &mut replies);
        socket.write_all(&replies.0).await?;
    }

    let mut stream = Stream::new();
    let mut check = Instant::now() + SETTLE;
    let result = loop {
        // As in `http::stream_audio`: a FIN does not wake `wait_read_ready`.
        if !socket.may_recv() || !socket.may_send() {
            break Ok(());
        }
        if Instant::now() >= check {
            check = Instant::now() + Duration::from_millis(250);
            let mut replies = Replies::new();
            radio.report(&mut session, &mut replies);
            if let Err(e) = socket.write_all(&replies.0).await {
                break Err(e);
            }
        }
        let event = select3(
            audio::tap_ready(),
            socket.wait_read_ready(),
            Timer::after(Duration::from_millis(250)),
        )
        .await;
        let step = match event {
            Either3::First(()) => stream.send(socket, session.channels()).await.map(|()| true),
            Either3::Second(()) => hear(socket, &mut session, &mut radio, &mut stream).await,
            Either3::Third(()) => Ok(true),
        };
        match step {
            Ok(true) => {}
            Ok(false) => break Ok(()),
            Err(e) => break Err(e),
        }
    };
    defmt::info!("tci: client disconnected");
    result
}

/// Reads and acts on one frame from the client. False when it is leaving.
async fn hear(
    socket: &mut TcpSocket<'_>,
    session: &mut Session,
    radio: &mut Receiver,
    stream: &mut Stream,
) -> Result<bool, Error> {
    use crate::http::read_exact;

    let mut head = [0u8; 2];
    if !read_exact(socket, &mut head).await? {
        return Ok(false);
    }
    let mut len = (head[1] & 0x7f) as usize;
    if len == 126 {
        let mut wide = [0u8; 2];
        if !read_exact(socket, &mut wide).await? {
            return Ok(false);
        }
        len = u16::from_be_bytes(wide) as usize;
    } else if len == 127 {
        return Ok(false);
    }
    let mut mask = [0u8; 4];
    if head[1] & 0x80 != 0 && !read_exact(socket, &mut mask).await? {
        return Ok(false);
    }

    // Read to the end even when too long to keep: a client that thinks it is
    // transmitting sends audio, and losing the connection over it is worse
    // than ignoring it.
    let mut buf = [0u8; 256];
    let mut left = len;
    while left > 0 {
        let n = left.min(buf.len());
        if !read_exact(socket, &mut buf[..n]).await? {
            return Ok(false);
        }
        left -= n;
    }
    if len > buf.len() {
        return Ok(true);
    }
    for (i, byte) in buf[..len].iter_mut().enumerate() {
        *byte ^= mask[i % 4];
    }

    match head[0] & 0x0f {
        0x8 => return Ok(false),
        0x9 if len < 126 => {
            socket.write_all(&[0x8a, len as u8]).await?;
            socket.write_all(&buf[..len]).await?;
        }
        0x1 => {
            let mut replies = Replies::new();
            let text = core::str::from_utf8(&buf[..len]).unwrap_or("");
            defmt::info!("tci: heard {=str}", text);
            let had_audio = session.wants_audio();
            session.handle(text, radio, &mut replies);
            // Answered first: a client may not expect audio before the echo.
            socket.write_all(&replies.0).await?;
            if session.wants_audio() != had_audio {
                stream.restart();
                audio::tap(!had_audio);
            }
        }
        _ => {}
    }
    Ok(true)
}

/// Commands on their way to the client, each in a text frame of its own.
struct Replies(heapless::Vec<u8, 1024>);

impl Replies {
    fn new() -> Self {
        Self(heapless::Vec::new())
    }
}

impl tci::Replies for Replies {
    #[inline(never)]
    #[unsafe(link_section = ".xip.services")]
    fn say(&mut self, command: fmt::Arguments<'_>) {
        let mut text = heapless::String::<124>::new();
        if write!(text, "{command};").is_err() {
            return;
        }
        let _ = self.0.extend_from_slice(&[0x81, text.len() as u8]);
        let _ = self.0.extend_from_slice(text.as_bytes());
    }
}

/// The attached radio, and what has been asked of it.
struct Receiver {
    /// A centre asked for and not yet seen in the spectrum, and when.
    pending: Option<(u32, Instant)>,
}

impl Receiver {
    /// Where the radio is, or is about to be.
    fn tuned(&self) -> Option<(u32, u32)> {
        let (centre, rate) = spectrum_feed::tuned()?;
        Some((self.pending.map_or(centre, |(wanted, _)| wanted), rate))
    }

    fn dial_hz(&self) -> Option<u32> {
        let (centre, _) = self.tuned()?;
        centre.checked_add_signed(audio::offset())
    }

    /// Tells the client if the page has changed what it is listening to.
    fn report(&mut self, session: &mut Session, out: &mut Replies) {
        /// A tuner may round what it is given.
        const NEAR_HZ: u32 = 100;
        if let (Some((wanted, since)), Some((centre, _))) = (self.pending, spectrum_feed::tuned()) {
            if centre.abs_diff(wanted) <= NEAR_HZ || since.elapsed() > SETTLE {
                self.pending = None;
            } else {
                return;
            }
        }
        if let Some(hz) = self.dial_hz() {
            if hz.abs_diff(session.dial_hz()) > NEAR_HZ {
                session.moved(hz, out);
            }
        }
        if demodulator(session.mode()) != audio::mode() {
            session.mode_changed(modulation(audio::mode()), out);
        }
    }
}

impl tci::Radio for Receiver {
    fn tune(&mut self, dial_hz: u32, mode: Modulation) -> bool {
        let Some((centre, offset)) =
            tci::place(dial_hz, mode, self.tuned(), crate::http::tuner_covers)
        else {
            defmt::warn!("tci: {=u32} Hz is outside the attached radio's range", dial_hz);
            return false;
        };
        if self.tuned().map(|(centre, _)| centre) != Some(centre) {
            spectrum_feed::request_tune(centre);
            self.pending = Some((centre, Instant::now()));
        }
        // Only what differs: either rebuilds the filters, which is heard.
        if audio::offset() != offset {
            audio::set_offset(offset);
        }
        if audio::mode() != demodulator(mode) {
            audio::set_mode(demodulator(mode));
        }
        defmt::info!("tci: dial {=u32} Hz, radio at {=u32}, {=str}", dial_hz, centre, mode.name());
        true
    }
}

/// The demodulator for a client's mode. The sidebands are the wide ones even
/// when it says plain "usb", as most do for digital modes too.
fn demodulator(mode: Modulation) -> Mode {
    match mode {
        Modulation::Usb | Modulation::Digu => Mode::Digu,
        Modulation::Lsb | Modulation::Digl => Mode::Digl,
        Modulation::Cw => Mode::Cw,
        Modulation::Am => Mode::Am,
        Modulation::Nfm => Mode::Nfm,
        Modulation::Wfm => Mode::Wfm,
    }
}

fn modulation(mode: Mode) -> Modulation {
    match mode {
        Mode::Usb => Modulation::Usb,
        Mode::Lsb => Modulation::Lsb,
        Mode::Digu => Modulation::Digu,
        Mode::Digl => Modulation::Digl,
        Mode::Cw => Modulation::Cw,
        Mode::Am => Modulation::Am,
        Mode::Nfm => Modulation::Nfm,
        Mode::Wfm => Modulation::Wfm,
    }
}

/// Audio on its way to the client.
struct Stream {
    resampler: Resampler,
    level: Level,
    /// The frame being gathered. Sent whole: an answer to a command goes out
    /// between frames, and in the middle of one it would be taken for audio.
    frame: heapless::Vec<f32, AUDIO_SAMPLES>,
}

impl Stream {
    fn new() -> Self {
        Self {
            resampler: Resampler::new(tci::AUDIO_RATE_HZ),
            level: Level::new(),
            frame: heapless::Vec::new(),
        }
    }

    /// Forgets what came before, for a client that starts again.
    fn restart(&mut self) {
        self.level = Level::new();
        self.frame.clear();
    }

    /// Sends what the tap holds.
    async fn send(&mut self, socket: &mut TcpSocket<'_>, channels: usize) -> Result<(), Error> {
        while self.gather() {
            let len = HEADER_LEN + AUDIO_SAMPLES * channels * 4;
            socket.write_all(&[0x82, 126, (len >> 8) as u8, len as u8]).await?;
            socket.write_all(&tci::audio_header(channels)).await?;
            for piece in self.frame.chunks(PIECE) {
                let mut out = [0u8; PIECE * 8];
                let n = encode(piece, channels, &mut out);
                socket.write_all(&out[..n]).await?;
            }
            self.frame.clear();
        }
        let lost = audio::tap_lost();
        if lost > 0 {
            defmt::warn!("tci: {=u32} samples lost, the client is not keeping up", lost);
        }
        Ok(())
    }

    /// Moves samples from the tap into the frame. True when it is full.
    #[inline(never)]
    #[unsafe(link_section = ".xip.services")]
    fn gather(&mut self) -> bool {
        // No more than the frame has room for, since resampling only ever
        // gives fewer, and a sample at a time at worst.
        while !self.frame.is_full() {
            let mut samples = [0.0f32; PIECE];
            let n = PIECE.min(AUDIO_SAMPLES - self.frame.len());
            let samples = &mut samples[..n];
            let Some(rate) = audio::tap_read(samples) else {
                return false;
            };
            if self.resampler.rate_hz() != rate {
                defmt::info!("tci: audio from {=u32} Hz", rate);
                self.resampler = Resampler::new(rate);
            }
            self.level.apply(samples);
            for &sample in samples.iter() {
                if let Some(sample) = self.resampler.push(sample) {
                    let _ = self.frame.push(sample);
                }
            }
        }
        true
    }
}

#[inline(never)]
#[unsafe(link_section = ".xip.services")]
fn encode(samples: &[f32], channels: usize, out: &mut [u8; PIECE * 8]) -> usize {
    let mut n = 0;
    for sample in samples {
        for _ in 0..channels {
            out[n..n + 4].copy_from_slice(&sample.to_le_bytes());
            n += 4;
        }
    }
    n
}
