//! The server side of TCI, Expert Electronics' Transceiver Control Interface,
//! for a radio that only receives.
//!
//! TCI is a WebSocket carrying both halves of what a digital-mode program
//! wants from a radio: short text commands (`vfo:0,0,14074000;`) and audio in
//! binary frames. One connection therefore replaces a serial port and a sound
//! card, which on a Mac would otherwise mean a virtual audio device.
//!
//! This crate is the protocol and nothing else: no sockets and no radio, so
//! it can be tested on the host. What it does is chosen from how existing
//! clients behave, JTDX above all. That one waits for an echo of everything it
//! sets, compares it with what it asked for, and gives up on the radio if the
//! two differ -- so a refusal is said by answering with what still holds.

#![cfg_attr(not(test), no_std)]

use core::fmt::{self, Write};

/// The rate every client assumes. JTDX does not look at the header's.
pub const AUDIO_RATE_HZ: u32 = 48_000;
/// Samples per channel in one audio frame.
pub const AUDIO_SAMPLES: usize = 480;
/// Length of the header before the audio.
pub const HEADER_LEN: usize = 64;

/// Digital modes put signals above the 2.7 kHz speech needs.
const SIDEBAND_HZ: i64 = 4_000;
/// How far from the radio's own centre a channel is kept: what the receiver
/// leaks there is a carrier in the middle of the audio.
const CENTRE_GUARD_HZ: i64 = 1_500;
/// Where the dial is put, from the centre, when the radio has to move.
const DIAL_OFFSET_HZ: i64 = 20_000;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Modulation {
    Usb,
    Lsb,
    Digu,
    Digl,
    Cw,
    Am,
    Nfm,
    Wfm,
}

impl Modulation {
    const ALL: [(Modulation, &'static str); 8] = [
        (Modulation::Usb, "usb"),
        (Modulation::Lsb, "lsb"),
        (Modulation::Digu, "digu"),
        (Modulation::Digl, "digl"),
        (Modulation::Cw, "cw"),
        (Modulation::Am, "am"),
        (Modulation::Nfm, "nfm"),
        (Modulation::Wfm, "wfm"),
    ];

    #[inline(never)]
    #[cfg_attr(feature = "xip", unsafe(link_section = ".xip.tci"))]
    pub fn from_name(name: &str) -> Option<Self> {
        Self::ALL.iter().find(|(_, n)| n.eq_ignore_ascii_case(name)).map(|&(m, _)| m)
    }

    #[inline(never)]
    #[cfg_attr(feature = "xip", unsafe(link_section = ".xip.tci"))]
    pub fn name(self) -> &'static str {
        Self::ALL.iter().find(|&&(m, _)| m == self).map_or("usb", |&(_, n)| n)
    }

    /// The channel around the dial, in hertz.
    fn span(self) -> (i64, i64) {
        match self {
            Modulation::Usb | Modulation::Digu => (0, SIDEBAND_HZ),
            Modulation::Lsb | Modulation::Digl => (-SIDEBAND_HZ, 0),
            Modulation::Cw => (-1_000, 1_000),
            Modulation::Am | Modulation::Nfm => (-6_500, 6_500),
            Modulation::Wfm => (-90_000, 90_000),
        }
    }
}

/// Where to put the radio's centre for a dial frequency, and how far from it
/// the dial then is.
///
/// The centre is left alone when the channel already fits, so that whatever
/// else is being decoded from the same samples goes on. `tuned` is the present
/// centre and sample rate.
#[inline(never)]
#[cfg_attr(feature = "xip", unsafe(link_section = ".xip.tci"))]
pub fn place(
    dial_hz: u32,
    mode: Modulation,
    tuned: Option<(u32, u32)>,
    covers: impl Fn(u32) -> bool,
) -> Option<(u32, i32)> {
    if !covers(dial_hz) {
        return None;
    }
    // As wide as the radio's whole span, and FM does not mind the leakage.
    if mode == Modulation::Wfm {
        return Some((dial_hz, 0));
    }
    let (low, high) = mode.span();
    if let Some((centre, rate)) = tuned {
        let offset = dial_hz as i64 - centre as i64;
        // The inner four fifths, before the radio's own filtering rolls off.
        let edge = rate as i64 * 2 / 5;
        let inside = offset + low >= -edge && offset + high <= edge;
        let clear = offset + low >= CENTRE_GUARD_HZ || offset + high <= -CENTRE_GUARD_HZ;
        if inside && clear {
            return Some((centre, offset as i32));
        }
    }
    // Below the dial, unless that is off the end of what the radio reaches.
    [DIAL_OFFSET_HZ, -DIAL_OFFSET_HZ].into_iter().find_map(|offset| {
        let centre = u32::try_from(dial_hz as i64 - offset).ok()?;
        covers(centre).then_some((centre, offset as i32))
    })
}

/// What a client can ask of the radio.
pub trait Radio {
    /// Tunes so that `dial_hz` is heard in `mode`. False if out of reach.
    fn tune(&mut self, dial_hz: u32, mode: Modulation) -> bool;
}

/// Where answers go, one command at a time and without the semicolon.
pub trait Replies {
    fn say(&mut self, command: fmt::Arguments<'_>);
}

/// One client's view of the radio.
pub struct Session {
    dial_hz: u32,
    /// The transmit frequency: remembered and repeated, since a client may
    /// set one before it has understood that there is no transmitter.
    transmit_hz: u32,
    split: bool,
    mode: Modulation,
    audio: bool,
    channels: u8,
}

impl Session {
    pub fn new(dial_hz: u32, mode: Modulation) -> Self {
        Self { dial_hz, transmit_hz: dial_hz, split: false, mode, audio: false, channels: 2 }
    }

    pub fn dial_hz(&self) -> u32 {
        self.dial_hz
    }

    pub fn mode(&self) -> Modulation {
        self.mode
    }

    /// Whether the client has asked for audio.
    pub fn wants_audio(&self) -> bool {
        self.audio
    }

    pub fn channels(&self) -> usize {
        self.channels as usize
    }

    /// What a client is told on connecting.
    ///
    /// `start` before `ready`: without it JTDX takes the radio for switched
    /// off and refuses it.
    #[inline(never)]
    #[cfg_attr(feature = "xip", unsafe(link_section = ".xip.tci"))]
    pub fn greet(&self, device: &str, limits: (u32, u32), rate_hz: u32, out: &mut impl Replies) {
        let half = rate_hz / 2;
        out.say(format_args!("protocol:ExpertSDR3,2.0"));
        out.say(format_args!("device:{device}"));
        out.say(format_args!("receive_only:true"));
        out.say(format_args!("trx_count:1"));
        out.say(format_args!("channels_count:2"));
        out.say(format_args!("vfo_limits:{},{}", limits.0, limits.1));
        out.say(format_args!("if_limits:-{half},{half}"));
        out.say(format_args!("modulations_list:{}", Names));
        self.say_vfo(0, out);
        self.say_vfo(1, out);
        self.say_mode(out);
        out.say(format_args!("rx_enable:0,true"));
        out.say(format_args!("tx_enable:0,false"));
        self.say_split(out);
        out.say(format_args!("trx:0,false"));
        out.say(format_args!("tune:0,false"));
        self.say_format(out);
        out.say(format_args!("start"));
        out.say(format_args!("ready"));
    }

    /// Tells the client that something else has moved the dial.
    pub fn moved(&mut self, dial_hz: u32, out: &mut impl Replies) {
        self.dial_hz = dial_hz;
        self.say_vfo(0, out);
    }

    /// Tells the client that something else has changed the mode.
    pub fn mode_changed(&mut self, mode: Modulation, out: &mut impl Replies) {
        self.mode = mode;
        self.say_mode(out);
    }

    /// Acts on one text frame, which may hold several commands.
    pub fn handle(&mut self, text: &str, radio: &mut impl Radio, out: &mut impl Replies) {
        for command in text.split(';') {
            let command = command.trim();
            if !command.is_empty() {
                self.command(command, radio, out);
            }
        }
    }

    #[inline(never)]
    #[cfg_attr(feature = "xip", unsafe(link_section = ".xip.tci"))]
    fn command(&mut self, command: &str, radio: &mut impl Radio, out: &mut impl Replies) {
        let (name, rest) = command.split_once(':').unwrap_or((command, ""));
        let name = name.trim();
        let mut args = rest.split(',').map(str::trim);
        let first = args.next().unwrap_or("");
        let second = args.next().unwrap_or("");
        let third = args.next().unwrap_or("");
        let is = |n: &str| name.eq_ignore_ascii_case(n);

        // There is one receiver. A command for another gets no answer, which
        // is what the protocol does with anything it cannot carry out.
        if is("vfo") && first == "0" {
            let channel = if second == "1" { 1 } else { 0 };
            // A frequency may come with decimals; whole hertz is all there is.
            if let Some(hz) = third.split('.').next().and_then(|v| v.parse::<u32>().ok()) {
                if channel == 1 {
                    self.transmit_hz = hz;
                } else if radio.tune(hz, self.mode) {
                    self.dial_hz = hz;
                }
            }
            self.say_vfo(channel, out);
        } else if is("modulation") && first == "0" {
            if let Some(mode) = Modulation::from_name(second) {
                // Tuned again, for the channel lies differently round the dial.
                if radio.tune(self.dial_hz, mode) {
                    self.mode = mode;
                }
                // In the client's own spelling, since it may compare.
                if self.mode == mode {
                    out.say(format_args!("modulation:0,{second}"));
                    return;
                }
            }
            self.say_mode(out);
        } else if is("audio_start") && matches!(first, "0" | "") {
            self.audio = true;
            out.say(format_args!("audio_start:0"));
        } else if is("audio_stop") && matches!(first, "0" | "") {
            self.audio = false;
            out.say(format_args!("audio_stop:0"));
        } else if is("audio_stream_channels") {
            if let Ok(n @ 1..=2) = first.parse() {
                self.channels = n;
            }
            out.say(format_args!("audio_stream_channels:{}", self.channels));
        } else if is("audio_samplerate") {
            out.say(format_args!("audio_samplerate:{AUDIO_RATE_HZ}"));
        } else if is("audio_stream_sample_type") {
            out.say(format_args!("audio_stream_sample_type:float32"));
        } else if is("audio_stream_samples") {
            out.say(format_args!("audio_stream_samples:{AUDIO_SAMPLES}"));
        } else if is("split_enable") && first == "0" {
            if !second.is_empty() {
                self.split = second.eq_ignore_ascii_case("true");
            }
            self.say_split(out);
        } else if is("rx_enable") && first == "0" {
            out.say(format_args!("rx_enable:0,true"));
        } else if is("trx") && first == "0" {
            out.say(format_args!("trx:0,false"));
        } else if is("tune") && first == "0" {
            out.say(format_args!("tune:0,false"));
        } else if is("tx_enable") && first == "0" {
            out.say(format_args!("tx_enable:0,false"));
        } else if is("start") {
            out.say(format_args!("start"));
        }
    }

    #[inline(never)]
    #[cfg_attr(feature = "xip", unsafe(link_section = ".xip.tci"))]
    fn say_vfo(&self, channel: u8, out: &mut impl Replies) {
        let hz = if channel == 1 { self.transmit_hz } else { self.dial_hz };
        out.say(format_args!("vfo:0,{channel},{hz}"));
    }

    #[inline(never)]
    #[cfg_attr(feature = "xip", unsafe(link_section = ".xip.tci"))]
    fn say_mode(&self, out: &mut impl Replies) {
        out.say(format_args!("modulation:0,{}", self.mode.name()));
    }

    #[inline(never)]
    #[cfg_attr(feature = "xip", unsafe(link_section = ".xip.tci"))]
    fn say_split(&self, out: &mut impl Replies) {
        out.say(format_args!("split_enable:0,{}", self.split));
    }

    #[inline(never)]
    #[cfg_attr(feature = "xip", unsafe(link_section = ".xip.tci"))]
    fn say_format(&self, out: &mut impl Replies) {
        out.say(format_args!("audio_samplerate:{AUDIO_RATE_HZ}"));
        out.say(format_args!("audio_stream_sample_type:float32"));
        out.say(format_args!("audio_stream_channels:{}", self.channels));
        out.say(format_args!("audio_stream_samples:{AUDIO_SAMPLES}"));
    }
}

/// Every modulation, separated by commas.
struct Names;

impl fmt::Display for Names {
    #[inline(never)]
    #[cfg_attr(feature = "xip", unsafe(link_section = ".xip.tci"))]
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        for (i, (_, name)) in Modulation::ALL.iter().enumerate() {
            if i > 0 {
                f.write_char(',')?;
            }
            f.write_str(name)?;
        }
        Ok(())
    }
}

/// The header of a frame of received audio.
///
/// Sixteen little-endian words: receiver, rate, format, codec, checksum,
/// length, type, channels, and the rest reserved. The length counts every
/// value in the frame, both channels together; JTDX halves it.
#[inline(never)]
#[cfg_attr(feature = "xip", unsafe(link_section = ".xip.tci"))]
pub fn audio_header(channels: usize) -> [u8; HEADER_LEN] {
    const FLOAT32: u32 = 3;
    const RX_AUDIO: u32 = 1;
    let words = [
        0,
        AUDIO_RATE_HZ,
        FLOAT32,
        0,
        0,
        (AUDIO_SAMPLES * channels) as u32,
        RX_AUDIO,
        channels as u32,
    ];
    let mut header = [0; HEADER_LEN];
    for (to, word) in header.chunks_exact_mut(4).zip(words) {
        to.copy_from_slice(&word.to_le_bytes());
    }
    header
}

/// Brings audio down to exactly [`AUDIO_RATE_HZ`].
///
/// An RTL-SDR's rates do not divide to it: 256 kHz comes out of the audio
/// chain at 51.2 kHz. Played as if it were 48 every tone would be 6% flat and
/// every slot 6% long, and nothing would decode.
///
/// Four-point cubic interpolation. The audio sits below 4 kHz, where at these
/// rates the error is some 60 dB down.
pub struct Resampler {
    rate_hz: u32,
    step: f32,
    /// Where the next output lies, in input samples after `history[1]`.
    next: f32,
    history: [f32; 4],
}

impl Resampler {
    /// `rate_hz` must not be below [`AUDIO_RATE_HZ`]: an input sample never
    /// gives more than one output.
    pub fn new(rate_hz: u32) -> Self {
        Self {
            rate_hz,
            step: (rate_hz as f32 / AUDIO_RATE_HZ as f32).max(1.0),
            next: 1.0,
            history: [0.0; 4],
        }
    }

    pub fn rate_hz(&self) -> u32 {
        self.rate_hz
    }

    pub fn push(&mut self, sample: f32) -> Option<f32> {
        self.history.rotate_left(1);
        self.history[3] = sample;
        self.next -= 1.0;
        if self.next >= 1.0 {
            return None;
        }
        let t = self.next;
        self.next += self.step;
        let [a, b, c, d] = self.history;
        // Lagrange through the four, between the middle two.
        Some(
            -a * t * (t - 1.0) * (t - 2.0) / 6.0
                + b * (t + 1.0) * (t - 1.0) * (t - 2.0) / 2.0
                - c * (t + 1.0) * t * (t - 2.0) / 2.0
                + d * (t + 1.0) * t * (t - 1.0) / 6.0,
        )
    }
}

/// Holds the audio at a level a client can use.
///
/// Received noise on a quiet band is a few millionths of full scale, and
/// clients turn what they are sent into 16-bit integers, where that is nothing
/// at all. Brought up until the peaks reach [`Level::PEAK`]; down at once for
/// something louder, up again slowly, so that one strong station does not move
/// the noise about within a slot more than it has to.
pub struct Level {
    gain: f32,
}

impl Level {
    const PEAK: f32 = 0.25;
    const MOST: f32 = 100_000.0;
    /// What a sample adds to the gain, as a share of it: 2 dB a second.
    const RISE: f32 = 0.23 / AUDIO_RATE_HZ as f32;

    pub fn new() -> Self {
        // None yet: the first samples set it, where coming up from nothing
        // would take half a minute.
        Self { gain: 0.0 }
    }

    /// Levels a short run of samples in place.
    #[inline(never)]
    #[cfg_attr(feature = "xip", unsafe(link_section = ".xip.tci"))]
    pub fn apply(&mut self, samples: &mut [f32]) {
        if samples.is_empty() {
            return;
        }
        let peak = samples.iter().fold(0.0f32, |p, s| p.max(s.abs()));
        if self.gain == 0.0 {
            self.gain = if peak > 0.0 { (Self::PEAK / peak).min(Self::MOST) } else { Self::MOST };
        }
        let from = self.gain;
        let mut to = (from * (1.0 + Self::RISE * samples.len() as f32)).min(Self::MOST);
        if peak * to > Self::PEAK {
            to = Self::PEAK / peak;
        }
        // Slid from one to the other: a step is a click.
        let slope = (to - from) / samples.len() as f32;
        let mut gain = from;
        for s in samples {
            gain += slope;
            *s = (*s * gain).clamp(-1.0, 1.0);
        }
        self.gain = to;
    }
}

impl Default for Level {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[derive(Default)]
    struct Said(Vec<String>);
    impl Replies for Said {
        fn say(&mut self, command: fmt::Arguments<'_>) {
            self.0.push(command.to_string());
        }
    }

    /// Reaches short wave only.
    #[derive(Default)]
    struct Fake(Vec<(u32, Modulation)>);
    impl Radio for Fake {
        fn tune(&mut self, dial_hz: u32, mode: Modulation) -> bool {
            let reached = (150_000..30_000_000).contains(&dial_hz);
            if reached {
                self.0.push((dial_hz, mode));
            }
            reached
        }
    }

    fn ask(session: &mut Session, text: &str) -> Vec<String> {
        let mut said = Said::default();
        session.handle(text, &mut Fake::default(), &mut said);
        said.0
    }

    fn session() -> Session {
        Session::new(14_074_000, Modulation::Usb)
    }

    #[test]
    fn greeting_starts_before_it_is_ready() {
        let mut said = Said::default();
        session().greet("x", (150_000, 1_900_000_000), 192_000, &mut said);
        let n = said.0.len();
        assert_eq!(&said.0[n - 2..], ["start", "ready"]);
        for want in [
            "receive_only:true",
            "vfo:0,0,14074000",
            "if_limits:-96000,96000",
            "modulations_list:usb,lsb,digu,digl,cw,am,nfm,wfm",
        ] {
            assert!(said.0.iter().any(|s| s == want), "{want}");
        }
    }

    /// The sequence JTDX goes through on opening the radio.
    #[test]
    fn jtdx_gets_the_echoes_it_waits_for() {
        let mut s = session();
        assert_eq!(ask(&mut s, "audio_start:0;"), ["audio_start:0"]);
        assert!(s.wants_audio());
        assert_eq!(ask(&mut s, "rx_sensors_enable:true,500;"), [""; 0]);
        assert_eq!(ask(&mut s, "vfo:0,0,14078000;"), ["vfo:0,0,14078000"]);
        assert_eq!(ask(&mut s, "modulation:0,digu;"), ["modulation:0,digu"]);
        assert_eq!(ask(&mut s, "vfo:0,1,14078500;"), ["vfo:0,1,14078500"]);
        assert_eq!(ask(&mut s, "split_enable:0,true;"), ["split_enable:0,true"]);
        assert_eq!(s.dial_hz(), 14_078_000);
    }

    #[test]
    fn transmitting_is_refused() {
        let mut s = session();
        assert_eq!(ask(&mut s, "trx:0,true;"), ["trx:0,false"]);
        assert_eq!(ask(&mut s, "trx:0,true,tci;"), ["trx:0,false"]);
        assert_eq!(ask(&mut s, "tune:0,true;"), ["tune:0,false"]);
    }

    #[test]
    fn what_cannot_be_done_is_answered_with_what_holds() {
        let mut s = session();
        assert_eq!(ask(&mut s, "vfo:0,0,144174000;"), ["vfo:0,0,14074000"]);
        assert_eq!(ask(&mut s, "modulation:0,drm;"), ["modulation:0,usb"]);
        assert_eq!(ask(&mut s, "audio_samplerate:12000;"), ["audio_samplerate:48000"]);
        assert_eq!(
            ask(&mut s, "audio_stream_sample_type:int16;"),
            ["audio_stream_sample_type:float32"]
        );
        // A second receiver, and rubbish.
        assert_eq!(ask(&mut s, "vfo:1,0,7074000;modulation:1,usb;;:;,;x"), [""; 0]);
    }

    #[test]
    fn queries_cases_and_several_in_one_frame() {
        let mut s = session();
        assert_eq!(
            ask(&mut s, "VFO:0,0; MODULATION:0;vfo:0,0,7074000.5;Modulation:0,DIGU;"),
            ["vfo:0,0,14074000", "modulation:0,usb", "vfo:0,0,7074000", "modulation:0,DIGU"]
        );
        assert_eq!(s.mode(), Modulation::Digu);
        assert_eq!(ask(&mut s, "audio_stream_channels:1;"), ["audio_stream_channels:1"]);
        assert_eq!(ask(&mut s, "audio_stream_channels:7;"), ["audio_stream_channels:1"]);
        assert_eq!(s.channels(), 1);
    }

    #[test]
    fn header_is_laid_out_as_clients_read_it() {
        let h = audio_header(2);
        let word = |i: usize| u32::from_le_bytes(h[i..i + 4].try_into().unwrap());
        assert_eq!([word(0), word(4), word(8), word(20), word(24), word(28)], [0, 48_000, 3, 960, 1, 2]);
        assert!(h[32..].iter().all(|&b| b == 0));
    }

    #[test]
    fn centre_stays_when_the_channel_fits() {
        let all = |_| true;
        let ft8 = Some((14_054_000, 192_000));
        // JS8 beside the FT8 the board is decoding itself.
        assert_eq!(place(14_078_000, Modulation::Usb, ft8, all), Some((14_054_000, 24_000)));
        // On the leakage at the centre, and past the edge.
        assert_eq!(place(14_053_000, Modulation::Usb, ft8, all), Some((14_033_000, 20_000)));
        assert_eq!(place(14_128_000, Modulation::Usb, ft8, all), Some((14_108_000, 20_000)));
        // The lower sideband runs the other way.
        assert_eq!(place(14_053_000, Modulation::Lsb, ft8, all), Some((14_033_000, 20_000)));
        assert_eq!(place(14_052_000, Modulation::Lsb, ft8, all), Some((14_054_000, -2_000)));
        assert_eq!(place(97_300_000, Modulation::Wfm, ft8, all), Some((97_300_000, 0)));
    }

    #[test]
    fn centre_goes_above_at_the_bottom_of_the_range() {
        let reach = |hz| hz >= 150_000;
        assert_eq!(place(160_000, Modulation::Am, None, reach), Some((180_000, -20_000)));
        assert_eq!(place(100_000, Modulation::Am, None, reach), None);
    }

    /// Amplitude of `hz` in `x`, and of everything else.
    fn tone(x: &[f32], hz: f64) -> (f64, f64) {
        let w = std::f64::consts::TAU * hz / AUDIO_RATE_HZ as f64;
        let (mut c, mut s) = (0.0, 0.0);
        for (i, &v) in x.iter().enumerate() {
            c += v as f64 * (w * i as f64).cos();
            s += v as f64 * (w * i as f64).sin();
        }
        let n = x.len() as f64 / 2.0;
        let (c, s) = (c / n, s / n);
        let rest = x
            .iter()
            .enumerate()
            .map(|(i, &v)| (v as f64 - c * (w * i as f64).cos() - s * (w * i as f64).sin()).powi(2))
            .sum::<f64>();
        (c.hypot(s), (2.0 * rest / x.len() as f64).sqrt())
    }

    #[test]
    fn level_finds_weak_noise_and_survives_a_strong_station() {
        let mut level = Level::new();
        let mut run = |amplitude: f32, seconds: f32| {
            let mut last = 0.0f32;
            for _ in 0..(seconds * AUDIO_RATE_HZ as f32 / 120.0) as usize {
                let mut x: Vec<f32> =
                    (0..120).map(|i| amplitude * (i as f32 * 0.3).sin()).collect();
                level.apply(&mut x);
                last = x.iter().fold(0.0, |p, s| p.max(s.abs()));
                assert!(last <= 1.0);
            }
            last
        };
        assert!((run(1e-4, 0.01) - 0.25).abs() < 0.01);
        assert!((run(0.01, 0.01) - 0.25).abs() < 0.01);
        // 40 dB back up, at 2 dB a second.
        assert!(run(1e-4, 5.0) < 0.05);
        assert!((run(1e-4, 20.0) - 0.25).abs() < 0.01);
        assert!(run(0.0, 1.0) == 0.0);
    }

    #[test]
    fn resampling_keeps_the_pitch() {
        // The V4 at 256 kHz, the V4 at 2.048 MHz, and a FUNcube.
        for rate in [51_200u32, 48_761, 48_000] {
            for hz in [300.0, 1_500.0, 3_000.0] {
                let mut r = Resampler::new(rate);
                let out: Vec<f32> = (0..rate)
                    .filter_map(|i| {
                        r.push((std::f64::consts::TAU * hz * i as f64 / rate as f64).sin() as f32)
                    })
                    .collect();
                assert!(out.len().abs_diff(AUDIO_RATE_HZ as usize) <= 2, "{rate}: {}", out.len());
                let whole = &out[480..480 + 46_080];
                let (wanted, rest) = tone(whole, hz);
                assert!((wanted - 1.0).abs() < 0.002, "{rate} {hz}: {wanted}");
                assert!(rest < 0.002, "{rate} {hz}: {rest}");
            }
        }
    }
}
