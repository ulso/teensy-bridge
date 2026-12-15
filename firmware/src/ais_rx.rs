//! AIS reception on the sample stream.
//!
//! Ships share two 25 kHz channels either side of 162.0 MHz, so tuning
//! between them puts both inside the window and each is recovered by mixing
//! it down to baseband separately. Both must be watched: a vessel alternates
//! between them, and listening to one halves the report rate for no saving
//! worth having.
//!
//! # Why the sample rate matters here
//!
//! At 2.4 Msps a 9600-baud symbol is exactly 250 samples, so decimating by 25
//! gives 96 kHz and a clean ten samples per symbol. At 2.048 Msps it would be
//! 213.33, and the fractional part would have to be resampled away. The
//! receiver therefore asks for 2.4 Msps, as ADS-B does.

use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

use ais::demod::{BitSync, Framer};
use ais::frame::MAX_PAYLOAD_BYTES;
use ais::Tracker;
use demod::{from_iq, FirDecimator, Fm, Nco};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::mutex::Mutex;

/// The sample rate asked of the radio when AIS is switched on.
///
/// AIS occupies about 75 kHz -- two 25 kHz channels 50 kHz apart -- so the
/// 2.4 Msps this used to request was thirty times more spectrum than the
/// decoder looks at, and every one of those samples still cost an oscillator
/// step, a complex multiply and a ring-buffer write, per channel. That is what
/// starved the executor: the watchdog's stall record pointed straight at
/// `FirDecimator::push`.
///
/// Splitting the decimation into two stages was the obvious-looking fix and
/// would have made it worse. The 48-tap dot product already runs only on
/// output samples, 96,000 a second rather than 2.4 million, so a second stage
/// adds pushes and taps without removing any. The cost is per *input* sample,
/// and the only way to cut it is to take fewer of them.
///
/// 288 kHz is a multiple of the channel rate, so the symbol period stays a
/// whole number of samples, and it is inside the radio's lower rate range.
pub const SAMPLE_RATE_HZ: u32 = 288_000;

/// Rate the demodulator runs at, whatever the radio delivers.
///
/// Ten samples per 9600-baud symbol. Everything downstream -- the
/// discriminator, the bit clock, the framing -- is built for this rate, so a
/// different front end changes only how far the input is decimated to reach
/// it. From an RTL-SDR's 288 kHz that is a factor of 3; from a FUNcube's
/// 192 kHz it is 2.
pub const CHANNEL_RATE_TARGET_HZ: u32 = 96_000;

/// Channel offsets from [`FREQUENCY_HZ`]: AIS 1 at 161.975, AIS 2 at 162.025.
const CHANNEL_OFFSETS_HZ: [f32; 2] = [-25_000.0, 25_000.0];

/// Derived, so the two cannot drift apart.
const DECIMATION: usize = (SAMPLE_RATE_HZ / CHANNEL_RATE_TARGET_HZ) as usize;
const CHANNEL_RATE_HZ: u32 = SAMPLE_RATE_HZ / DECIMATION as u32;

/// Whether a sample rate reaches the channel rate by whole-number decimation.
///
/// A fractional factor would need resampling, and a symbol period that is not
/// a whole number of samples defeats the bit clock -- so an unusable rate is
/// refused rather than approximated.
pub const fn decimation_for(sample_rate_hz: u32) -> Option<usize> {
    if sample_rate_hz % CHANNEL_RATE_TARGET_HZ == 0 {
        Some((sample_rate_hz / CHANNEL_RATE_TARGET_HZ) as usize)
    } else {
        None
    }
}

/// Taps in the channel filter.
///
/// The neighbouring channel is 50 kHz away and the wanted signal is about
/// 14 kHz wide, so the filter has a long way to fall in a short distance.
const TAPS: usize = 48;

/// Vessels are held for ten minutes: a ship at anchor reports every three,
/// and dropping it between reports would make the list flicker.
pub const EXPIRY_MS: u64 = 600_000;

pub static TRACKER: Mutex<CriticalSectionRawMutex, Tracker> = Mutex::new(Tracker::new());

static ENABLED: AtomicBool = AtomicBool::new(false);
static FRAMES: AtomicU32 = AtomicU32::new(0);
/// HDLC flags and flag-delimited runs seen, per channel summed. Zero frames
/// with zero flags means nothing is being heard; zero frames with many flags
/// means it is being heard and decoded wrongly.
static FLAGS: AtomicU32 = AtomicU32::new(0);
static CANDIDATES: AtomicU32 = AtomicU32::new(0);
/// Strongest channel magnitude seen since the last report, scaled by 1000.
/// The counterpart of the ADS-B power reading: it distinguishes a dead
/// antenna from a live one with nothing on it.
static PEAK_LEVEL: AtomicU32 = AtomicU32::new(0);
/// Frames that framed correctly but failed their check sequence. The number
/// that separates "hearing nothing" from "hearing noise".
static REJECTED: AtomicU32 = AtomicU32::new(0);

pub fn set_enabled(on: bool) {
    if on {
        // ADS-B costs about two thirds of a core on its own and this costs a
        // large fraction of the rest, so the two together do not fit. Running
        // both starves the executor: the sample loop never finishes a buffer
        // before the next arrives, the USB device task stops being serviced,
        // and the board goes silent -- which is not a hang that any timeout
        // rescues, because nothing is stuck, everything is merely too slow.
        //
        // Enforced here rather than in the page. A browser that sends the
        // wrong pair, or two browsers disagreeing, must not be able to wedge
        // the board.
        if crate::adsb_rx::is_enabled() {
            defmt::info!("ais: switching ADS-B off, they do not fit together");
            crate::adsb_rx::set_enabled(false);
        }
        // Another frequency and another rate: FT8 could hear nothing.
        if crate::ft8_rx::is_enabled() {
            defmt::info!("ais: switching FT8 off");
            crate::ft8_rx::set_enabled(false, 0);
        }
    }
    ENABLED.store(on, Ordering::Release);
}

pub fn is_enabled() -> bool {
    ENABLED.load(Ordering::Acquire)
}

pub fn counters() -> (u32, u32) {
    (
        FRAMES.load(Ordering::Relaxed),
        REJECTED.load(Ordering::Relaxed),
    )
}

/// Flags seen, frame candidates, and peak channel level (x1000).
pub fn diagnostics() -> (u32, u32, u32) {
    (
        FLAGS.load(Ordering::Relaxed),
        CANDIDATES.load(Ordering::Relaxed),
        PEAK_LEVEL.swap(0, Ordering::Relaxed),
    )
}

/// One AIS channel: mix to baseband, filter, discriminate, recover bits.
struct Channel {
    nco: Nco,
    filter: FirDecimator<TAPS>,
    discriminator: Fm,
    sync: BitSync,
    framer: Framer,
}

impl Channel {
    /// Replaces every field for a new rate, without building a `Channel`.
    ///
    /// Field by field deliberately: `*self = Channel::new(..)` would put a
    /// second 5,752-byte channel on the stack while the assignment ran, which
    /// is the cost this exists to avoid.
    fn reconfigure(&mut self, offset_hz: f32, sample_rate_hz: u32, decimation: usize) {
        self.nco = Nco::new();
        self.nco.set_frequency(-offset_hz, sample_rate_hz as f32);
        self.filter = FirDecimator::new(decimation, 12_000.0 / sample_rate_hz as f32);
        self.discriminator = Fm::new(2_400.0, CHANNEL_RATE_HZ as f32);
        self.sync = BitSync::new(CHANNEL_RATE_HZ);
        self.framer = Framer::new();
    }

    fn new(offset_hz: f32) -> Self {
        let mut nco = Nco::new();
        // Mixing *down* by the channel's offset, so the oscillator runs at
        // the negative of it.
        nco.set_frequency(-offset_hz, SAMPLE_RATE_HZ as f32);
        Self {
            nco,
            // Cutoff is a fraction of the input rate. Half the channel
            // spacing would let the neighbour through at its own edge, so
            // this sits inside it.
            filter: FirDecimator::new(DECIMATION, 12_000.0 / SAMPLE_RATE_HZ as f32),
            // AIS uses about 2.4 kHz deviation, but the discriminator's
            // scaling only sets the amplitude the slicer sees, and the
            // slicer is relative to its own mean.
            discriminator: Fm::new(2_400.0, CHANNEL_RATE_HZ as f32),
            sync: BitSync::new(CHANNEL_RATE_HZ),
            framer: Framer::new(),
        }
    }
}

pub struct Receiver {
    channels: [Channel; 2],
}

impl Receiver {
    pub fn new() -> Self {
        Self {
            channels: [
                Channel::new(CHANNEL_OFFSETS_HZ[0]),
                Channel::new(CHANNEL_OFFSETS_HZ[1]),
            ],
        }
    }

    /// Rebuilds in place for a new sample rate.
    ///
    /// Only 2.4 Msps gives a whole number of samples per symbol, so anything
    /// else is refused rather than decoded badly -- a receiver that silently
    /// produces nothing is harder to diagnose than one that says why.
    ///
    /// In place, and not by assigning a freshly built one, because a
    /// `Receiver` is 11,504 bytes: returning one by value puts two or three
    /// copies of it on the stack at once for the duration of the assignment.
    /// This is what enabling ADS-B used to do -- it changes the rate, which
    /// rebuilt this -- and it took the stack from 37% to 98% and then over the
    /// end of DTCM, hard-faulting at `far=0x1ffffb70`. Each field is replaced
    /// separately so the largest temporary is one field, not one receiver.
    pub fn reconfigure(&mut self, sample_rate_hz: u32) {
        let Some(decimation) = decimation_for(sample_rate_hz) else {
            defmt::warn!(
                "ais: {=u32} Hz does not divide to {=u32}; the symbol period \
                 would be fractional and the bit clock cannot lock",
                sample_rate_hz,
                CHANNEL_RATE_TARGET_HZ
            );
            for (channel, offset_hz) in self.channels.iter_mut().zip(CHANNEL_OFFSETS_HZ) {
                channel.reconfigure(offset_hz, SAMPLE_RATE_HZ, DECIMATION);
            }
            return;
        };
        for (channel, offset_hz) in self.channels.iter_mut().zip(CHANNEL_OFFSETS_HZ) {
            channel.reconfigure(offset_hz, sample_rate_hz, decimation);
        }
        defmt::info!(
            "ais: {=u32} Hz decimated by {=usize} to {=u32} Hz",
            sample_rate_hz,
            decimation,
            CHANNEL_RATE_TARGET_HZ
        );
    }

    /// Builds a receiver for whatever rate the attached radio delivers.
    pub fn at_rate(sample_rate_hz: u32) -> Self {
        let Some(decimation) = decimation_for(sample_rate_hz) else {
            defmt::warn!(
                "ais: {=u32} Hz does not divide to {=u32}; the symbol period \
                 would be fractional and the bit clock cannot lock",
                sample_rate_hz,
                CHANNEL_RATE_TARGET_HZ
            );
            return Self::new();
        };
        let mut receiver = Self::new();
        for (channel, offset_hz) in receiver.channels.iter_mut().zip(CHANNEL_OFFSETS_HZ) {
            channel.nco.set_frequency(-offset_hz, sample_rate_hz as f32);
            // Twelve kilohertz of passband: an AIS channel is 25 kHz wide and
            // the filter is symmetric about the channel centre.
            channel.filter =
                FirDecimator::new(decimation, 12_000.0 / sample_rate_hz as f32);
        }
        defmt::info!(
            "ais: {=u32} Hz decimated by {=usize} to {=u32} Hz",
            sample_rate_hz,
            decimation,
            CHANNEL_RATE_TARGET_HZ
        );
        receiver
    }

    /// Feeds one buffer of interleaved unsigned 8-bit IQ.
    pub async fn process(&mut self, iq: &[u8], now_ms: u64) {
        self.process_with(iq, 2, |p| from_iq(p[0], p[1]), now_ms).await
    }

    /// Feeds 16-bit signed IQ, as a FUNcube sends it.
    pub async fn process_iq16(&mut self, iq: &[u8], now_ms: u64) {
        self.process_with(
            iq,
            4,
            |p| {
                demod::from_iq16(
                    i16::from_le_bytes([p[0], p[1]]),
                    i16::from_le_bytes([p[2], p[3]]),
                )
            },
            now_ms,
        )
        .await
    }

    async fn process_with(
        &mut self,
        iq: &[u8],
        stride: usize,
        decode: impl Fn(&[u8]) -> demod::C32,
        now_ms: u64,
    ) {
        let mut body = [0u8; MAX_PAYLOAD_BYTES];
        let mut found: Option<usize> = None;

        for pair in iq.chunks_exact(stride) {
            let sample = decode(pair);
            for channel in self.channels.iter_mut() {
                let mixed = sample.mul(channel.nco.next());
                let Some(low) = channel.filter.push(mixed) else {
                    continue;
                };
                // Magnitude before discrimination: the discriminator's output
                // says nothing about whether there was a carrier to discriminate.
                let magnitude = low.re * low.re + low.im * low.im;
                let scaled = (magnitude * 1000.0) as u32;
                PEAK_LEVEL.fetch_max(scaled, Ordering::Relaxed);

                let Some(level) = channel.sync.push(channel.discriminator.demodulate(low)) else {
                    continue;
                };
                if let Some(n) = channel.framer.push(level, &mut body) {
                    found = Some(n);
                }
            }
            // Locking is awaited, so it cannot happen inside the sample loop
            // without holding the lock across it. One frame per buffer is
            // enough: a slot is 26.7 ms and a buffer under one.
            if found.is_some() {
                break;
            }
        }

        let flags = self.channels.iter().map(|c| c.framer.stats.flags).sum();
        let candidates = self.channels.iter().map(|c| c.framer.stats.candidates).sum();
        FLAGS.store(flags, Ordering::Relaxed);
        CANDIDATES.store(candidates, Ordering::Relaxed);

        let Some(n) = found else { return };
        FRAMES.fetch_add(1, Ordering::Relaxed);
        let mut tracker = TRACKER.lock().await;
        if tracker.ingest(&body[..n], now_ms).is_none() {
            REJECTED.fetch_add(1, Ordering::Relaxed);
        }
    }
}

impl Default for Receiver {
    fn default() -> Self {
        Self::new()
    }
}

pub async fn expire(now_ms: u64) {
    TRACKER.lock().await.expire(now_ms, EXPIRY_MS);
}

/// Serialises the vessel list.
///
/// Shares `write_fixed5` with the ADS-B endpoint: `{:.5}` pulls in the whole
/// float formatting machinery, which costs several kilobytes of instruction
/// memory this firmware does not have.
pub async fn to_json(out: &mut heapless::String<4096>) {
    use core::fmt::Write;

    let tracker = TRACKER.lock().await;
    let (frames, rejected) = counters();
    let (flags, candidates, peak) = diagnostics();
    let _ = write!(
        out,
        r#"{{"frames":{frames},"rejected":{rejected},"flags":{},"candidates":{},"peak":{},"count":{},"ships":["#,
        flags,
        candidates,
        peak,
        tracker.len()
    );

    for (i, ship) in tracker.iter().enumerate() {
        if i > 0 {
            let _ = out.push(',');
        }
        let _ = write!(out, r#"{{"mmsi":{}"#, ship.mmsi);
        if ship.has_name {
            let name = core::str::from_utf8(&ship.name).unwrap_or("").trim_end();
            let _ = write!(out, r#","name":"{name}""#);
            let call = core::str::from_utf8(&ship.callsign).unwrap_or("").trim_end();
            if !call.is_empty() {
                let _ = write!(out, r#","callsign":"{call}""#);
            }
        }
        if let (Some(lat), Some(lon)) = (ship.latitude, ship.longitude) {
            let _ = out.push_str(r#","lat":"#);
            crate::json::write_fixed5(out, lat);
            let _ = out.push_str(r#","lon":"#);
            crate::json::write_fixed5(out, lon);
        }
        if let Some(v) = ship.speed_kt {
            // Tenths of a knot, without dragging in float formatting.
            let tenths = (v * 10.0) as i32;
            let _ = write!(out, r#","speed":{}.{}"#, tenths / 10, tenths % 10);
        }
        if let Some(v) = ship.course_deg {
            let _ = write!(out, r#","course":{}"#, v as i32);
        }
        if let Some(v) = ship.heading_deg {
            let _ = write!(out, r#","heading":{v}"#);
        }
        let _ = write!(
            out,
            r#","classB":{},"messages":{}}}"#,
            ship.class_b, ship.messages
        );
    }
    let _ = out.push_str("]}");
}
