//! ADS-B reception on the sample stream.
//!
//! Runs only while enabled, because unlike the spectrum it cannot be
//! rate-limited: a frame lasts 120 microseconds, so skipping buffers means
//! missing aircraft rather than merely updating slowly.
//!
//! # Frames straddle buffers
//!
//! A buffer holds under a millisecond and a frame is 120 microseconds, so
//! messages routinely begin near the end of one buffer and finish in the next.
//! The scan reports how many trailing samples could still hold the start of a
//! frame, and those are carried into the next buffer rather than discarded --
//! without that, a predictable fraction of every aircraft's messages would be
//! lost, which looks like poor sensitivity.

use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

use adsb::demod::{frame_samples, power_buffer, Demodulator};
use adsb::Tracker;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::mutex::Mutex;

/// Where ADS-B lives.
pub const FREQUENCY_HZ: u32 = 1_090_000_000;

/// Samples carried between buffers, sized for the longest frame.
const CARRY: usize = 320;

/// Power samples per buffer, plus the carry-over.
const WINDOW: usize = imxrt_usbh::SLOT_LEN / 2 + CARRY;

pub static TRACKER: Mutex<CriticalSectionRawMutex, Tracker> = Mutex::new(Tracker::new());

static ENABLED: AtomicBool = AtomicBool::new(false);
static ACCEPTED: AtomicU32 = AtomicU32::new(0);
static REJECTED: AtomicU32 = AtomicU32::new(0);

pub fn set_enabled(on: bool) {
    ENABLED.store(on, Ordering::Release);
}

pub fn is_enabled() -> bool {
    ENABLED.load(Ordering::Acquire)
}

pub fn counters() -> (u32, u32) {
    (
        ACCEPTED.load(Ordering::Relaxed),
        REJECTED.load(Ordering::Relaxed),
    )
}

/// Per-session decoder state, owned by the sample loop.
pub struct Receiver {
    demod: Demodulator,
    power: [u32; WINDOW],
    carried: usize,
    span: usize,
}

impl Receiver {
    pub fn new(sample_rate_hz: u32) -> Self {
        Self {
            demod: Demodulator::new(sample_rate_hz),
            power: [0; WINDOW],
            carried: 0,
            span: frame_samples(sample_rate_hz as f32 / 1_000_000.0),
        }
    }

    /// Scans one buffer of interleaved 8-bit I/Q.
    pub async fn process(&mut self, iq: &[u8], now_ms: u64) {
        // The tail of the previous buffer sits at the front, so a frame that
        // began there is still complete here.
        let carried = self.carried;
        let produced = {
            let room = WINDOW - carried;
            let mut scratch = [0u32; imxrt_usbh::SLOT_LEN / 2];
            let n = power_buffer(iq, &mut scratch).min(room);
            self.power[carried..carried + n].copy_from_slice(&scratch[..n]);
            n
        };
        let filled = carried + produced;

        let mut frames: [[u8; 14]; 8] = [[0; 14]; 8];
        let mut found = 0usize;
        let tail = self.demod.scan(&self.power[..filled], |frame| {
            if found < frames.len() {
                frames[found] = *frame;
                found += 1;
            }
        });

        if found > 0 {
            let mut tracker = TRACKER.lock().await;
            for frame in frames.iter().take(found) {
                if tracker.ingest(frame, now_ms).is_some() {
                    ACCEPTED.fetch_add(1, Ordering::Relaxed);
                }
            }
        }

        // Carry the trailing samples that could hold the start of a frame.
        let keep = tail.min(self.span.min(CARRY));
        let from = filled.saturating_sub(keep);
        self.power.copy_within(from..filled, 0);
        self.carried = filled - from;
    }
}

/// Removes aircraft that have gone quiet.
pub async fn expire(now_ms: u64) {
    TRACKER.lock().await.expire(now_ms);
}

/// Renders the aircraft as JSON.
///
/// Written by hand rather than with a serialiser: the shape is fixed, the
/// board has no allocator, and a dependency would cost more than the forty
/// lines it saves.
pub async fn to_json(out: &mut heapless::String<4096>) {
    use core::fmt::Write;

    let tracker = TRACKER.lock().await;
    let (accepted, rejected) = counters();
    let _ = write!(
        out,
        r#"{{"accepted":{accepted},"rejected":{rejected},"count":{},"aircraft":["#,
        tracker.count()
    );

    for (i, a) in tracker.iter().enumerate() {
        if i > 0 {
            let _ = out.push(',');
        }
        let _ = write!(out, r#"{{"icao":"{:06X}""#, a.icao);
        if a.has_callsign {
            let name = core::str::from_utf8(&a.callsign).unwrap_or("").trim_end();
            let _ = write!(out, r#","callsign":"{name}""#);
        }
        if let Some(v) = a.altitude_ft {
            let _ = write!(out, r#","altitude":{v}"#);
        }
        if let (Some(lat), Some(lon)) = (a.latitude, a.longitude) {
            // Five decimals is about a metre, which is far finer than ADS-B
            // reports and keeps the document small.
            let _ = write!(out, r#","lat":{lat:.5},"lon":{lon:.5}"#);
        }
        if let Some(v) = a.ground_speed_kt {
            let _ = write!(out, r#","speed":{:.0}"#, v);
        }
        if let Some(v) = a.heading_deg {
            let _ = write!(out, r#","heading":{:.0}"#, v);
        }
        if let Some(v) = a.vertical_rate_fpm {
            let _ = write!(out, r#","vrate":{v}"#);
        }
        let _ = write!(out, r#","messages":{},"seen":{}}}"#, a.messages, a.last_seen_ms);
    }
    let _ = out.push_str("]}");
}
