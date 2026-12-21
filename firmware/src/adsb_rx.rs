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

/// Samples carried between buffers, sized for the longest frame.
const CARRY: usize = 320;

/// Power samples per buffer, plus the carry-over.
const WINDOW: usize = imxrt_usbh::SLOT_LEN / 2 + CARRY;

pub static TRACKER: Mutex<CriticalSectionRawMutex, Tracker> = Mutex::new(Tracker::new());

static ENABLED: AtomicBool = AtomicBool::new(false);
static ACCEPTED: AtomicU32 = AtomicU32::new(0);
/// Preambles that looked right but failed parity. Mostly noise -- and the
/// number that distinguishes "hearing nothing" from "hearing something and
/// decoding it wrongly".
static CANDIDATES: AtomicU32 = AtomicU32::new(0);
/// Strongest and typical sample power seen, for judging whether anything is
/// arriving at all. A detector that is too strict and an antenna that hears
/// nothing both produce zero frames; these tell them apart.
static PEAK_POWER: AtomicU32 = AtomicU32::new(0);
static MEAN_POWER: AtomicU32 = AtomicU32::new(0);

pub fn set_enabled(on: bool) {
    if on && crate::ais_rx::is_enabled() {
        // See the note in `ais_rx::set_enabled`: the two decoders together
        // exceed the processor and starve the executor.
        defmt::info!("adsb: switching AIS off, they do not fit together");
        crate::ais_rx::set_enabled(false);
    }
    if on && crate::ft8_rx::is_enabled() {
        // ADS-B retunes to 1090 MHz at another rate, so FT8 and FT4 would
        // only be holding their buffers for nothing.
        defmt::info!("adsb: switching FT8 off");
        crate::ft8_rx::switch_off();
    }
    if on && crate::audio::is_listening() {
        // Said out loud because the audio simply stops, and silence with no
        // explanation reads as a fault. See the note at the audio call in
        // `rtl_tcp::idle_pump` for the measurement behind it.
        defmt::info!("adsb: suspending audio, they do not fit together either");
    }
    ENABLED.store(on, Ordering::Release);
}

pub fn is_enabled() -> bool {
    ENABLED.load(Ordering::Acquire)
}

/// Strongest sample power since the last call, and a recent mean.
pub fn power_levels() -> (u32, u32) {
    (
        PEAK_POWER.swap(0, Ordering::Relaxed),
        MEAN_POWER.load(Ordering::Relaxed),
    )
}

pub fn counters() -> (u32, u32) {
    (
        ACCEPTED.load(Ordering::Relaxed),
        CANDIDATES.load(Ordering::Relaxed),
    )
}

/// The window of sample powers, in OCRAM rather than on the stack.
///
/// Nine kilobytes is far too much to build as a local. Constructing it inside
/// the sample loop overflowed the stack, and did so silently: the overflow
/// took out the fault handler's own working space, so instead of the hard
/// fault message this firmware normally prints, the board simply reset.
#[unsafe(link_section = ".uninit")]
static POWER: Ocram<WINDOW> = Ocram(core::cell::UnsafeCell::new(
    core::mem::MaybeUninit::uninit(),
));

#[repr(C, align(4))]
struct Ocram<const N: usize>(core::cell::UnsafeCell<core::mem::MaybeUninit<[u32; N]>>);

// SAFETY: a single `Receiver` exists, guarded by the claim flag below.
unsafe impl<const N: usize> Sync for Ocram<N> {}

static POWER_CLAIMED: AtomicBool = AtomicBool::new(false);

/// Per-session decoder state, owned by the sample loop.
pub struct Receiver {
    demod: Demodulator,
    power: &'static mut [u32],
    carried: usize,
    span: usize,
}

impl Receiver {
    /// # Panics
    ///
    /// If two receivers exist at once. There is one sample loop, so a second
    /// would mean a structural mistake rather than a condition to handle.
    pub fn new(sample_rate_hz: u32) -> Self {
        assert!(
            !POWER_CLAIMED.swap(true, Ordering::AcqRel),
            "adsb receiver claimed twice"
        );
        // SAFETY: exclusive by the flag above. `.uninit` is NOLOAD, so it is
        // zeroed in place rather than through a stack-sized temporary.
        let power = unsafe {
            let p = POWER.0.get() as *mut u32;
            core::ptr::write_bytes(p, 0, WINDOW);
            core::slice::from_raw_parts_mut(p, WINDOW)
        };
        Self {
            demod: Demodulator::new(sample_rate_hz),
            power,
            carried: 0,
            span: frame_samples(sample_rate_hz as f32 / 1_000_000.0),
        }
    }

    /// Scans one buffer of interleaved 8-bit I/Q.
    pub async fn process(&mut self, iq: &[u8], now_ms: u64) {
        // The tail of the previous buffer sits at the front, so a frame that
        // began there is still complete here.
        //
        // Written straight into place. An earlier version computed powers into
        // an eight-kilobyte local and copied them across, which cost a copy of
        // every sample and was half of what overflowed the stack.
        let carried = self.carried;
        let produced = power_buffer(iq, &mut self.power[carried..]);
        let filled = carried + produced;

        // Cheap survey of the buffer: the strongest sample, and the mean.
        // A real pulse stands far above the noise, so if the peak sits close
        // to the mean there is nothing to decode however permissive the
        // detector is made.
        {
            let window = &self.power[carried..filled];
            let mut peak = 0u32;
            let mut total = 0u64;
            for v in window {
                if *v > peak {
                    peak = *v;
                }
                total += *v as u64;
            }
            PEAK_POWER.fetch_max(peak, Ordering::Relaxed);
            if !window.is_empty() {
                MEAN_POWER.store((total / window.len() as u64) as u32, Ordering::Relaxed);
            }
        }

        let mut frames: [[u8; 14]; 8] = [[0; 14]; 8];
        let mut found = 0usize;
        let scan = self.demod.scan(&self.power[..filled], |frame| {
            if found < frames.len() {
                frames[found] = *frame;
                found += 1;
            }
        });
        let tail = scan.tail;
        if scan.candidates > 0 {
            CANDIDATES.fetch_add(scan.candidates, Ordering::Relaxed);
        }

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

impl Receiver {
    /// Rebuilds in place for a new sample rate, keeping the buffer it holds.
    ///
    /// In place rather than by assigning a fresh receiver: the claim on
    /// `POWER` then never has to be released and retaken, so there is no
    /// ordering to get wrong, and nothing is copied through the stack. See the
    /// note on `ais_rx::Receiver::reconfigure` for why that matters here.
    pub fn reconfigure(&mut self, sample_rate_hz: u32) {
        self.demod = Demodulator::new(sample_rate_hz);
        self.power.fill(0);
        self.carried = 0;
        self.span = frame_samples(sample_rate_hz as f32 / 1_000_000.0);
    }
}

impl Drop for Receiver {
    fn drop(&mut self) {
        POWER_CLAIMED.store(false, Ordering::Release);
    }
}

/// Removes aircraft that have gone quiet.
pub async fn expire(now_ms: u64) {
    TRACKER.lock().await.expire(now_ms);
}

/// Writes a number with five decimal places, without float formatting.
///
/// `{:.5}` pulls in the whole float-to-decimal machinery, which costs several
/// kilobytes of instruction memory -- a region this firmware has almost none
/// of left. Five decimals is about a metre, far finer than ADS-B reports.
///
/// The sign is written separately because a value between -1 and 0 has an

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
        r#"{{"accepted":{accepted},"candidates":{rejected},"count":{},"aircraft":["#,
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
            let _ = out.push_str(r#","lat":"#);
            crate::json::write_fixed5(out, lat);
            let _ = out.push_str(r#","lon":"#);
            crate::json::write_fixed5(out, lon);
        }
        if let Some(v) = a.ground_speed_kt {
            let _ = write!(out, r#","speed":{}"#, v as i32);
        }
        if let Some(v) = a.heading_deg {
            let _ = write!(out, r#","heading":{}"#, v as i32);
        }
        if let Some(v) = a.vertical_rate_fpm {
            let _ = write!(out, r#","vrate":{v}"#);
        }
        let _ = write!(out, r#","messages":{},"seen":{}}}"#, a.messages, a.last_seen_ms);
    }
    let _ = out.push_str("]}");
}
