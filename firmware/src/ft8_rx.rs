//! FT8 reception on the sample stream.
//!
//! FT8 is a narrow digital mode: everyone on a band transmits within the
//! 3 kHz above an agreed dial frequency -- 144.174 MHz on two metres,
//! 432.174 on seventy centimetres -- in 15-second slots that start on the UTC
//! quarter minute. A receiver therefore needs three things: an upper-sideband
//! audio channel at that dial frequency, a clock that knows where the slots
//! begin, and enough memory to hold a whole slot as a waterfall.
//!
//! # Memory
//!
//! The waterfall is about 215 KB, and this board does not have that to spare.
//! It borrows the `rtl_tcp` transmit buffer instead, which is 256 KB and idle
//! whenever no SDR program is connected. The two cannot sensibly run together
//! anyway: both want the radio tuned their own way. So while FT8 is switched
//! on the `rtl_tcp` server is closed -- a connected client is disconnected --
//! and it opens again when FT8 is switched off. See [`crate::rtl_tcp::run`].
//!
//! Everything else FT8 needs lives in the same buffer too: the decoder's
//! state, the table of callsigns heard, the channel filters and a backlog of
//! audio. None of it costs the tightly-coupled memory, which is nearly full.
//!
//! # Tuning
//!
//! The page tunes the radio 20 kHz below the dial frequency, so that what the
//! receiver leaks at its own centre is well away from the channel. The
//! receiver works from wherever the radio is actually tuned, so any centre
//! that keeps the dial's 3 kHz inside the span will do.
//!
//! # Time
//!
//! The board has no clock of its own beyond its uptime. The page sends the
//! browser's time with every poll, and [`set_time`] keeps the difference.
//! Desktop clocks are kept to within a few milliseconds by NTP, which is far
//! better than FT8 needs: the decoder accepts messages starting a second or
//! more from where it expects them. Once set, the offset holds without a page
//! open; the crystal drifts by a fraction of a second a day.
//!
//! # Decoding without stopping the radio
//!
//! A slot is decoded after it ends, and that is far too much arithmetic to do
//! between two buffers of samples: the dongle does not wait, and the executor
//! would starve. The decode is done in steps from the sample loop instead, a
//! few milliseconds' worth after each buffer, and the audio that arrives
//! meanwhile -- the start of the next slot -- waits in a backlog and is fed to
//! the waterfall once the decode is over.

use core::mem::{size_of, MaybeUninit};
use core::sync::atomic::{AtomicBool, AtomicU32, AtomicU8, Ordering};

use demod::{FirDecimator, Nco, Ssb, C32};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::mutex::Mutex;
use embassy_time::{Duration, Instant};
use ft8::{CallsignTable, Decoder, Monitor, Step, Text};
use portable_atomic::AtomicI64;

/// The sample rate asked of an RTL-SDR when FT8 is switched on.
///
/// The lowest convenient multiple of the decoder's 12.8 kHz -- twenty times
/// it -- inside the radio's lower range. Like AIS, the less spectrum taken in,
/// the less every sample costs; FT8 needs 3 kHz of it. A FUNcube's fixed
/// 192 kHz is fifteen times 12.8 kHz and works as it is.
pub const SAMPLE_RATE_HZ: u32 = 256_000;

/// Width of the audio channel above the dial. The decoder searches 200 to
/// 3000 Hz.
const BANDWIDTH_HZ: f32 = 3_200.0;

/// Taps in the decimator from the radio's rate to 12.8 kHz.
///
/// Its job is only to keep what would alias into the channel out of it; the
/// channel's shape comes from the filter after it, at the low rate, where
/// taps are cheap. At 256 kHz the transition band is about 9 kHz wide, and
/// what aliases into the channel lies 11 kHz away.
const DECIMATE_TAPS: usize = 96;

/// Taps in the channel filter at 12.8 kHz: a transition of about 330 Hz.
const CHANNEL_TAPS: usize = 128;

/// Accepted decimation factors. Below eight, one buffer of samples would give
/// more audio than [`AUDIO_CHUNK`] holds; above 32, one 96-tap stage no longer
/// keeps aliases out.
const DECIMATION_RANGE: core::ops::RangeInclusive<usize> = 8..=32;

/// Audio samples produced at a time.
const AUDIO_CHUNK: usize = 256;

/// Audio held while a slot is being decoded: 0.64 s at 12.8 kHz.
const BACKLOG: usize = 8192;

/// Longest a slot may already have run and still be collected, padded with
/// silence at the start. A message starts half a second into its slot, so up
/// to a second and a half late loses at most part of the first Costas array,
/// and the message still decodes from the rest.
const LATE_START_MS: u64 = 1_500;

/// Decoding time spent after each buffer of samples before letting other
/// tasks in. A buffer lasts 8 ms at 256 kHz, and the sample loop needs a
/// fraction of that.
const STEP_BUDGET: Duration = Duration::from_millis(3);

/// Messages kept for the page, newest replacing oldest.
const LOG_LEN: usize = 60;

const SLOT_MS: u64 = ft8::SLOT_SECONDS as u64 * 1000;

static ENABLED: AtomicBool = AtomicBool::new(false);
static DIAL_HZ: AtomicU32 = AtomicU32::new(144_174_000);

/// Unix time in milliseconds minus uptime in milliseconds, once known.
static CLOCK_OFFSET_MS: AtomicI64 = AtomicI64::new(0);
static CLOCK_SET: AtomicBool = AtomicBool::new(false);
/// Set when the clock moves far enough that the slot in progress is no longer
/// where it was thought to be.
static RESYNC: AtomicBool = AtomicBool::new(false);

/// What the receiver is doing, for the page. See [`State`].
static STATE: AtomicU8 = AtomicU8::new(State::Off as u8);

/// Slots decoded, and slots started late enough to have been padded.
static SLOTS: AtomicU32 = AtomicU32::new(0);
static LATE_STARTS: AtomicU32 = AtomicU32::new(0);
/// Backlogs that overflowed because a decode ran too long.
static OVERFLOWS: AtomicU32 = AtomicU32::new(0);
/// Wall time from end of collection to end of decode, last slot.
static DECODE_MS: AtomicU32 = AtomicU32::new(0);
/// Processor time spent decoding the last slot, in microseconds.
static DECODE_CPU_US: AtomicU32 = AtomicU32::new(0);
/// Candidates the last sync search kept, and messages it gave.
static CANDIDATES: AtomicU32 = AtomicU32::new(0);
static FOUND: AtomicU32 = AtomicU32::new(0);
static TOTAL: AtomicU32 = AtomicU32::new(0);
/// Average waterfall byte of the last slot: 2 x dB + 240. Says whether the
/// audio sits sensibly inside the waterfall's -120 to +7 dB range or is being
/// clipped at either end.
static LEVEL: AtomicU32 = AtomicU32::new(0);

#[derive(Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
enum State {
    Off = 0,
    /// No time from a browser yet, so no idea where slots begin.
    NoClock,
    /// Something else holds the buffer.
    NoBuffer,
    /// The radio's sample rate is not a usable multiple of 12.8 kHz.
    BadRate,
    /// The dial frequency is not inside the tuned span.
    OutOfSpan,
    /// Waiting for the next slot to begin.
    Waiting,
    Collecting,
    Decoding,
}

impl State {
    fn name(self) -> &'static str {
        match self {
            State::Off => "off",
            State::NoClock => "no clock",
            State::NoBuffer => "no buffer",
            State::BadRate => "sample rate",
            State::OutOfSpan => "dial outside span",
            State::Waiting => "waiting for slot",
            State::Collecting => "collecting",
            State::Decoding => "decoding",
        }
    }

    fn from_u8(v: u8) -> Self {
        match v {
            1 => State::NoClock,
            2 => State::NoBuffer,
            3 => State::BadRate,
            4 => State::OutOfSpan,
            5 => State::Waiting,
            6 => State::Collecting,
            7 => State::Decoding,
            _ => State::Off,
        }
    }
}

fn set_state(state: State) {
    STATE.store(state as u8, Ordering::Relaxed);
}

/// Switches decoding on at a dial frequency, or off.
#[inline(never)]
#[unsafe(link_section = ".xip.ft8")]
pub fn set_enabled(on: bool, dial_hz: u32) {
    if on {
        // Both want the radio somewhere else and at another rate, and ADS-B
        // alone takes most of the processor.
        if crate::adsb_rx::is_enabled() {
            defmt::info!("ft8: switching ADS-B off");
            crate::adsb_rx::set_enabled(false);
        }
        if crate::ais_rx::is_enabled() {
            defmt::info!("ft8: switching AIS off");
            crate::ais_rx::set_enabled(false);
        }
        DIAL_HZ.store(dial_hz, Ordering::Release);
    } else {
        set_state(State::Off);
    }
    ENABLED.store(on, Ordering::Release);
}

pub fn is_enabled() -> bool {
    ENABLED.load(Ordering::Acquire)
}

/// Records the browser's clock, in Unix milliseconds.
#[inline(never)]
#[unsafe(link_section = ".xip.ft8")]
pub fn set_time(unix_ms: u64) {
    let offset = unix_ms as i64 - Instant::now().as_millis() as i64;
    let previous = CLOCK_OFFSET_MS.swap(offset, Ordering::AcqRel);
    let was_set = CLOCK_SET.swap(true, Ordering::AcqRel);
    // Small corrections are the network's jitter and change nothing. A large
    // one means the slot boundary was in the wrong place.
    if was_set && (offset - previous).abs() > 500 {
        defmt::warn!("ft8: clock moved by {=i64} ms", offset - previous);
        RESYNC.store(true, Ordering::Release);
    }
}

fn utc_ms(now: Instant) -> Option<u64> {
    if !CLOCK_SET.load(Ordering::Acquire) {
        return None;
    }
    let utc = now.as_millis() as i64 + CLOCK_OFFSET_MS.load(Ordering::Acquire);
    u64::try_from(utc).ok()
}

// ── The page's list ─────────────────────────────────────────────────────────

#[derive(Clone, Copy)]
struct Entry {
    /// Start of the slot, Unix seconds.
    slot_s: u32,
    /// The dial it was heard at. The list outlives a change of band.
    dial_hz: u32,
    snr_db: i8,
    /// Time offset from the nominal start, tenths of a second.
    dt_tenths: i8,
    freq_hz: u16,
    text: Text,
}

struct Log {
    entries: [MaybeUninit<Entry>; LOG_LEN],
    /// Entries ever written; the newest is at `(written - 1) % LOG_LEN`.
    written: u32,
}

static LOG: Mutex<CriticalSectionRawMutex, Log> = Mutex::new(Log {
    entries: [const { MaybeUninit::uninit() }; LOG_LEN],
    written: 0,
});

impl Log {
    fn push(&mut self, entry: Entry) {
        self.entries[self.written as usize % LOG_LEN] = MaybeUninit::new(entry);
        self.written += 1;
    }

    /// Newest first.
    fn newest(&self) -> impl Iterator<Item = &Entry> {
        let len = (self.written as usize).min(LOG_LEN);
        (0..len).map(move |i| {
            let index = (self.written as usize - 1 - i) % LOG_LEN;
            // SAFETY: the `len` most recent entries have all been written.
            unsafe { self.entries[index].assume_init_ref() }
        })
    }
}

/// Serialises the state and the messages heard, newest first, as many as fit.
pub async fn to_json(out: &mut heapless::String<4096>) {
    let log = LOG.lock().await;
    write_json(out, &log);
}

/// The formatting proper. Rarely called, so in flash with the rest of the
/// cold code; see [`run_steps`].
#[inline(never)]
#[unsafe(link_section = ".xip.ft8")]
fn write_json(out: &mut heapless::String<4096>, log: &Log) {
    use core::fmt::Write;

    let state = State::from_u8(STATE.load(Ordering::Relaxed));
    let _ = write!(
        out,
        r#"{{"enabled":{},"dialHz":{},"state":"{}","clock":{},"slots":{},"lateStarts":{},"overflows":{},"decodeMs":{},"decodeCpuMs":{},"candidates":{},"found":{},"total":{},"level":{},"messages":["#,
        is_enabled(),
        DIAL_HZ.load(Ordering::Relaxed),
        state.name(),
        CLOCK_SET.load(Ordering::Relaxed),
        SLOTS.load(Ordering::Relaxed),
        LATE_STARTS.load(Ordering::Relaxed),
        OVERFLOWS.load(Ordering::Relaxed),
        DECODE_MS.load(Ordering::Relaxed),
        DECODE_CPU_US.load(Ordering::Relaxed) / 1000,
        CANDIDATES.load(Ordering::Relaxed),
        FOUND.load(Ordering::Relaxed),
        TOTAL.load(Ordering::Relaxed),
        LEVEL.load(Ordering::Relaxed),
    );

    // Room for the closing brackets, whatever the last entry costs.
    const RESERVE: usize = 4;
    let mut first = true;
    for e in log.newest() {
        let mut item = heapless::String::<128>::new();
        let _ = write!(
            item,
            r#"{}{{"slot":{},"dialHz":{},"snr":{},"dt":{},"freq":{},"text":"{}"}}"#,
            if first { "" } else { "," },
            e.slot_s,
            e.dial_hz,
            e.snr_db,
            e.dt_tenths,
            e.freq_hz,
            // Only A-Z, 0-9, space and +-./?<> can appear: nothing JSON
            // would need escaped.
            e.text.as_str()
        );
        if out.len() + item.len() + RESERVE > out.capacity() {
            break;
        }
        let _ = out.push_str(&item);
        first = false;
    }
    let _ = out.push_str("]}");
}

// ── The borrowed buffer ─────────────────────────────────────────────────────

/// Everything that lives in the borrowed buffer.
struct Work {
    monitor: Monitor,
    decoder: Decoder,
    calls: CallsignTable,
    front: FrontEnd,
    backlog: [f32; BACKLOG],
}

const _: () = assert!(size_of::<Work>() <= crate::rtl_tcp::TX_LEN);
const _: () = assert!(core::mem::align_of::<Work>() <= 32);

/// Takes the buffer and builds the work area in it, if the buffer is free.
fn claim_work() -> Option<&'static mut Work> {
    let buf = crate::rtl_tcp::borrow_tx_buffer()?;
    let slot = buf.as_mut_ptr() as *mut MaybeUninit<Work>;
    // SAFETY: the buffer is ours until returned, large enough and aligned
    // enough (both checked above at compile time), and each field is
    // initialised in place below before the whole is assumed initialised --
    // through raw pointers, so no reference to uninitialised memory exists.
    // In place because `Work` is a quarter of a megabyte: building it as a
    // value would put it on the stack first.
    unsafe {
        let w = (*slot).as_mut_ptr();
        Monitor::init(&mut *(core::ptr::addr_of_mut!((*w).monitor) as *mut MaybeUninit<Monitor>));
        core::ptr::addr_of_mut!((*w).decoder).write(Decoder::new());
        core::ptr::addr_of_mut!((*w).calls).write(CallsignTable::new());
        FrontEnd::init(core::ptr::addr_of_mut!((*w).front));
        core::ptr::write_bytes(core::ptr::addr_of_mut!((*w).backlog), 0, 1);
        Some((*slot).assume_init_mut())
    }
}

// ── From I/Q to 12.8 kHz audio ──────────────────────────────────────────────

/// An upper-sideband receiver for the 3.2 kHz above the dial frequency.
///
/// The same arrangement as the sideband path in [`crate::audio`]: shift the
/// wanted 3.2 kHz to straddle zero, low-pass it to half that, shift it back up
/// and take the real part. A symmetric low-pass applied without the first
/// shift would keep the lower sideband too and fold it on top.
struct FrontEnd {
    nco: Nco,
    decimate: FirDecimator<DECIMATE_TAPS>,
    channel: FirDecimator<CHANNEL_TAPS>,
    ssb: Ssb,
    /// Rate and dial offset the filters are built for.
    rate: u32,
    offset_hz: i32,
    decimation: usize,
}

impl FrontEnd {
    /// Builds one in place, unconfigured.
    ///
    /// # Safety
    ///
    /// `at` must be valid for writes.
    unsafe fn init(at: *mut Self) {
        unsafe {
            at.write(Self {
                nco: Nco::new(),
                decimate: FirDecimator::new(1, 0.45),
                channel: FirDecimator::new(1, 0.45),
                ssb: Ssb::new(BANDWIDTH_HZ, ft8::SAMPLE_RATE as f32),
                rate: 0,
                offset_hz: 0,
                decimation: 0,
            });
        }
    }

    /// Rebuilds the filters if the rate or offset changed. Returns the state
    /// to report if this rate or offset cannot be received.
    fn configure(&mut self, rate: u32, offset_hz: i32) -> Result<(), State> {
        if rate != self.rate {
            self.rate = rate;
            self.offset_hz = i32::MIN;
            self.decimation = 0;
            if rate % ft8::SAMPLE_RATE == 0 {
                let d = (rate / ft8::SAMPLE_RATE) as usize;
                if DECIMATION_RANGE.contains(&d) {
                    self.decimation = d;
                    self.decimate = FirDecimator::new(d, 3_000.0 / rate as f32);
                    self.channel = FirDecimator::new(
                        1,
                        BANDWIDTH_HZ / 2.0 / ft8::SAMPLE_RATE as f32,
                    );
                    defmt::info!("ft8: {=u32} Hz in, decimating by {=usize}", rate, d);
                }
            }
        }
        if self.decimation == 0 {
            return Err(State::BadRate);
        }
        // The whole channel inside the inner four fifths of the span, where
        // the radio's own filtering has not yet begun to roll off.
        let edge = offset_hz.unsigned_abs() as f32 + BANDWIDTH_HZ;
        if edge > rate as f32 * 0.4 {
            return Err(State::OutOfSpan);
        }
        if offset_hz != self.offset_hz {
            self.offset_hz = offset_hz;
            let shift = Ssb::pre_shift_hz(BANDWIDTH_HZ, offset_hz as f32, 0.0, false);
            self.nco.set_frequency(shift, rate as f32);
        }
        Ok(())
    }

    /// One complex sample in, perhaps one audio sample out.
    #[inline(always)]
    fn push(&mut self, sample: C32) -> Option<f32> {
        let mixed = sample.mul(self.nco.next());
        let decimated = self.decimate.push(mixed)?;
        let filtered = self.channel.push(decimated)?;
        Some(self.ssb.demodulate(filtered))
    }
}

// ── The receiver ────────────────────────────────────────────────────────────

#[derive(Clone, Copy, PartialEq, Eq)]
enum Phase {
    Waiting,
    Collecting,
    Decoding,
}

/// The receiver, owned by a sample loop.
///
/// Holds the borrowed buffer while FT8 is on and gives it back when it is
/// switched off -- or when the loop ends and this is dropped, which is what
/// lets the `rtl_tcp` server have it again.
pub struct Receiver {
    work: Option<&'static mut Work>,
    phase: Phase,
    /// Start of the slot being collected or decoded, Unix milliseconds.
    slot_ms: u64,
    /// The dial the slot is being heard at.
    dial_hz: u32,
    /// Audio held during a decode, and where in its slot it begins, in
    /// samples.
    backlog_len: usize,
    backlog_at: usize,
    backlog_slot_ms: u64,
    backlog_overflowed: bool,
    decode_began: Instant,
    decode_cycles: u64,
    found: u32,
}

impl Receiver {
    pub const fn new() -> Self {
        Self {
            work: None,
            phase: Phase::Waiting,
            slot_ms: 0,
            dial_hz: 0,
            backlog_len: 0,
            backlog_at: 0,
            backlog_slot_ms: 0,
            backlog_overflowed: false,
            decode_began: Instant::from_ticks(0),
            decode_cycles: 0,
            found: 0,
        }
    }

    /// Whether there is anything to do: switched on, or still holding the
    /// buffer and needing to give it back.
    pub fn is_active(&self) -> bool {
        is_enabled() || self.work.is_some()
    }

    /// Feeds one buffer of interleaved 8-bit I/Q, as an RTL-SDR sends it.
    pub async fn process(&mut self, iq: &[u8], rate: u32, center_hz: u32) {
        self.process_with(iq, 2, rate, center_hz, |p| demod::from_iq(p[0], p[1]))
            .await;
    }

    /// Feeds 16-bit signed I/Q, as a FUNcube Dongle Pro+ sends it.
    pub async fn process_iq16(&mut self, iq: &[u8], rate: u32, center_hz: u32) {
        self.process_with(iq, 4, rate, center_hz, |q| {
            demod::from_iq16(
                i16::from_le_bytes([q[0], q[1]]),
                i16::from_le_bytes([q[2], q[3]]),
            )
        })
        .await;
    }

    async fn process_with(
        &mut self,
        iq: &[u8],
        stride: usize,
        rate: u32,
        center_hz: u32,
        decode: impl Fn(&[u8]) -> C32,
    ) {
        if !is_enabled() {
            self.release();
            set_state(State::Off);
            return;
        }
        let now = Instant::now();
        let Some(utc) = utc_ms(now) else {
            set_state(State::NoClock);
            return;
        };
        if self.work.is_none() {
            match claim_work() {
                Some(work) => {
                    defmt::info!("ft8: buffer borrowed, {=usize} bytes", size_of::<Work>());
                    self.work = Some(work);
                    self.phase = Phase::Waiting;
                }
                None => {
                    set_state(State::NoBuffer);
                    return;
                }
            }
        }
        if RESYNC.swap(false, Ordering::AcqRel) {
            self.restart();
        }
        // A slot begun on one band and ended on another is neither's, and what
        // was decoded of it would be listed under the wrong one.
        let dial_hz = DIAL_HZ.load(Ordering::Acquire);
        if dial_hz != self.dial_hz {
            self.dial_hz = dial_hz;
            self.restart();
        }

        let started = crate::cycles::now();
        self.feed(iq, stride, rate, center_hz, utc, decode);
        crate::cycles::FT8.record(started);

        if self.phase == Phase::Decoding {
            self.decode_some().await;
        }
    }

    /// Filters one buffer down to audio and places it: in the waterfall, in
    /// the backlog, or nowhere.
    ///
    /// Out of line and in flash, like [`run_steps`] and for the same reason;
    /// it is a small loop that the instruction cache holds.
    #[inline(never)]
    #[unsafe(link_section = ".xip.ft8")]
    fn feed(
        &mut self,
        iq: &[u8],
        stride: usize,
        rate: u32,
        center_hz: u32,
        utc: u64,
        decode: impl Fn(&[u8]) -> C32,
    ) {
        let offset = self.dial_hz as i64 - center_hz as i64;
        let offset = offset.clamp(i32::MIN as i64, i32::MAX as i64) as i32;
        let front_ok = match self.work.as_mut() {
            Some(w) => w.front.configure(rate, offset),
            None => return,
        };
        if let Err(state) = front_ok {
            set_state(state);
            if self.phase == Phase::Collecting {
                self.restart();
            }
            return;
        }

        let mut audio = [0.0f32; AUDIO_CHUNK];
        // Small enough that one piece cannot give more than a chunk.
        let piece = AUDIO_CHUNK * DECIMATION_RANGE.start() * stride;
        for part in iq.chunks(piece) {
            let mut n = 0;
            if let Some(w) = self.work.as_mut() {
                for s in part.chunks_exact(stride) {
                    if let Some(a) = w.front.push(decode(s)) {
                        audio[n] = a;
                        n += 1;
                    }
                }
            }
            self.take_audio(&audio[..n], utc);
        }
    }

    /// Gives the buffer back.
    fn release(&mut self) {
        if self.work.take().is_some() {
            crate::rtl_tcp::return_tx_buffer();
            defmt::info!("ft8: buffer returned");
        }
        self.phase = Phase::Waiting;
    }

    /// Abandons the slot in progress.
    fn restart(&mut self) {
        self.phase = Phase::Waiting;
        self.backlog_len = 0;
        self.backlog_overflowed = false;
    }

    /// Places audio that ends at `utc`.
    fn take_audio(&mut self, audio: &[f32], utc: u64) {
        let Some(w) = self.work.as_mut() else { return };
        let slot_ms = utc - utc % SLOT_MS;
        // Where in its slot the first of these samples belongs.
        let into = ((utc % SLOT_MS) as usize * ft8::SAMPLE_RATE as usize / 1000)
            .saturating_sub(audio.len());

        match self.phase {
            Phase::Waiting => {
                set_state(State::Waiting);
                if into as u64 * 1000 / ft8::SAMPLE_RATE as u64 > LATE_START_MS {
                    return;
                }
                w.monitor.reset();
                self.slot_ms = slot_ms;
                self.phase = Phase::Collecting;
                if into > ft8::BLOCK_SAMPLES {
                    LATE_STARTS.fetch_add(1, Ordering::Relaxed);
                }
                pad_to(&mut w.monitor, into);
                w.monitor.push(audio);
                set_state(State::Collecting);
            }
            Phase::Collecting => {
                if slot_ms != self.slot_ms {
                    // The slot ended before the waterfall filled, which
                    // happens when samples went missing: decode what there is.
                    self.begin_decode();
                    self.take_audio(audio, utc);
                    return;
                }
                // Keep time if samples went missing -- a dongle that stalled
                // and was restarted, say. More than a symbol behind is filled
                // with silence, so everything after stays where it belongs.
                if into > w.monitor.samples() + ft8::BLOCK_SAMPLES {
                    pad_to(&mut w.monitor, into);
                }
                w.monitor.push(audio);
                if w.monitor.is_full() {
                    self.begin_decode();
                }
            }
            Phase::Decoding => {
                if slot_ms == self.slot_ms {
                    // The tail of the slot being decoded: nothing listens to
                    // it any more.
                    return;
                }
                if self.backlog_len == 0 {
                    self.backlog_at = into;
                    self.backlog_slot_ms = slot_ms;
                }
                let room = BACKLOG - self.backlog_len;
                let n = audio.len().min(room);
                w.backlog[self.backlog_len..self.backlog_len + n].copy_from_slice(&audio[..n]);
                self.backlog_len += n;
                if n < audio.len() && !self.backlog_overflowed {
                    self.backlog_overflowed = true;
                    OVERFLOWS.fetch_add(1, Ordering::Relaxed);
                }
            }
        }
    }

    #[inline(never)]
    #[unsafe(link_section = ".xip.ft8")]
    fn begin_decode(&mut self) {
        let Some(w) = self.work.as_mut() else { return };
        LEVEL.store(mean_level(&w.monitor), Ordering::Relaxed);
        w.decoder.start();
        self.phase = Phase::Decoding;
        self.backlog_len = 0;
        self.backlog_overflowed = false;
        self.decode_began = Instant::now();
        self.decode_cycles = 0;
        self.found = 0;
        set_state(State::Decoding);
    }

    /// Runs decoder steps for a while, then lets the rest of the board in.
    async fn decode_some(&mut self) {
        let started = crate::cycles::now();
        let mut heard: heapless::Vec<Entry, 8> = heapless::Vec::new();
        let slot_s = (self.slot_ms / 1000) as u32;
        let done = match self.work.as_mut() {
            Some(w) => run_steps(w, Instant::now() + STEP_BUDGET, slot_s, self.dial_hz, &mut heard),
            None => false,
        };
        self.decode_cycles += crate::cycles::now().wrapping_sub(started) as u64;
        crate::cycles::FT8_DECODE.record(started);

        if !heard.is_empty() {
            self.found += heard.len() as u32;
            TOTAL.fetch_add(heard.len() as u32, Ordering::Relaxed);
            let mut log = LOG.lock().await;
            for e in heard {
                defmt::info!("ft8: {=i8} dB {=u16} Hz {=str}", e.snr_db, e.freq_hz, e.text.as_str());
                log.push(e);
            }
        }
        if done {
            self.finish_decode();
        }
        // Whether or not anything else is waiting, so that a run of buffers
        // that are always ready cannot keep the executor to this task.
        embassy_futures::yield_now().await;
    }

    #[inline(never)]
    #[unsafe(link_section = ".xip.ft8")]
    fn finish_decode(&mut self) {
        SLOTS.fetch_add(1, Ordering::Relaxed);
        FOUND.store(self.found, Ordering::Relaxed);
        DECODE_MS.store(self.decode_began.elapsed().as_millis() as u32, Ordering::Relaxed);
        DECODE_CPU_US.store(crate::cycles::micros(self.decode_cycles) as u32, Ordering::Relaxed);
        defmt::info!(
            "ft8: slot decoded, {=u32} messages, {=u32} ms ({=u32} ms of processor)",
            self.found,
            DECODE_MS.load(Ordering::Relaxed),
            DECODE_CPU_US.load(Ordering::Relaxed) / 1000
        );

        let Some(w) = self.work.as_mut() else { return };
        w.monitor.reset();
        if self.backlog_len == 0 {
            // Finished before the next slot began.
            self.phase = Phase::Waiting;
            set_state(State::Waiting);
            return;
        }
        // The next slot began during the decode: its start is in the backlog.
        // Overflowed or not, what is there is in order from its start, and
        // anything lost after it is padded over by the next buffer.
        self.slot_ms = self.backlog_slot_ms;
        self.phase = Phase::Collecting;
        pad_to(&mut w.monitor, self.backlog_at);
        w.monitor.push(&w.backlog[..self.backlog_len]);
        self.backlog_len = 0;
        set_state(State::Collecting);
    }
}

impl Default for Receiver {
    fn default() -> Self {
        Self::new()
    }
}

impl Drop for Receiver {
    fn drop(&mut self) {
        self.release();
    }
}

/// Runs decoder steps until `until`, or until `heard` is full. Returns true
/// when the slot is finished.
///
/// Out of line and in flash, on purpose. Everything the decoder does --
/// sync search, soft bits, belief propagation, CRC, unpacking -- is inlined
/// into whatever calls it, and inlined into the sample loop it took 18 KB of
/// instruction memory that is not there. Placed in `.xip` it runs from the
/// QSPI flash through the instruction cache instead, along with everything
/// inlined into it. The cost is the cache's to absorb: the loops are small
/// and run many times over.
#[inline(never)]
#[unsafe(link_section = ".xip.ft8")]
fn run_steps(
    work: &mut Work,
    until: Instant,
    slot_s: u32,
    dial_hz: u32,
    heard: &mut heapless::Vec<Entry, 8>,
) -> bool {
    let Work { monitor, decoder, calls, .. } = work;
    while Instant::now() < until && !heard.is_full() {
        match decoder.step(monitor, calls) {
            Step::Working => {}
            Step::Found(m) => {
                let _ = heard.push(Entry {
                    slot_s,
                    dial_hz,
                    snr_db: m.snr_db.clamp(-128.0, 127.0) as i8,
                    // A message is meant to begin half a second in.
                    dt_tenths: tenths(m.time_s - 0.5),
                    freq_hz: m.freq_hz as u16,
                    text: m.text,
                });
            }
            Step::Done => {
                CANDIDATES.store(decoder.candidates() as u32, Ordering::Relaxed);
                calls.end_slot();
                return true;
            }
        }
    }
    false
}

/// Seconds to tenths, rounded and clamped to a byte.
fn tenths(seconds: f32) -> i8 {
    let x = seconds * 10.0;
    let rounded = if x < 0.0 { x - 0.5 } else { x + 0.5 };
    rounded.clamp(-128.0, 127.0) as i8
}

/// Pushes silence until the monitor has `samples` samples.
fn pad_to(monitor: &mut Monitor, samples: usize) {
    const ZEROS: [f32; 256] = [0.0; 256];
    while monitor.samples() < samples && !monitor.is_full() {
        let n = (samples - monitor.samples()).min(ZEROS.len());
        monitor.push(&ZEROS[..n]);
    }
}

/// Average waterfall byte, sampled.
fn mean_level(monitor: &Monitor) -> u32 {
    let mut sum = 0u32;
    let mut n = 0u32;
    // Every 61st byte is plenty and touches each part of the band.
    for b in monitor.waterfall().iter().step_by(61) {
        sum += *b as u32;
        n += 1;
    }
    sum.checked_div(n).unwrap_or(0)
}
