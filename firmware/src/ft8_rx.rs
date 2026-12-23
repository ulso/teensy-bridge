//! FT8 and FT4 reception on the sample stream.
//!
//! FT8 is a narrow digital mode: everyone on a band transmits within the
//! 3 kHz above an agreed dial frequency -- 144.174 MHz on two metres,
//! 432.174 on seventy centimetres -- in 15-second slots that start on the UTC
//! quarter minute. A receiver therefore needs three things: an upper-sideband
//! audio channel at that dial frequency, a clock that knows where the slots
//! begin, and enough memory to hold a whole slot as a waterfall.
//!
//! FT4 is the same messages sent four times faster in 7.5-second slots, a
//! few kilohertz up the band from FT8 -- 14.080 MHz against 14.074. Both are
//! received from the same samples at once, each through its own channel
//! filter at its own dial, with its own waterfall and decoder; the page's
//! list holds both, each message marked with its mode. Everything below
//! about slots, clocks and decoding in steps holds for each alike.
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
//! FT4's waterfall is about 81 KB, and has a static area of its own in OCRAM,
//! made room for by keeping the page in flash. It needs no backlog: its
//! waterfall is full 6.1 s into a 7.5 s slot, which leaves the rest of the
//! slot to decode in, and a decode that runs over starts the next slot a
//! little late rather than losing it.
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
use ft8::{Backlog, CallsignTable, Decoder, Ft4, Ft8, Monitor, Protocol, Step, Text};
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

/// Taps in the decimator from the radio's rate to the audio rate.
///
/// Its job is only to keep what would alias into the channel out of it; the
/// channel's shape comes from the filter after it, at the low rate, where
/// taps are cheap. At 256 kHz the transition band is about 9 kHz wide, and
/// what aliases into the channel lies 11 kHz away.
const DECIMATE_TAPS: usize = 96;

/// Taps in the channel filter at the audio rate: a transition of about
/// 330 Hz at FT8's 12.8 kHz, 280 Hz at FT4's 10.7.
const CHANNEL_TAPS: usize = 128;

/// Accepted decimation factors. Below eight, one buffer of samples would give
/// more audio than [`AUDIO_CHUNK`] holds; above 32, one 96-tap stage no longer
/// keeps aliases out.
const DECIMATION_RANGE: core::ops::RangeInclusive<usize> = 8..=32;

/// Audio samples produced at a time.
const AUDIO_CHUNK: usize = 256;

/// Audio held while an FT8 slot is being decoded: 0.64 s at 12.8 kHz.
const FT8_BACKLOG: usize = 8192;

/// The most decoding time spent after a buffer of samples before letting other
/// tasks in, shared between the modes decoding at the time. An RTL-SDR's
/// buffer lasts 8 ms at 256 kHz, and the sample loop needs a fraction of that.
const STEP_BUDGET_US: i32 = 3_000;

/// The share of a buffer's own length that may go to decoding, in tenths.
///
/// A FUNcube's buffers last one millisecond, so three milliseconds after each
/// lost most of the samples that arrived during a decode. What is left over is
/// for the audio chain, and for the network: with less, a TCI client's audio
/// stood still for as long as the decode took.
const DECODE_SHARE_TENTHS: u32 = 6;

/// Messages kept for the page, newest replacing oldest.
const LOG_LEN: usize = 60;


/// Unix time in milliseconds minus uptime in milliseconds, once known.
static CLOCK_OFFSET_MS: AtomicI64 = AtomicI64::new(0);
static CLOCK_SET: AtomicBool = AtomicBool::new(false);
/// A large jump waits here until the next poll confirms it; `NO_PENDING`
/// when none waits.
static PENDING_OFFSET_MS: AtomicI64 = AtomicI64::new(NO_PENDING);
const NO_PENDING: i64 = i64::MIN;

/// One mode's switch, dial and figures for the page.
struct Channel {
    enabled: AtomicBool,
    dial_hz: AtomicU32,
    /// Set when the clock moves far enough that the slot in progress is no
    /// longer where it was thought to be.
    resync: AtomicBool,
    /// What the receiver is doing, for the page. See [`State`].
    state: AtomicU8,
    /// Slots decoded, and slots started late enough to have been padded.
    slots: AtomicU32,
    late_starts: AtomicU32,
    /// Backlogs that overflowed because a decode ran too long.
    overflows: AtomicU32,
    /// Wall time from end of collection to end of decode, last slot.
    decode_ms: AtomicU32,
    /// Processor time spent decoding the last slot, in microseconds.
    decode_cpu_us: AtomicU32,
    /// Candidates the last sync search kept, and messages it gave.
    candidates: AtomicU32,
    found: AtomicU32,
    total: AtomicU32,
    /// Average waterfall byte of the last slot: 2 x dB + 240. Says whether
    /// the audio sits sensibly inside the waterfall's -120 to +7 dB range or
    /// is being clipped at either end.
    level: AtomicU32,
}

impl Channel {
    const fn new(dial_hz: u32) -> Self {
        Self {
            enabled: AtomicBool::new(false),
            dial_hz: AtomicU32::new(dial_hz),
            resync: AtomicBool::new(false),
            state: AtomicU8::new(State::Off as u8),
            slots: AtomicU32::new(0),
            late_starts: AtomicU32::new(0),
            overflows: AtomicU32::new(0),
            decode_ms: AtomicU32::new(0),
            decode_cpu_us: AtomicU32::new(0),
            candidates: AtomicU32::new(0),
            found: AtomicU32::new(0),
            total: AtomicU32::new(0),
            level: AtomicU32::new(0),
        }
    }

    fn set_state(&self, state: State) {
        self.state.store(state as u8, Ordering::Relaxed);
    }

    fn state(&self) -> State {
        State::from_u8(self.state.load(Ordering::Relaxed))
    }

    fn is_enabled(&self) -> bool {
        self.enabled.load(Ordering::Acquire)
    }
}

static FT8: Channel = Channel::new(144_174_000);
static FT4: Channel = Channel::new(144_170_000);

#[derive(Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
enum State {
    Off = 0,
    /// No time from a browser yet, so no idea where slots begin.
    NoClock,
    /// Something else holds the buffer.
    NoBuffer,
    /// The radio's sample rate is not a usable multiple of the audio rate.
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

/// Switches FT8 decoding on at a dial frequency, or off.
pub fn set_enabled(on: bool, dial_hz: u32) {
    switch(&FT8, on, dial_hz);
}

/// Switches FT4 decoding on at a dial frequency, or off. Independent of FT8,
/// though the page switches the two together.
pub fn set_ft4(on: bool, dial_hz: u32) {
    switch(&FT4, on, dial_hz);
}

/// Switches both off: for a receiver that is about to retune the radio.
pub fn switch_off() {
    switch(&FT8, false, 0);
    switch(&FT4, false, 0);
}

#[inline(never)]
#[unsafe(link_section = ".xip.ft8")]
fn switch(channel: &Channel, on: bool, dial_hz: u32) {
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
        channel.dial_hz.store(dial_hz, Ordering::Release);
    } else {
        channel.set_state(State::Off);
    }
    channel.enabled.store(on, Ordering::Release);
}

/// Whether either mode is switched on, and so wants the radio where it is.
pub fn is_enabled() -> bool {
    FT8.is_enabled() || FT4.is_enabled()
}

/// Records the browser's clock, in Unix milliseconds.
///
/// The time is read when the browser sends the request, so a request held
/// up on the way (Safari did so for 1.3 s when a tab was hidden or shown)
/// arrives with an old time. A single large jump is therefore not believed:
/// the clock moves only when the next poll agrees with it.
#[inline(never)]
#[unsafe(link_section = ".xip.ft8")]
pub fn set_time(unix_ms: u64) {
    let offset = unix_ms as i64 - Instant::now().as_millis() as i64;
    if !CLOCK_SET.load(Ordering::Acquire) {
        CLOCK_OFFSET_MS.store(offset, Ordering::Release);
        CLOCK_SET.store(true, Ordering::Release);
        return;
    }
    let current = CLOCK_OFFSET_MS.load(Ordering::Acquire);
    // Small corrections are the network's jitter and change nothing.
    if (offset - current).abs() <= 500 {
        CLOCK_OFFSET_MS.store(offset, Ordering::Release);
        PENDING_OFFSET_MS.store(NO_PENDING, Ordering::Release);
        return;
    }
    let pending = PENDING_OFFSET_MS.swap(offset, Ordering::AcqRel);
    if pending == NO_PENDING || (offset - pending).abs() > 500 {
        defmt::info!("ft8: clock sample {=i64} ms off, waiting for the next", offset - current);
        return;
    }
    // Two polls in a row agree: the slot boundary was in the wrong place.
    PENDING_OFFSET_MS.store(NO_PENDING, Ordering::Release);
    CLOCK_OFFSET_MS.store(offset, Ordering::Release);
    defmt::warn!("ft8: clock moved by {=i64} ms", offset - current);
    FT8.resync.store(true, Ordering::Release);
    FT4.resync.store(true, Ordering::Release);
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
    /// FT4 rather than FT8.
    ft4: bool,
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

    // FT8's figures at the top level, as before FT4 was added; FT4's in an
    // object of their own.
    let _ = write!(out, r#"{{"clock":{},"#, CLOCK_SET.load(Ordering::Relaxed));
    write_channel(out, &FT8);
    let _ = out.push_str(r#","ft4":{"#);
    write_channel(out, &FT4);
    let _ = out.push_str(r#"},"messages":["#);

    // Room for the closing brackets, whatever the last entry costs.
    const RESERVE: usize = 4;
    let mut first = true;
    for e in log.newest() {
        let mut item = heapless::String::<128>::new();
        let _ = write!(
            item,
            r#"{}{{"mode":"{}","slot":{},"dialHz":{},"snr":{},"dt":{},"freq":{},"text":"{}"}}"#,
            if first { "" } else { "," },
            if e.ft4 { "FT4" } else { "FT8" },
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

/// One mode's figures, as the members of a JSON object without its braces.
#[inline(never)]
#[unsafe(link_section = ".xip.ft8")]
fn write_channel(out: &mut heapless::String<4096>, c: &Channel) {
    use core::fmt::Write;
    let _ = write!(
        out,
        r#""enabled":{},"dialHz":{},"state":"{}","slots":{},"lateStarts":{},"overflows":{},"decodeMs":{},"decodeCpuMs":{},"candidates":{},"found":{},"total":{},"level":{}"#,
        c.is_enabled(),
        c.dial_hz.load(Ordering::Relaxed),
        c.state().name(),
        c.slots.load(Ordering::Relaxed),
        c.late_starts.load(Ordering::Relaxed),
        c.overflows.load(Ordering::Relaxed),
        c.decode_ms.load(Ordering::Relaxed),
        c.decode_cpu_us.load(Ordering::Relaxed) / 1000,
        c.candidates.load(Ordering::Relaxed),
        c.found.load(Ordering::Relaxed),
        c.total.load(Ordering::Relaxed),
        c.level.load(Ordering::Relaxed),
    );
}

// ── The modes ───────────────────────────────────────────────────────────────

/// What a receiver needs to know of its mode beyond the decoder's constants.
trait Mode: Protocol {
    /// Tagged on its messages.
    const IS_FT4: bool;

    /// Longest a slot may already have run and still be collected, padded
    /// with silence at the start.
    const LATE_START_MS: u64;

    /// Audio held while a slot is being decoded.
    type Backlog: AsRef<[f32]> + AsMut<[f32]>;

    fn channel() -> &'static Channel;

    /// Room for the work area, if it is free.
    fn borrow() -> Option<*mut Work<Self>>;

    /// Gives back what [`Mode::borrow`] lent.
    fn give_back();
}

impl Mode for Ft8 {
    const IS_FT4: bool = false;
    // A message starts half a second into its slot, so up to a second and a
    // half late loses at most part of the first Costas array, and the
    // message still decodes from the rest.
    const LATE_START_MS: u64 = 1_500;
    type Backlog = [f32; FT8_BACKLOG];

    fn channel() -> &'static Channel {
        &FT8
    }

    fn borrow() -> Option<*mut Work<Self>> {
        crate::rtl_tcp::borrow_tx_buffer().map(|b| b.as_mut_ptr() as *mut Work<Self>)
    }

    fn give_back() {
        crate::rtl_tcp::return_tx_buffer();
    }
}

const _: () = assert!(size_of::<Work<Ft8>>() <= crate::rtl_tcp::TX_LEN);
const _: () = assert!(core::mem::align_of::<Work<Ft8>>() <= 32);

impl Mode for Ft4 {
    const IS_FT4: bool = true;
    // Its symbols are a third as long and the sync search reaches back ten
    // of them, half a second: a slot joined 0.7 s late still finds a message
    // that began 0.2 s before the audio did.
    const LATE_START_MS: u64 = 700;
    type Backlog = [f32; 0];

    fn channel() -> &'static Channel {
        &FT4
    }

    fn borrow() -> Option<*mut Work<Self>> {
        FT4_CLAIMED
            .compare_exchange(false, true, Ordering::AcqRel, Ordering::Acquire)
            .ok()?;
        Some(FT4_AREA.0.get() as *mut Work<Self>)
    }

    fn give_back() {
        FT4_CLAIMED.store(false, Ordering::Release);
    }
}

/// FT4's work area, in OCRAM. `.uninit` is not zeroed at boot; the claim
/// builds it in place.
#[repr(C, align(32))]
struct Ft4Area(core::cell::UnsafeCell<MaybeUninit<Work<Ft4>>>);

// SAFETY: access is serialised by `FT4_CLAIMED`.
unsafe impl Sync for Ft4Area {}

#[unsafe(link_section = ".uninit")]
static FT4_AREA: Ft4Area = Ft4Area(core::cell::UnsafeCell::new(MaybeUninit::uninit()));
static FT4_CLAIMED: AtomicBool = AtomicBool::new(false);

/// The modes' filters, FT8's and then FT4's, in DTCM.
///
/// The work areas are in OCRAM, which has no data cache in front of it on this
/// board: a read there is tens of cycles, and a filter makes three for every
/// tap. With the filters in the work areas the two modes took 65% of the
/// processor between them just listening, and a decode on top of that was more
/// than there was.
struct Fronts([core::cell::UnsafeCell<MaybeUninit<FrontEnd>>; 2]);

// SAFETY: each is used only through its mode's work area, of which there is
// one at a time.
unsafe impl Sync for Fronts {}

static FRONTS: Fronts =
    Fronts([const { core::cell::UnsafeCell::new(MaybeUninit::uninit()) }; 2]);

// ── The work area ───────────────────────────────────────────────────────────

/// Everything a mode's receiver needs while it is on.
struct Work<P: Mode> {
    monitor: Monitor<P>,
    decoder: Decoder<P>,
    calls: CallsignTable,
    /// Not in here with the rest: see [`FRONTS`].
    front: &'static mut FrontEnd,
    backlog: P::Backlog,
}

/// Takes the work area and builds it in place, if it is free.
#[inline(never)]
#[unsafe(link_section = ".xip.ft8")]
fn claim_work<P: Mode>() -> Option<&'static mut Work<P>> {
    let w = P::borrow()?;
    // SAFETY: the area is ours until given back, large enough and aligned
    // enough (checked at compile time for FT8's borrowed buffer, by the type
    // for FT4's), and each field is initialised in place below before the
    // whole is assumed initialised -- through raw pointers, so no reference
    // to uninitialised memory exists. In place because `Work` is up to a
    // quarter of a megabyte: building it as a value would put it on the
    // stack first.
    unsafe {
        Monitor::init(&mut *(core::ptr::addr_of_mut!((*w).monitor) as *mut MaybeUninit<Monitor<P>>));
        core::ptr::addr_of_mut!((*w).decoder).write(Decoder::new());
        core::ptr::addr_of_mut!((*w).calls).write(CallsignTable::new());
        let front = FRONTS.0[P::IS_FT4 as usize].get() as *mut FrontEnd;
        FrontEnd::init(front, P::RATE_NUM, P::RATE_DEN);
        core::ptr::addr_of_mut!((*w).front).write(&mut *front);
        core::ptr::write_bytes(core::ptr::addr_of_mut!((*w).backlog), 0, 1);
        Some(&mut *w)
    }
}

// ── From I/Q to audio ───────────────────────────────────────────────────────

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
    /// Audio rate, `rate_num / rate_den` Hz.
    rate_num: u32,
    rate_den: u32,
    /// Rate and dial offset the filters are built for.
    rate: u32,
    offset_hz: i32,
    decimation: usize,
}

impl FrontEnd {
    /// Builds one in place, unconfigured, for audio at `rate_num / rate_den`
    /// Hz.
    ///
    /// # Safety
    ///
    /// `at` must be valid for writes.
    #[inline(never)]
    #[unsafe(link_section = ".xip.ft8")]
    unsafe fn init(at: *mut Self, rate_num: u32, rate_den: u32) {
        unsafe {
            at.write(Self {
                nco: Nco::new(),
                decimate: FirDecimator::new(1, 0.45),
                channel: FirDecimator::new(1, 0.45),
                ssb: Ssb::new(BANDWIDTH_HZ, rate_num as f32 / rate_den as f32),
                rate_num,
                rate_den,
                rate: 0,
                offset_hz: 0,
                decimation: 0,
            });
        }
    }

    /// Rebuilds the filters if the rate or offset changed. Returns the state
    /// to report if this rate or offset cannot be received.
    #[inline(never)]
    #[unsafe(link_section = ".xip.ft8")]
    fn configure(&mut self, rate: u32, offset_hz: i32) -> Result<(), State> {
        if rate != self.rate {
            self.rate = rate;
            self.offset_hz = i32::MIN;
            self.decimation = 0;
            let scaled = rate as u64 * self.rate_den as u64;
            if scaled % self.rate_num as u64 == 0 {
                let d = (scaled / self.rate_num as u64) as usize;
                if DECIMATION_RANGE.contains(&d) {
                    let audio = self.rate_num as f32 / self.rate_den as f32;
                    self.decimation = d;
                    self.decimate = FirDecimator::new(d, 3_000.0 / rate as f32);
                    self.channel = FirDecimator::new(1, BANDWIDTH_HZ / 2.0 / audio);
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

    /// Filters interleaved I/Q, 8-bit when `stride` is two bytes and 16-bit
    /// when it is four, and returns how many audio samples it gave.
    ///
    /// Once for both modes and both widths, and in instruction memory unlike
    /// the rest: it runs for every sample, and during a decode it and the
    /// decoder would take turns to throw each other out of the cache.
    #[inline(never)]
    fn filter(&mut self, iq: &[u8], stride: usize, audio: &mut [f32; AUDIO_CHUNK]) -> usize {
        let mut n = 0;
        for s in iq.chunks_exact(stride) {
            let sample = match *s {
                [i, q] => demod::from_iq(i, q),
                [i0, i1, q0, q1] => {
                    demod::from_iq16(i16::from_le_bytes([i0, i1]), i16::from_le_bytes([q0, q1]))
                }
                _ => return n,
            };
            if let Some(a) = self.push(sample) {
                audio[n] = a;
                n += 1;
            }
        }
        n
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
    /// Collecting again after a decode, a piece of the backlog at a time.
    CatchingUp,
}

/// The receiver, owned by a sample loop: one for each mode.
///
/// Holds the work areas while a mode is on and gives them back when it is
/// switched off -- or when the loop ends and this is dropped, which is what
/// lets the `rtl_tcp` server have its buffer again.
pub struct Receiver {
    ft8: ModeReceiver<Ft8>,
    ft4: ModeReceiver<Ft4>,
    /// Decoding time earned by the samples received and not yet spent, in
    /// microseconds. Negative after a step that ran over, which a single step
    /// of the decoder can do to a short buffer's share.
    credit_us: i32,
    /// Whose turn it is when both are decoding.
    ft4_next: bool,
}

impl Receiver {
    pub const fn new() -> Self {
        Self { ft8: ModeReceiver::new(), ft4: ModeReceiver::new(), credit_us: 0, ft4_next: false }
    }

    /// Whether there is anything to do: either mode switched on, or still
    /// holding its work area and needing to give it back.
    pub fn is_active(&self) -> bool {
        self.ft8.is_active() || self.ft4.is_active()
    }

    /// Feeds one buffer of interleaved 8-bit I/Q, as an RTL-SDR sends it.
    pub async fn process(&mut self, iq: &[u8], rate: u32, center_hz: u32) {
        self.process_with(iq, 2, rate, center_hz, false).await;
    }

    /// Feeds 16-bit signed I/Q, as a FUNcube Dongle Pro+ sends it. `behind` is
    /// whether another packet is waiting already: decoding is then put off,
    /// since a step can take eleven milliseconds and the queue holds sixteen.
    pub async fn process_iq16(&mut self, iq: &[u8], rate: u32, center_hz: u32, behind: bool) {
        self.process_with(iq, 4, rate, center_hz, behind).await;
    }

    async fn process_with(
        &mut self,
        iq: &[u8],
        stride: usize,
        rate: u32,
        center_hz: u32,
        behind: bool,
    ) {
        let utc = utc_ms(Instant::now());
        let ft8 = self.ft8.take(iq, stride, rate, center_hz, utc);
        let ft4 = self.ft4.take(iq, stride, rate, center_hz, utc);
        if !ft8 && !ft4 {
            self.credit_us = 0;
            return;
        }
        let lasts_us = (iq.len() / stride) as u64 * 1_000_000 / rate.max(1) as u64;
        let earned = (lasts_us as u32 * DECODE_SHARE_TENTHS / 10) as i32;
        self.credit_us = (self.credit_us + earned).min(STEP_BUDGET_US);
        if behind || self.credit_us <= 0 {
            // Buffers may be waiting, and then nothing else in the loop lets
            // the network in.
            let_others_in().await;
            return;
        }
        // In turn when both are decoding, so that no more than one long step
        // passes without a buffer read.
        let budget = Duration::from_micros(self.credit_us as u64);
        self.credit_us -= if ft4 && (self.ft4_next || !ft8) {
            self.ft4_next = false;
            self.ft4.work_some(budget).await
        } else {
            self.ft4_next = true;
            self.ft8.work_some(budget).await
        };
    }
}

impl Default for Receiver {
    fn default() -> Self {
        Self::new()
    }
}

/// One mode's receiver.
struct ModeReceiver<P: Mode> {
    work: Option<&'static mut Work<P>>,
    phase: Phase,
    /// Start of the slot being collected or decoded, Unix milliseconds.
    slot_ms: u64,
    /// The dial the slot is being heard at.
    dial_hz: u32,
    /// Audio held during a decode and until it has been caught up with, and
    /// where in its slot it begins, in samples.
    backlog: Backlog,
    backlog_at: usize,
    backlog_slot_ms: u64,
    backlog_overflowed: bool,
    decode_began: Instant,
    decode_cycles: u64,
    found: u32,
}

impl<P: Mode> ModeReceiver<P> {
    const fn new() -> Self {
        Self {
            work: None,
            phase: Phase::Waiting,
            slot_ms: 0,
            dial_hz: 0,
            backlog: Backlog::new(),
            backlog_at: 0,
            backlog_slot_ms: 0,
            backlog_overflowed: false,
            decode_began: Instant::from_ticks(0),
            decode_cycles: 0,
            found: 0,
        }
    }

    fn is_active(&self) -> bool {
        P::channel().is_enabled() || self.work.is_some()
    }

    /// Audio samples into the slot at `utc`, Unix milliseconds.
    fn samples_into(utc: u64) -> usize {
        ((utc % P::SLOT_MS as u64) * P::RATE_NUM as u64 / (P::RATE_DEN as u64 * 1000)) as usize
    }

    /// Takes one buffer. Returns whether there is more to do with what has
    /// been taken: a decode, or a backlog to catch up with.
    fn take(
        &mut self,
        iq: &[u8],
        stride: usize,
        rate: u32,
        center_hz: u32,
        utc: Option<u64>,
    ) -> bool {
        let channel = P::channel();
        if !channel.is_enabled() {
            self.release();
            channel.set_state(State::Off);
            return false;
        }
        let Some(utc) = utc else {
            channel.set_state(State::NoClock);
            return false;
        };
        if self.work.is_none() {
            match claim_work::<P>() {
                Some(work) => {
                    if P::IS_FT4 {
                        defmt::info!("ft4: work area claimed, {=usize} bytes", size_of::<Work<P>>());
                    } else {
                        defmt::info!("ft8: buffer borrowed, {=usize} bytes", size_of::<Work<P>>());
                    }
                    self.work = Some(work);
                    self.phase = Phase::Waiting;
                }
                None => {
                    channel.set_state(State::NoBuffer);
                    return false;
                }
            }
        }
        if channel.resync.swap(false, Ordering::AcqRel) {
            self.restart();
        }
        // A slot begun on one band and ended on another is neither's, and what
        // was decoded of it would be listed under the wrong one.
        let dial_hz = channel.dial_hz.load(Ordering::Acquire);
        if dial_hz != self.dial_hz {
            self.dial_hz = dial_hz;
            self.restart();
        }

        let started = crate::cycles::now();
        self.feed(iq, stride, rate, center_hz, utc);
        crate::cycles::FT8.record(started);

        matches!(self.phase, Phase::Decoding | Phase::CatchingUp)
    }

    /// Filters one buffer down to audio and places it: in the waterfall, in
    /// the backlog, or nowhere.
    ///
    /// Out of line and in flash, like [`run_steps`] and for the same reason.
    #[inline(never)]
    #[unsafe(link_section = ".xip.ft8")]
    fn feed(
        &mut self,
        iq: &[u8],
        stride: usize,
        rate: u32,
        center_hz: u32,
        utc: u64,
    ) {
        let offset = self.dial_hz as i64 - center_hz as i64;
        let offset = offset.clamp(i32::MIN as i64, i32::MAX as i64) as i32;
        let front_ok = match self.work.as_mut() {
            Some(w) => w.front.configure(rate, offset),
            None => return,
        };
        if let Err(state) = front_ok {
            P::channel().set_state(state);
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
                n = w.front.filter(part, stride, &mut audio);
            }
            self.take_audio(&audio[..n], utc);
        }
    }

    /// Gives the work area back.
    fn release(&mut self) {
        if self.work.take().is_some() {
            P::give_back();
            if P::IS_FT4 {
                defmt::info!("ft4: work area released");
            } else {
                defmt::info!("ft8: buffer returned");
            }
        }
        self.phase = Phase::Waiting;
    }

    /// Abandons the slot in progress.
    fn restart(&mut self) {
        self.phase = Phase::Waiting;
        self.backlog.clear();
        self.backlog_overflowed = false;
    }

    /// Places audio that ends at `utc`. In flash with [`Self::feed`], which
    /// calls it.
    #[unsafe(link_section = ".xip.ft8")]
    fn take_audio(&mut self, audio: &[f32], utc: u64) {
        let channel = P::channel();
        let Some(w) = self.work.as_mut() else { return };
        let slot_ms = utc - utc % P::SLOT_MS as u64;
        // Where in its slot the first of these samples belongs.
        let into = Self::samples_into(utc).saturating_sub(audio.len());

        match self.phase {
            Phase::Waiting => {
                channel.set_state(State::Waiting);
                if into as u64 * 1000 * P::RATE_DEN as u64 / P::RATE_NUM as u64 > P::LATE_START_MS {
                    return;
                }
                w.monitor.reset();
                self.slot_ms = slot_ms;
                self.phase = Phase::Collecting;
                if into > P::BLOCK_SAMPLES {
                    channel.late_starts.fetch_add(1, Ordering::Relaxed);
                }
                w.monitor.pad_to(into);
                w.monitor.push(audio);
                channel.set_state(State::Collecting);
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
                if into > w.monitor.samples() + P::BLOCK_SAMPLES {
                    w.monitor.pad_to(into);
                }
                w.monitor.push(audio);
                if w.monitor.is_full() {
                    self.begin_decode();
                }
            }
            Phase::Decoding => {
                // The tail of the slot being decoded, which nothing listens
                // to any more, or a mode with no backlog: its next slot is
                // joined late once the decode is over.
                let store = w.backlog.as_mut();
                if slot_ms == self.slot_ms || store.is_empty() {
                    return;
                }
                if self.backlog.is_empty() || slot_ms != self.backlog_slot_ms {
                    self.backlog.clear();
                    self.backlog_at = into;
                    self.backlog_slot_ms = slot_ms;
                }
                let dropped = self.backlog.push(store, audio);
                self.backlog_at += dropped;
                if dropped > 0 && !self.backlog_overflowed {
                    self.backlog_overflowed = true;
                    channel.overflows.fetch_add(1, Ordering::Relaxed);
                }
            }
            // Behind what is there already. It goes down far faster than it
            // grows, so there is room.
            Phase::CatchingUp => {
                self.backlog.push(w.backlog.as_mut(), audio);
            }
        }
    }

    #[inline(never)]
    #[unsafe(link_section = ".xip.ft8")]
    fn begin_decode(&mut self) {
        let Some(w) = self.work.as_mut() else { return };
        let channel = P::channel();
        channel.level.store(mean_level(&w.monitor), Ordering::Relaxed);
        w.decoder.start();
        self.phase = Phase::Decoding;
        self.backlog.clear();
        self.backlog_overflowed = false;
        self.decode_began = Instant::now();
        self.decode_cycles = 0;
        self.found = 0;
        channel.set_state(State::Decoding);
        let _ = (crate::cycles::IQ_READ.take(), crate::cycles::FT8.take(), crate::cycles::FT8_YIELD.take());
    }

    /// Decodes for `budget`, or catches up by one transform, and then lets the
    /// rest of the board in. Returns the microseconds the work took.
    async fn work_some(&mut self, budget: Duration) -> i32 {
        let started = crate::cycles::now();
        if self.phase == Phase::CatchingUp {
            self.catch_up();
            let spent = crate::cycles::now().wrapping_sub(started) as u64;
            let_others_in().await;
            return crate::cycles::micros(spent) as i32;
        }
        let mut heard: heapless::Vec<Entry, 8> = heapless::Vec::new();
        let slot_s = (self.slot_ms / 1000) as u32;
        let done = match self.work.as_mut() {
            Some(w) => run_steps(w, Instant::now() + budget, slot_s, self.dial_hz, &mut heard),
            None => false,
        };
        let spent = crate::cycles::now().wrapping_sub(started) as u64;
        self.decode_cycles += spent;
        crate::cycles::FT8_DECODE.record(started);

        if !heard.is_empty() {
            self.found += heard.len() as u32;
            P::channel().total.fetch_add(heard.len() as u32, Ordering::Relaxed);
            let mut log = LOG.lock().await;
            for e in heard {
                if P::IS_FT4 {
                    defmt::info!("ft4: {=i8} dB {=u16} Hz {=str}", e.snr_db, e.freq_hz, e.text.as_str());
                } else {
                    defmt::info!("ft8: {=i8} dB {=u16} Hz {=str}", e.snr_db, e.freq_hz, e.text.as_str());
                }
                log.push(e);
            }
        }
        if done {
            self.finish_decode();
        }
        // Whether or not anything else is waiting, so that a run of buffers
        // that are always ready cannot keep the executor to this task.
        let_others_in().await;
        crate::cycles::micros(spent) as i32
    }

    #[inline(never)]
    #[unsafe(link_section = ".xip.ft8")]
    fn finish_decode(&mut self) {
        let channel = P::channel();
        channel.slots.fetch_add(1, Ordering::Relaxed);
        channel.found.store(self.found, Ordering::Relaxed);
        let ms = self.decode_began.elapsed().as_millis() as u32;
        let cpu_us = crate::cycles::micros(self.decode_cycles) as u32;
        channel.decode_ms.store(ms, Ordering::Relaxed);
        channel.decode_cpu_us.store(cpu_us, Ordering::Relaxed);
        if P::IS_FT4 {
            defmt::info!(
                "ft4: slot decoded, {=u32} messages, {=u32} ms ({=u32} ms of processor)",
                self.found,
                ms,
                cpu_us / 1000
            );
        } else {
            defmt::info!(
                "ft8: slot decoded, {=u32} messages, {=u32} ms ({=u32} ms of processor)",
                self.found,
                ms,
                cpu_us / 1000
            );
        }

        let (read, packets) = crate::cycles::IQ_READ.take();
        let (feed, _) = crate::cycles::FT8.take();
        let (others, yields) = crate::cycles::FT8_YIELD.take();
        defmt::info!(
            "ft8: meanwhile {=u32} packets, {=u64} us reading, {=u64} us filtering, {=u64} us elsewhere in {=u32} yields",
            packets,
            crate::cycles::micros(read),
            crate::cycles::micros(feed),
            crate::cycles::micros(others),
            yields
        );

        let Some(w) = self.work.as_mut() else { return };
        w.monitor.reset();
        if self.backlog.is_empty() {
            // Finished before the next slot began, or a mode with no backlog.
            self.phase = Phase::Waiting;
            channel.set_state(State::Waiting);
            return;
        }
        // The next slot began during the decode, and the latest of it is in
        // the backlog: all of it, unless the decode took long.
        self.slot_ms = self.backlog_slot_ms;
        self.phase = Phase::CatchingUp;
        w.monitor.pad_to(self.backlog_at);
        channel.set_state(State::Collecting);
    }

    /// Takes from the backlog as much as one transform needs.
    ///
    /// All of it at once was eight transforms and thirty milliseconds, twice
    /// what the queue of samples from a FUNcube holds: every slot decoded cost
    /// a piece of the audio for everyone else.
    #[inline(never)]
    #[unsafe(link_section = ".xip.ft8")]
    fn catch_up(&mut self) {
        let Some(w) = self.work.as_mut() else { return };
        let store = w.backlog.as_ref();
        let piece = self.backlog.front(store, w.monitor.until_transform());
        w.monitor.push(piece);
        self.backlog.pop(store, piece.len());
        if self.backlog.is_empty() {
            self.phase = Phase::Collecting;
        }
    }
}

impl<P: Mode> Drop for ModeReceiver<P> {
    fn drop(&mut self) {
        self.release();
    }
}

/// Lets every other task have a few turns, during a decode.
///
/// One is not enough. A network packet goes out in up to four pieces, and each
/// waits for a turn after the one before it: at a turn for every millisecond
/// of samples, a TCI client got half of its audio.
async fn let_others_in() {
    let started = crate::cycles::now();
    for _ in 0..4 {
        embassy_futures::yield_now().await;
    }
    crate::cycles::FT8_YIELD.record(started);
}

/// Runs decoder steps until `until`, or until `heard` is full. Returns true
/// when the slot is finished.
///
/// Out of line and in flash, on purpose. Everything the decoder does --
/// sync search, soft bits, CRC, unpacking -- is inlined
/// into whatever calls it, and inlined into the sample loop it took 18 KB of
/// instruction memory that is not there. Placed in `.xip` it runs from the
/// QSPI flash through the instruction cache instead, along with everything
/// inlined into it. The cost is the cache's to absorb: the loops are small
/// and run many times over. Belief propagation is the exception, being where
/// the longest steps are: see `ft8::ldpc::decode`.
#[inline(never)]
#[unsafe(link_section = ".xip.ft8")]
fn run_steps<P: Mode>(
    work: &mut Work<P>,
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
                    ft4: P::IS_FT4,
                    snr_db: m.snr_db.clamp(-128.0, 127.0) as i8,
                    // A message is meant to begin half a second in.
                    dt_tenths: tenths(m.time_s - 0.5),
                    freq_hz: m.freq_hz as u16,
                    text: m.text,
                });
            }
            Step::Done => {
                P::channel().candidates.store(decoder.candidates() as u32, Ordering::Relaxed);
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

/// Average waterfall byte, sampled.
fn mean_level<P: Protocol>(monitor: &Monitor<P>) -> u32 {
    let mut sum = 0u32;
    let mut n = 0u32;
    // Every 61st byte is plenty and touches each part of the band.
    for b in monitor.waterfall().iter().step_by(61) {
        sum += *b as u32;
        n += 1;
    }
    sum.checked_div(n).unwrap_or(0)
}
