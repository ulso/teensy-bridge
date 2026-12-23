//! Demodulated audio, from I/Q to PCM a browser can play.
//!
//! # Running only when someone is listening
//!
//! Unlike the spectrum, which is rate-limited to a few dozen frames a second,
//! audio has to process *every* sample: a skipped buffer is an audible gap.
//! That makes it the most expensive thing on the board, so the chain stays
//! idle until a client connects and stops again when it leaves.
//!
//! # Block size
//!
//! 480 samples, matching the sibling pico-io-bridge's audio path -- 10 ms at
//! 48 kHz, short enough to keep latency low and long enough that per-block
//! overhead does not matter.

use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

pub use demod::Mode;
use demod::{
    Am, DcBlock, Deemphasis, FirDecimator, Fm, Nco, NoiseSquelch, RealFirDecimator, Ssb,
    StereoPilot, TARGET_RATE,
};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_sync::signal::Signal;

/// Samples per block.
pub const BLOCK: usize = 480;

/// Taps per stage. The first runs at a high rate so it is kept short; the
/// second does the sharp channel filtering, where samples are cheap.
const STAGE1_TAPS: usize = 32;
const STAGE2_TAPS: usize = 64;
const AUDIO_TAPS: usize = 32;

/// Taps in the sideband channel filter.
///
/// This is what rejects the opposite sideband, and where it runs matters far
/// more than how many taps it has. A windowed sinc's transition is roughly
/// 3.3/taps of its sample rate, so 64 taps at a 48 kHz IF gives about 2.5 kHz
/// -- which barely attenuates an image a few hundred hertz away. The same
/// filter at 12 kHz gives about 400 Hz.
///
/// The symptom is not a dull edge to the audio, it is a beat. The wanted tone
/// lands at f minus the residual tuning error and the leaked image at f plus
/// it, so the two sum to an amplitude modulation at twice that error. Measured
/// here before this filter existed: sidebands 15.6 dB down at +/-100 Hz, an
/// envelope varying by 25% rms, and a tone carrying only 93% of the audio
/// energy.
const CHANNEL_TAPS: usize = 128;

/// De-emphasis time constant. 50 microseconds is the European standard;
/// North America uses 75.
const DEEMPHASIS_TAU: f32 = 50e-6;

/// Pilot level above which a station is treated as stereo.
const PILOT_THRESHOLD: f32 = 0.004;

/// One block of audio, with the rate needed to play it.
///
/// Always two channels. A mono source writes the same value to both rather
/// than the format changing underneath a listener, which would mean
/// renegotiating with the browser every time a station changes.
#[derive(Clone, Copy)]
pub struct Block {
    pub rate_hz: u32,
    pub stereo: bool,
    /// Interleaved left and right.
    pub samples: [i16; BLOCK * 2],
}

/// Blocks waiting for the network. Four is 40 ms: enough to ride out a pause
/// in the web task, short enough that latency stays low.
static BLOCKS: Channel<CriticalSectionRawMutex, Block, 4> = Channel::new();

/// How many audio sockets are open. A count, not a flag: see `listener_left`.
static LISTENERS: AtomicU32 = AtomicU32::new(0);
/// Whether the listener wants stereo where a station offers it.
static STEREO_WANTED: AtomicBool = AtomicBool::new(true);
/// Whether a pilot is currently being tracked.
static STEREO_LOCKED: AtomicBool = AtomicBool::new(false);
static MODE: AtomicU32 = AtomicU32::new(0);
static OFFSET_HZ: AtomicU32 = AtomicU32::new(0);
static DIRTY: AtomicBool = AtomicBool::new(true);

/// A listener has connected: the chain runs while there is at least one.
pub fn listener_joined() {
    LISTENERS.fetch_add(1, Ordering::AcqRel);
    DIRTY.store(true, Ordering::Release);
}

/// A listener has gone.
///
/// This was a single on/off flag, and that lost audio whenever one listener
/// replaced another. A handler whose client had vanished only found out when
/// it next tried to write -- which was when the new client's arrival restarted
/// the chain -- and then switched the chain off for everyone on its way out.
/// The new client got "connected" and then silence, every time, until the
/// board was reset.
pub fn listener_left() {
    let _ = LISTENERS.try_update(Ordering::AcqRel, Ordering::Acquire, |n| n.checked_sub(1));
    DIRTY.store(true, Ordering::Release);
}

pub fn is_listening() -> bool {
    LISTENERS.load(Ordering::Acquire) > 0 || TAP.on.load(Ordering::Acquire)
}

/// Samples the tap holds: 21 ms, which is twice the longest the sample loop
/// keeps the server waiting.
const TAP_LEN: usize = 1024;

/// A second way out for the audio, for the TCI server.
///
/// Its own, because the web page's queue has one reader: two would get every
/// other block each. And unscaled floating point, because the page's 16-bit
/// samples are scaled for the ear -- the noise of a quiet band is less than
/// one step of them, and the weak signals in it would be rounded away.
///
/// One channel, a ring with one writer and one reader.
struct Tap {
    on: AtomicBool,
    rate_hz: AtomicU32,
    /// Where each has got to in the ring. One place is always left empty, so
    /// that equal means there is nothing to read.
    write_at: AtomicU32,
    read_at: AtomicU32,
    lost: AtomicU32,
    ready: Signal<CriticalSectionRawMutex, ()>,
}

/// The tap's samples. In OCRAM, where a read is slow, because there are few.
#[repr(C, align(32))]
struct TapRing(core::cell::UnsafeCell<core::mem::MaybeUninit<[f32; TAP_LEN]>>);

#[unsafe(link_section = ".uninit")]
static TAP_RING: TapRing = TapRing(core::cell::UnsafeCell::new(core::mem::MaybeUninit::uninit()));

// SAFETY: a sample is touched by the writer before `write_at` passes it and by
// the reader after, and there is one of each -- see `tap_read`.
unsafe impl Sync for TapRing {}

static TAP: Tap = Tap {
    on: AtomicBool::new(false),
    rate_hz: AtomicU32::new(0),
    write_at: AtomicU32::new(0),
    read_at: AtomicU32::new(0),
    lost: AtomicU32::new(0),
    ready: Signal::new(),
};

/// Opens or closes the tap. The chain runs while it is open.
///
/// For the TCI task only, which is its one reader.
pub fn tap(on: bool) {
    if on {
        TAP.read_at.store(TAP.write_at.load(Ordering::Acquire), Ordering::Release);
        TAP.lost.store(0, Ordering::Relaxed);
    }
    TAP.on.store(on, Ordering::Release);
    DIRTY.store(true, Ordering::Release);
}

/// Waits until there may be something to read. Safe to abandon.
pub async fn tap_ready() {
    TAP.ready.wait().await
}

/// Fills `out` from the tap if it holds that much, and gives the rate.
///
/// For the TCI task only, like [`tap`].
pub fn tap_read(out: &mut [f32]) -> Option<u32> {
    let mut at = TAP.read_at.load(Ordering::Relaxed) as usize;
    let end = TAP.write_at.load(Ordering::Acquire) as usize;
    if (end + TAP_LEN - at) % TAP_LEN < out.len() {
        return None;
    }
    for sample in out.iter_mut() {
        // SAFETY: before `write_at`, so the writer is done with it.
        *sample = unsafe { *(TAP_RING.0.get() as *const f32).add(at) };
        at = (at + 1) % TAP_LEN;
    }
    TAP.read_at.store(at as u32, Ordering::Release);
    Some(TAP.rate_hz.load(Ordering::Relaxed))
}

/// Samples dropped because the reader fell behind, since last asked.
pub fn tap_lost() -> u32 {
    TAP.lost.swap(0, Ordering::Relaxed)
}

/// One sample into the tap. Dropped when it is full, as with [`BLOCKS`].
fn tap_write(sample: f32) {
    let at = TAP.write_at.load(Ordering::Relaxed) as usize;
    let next = (at + 1) % TAP_LEN;
    if next == TAP.read_at.load(Ordering::Acquire) as usize {
        TAP.lost.fetch_add(1, Ordering::Relaxed);
        return;
    }
    // SAFETY: not before `read_at`, so the reader is done with it.
    unsafe { *(TAP_RING.0.get() as *mut f32).add(at) = sample };
    TAP.write_at.store(next as u32, Ordering::Release);
}

pub fn set_stereo(on: bool) {
    STEREO_WANTED.store(on, Ordering::Release);
    DIRTY.store(true, Ordering::Release);
}

pub fn stereo_wanted() -> bool {
    STEREO_WANTED.load(Ordering::Acquire)
}

/// Whether a stereo pilot is actually present on the current station.
pub fn stereo_locked() -> bool {
    STEREO_LOCKED.load(Ordering::Acquire)
}

/// Squelch threshold, 0 (open) to 100 (tightest), and what it is doing.
static SQUELCH: core::sync::atomic::AtomicU8 = core::sync::atomic::AtomicU8::new(0);
static SQUELCH_OPEN: AtomicBool = AtomicBool::new(true);
static SQUELCH_LEVEL: core::sync::atomic::AtomicU8 = core::sync::atomic::AtomicU8::new(0);

/// 0 disables the squelch entirely; higher demands a quieter signal.
pub fn set_squelch(threshold: u8) {
    SQUELCH.store(threshold.min(100), Ordering::Release);
    DIRTY.store(true, Ordering::Release);
}

pub fn squelch_threshold() -> u8 {
    SQUELCH.load(Ordering::Acquire)
}

/// Whether audio is currently passing. Meaningful for narrow FM only.
pub fn squelch_open() -> bool {
    SQUELCH_OPEN.load(Ordering::Relaxed)
}

/// Measured noise above the audio band, 0 (quiet) to 100 (full hiss).
///
/// Reported so the threshold can be set by looking at it rather than by
/// guessing: park on a quiet channel to see where the noise sits, then on a
/// signal to see where it drops to, and put the threshold between them.
pub fn squelch_level() -> u8 {
    SQUELCH_LEVEL.load(Ordering::Relaxed)
}

pub fn set_mode(mode: Mode) {
    MODE.store(mode.code(), Ordering::Release);
    DIRTY.store(true, Ordering::Release);
}

pub fn mode() -> Mode {
    Mode::from_code(MODE.load(Ordering::Acquire))
}

/// Offset from the tuned centre, in hertz, of the signal to listen to.
pub fn set_offset(hz: i32) {
    OFFSET_HZ.store(hz as u32, Ordering::Release);
    DIRTY.store(true, Ordering::Release);
}

pub fn offset() -> i32 {
    OFFSET_HZ.load(Ordering::Acquire) as i32
}

pub async fn next_block() -> Block {
    BLOCKS.receive().await
}

/// Empties the queue, so a new listener does not hear the previous one's tail.
pub fn flush() {
    while BLOCKS.try_receive().is_ok() {}
}

/// The processing chain, owned by the sample loop.
pub struct Chain {
    /// Removes the receiver's own oscillator leakage, before anything else
    /// moves it away from zero. See [`DcBlock`].
    dc: DcBlock,
    nco: Nco,
    stage1: FirDecimator<STAGE1_TAPS>,
    stage2: FirDecimator<STAGE2_TAPS>,
    /// Sideband channel filter, run at the IF rate without decimating.
    channel: FirDecimator<CHANNEL_TAPS>,
    /// Whether the decimation stages do anything.
    ///
    /// A stage with a factor of one and a cutoff at the Nyquist limit is an
    /// all-pass: it costs every one of its taps and changes nothing. That is
    /// not a corner case here. Wide FM asks for a 240 kHz IF, and a FUNcube
    /// delivers 192 kHz, so the decimation works out to one and *both* stages
    /// become all-pass -- 32 taps and 64 taps evaluated at the full input
    /// rate, about seventy megaflops spent on nothing. The chain still ran,
    /// which is why this went unnoticed, until switching stereo on added the
    /// pilot and the difference channel and the processor ran out.
    stage1_active: bool,
    stage2_active: bool,
    /// Whether to run the channel filter at all.
    ///
    /// Not a wide cutoff for the other modes -- skipped entirely. A filter
    /// with nothing to reject still costs its taps, and this one runs at the
    /// IF rate: 128 taps at an SSB IF of 48 kHz is six million complex
    /// multiply-accumulates a second, while the same filter at wide FM's
    /// 192 kHz IF is twenty-five million, on top of a chain already sized for
    /// this processor. Leaving it enabled for every mode is what took the
    /// board down when a preset switched it to WFM.
    channel_active: bool,
    audio: RealFirDecimator<AUDIO_TAPS>,
    /// Difference channel, decimated alongside the sum.
    audio_diff: RealFirDecimator<AUDIO_TAPS>,
    pilot: StereoPilot,
    deemphasis: Deemphasis,
    deemphasis_right: Deemphasis,
    am: Am,
    fm: Fm,
    /// Noise gate for narrow FM. Runs at the intermediate rate, on the
    /// discriminator output, because that is where the hiss it measures is.
    squelch: NoiseSquelch,
    ssb: Ssb,
    mode: Mode,
    input_rate: u32,
    if_rate: u32,
    output_rate: u32,
    pending: [i16; BLOCK * 2],
    filled: usize,
}

impl Chain {
    pub fn new(input_rate: u32) -> Self {
        let mut chain = Self {
            dc: DcBlock::new(input_rate as f32),
            nco: Nco::new(),
            stage1: FirDecimator::new(1, 0.25),
            stage2: FirDecimator::new(1, 0.25),
            channel: FirDecimator::new(1, 0.45),
            channel_active: false,
            stage1_active: false,
            stage2_active: false,
            audio: RealFirDecimator::new(1, 0.25),
            audio_diff: RealFirDecimator::new(1, 0.25),
            pilot: StereoPilot::new(TARGET_RATE as f32),
            deemphasis: Deemphasis::new(DEEMPHASIS_TAU, TARGET_RATE as f32),
            deemphasis_right: Deemphasis::new(DEEMPHASIS_TAU, TARGET_RATE as f32),
            am: Am::new(),
            fm: Fm::new(5_000.0, TARGET_RATE as f32),
            squelch: NoiseSquelch::new(TARGET_RATE as f32),
            ssb: Ssb::new(2_700.0, TARGET_RATE as f32),
            mode: Mode::Nfm,
            input_rate,
            if_rate: TARGET_RATE,
            output_rate: TARGET_RATE,
            pending: [0; BLOCK * 2],
            filled: 0,
        };
        chain.reconfigure(input_rate);
        chain
    }

    /// Rebuilds the filters for the current rate, mode and offset.
    ///
    /// The decimation is split as evenly as the factors allow. All of it in
    /// one stage would need a very long filter; too little in the first leaves
    /// the second running at a high rate, which is where the cost is.
    ///
    /// From flash: it runs when someone changes something, and instruction
    /// memory is full.
    #[inline(never)]
    #[unsafe(link_section = ".xip.audio")]
    pub fn reconfigure(&mut self, input_rate: u32) {
        self.input_rate = input_rate;
        self.mode = mode();

        // Decimate to the rate the discriminator wants, not straight to audio.
        let total = (input_rate / self.mode.if_rate_hz()).max(1) as usize;
        let mut first = 1;
        for candidate in (2..=16).rev() {
            if total % candidate == 0 {
                first = candidate;
                break;
            }
        }
        let second = (total / first).max(1);
        self.if_rate = input_rate / (first * second) as u32;

        self.stage1 = FirDecimator::new(first, (0.45 / first as f32).min(0.45));
        self.stage1_active = first > 1;

        // Never wider than the IF rate can carry, whatever the mode asks for.
        // Sideband modes filter at *half* the bandwidth: the wanted sideband
        // has been shifted to straddle zero, so it occupies plus and minus
        // half, and a wider filter would readmit the other sideband.
        let wanted = self.mode.bandwidth_hz();
        let wanted = if self.mode.is_ssb() { wanted / 2.0 } else { wanted };
        let bandwidth = wanted.min(self.if_rate as f32 * 0.45);
        // Stage two only has to decimate cleanly; the channel shaping happens
        // below, where it is cheap and sharp. Asking this stage to do both
        // would tie the channel filter's sharpness to the pre-decimation rate.
        let decimation_cutoff = (0.45 / second as f32).min(0.45);
        self.stage2 = FirDecimator::new(second, decimation_cutoff);
        self.stage2_active = second > 1;

        // The channel filter proper, at the IF rate and without decimating.
        //
        // Only for the sideband modes. FM and AM take their selectivity from
        // stage two and run at IF rates where 128 taps would be expensive for
        // no benefit -- wide FM's IF is 240 kHz, where this would cost more
        // than the rest of the chain together.
        self.channel_active = self.mode.is_ssb();
        if self.channel_active {
            self.channel = FirDecimator::new(1, (bandwidth / self.if_rate as f32).min(0.45));
        }

        // Audio stage, needed only when the IF runs above the audio rate.
        let audio_factor = (self.if_rate / TARGET_RATE).max(1) as usize;
        self.output_rate = self.if_rate / audio_factor as u32;
        // 15 kHz is the top of broadcast FM audio.
        let audio_cutoff = (15_000.0 / self.if_rate as f32).min(0.45);
        self.audio = RealFirDecimator::new(audio_factor, audio_cutoff);

        self.audio_diff = RealFirDecimator::new(audio_factor, audio_cutoff);
        self.pilot = StereoPilot::new(self.if_rate as f32);
        self.deemphasis = Deemphasis::new(DEEMPHASIS_TAU, self.output_rate as f32);
        self.deemphasis_right = Deemphasis::new(DEEMPHASIS_TAU, self.output_rate as f32);
        STEREO_LOCKED.store(false, Ordering::Release);
        self.fm = Fm::new(self.mode.deviation_hz(), self.if_rate as f32);
        self.am = Am::new();
        self.dc.reconfigure(input_rate as f32);
        // Rebuilt at the intermediate rate, which is where it is fed, and the
        // threshold reapplied because rebuilding would otherwise silently
        // reset the user's setting to zero.
        self.squelch.reconfigure(self.if_rate as f32);
        self.squelch.set_threshold(squelch_threshold());
        SQUELCH_OPEN.store(true, Ordering::Relaxed);
        self.ssb = Ssb::new(self.mode.bandwidth_hz(), self.if_rate as f32);

        // Sideband work needs the wanted half shifted across zero *before* the
        // channel filter, since a symmetric low-pass would otherwise keep both
        // halves and fold them together.
        let shift = if self.mode.is_ssb() {
            Ssb::pre_shift_hz(
                self.mode.bandwidth_hz(),
                offset() as f32,
                self.mode.pitch_hz(),
                self.mode.is_lower(),
            )
        } else {
            -(offset() as f32)
        };
        self.nco.set_frequency(shift, input_rate as f32);
        self.filled = 0;

        defmt::info!(
            "audio: {=str} | if {=u32} Hz ({=usize}x{=usize}) -> audio {=u32} Hz (/{=usize}), offset {=i32} Hz",
            self.mode.name(),
            self.if_rate,
            first,
            second,
            self.output_rate,
            audio_factor,
            offset()
        );
    }

    /// Processes one buffer of interleaved 8-bit I/Q.
    pub fn process(&mut self, iq: &[u8]) {
        self.process_with(iq, 2, |pair| demod::from_iq(pair[0], pair[1]));
    }

    /// Feeds 16-bit signed I/Q, as a FUNcube Dongle Pro+ sends it.
    ///
    /// Four bytes per sample rather than two, and signed rather than offset
    /// binary -- so there is an exact zero and no DC term to remove, unlike
    /// the RTL-SDR's format.
    pub fn process_iq16(&mut self, iq: &[u8]) {
        self.process_with(iq, 4, |quad| {
            demod::from_iq16(
                i16::from_le_bytes([quad[0], quad[1]]),
                i16::from_le_bytes([quad[2], quad[3]]),
            )
        });
    }

    /// The chain proper, over whatever sample format the caller decodes.
    ///
    /// Generic over the conversion rather than duplicated per format: every
    /// stage after the first is identical, and two copies of a signal chain
    /// diverge quietly -- a fix applied to one and not the other is invisible
    /// until someone compares the audio.
    fn process_with(&mut self, iq: &[u8], stride: usize, decode: impl Fn(&[u8]) -> demod::C32) {
        if DIRTY.swap(false, Ordering::AcqRel) {
            self.reconfigure(self.input_rate);
        }

        // The receiver's own leakage, removed as a constant and measured over
        // the block on the way through -- see `DcBlock` for why per block and
        // not per sample. The offset applied is the estimate from the blocks
        // before this one: the leakage drifts over seconds, and a separate
        // pass to measure this block first costs a call per sample at this
        // build's optimisation level, which is more than it saves.
        let dc = self.dc.offset();
        let mut sum = demod::C32::default();

        let tapped = TAP.on.load(Ordering::Acquire);
        let lower = self.mode.is_lower();
        for pair in iq.chunks_exact(stride) {
            // Conjugated for the lower sideband, which mirrors the spectrum
            // and turns it into an upper-sideband problem.
            //
            // Blocked before the oscillator, not after: the leakage is at the
            // tuned centre, and the oscillator is what moves it somewhere else.
            let raw = decode(pair);
            sum.re += raw.re;
            sum.im += raw.im;
            let sample = Ssb::prepare(demod::C32::new(raw.re - dc.re, raw.im - dc.im), lower);
            let mixed = sample.mul(self.nco.next());

            let first = if self.stage1_active {
                match self.stage1.push(mixed) {
                    Some(sample) => sample,
                    None => continue,
                }
            } else {
                mixed
            };
            let second = if self.stage2_active {
                match self.stage2.push(first) {
                    Some(sample) => sample,
                    None => continue,
                }
            } else {
                first
            };
            let second = if self.channel_active {
                match self.channel.push(second) {
                    Some(filtered) => filtered,
                    None => continue,
                }
            } else {
                second
            };

            let discriminated = match self.mode {
                Mode::Am => self.am.demodulate(second),
                Mode::Nfm | Mode::Wfm => self.fm.demodulate(second),
                Mode::Usb | Mode::Lsb | Mode::Cw | Mode::Digu | Mode::Digl => {
                    self.ssb.demodulate(second)
                }
            };
            // Narrow FM only. Broadcast FM is a continuous carrier that never
            // wants gating, and the measurement has no meaning for AM or
            // sideband, where there is no discriminator hiss to read. Fed
            // every intermediate-rate sample rather than every audio sample,
            // because the noise it looks for lives above the audio band and
            // decimation is exactly what removes it.
            let passing = self.mode != Mode::Nfm || self.squelch.update(discriminated);

            // Only wide FM carries a stereo multiplex, and only it runs at an
            // intermediate rate high enough to contain the 38 kHz subcarrier.
            let stereo = self.mode == Mode::Wfm && stereo_wanted();
            let difference = if stereo {
                // The regenerated carrier brings the difference channel down
                // to baseband; doubling restores what the modulation halved.
                let carrier = self.pilot.advance(discriminated);
                self.audio_diff.push(discriminated * carrier * 2.0)
            } else {
                None
            };

            let Some(audio) = self.audio.push(discriminated) else {
                continue;
            };

            let locked = stereo && self.pilot.lock_level() > PILOT_THRESHOLD;
            STEREO_LOCKED.store(locked, Ordering::Relaxed);

            let (mut left, mut right) = match (locked, difference) {
                (true, Some(diff)) => (audio + diff, audio - diff),
                _ => (audio, audio),
            };

            // Broadcasters pre-emphasise treble before transmission and the
            // receiver must undo it, or the result is bright and hissy -- the
            // rising noise the pre-emphasis existed to hide. Frequency
            // modulation only; it has no meaning for AM or sideband.
            if matches!(self.mode, Mode::Wfm | Mode::Nfm) {
                left = self.deemphasis.process(left);
                right = self.deemphasis_right.process(right);
            }

            // Muted here rather than earlier so the de-emphasis filters keep
            // running on the noise: stopping them would leave stale state to
            // discharge as a thump the moment the gate reopened.
            if !passing {
                left = 0.0;
                right = 0.0;
            }

            if tapped {
                tap_write((left + right) * 0.5);
            }

            // Clipped rather than wrapped: a loud signal should distort, not
            // invert, which is the difference between "too loud" and "broken".
            let gain = self.mode.gain();
            let at = self.filled * 2;
            self.pending[at] = (left * gain).clamp(-32_767.0, 32_767.0) as i16;
            self.pending[at + 1] = (right * gain).clamp(-32_767.0, 32_767.0) as i16;
            self.filled += 1;

            if self.filled == BLOCK {
                self.filled = 0;
                // Once per block, not per sample: this is for a meter in the
                // web page, and a store on every intermediate-rate sample
                // would cost more than the squelch itself.
                SQUELCH_OPEN.store(passing, Ordering::Relaxed);
                SQUELCH_LEVEL.store(self.squelch.level(), Ordering::Relaxed);
                let block = Block {
                    rate_hz: self.output_rate,
                    stereo: stereo_locked(),
                    samples: self.pending,
                };
                // Dropped rather than awaited: blocking here would stall the
                // sample reader and stop the radio, which costs far more than
                // one lost block of audio.
                let _ = BLOCKS.try_send(block);
            }
        }
        self.dc.track(sum, iq.len() / stride);
        if tapped {
            TAP.rate_hz.store(self.output_rate, Ordering::Relaxed);
            TAP.ready.signal(());
        }
    }
}

