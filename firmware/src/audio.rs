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

use demod::{Am, FirDecimator, Fm, Nco, RealFirDecimator};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;

/// Samples per block.
pub const BLOCK: usize = 480;

/// Nominal output rate. The real rate is the input rate divided by the chosen
/// decimation, which rarely lands exactly here -- the browser is told the
/// actual figure and resamples.
pub const TARGET_RATE: u32 = 48_000;

/// Taps per stage. The first runs at a high rate so it is kept short; the
/// second does the sharp channel filtering, where samples are cheap.
const STAGE1_TAPS: usize = 32;
const STAGE2_TAPS: usize = 64;
const AUDIO_TAPS: usize = 32;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Mode {
    Nfm,
    Wfm,
    Am,
}

impl Mode {
    pub fn from_name(name: &str) -> Option<Self> {
        match name {
            "nfm" => Some(Mode::Nfm),
            "wfm" => Some(Mode::Wfm),
            "am" => Some(Mode::Am),
            _ => None,
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Mode::Nfm => "nfm",
            Mode::Wfm => "wfm",
            Mode::Am => "am",
        }
    }

    /// Channel bandwidth, which sets the signal filter's cutoff.
    fn bandwidth_hz(self) -> f32 {
        match self {
            Mode::Nfm => 12_500.0,
            // 75 kHz deviation, so the signal filter must pass it undamaged.
            Mode::Wfm => 180_000.0,
            Mode::Am => 8_000.0,
        }
    }

    /// The rate the discriminator runs at.
    ///
    /// Wide FM must be demodulated above its deviation. At an audio rate the
    /// channel filter would clip the signal before the discriminator saw it,
    /// which distorts rather than band-limits. Narrow modes fit within the
    /// audio rate and need no extra stage.
    fn if_rate_hz(self) -> u32 {
        match self {
            Mode::Wfm => 240_000,
            _ => TARGET_RATE,
        }
    }

    fn deviation_hz(self) -> f32 {
        match self {
            Mode::Wfm => 75_000.0,
            _ => 5_000.0,
        }
    }

    /// Output scaling.
    ///
    /// A discriminator can swing to a full half-turn of phase on noise, which
    /// is well beyond the deviation a real signal uses. Scaling so that full
    /// deviation reaches full scale therefore clips on every noise spike --
    /// measured as a crest factor of 27 with the peak pegged. These leave
    /// headroom above nominal deviation instead, and the listener has a volume
    /// control for the rest.
    fn gain(self) -> f32 {
        match self {
            Mode::Wfm => 5_000.0,
            Mode::Nfm => 8_000.0,
            Mode::Am => 16_000.0,
        }
    }
}

/// One block of audio, with the rate needed to play it.
#[derive(Clone, Copy)]
pub struct Block {
    pub rate_hz: u32,
    pub samples: [i16; BLOCK],
}

/// Blocks waiting for the network. Four is 40 ms: enough to ride out a pause
/// in the web task, short enough that latency stays low.
static BLOCKS: Channel<CriticalSectionRawMutex, Block, 4> = Channel::new();

static ENABLED: AtomicBool = AtomicBool::new(false);
static MODE: AtomicU32 = AtomicU32::new(0);
static OFFSET_HZ: AtomicU32 = AtomicU32::new(0);
static DIRTY: AtomicBool = AtomicBool::new(true);

pub fn set_listening(on: bool) {
    ENABLED.store(on, Ordering::Release);
    DIRTY.store(true, Ordering::Release);
}

pub fn is_listening() -> bool {
    ENABLED.load(Ordering::Acquire)
}

pub fn set_mode(mode: Mode) {
    MODE.store(mode as u32, Ordering::Release);
    DIRTY.store(true, Ordering::Release);
}

pub fn mode() -> Mode {
    match MODE.load(Ordering::Acquire) {
        1 => Mode::Wfm,
        2 => Mode::Am,
        _ => Mode::Nfm,
    }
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
    nco: Nco,
    stage1: FirDecimator<STAGE1_TAPS>,
    stage2: FirDecimator<STAGE2_TAPS>,
    audio: RealFirDecimator<AUDIO_TAPS>,
    am: Am,
    fm: Fm,
    mode: Mode,
    input_rate: u32,
    if_rate: u32,
    output_rate: u32,
    pending: [i16; BLOCK],
    filled: usize,
}

impl Chain {
    pub fn new(input_rate: u32) -> Self {
        let mut chain = Self {
            nco: Nco::new(),
            stage1: FirDecimator::new(1, 0.25),
            stage2: FirDecimator::new(1, 0.25),
            audio: RealFirDecimator::new(1, 0.25),
            am: Am::new(),
            fm: Fm::new(5_000.0, TARGET_RATE as f32),
            mode: Mode::Nfm,
            input_rate,
            if_rate: TARGET_RATE,
            output_rate: TARGET_RATE,
            pending: [0; BLOCK],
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

        let intermediate = input_rate as f32 / first as f32;
        self.stage1 = FirDecimator::new(first, (0.45 / first as f32).min(0.45));

        // Never wider than the IF rate can carry, whatever the mode asks for.
        let bandwidth = self.mode.bandwidth_hz().min(self.if_rate as f32 * 0.45);
        self.stage2 = FirDecimator::new(second, (bandwidth / intermediate).min(0.45));

        // Audio stage, needed only when the IF runs above the audio rate.
        let audio_factor = (self.if_rate / TARGET_RATE).max(1) as usize;
        self.output_rate = self.if_rate / audio_factor as u32;
        // 15 kHz is the top of broadcast FM audio.
        let audio_cutoff = (15_000.0 / self.if_rate as f32).min(0.45);
        self.audio = RealFirDecimator::new(audio_factor, audio_cutoff);

        self.fm = Fm::new(self.mode.deviation_hz(), self.if_rate as f32);
        self.am = Am::new();
        self.nco.set_frequency(-(offset() as f32), input_rate as f32);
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

    pub fn output_rate(&self) -> u32 {
        self.output_rate
    }

    /// Processes one buffer of interleaved 8-bit I/Q.
    pub fn process(&mut self, iq: &[u8]) {
        if DIRTY.swap(false, Ordering::AcqRel) {
            self.reconfigure(self.input_rate);
        }

        for pair in iq.chunks_exact(2) {
            let sample = demod::from_iq(pair[0], pair[1]);
            let mixed = sample.mul(self.nco.next());

            let Some(first) = self.stage1.push(mixed) else {
                continue;
            };
            let Some(second) = self.stage2.push(first) else {
                continue;
            };

            let discriminated = match self.mode {
                Mode::Am => self.am.demodulate(second),
                Mode::Nfm | Mode::Wfm => self.fm.demodulate(second),
            };
            let Some(audio) = self.audio.push(discriminated) else {
                continue;
            };

            // Clipped rather than wrapped: a loud signal should distort, not
            // invert, which is the difference between "too loud" and "broken".
            let scaled = (audio * self.mode.gain()).clamp(-32_767.0, 32_767.0) as i16;
            self.pending[self.filled] = scaled;
            self.filled += 1;

            if self.filled == BLOCK {
                self.filled = 0;
                let block = Block {
                    rate_hz: self.output_rate,
                    samples: self.pending,
                };
                // Dropped rather than awaited: blocking here would stall the
                // sample reader and stop the radio, which costs far more than
                // one lost block of audio.
                let _ = BLOCKS.try_send(block);
            }
        }
    }
}
