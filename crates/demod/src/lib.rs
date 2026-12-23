//! Turning I/Q at megasamples per second into audio at tens of kilosamples.
//!
//! # The shape of the chain
//!
//! ```text
//!   I/Q at fs  ->  mix  ->  decimate  ->  demodulate  ->  audio
//! ```
//!
//! The mixer shifts a signal that is offset from the tuned centre down to
//! zero, so a station can be listened to without retuning the hardware --
//! which is what makes clicking a waterfall to listen work.
//!
//! Decimation is where nearly all the arithmetic goes, and it is done in two
//! stages. One stage decimating by fifty would need either far more taps than
//! two stages combined, or a transition band too wide to keep adjacent
//! channels out. Two stages cost less and filter better; this is standard
//! practice and not an optimisation.
//!
//! Cost is proportional to *output* rate, not input: a decimating filter only
//! evaluates the taps at samples it keeps.

#![no_std]

use core::f32::consts::PI;

/// A complex sample.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct C32 {
    pub re: f32,
    pub im: f32,
}

impl C32 {
    pub const fn new(re: f32, im: f32) -> Self {
        Self { re, im }
    }

    #[inline(always)]
    pub fn mul(self, other: Self) -> Self {
        Self {
            re: self.re * other.re - self.im * other.im,
            im: self.re * other.im + self.im * other.re,
        }
    }

    /// Multiplies by the conjugate of `other`, which is the phase *difference*
    /// between the two and the heart of FM demodulation.
    #[inline(always)]
    pub fn mul_conj(self, other: Self) -> Self {
        Self {
            re: self.re * other.re + self.im * other.im,
            im: self.im * other.re - self.re * other.im,
        }
    }

    #[inline(always)]
    pub fn magnitude(self) -> f32 {
        libm::sqrtf(self.re * self.re + self.im * self.im)
    }
}

/// Converts the dongle's offset-binary bytes to complex samples.
///
/// Centred on 127.5 rather than 128: offset binary has no exact zero, and
/// using 128 leaves a DC term that an AM detector hears as a constant tone.
#[inline(always)]
pub fn from_iq(i: u8, q: u8) -> C32 {
    C32::new((i as f32 - 127.5) * (1.0 / 127.5), (q as f32 - 127.5) * (1.0 / 127.5))
}

/// Converts 16-bit signed PCM to complex samples.
///
/// What a FUNcube Dongle Pro+ sends: its I/Q arrives as a stereo audio stream,
/// I in the left channel and Q in the right. Signed two's complement, so
/// unlike the offset-binary form above there is an exact zero and no DC term
/// to remove.
#[inline(always)]
pub fn from_iq16(i: i16, q: i16) -> C32 {
    const SCALE: f32 = 1.0 / 32768.0;
    C32::new(i as f32 * SCALE, q as f32 * SCALE)
}

// ── Oscillator ──────────────────────────────────────────────────────────────

/// One full turn of sine, in 1024 steps.
const SINE_BITS: usize = 10;
const SINE_LEN: usize = 1 << SINE_BITS;

/// The sine table every oscillator reads, computed when the crate is built.
///
/// Each `Nco` used to carry its own copy: five of them on the board -- the
/// audio chain's, the stereo pilot's, the sideband shifter's and one per AIS
/// channel -- which is twenty kilobytes of identical numbers in the scarcest
/// memory there is. Worse, each was built on the stack on its way into place,
/// four kilobytes at a time inside constructors that were already large, and
/// the stack is what ran out.
///
/// Placed in `.data` on the board, which the linker puts in tightly coupled
/// memory, rather than `.rodata`, which it puts in the slower OCRAM: two
/// lookups a sample at two million samples a second is no place for a slow
/// read. On the host it stays wherever the compiler puts it.
#[cfg_attr(target_os = "none", unsafe(link_section = ".data.demod_sine"))]
static SINE: [f32; SINE_LEN] = sine_table();

const fn sine_table() -> [f32; SINE_LEN] {
    let mut table = [0.0f32; SINE_LEN];
    let mut i = 0;
    while i < SINE_LEN {
        table[i] = const_sin(2.0 * core::f64::consts::PI * i as f64 / SINE_LEN as f64) as f32;
        i += 1;
    }
    table
}

/// Sine of `x` in `[0, 2pi)`, for building the table at compile time, where
/// `libm` cannot be called.
///
/// Folded to `[-pi, pi]` and summed as a Taylor series to the 33rd power, whose
/// next term is below 1e-20 there -- far past the f32 the table stores.
const fn const_sin(x: f64) -> f64 {
    let pi = core::f64::consts::PI;
    let x = if x > pi { x - 2.0 * pi } else { x };
    let x2 = x * x;
    let mut term = x;
    let mut sum = x;
    let mut n = 1;
    while n <= 16 {
        term = -term * x2 / ((2 * n) * (2 * n + 1)) as f64;
        sum += term;
        n += 1;
    }
    sum
}

/// Complex oscillator for shifting a signal in frequency.
///
/// Phase is a 32-bit accumulator, so frequency resolution is the sample rate
/// divided by 2^32 -- fractions of a millihertz at any rate used here, and
/// with no drift, since phase never leaves the integer domain.
pub struct Nco {
    phase: u32,
    step: u32,
}

impl Nco {
    pub const fn new() -> Self {
        Self { phase: 0, step: 0 }
    }

    /// Sets the shift in hertz. Negative moves a signal above the centre down
    /// towards it, which is the usual direction.
    pub fn set_frequency(&mut self, hz: f32, sample_rate: f32) {
        let normalised = hz / sample_rate;
        self.step = (normalised * 4_294_967_296.0) as i64 as u32;
    }

    #[inline(always)]
    fn sine(&self, phase: u32) -> f32 {
        SINE[(phase >> (32 - SINE_BITS)) as usize]
    }

    /// Next oscillator sample, advancing the phase.
    #[inline(always)]
    pub fn next(&mut self) -> C32 {
        let phase = self.phase;
        self.phase = self.phase.wrapping_add(self.step);
        // Cosine is sine a quarter turn ahead.
        C32::new(self.sine(phase.wrapping_add(0x4000_0000)), self.sine(phase))
    }

    pub fn reset(&mut self) {
        self.phase = 0;
    }
}

impl Default for Nco {
    fn default() -> Self {
        Self::new()
    }
}

// ── Filtering ───────────────────────────────────────────────────────────────

/// Fills `taps` with a windowed-sinc low-pass.
///
/// `cutoff` is a fraction of the sample rate, so 0.25 means a quarter of the
/// rate. A Hamming window is used: without a window the truncated sinc has
/// sidelobes around -21 dB, which lets adjacent channels straight through.
pub fn lowpass(taps: &mut [f32], cutoff: f32) {
    let n = taps.len();
    let centre = (n - 1) as f32 / 2.0;
    let mut sum = 0.0;

    for (i, tap) in taps.iter_mut().enumerate() {
        let x = i as f32 - centre;
        let sinc = if x == 0.0 {
            2.0 * cutoff
        } else {
            libm::sinf(2.0 * PI * cutoff * x) / (PI * x)
        };
        let window = 0.54 - 0.46 * libm::cosf(2.0 * PI * i as f32 / (n - 1) as f32);
        *tap = sinc * window;
        sum += *tap;
    }

    // Normalised to unity gain at DC, so decimating does not change level.
    if sum != 0.0 {
        for tap in taps.iter_mut() {
            *tap /= sum;
        }
    }
}

/// Adds the products of a run of samples and as many taps, four at a time
/// where there are four.
#[inline(always)]
fn accumulate(mut acc: C32, samples: &[C32], taps: &[f32]) -> C32 {
    let (samples4, samples1) = samples.as_chunks::<4>();
    let (taps4, taps1) = taps.as_chunks::<4>();
    for (s, t) in samples4.iter().zip(taps4) {
        acc.re += s[0].re * t[0];
        acc.im += s[0].im * t[0];
        acc.re += s[1].re * t[1];
        acc.im += s[1].im * t[1];
        acc.re += s[2].re * t[2];
        acc.im += s[2].im * t[2];
        acc.re += s[3].re * t[3];
        acc.im += s[3].im * t[3];
    }
    for (s, t) in samples1.iter().zip(taps1) {
        acc.re += s.re * t;
        acc.im += s.im * t;
    }
    acc
}

/// A decimating FIR over complex samples.
///
/// Only computes an output for samples it keeps, so the cost is the output
/// rate times the tap count -- not the input rate. That is the whole reason a
/// 2.4 MHz stream can be filtered on this processor at all.
pub struct FirDecimator<const TAPS: usize> {
    taps: [f32; TAPS],
    history: [C32; TAPS],
    position: usize,
    factor: usize,
    countdown: usize,
}

impl<const TAPS: usize> FirDecimator<TAPS> {
    pub fn new(factor: usize, cutoff: f32) -> Self {
        let mut taps = [0.0f32; TAPS];
        lowpass(&mut taps, cutoff);
        Self {
            taps,
            history: [C32::default(); TAPS],
            position: 0,
            factor: factor.max(1),
            countdown: factor.max(1),
        }
    }

    /// Feeds one sample, returning an output when one is due.
    #[inline]
    pub fn push(&mut self, sample: C32) -> Option<C32> {
        self.history[self.position] = sample;
        self.position += 1;
        if self.position == TAPS {
            self.position = 0;
        }

        self.countdown -= 1;
        if self.countdown != 0 {
            return None;
        }
        self.countdown = self.factor;

        // Oldest first: from here to the end of the history, then from its
        // start. As two plain runs, since a wrap to check for at every tap
        // cost more than the arithmetic.
        let (newer, older) = self.history.split_at(self.position);
        let (first, rest) = self.taps.split_at(older.len());
        let acc = accumulate(C32::default(), older, first);
        Some(accumulate(acc, newer, rest))
    }

    pub fn factor(&self) -> usize {
        self.factor
    }
}

/// A decimating FIR over real samples, for audio after a discriminator.
///
/// Wide FM has to be demodulated at a rate that contains its deviation --
/// 75 kHz for broadcast -- and the result decimated to an audio rate
/// afterwards. Filtering the *signal* to 48 kHz first would clip it before the
/// discriminator saw it, which distorts rather than merely band-limits.
pub struct RealFirDecimator<const TAPS: usize> {
    taps: [f32; TAPS],
    history: [f32; TAPS],
    position: usize,
    factor: usize,
    countdown: usize,
}

impl<const TAPS: usize> RealFirDecimator<TAPS> {
    pub fn new(factor: usize, cutoff: f32) -> Self {
        let mut taps = [0.0f32; TAPS];
        lowpass(&mut taps, cutoff);
        Self {
            taps,
            history: [0.0; TAPS],
            position: 0,
            factor: factor.max(1),
            countdown: factor.max(1),
        }
    }

    #[inline]
    pub fn push(&mut self, sample: f32) -> Option<f32> {
        self.history[self.position] = sample;
        self.position += 1;
        if self.position == TAPS {
            self.position = 0;
        }

        self.countdown -= 1;
        if self.countdown != 0 {
            return None;
        }
        self.countdown = self.factor;

        let (newer, older) = self.history.split_at(self.position);
        let (first, rest) = self.taps.split_at(older.len());
        let mut acc = 0.0;
        for (s, tap) in older.iter().zip(first).chain(newer.iter().zip(rest)) {
            acc += s * tap;
        }
        Some(acc)
    }
}

// ── Demodulators ────────────────────────────────────────────────────────────

/// Fast two-argument arctangent.
///
/// Accurate to about 0.003 radians, which for FM audio is around 60 dB below
/// full deviation -- inaudible. `libm::atan2f` is far more accurate and far
/// slower, and this runs once per output sample.
#[inline(always)]
pub fn atan2_fast(y: f32, x: f32) -> f32 {
    const COEFF_A: f32 = 0.972_394_2;
    const COEFF_B: f32 = -0.191_957_8;

    if x == 0.0 && y == 0.0 {
        return 0.0;
    }
    let abs_y = libm::fabsf(y);
    let abs_x = libm::fabsf(x);
    let (ratio, offset) = if abs_x >= abs_y {
        (y / x, 0.0)
    } else {
        (-x / y, if y >= 0.0 { PI / 2.0 } else { -PI / 2.0 })
    };
    let angle = COEFF_A * ratio + COEFF_B * ratio * ratio * ratio;
    let angle = angle + offset;
    if x < 0.0 && abs_x >= abs_y {
        if y >= 0.0 {
            angle + PI
        } else {
            angle - PI
        }
    } else {
        angle
    }
}

/// Amplitude demodulation.
///
/// Keeps a slow running mean and subtracts it, because the carrier appears as
/// a large DC term that would otherwise dominate the output and leave the
/// audio riding on an offset.
pub struct Am {
    dc: f32,
}

impl Default for Am {
    fn default() -> Self {
        Self::new()
    }
}

impl Am {
    pub const fn new() -> Self {
        Self { dc: 0.0 }
    }

    #[inline]
    pub fn demodulate(&mut self, sample: C32) -> f32 {
        let magnitude = sample.magnitude();
        // One-pole average, slow enough to track fading but not audio.
        self.dc += (magnitude - self.dc) * 0.0005;
        magnitude - self.dc
    }
}

/// Frequency demodulation by phase difference.
pub struct Fm {
    previous: C32,
    gain: f32,
}

impl Fm {
    /// `deviation` and `sample_rate` set the output scaling so that full
    /// deviation reaches full scale.
    pub fn new(deviation_hz: f32, sample_rate: f32) -> Self {
        Self {
            previous: C32::new(0.0, 0.0),
            gain: sample_rate / (2.0 * PI * deviation_hz),
        }
    }

    #[inline]
    pub fn demodulate(&mut self, sample: C32) -> f32 {
        // The phase advance between consecutive samples is proportional to the
        // instantaneous frequency, which is the modulation.
        let diff = sample.mul_conj(self.previous);
        self.previous = sample;
        atan2_fast(diff.im, diff.re) * self.gain
    }
}

/// Undoes the treble boost a broadcast transmitter applies.
///
/// FM broadcasting pre-emphasises high frequencies before transmission and the
/// receiver must undo it, or everything sounds bright and hissy -- the noise
/// rises with frequency, which is exactly what the pre-emphasis was there to
/// suppress. Europe uses a 50 microsecond time constant, North America 75.
pub struct Deemphasis {
    alpha: f32,
    state: f32,
}

impl Deemphasis {
    /// `tau` in seconds: 50e-6 in Europe, 75e-6 in North America.
    pub fn new(tau: f32, sample_rate: f32) -> Self {
        let dt = 1.0 / sample_rate;
        Self {
            // One pole, from the exact discretisation rather than dt/tau: at
            // audio rates the approximation is close, but this costs one
            // exponential at construction and nothing afterwards.
            alpha: 1.0 - libm::expf(-dt / tau),
            state: 0.0,
        }
    }

    #[inline]
    pub fn process(&mut self, sample: f32) -> f32 {
        self.state += self.alpha * (sample - self.state);
        self.state
    }
}

/// Removes the constant term from an I/Q stream.
///
/// # Why the audio path needs this
///
/// A quadrature receiver leaks its own local oscillator into its mixer, and
/// that leakage lands at exactly zero hertz -- the middle of the tuned span --
/// as a steady offset on I and Q. It is not a signal and it never goes away.
///
/// In AM it is harmless: the magnitude of a constant is a constant, and the
/// audio high-pass removes it. In FM it corrupts the discriminator's idea of
/// where the phasor is. In CW and sideband it is audible and maddening,
/// because those modes translate the tuned centre to a fixed audio pitch: the
/// leakage arrives as a tone that sits at the same frequency however the radio
/// is tuned and whatever is on the air. Measured on a FUNcube Dongle at seven
/// tunings from 7 to 50 MHz, it was 701 Hz at forty thousand times the noise
/// floor, identical at every one of them.
///
/// # Why it is applied before the mixer
///
/// The offset is at the tuner's centre, so it is at zero hertz only until the
/// oscillator moves everything. Removing it afterwards would notch whatever
/// the listener had tuned to instead of the leakage.
///
/// The consequence is a notch at the exact centre of the span. That is
/// unavoidable -- the leakage and a signal there are indistinguishable -- and
/// it is why receivers of this kind are listened to slightly off-centre, which
/// the offset control exists for.
///
/// # Why the estimate moves once per block
///
/// The first version updated the mean on every sample. That is four
/// multiply-adds at the full input rate -- two million a second from an
/// RTL-SDR -- and it measured 178 microseconds of every 1000 on the board,
/// enough on its own to push wide FM in stereo past what the processor has
/// and make the audio stutter. The leakage drifts over seconds, so following
/// it per sample buys nothing: the caller sums each block, [`track`] moves
/// the estimate once with the same 50 Hz corner, and the per-sample work is
/// one subtraction of a constant.
///
/// [`track`]: DcBlock::track
pub struct DcBlock {
    mean: C32,
    sample_rate: f32,
}

/// Corner frequency of the notch, in hertz.
///
/// Wide enough to follow the drift of a warming front end, narrow enough that
/// the hole it leaves is a fraction of the narrowest channel here.
const DC_CORNER_HZ: f32 = 50.0;

impl DcBlock {
    pub fn new(sample_rate: f32) -> Self {
        Self {
            mean: C32::default(),
            sample_rate,
        }
    }

    /// Changes the rate, keeping the estimate: the offset belongs to the
    /// hardware, which has not changed.
    pub fn reconfigure(&mut self, sample_rate: f32) {
        self.sample_rate = sample_rate;
    }

    /// Moves the estimate towards one block's mean, given the block's sum.
    ///
    /// The step follows from how long the block lasts, so the corner stays at
    /// 50 Hz whatever the block size or rate. Call it before removing the
    /// offset from the same block.
    pub fn track(&mut self, sum: C32, count: usize) {
        if count == 0 {
            return;
        }
        let n = count as f32;
        let alpha = 1.0 - libm::expf(-2.0 * PI * DC_CORNER_HZ * n / self.sample_rate);
        self.mean.re += alpha * (sum.re / n - self.mean.re);
        self.mean.im += alpha * (sum.im / n - self.mean.im);
    }

    /// The offset to subtract from every sample of the current block.
    #[inline(always)]
    pub fn offset(&self) -> C32 {
        self.mean
    }
}

/// Noise-operated squelch for narrow FM.
///
/// # What it measures
///
/// Not signal strength. A frequency discriminator fed noise produces a hiss
/// whose power rises with frequency, and a carrier suppresses it -- the
/// stronger the carrier, the quieter the discriminator gets. So the useful
/// measurement is the *noise above the audio band*: loud there means no
/// signal, quiet there means someone is transmitting. That is why this works
/// on a weak-but-clean signal where a strength-based gate would still be shut,
/// and why it needs no reference level for the antenna or the gain setting.
///
/// The band above the audio is measured with two cascaded one-pole high-passes
/// and a rectifier. Two poles rather than one because a single pole only falls
/// at 6 dB per octave, and speech energy at 3 kHz would leak into a 6 kHz
/// measurement enough to hold the squelch open on silence.
///
/// # Averaging and hang
///
/// The rectified noise is averaged with a single time constant in both
/// directions, because what the decision needs is a mean level. An earlier
/// version used a fast release and a slow attack, the way a compressor tracks
/// a peak, and that was wrong in a way worth recording: rectified noise
/// fluctuates down to nearly zero between samples, so an envelope that falls
/// quickly and rises slowly settles on the *troughs* rather than the average.
/// Full-scale hiss then measured as 8 out of 100 and the gate never closed.
///
/// Riding through the gaps is the hang timer's job instead: it holds the gate
/// open after the measurement says to close, so a transmission with pauses in
/// it stays open throughout rather than chattering on every syllable.
///
/// Hysteresis on top of the hang: opening and closing at the same level means
/// a signal sitting exactly at the threshold toggles on every sample.
pub struct NoiseSquelch {
    /// Cascaded low-pass states; the high-pass is the input minus these.
    lp1: f32,
    lp2: f32,
    /// High-pass coefficient, from the cutoff.
    hp_alpha: f32,
    /// Smoothed rectified noise.
    envelope: f32,
    smoothing: f32,
    /// What an open squelch measures on *this* receiver, learned as it runs.
    ///
    /// It is learned only while the gate is shut -- that is, only from audio
    /// believed to be hiss -- and then averaged evenly in both directions.
    ///
    /// Two asymmetric versions came before this and both drifted. Following
    /// the envelope up quickly and down slowly makes a peak follower: it
    /// settles well above the average of a fluctuating signal, so the ordinary
    /// reading sinks and a threshold that worked when it was set does not a
    /// few minutes later. Measured on a FUNcube at 150 MHz, the median reading
    /// fell from 100 to 67 over three minutes.
    ///
    /// The asymmetry existed to stop a long transmission dragging the
    /// reference down to the signal's own quiet level, which would shut the
    /// gate in the middle of it. Learning only while shut achieves that
    /// directly and without the bias -- a transmission opens the gate, which
    /// suspends the learning, so there is nothing to drag -- and an even
    /// average then converges on what an idle channel measures rather than on
    /// its loudest excursion.
    reference: f32,
    reference_track: f32,
    /// 0 = wide open, 100 = tightest. See [`NoiseSquelch::set_threshold`].
    threshold: u8,
    open: bool,
    hang_samples: u32,
    hang: u32,
}

/// Where the noise measurement starts, in hertz.
///
/// Above speech, below the highest frequency the discriminator can deliver.
const NOISE_CUTOFF_HZ: f32 = 6_000.0;

/// The reference starts at nothing and is learned upwards.
///
/// It began as 0.70, measured from an RTL-SDR, and that was wrong twice over.
/// It is not a property of frequency modulation but of the receiver in front
/// of it: a FUNcube Dongle, with a real analogue front end and a 16-bit
/// converter, is roughly twenty times quieter, so against a fixed 0.70 its
/// idle channel measured a *median of 5* out of 100 and the gate never closed
/// at all. Switching the LNA moves it too.
///
/// Starting high was the second mistake, because the reference only falls with
/// a twenty-second time constant: a guess that is too high takes minutes to
/// decay, and every retune reset it to the guess again. Starting at zero costs
/// nothing, since the rise is half a second -- an idle channel is measured
/// almost immediately, and a channel that is busy at that moment corrects
/// itself the first time it goes quiet.
const INITIAL_REFERENCE: f32 = 0.0;

/// The reference must never reach zero, or the level becomes a division by it.
const MIN_REFERENCE: f32 = 1e-6;

impl NoiseSquelch {
    pub fn new(sample_rate: f32) -> Self {
        let dt = 1.0 / sample_rate;
        Self {
            lp1: 0.0,
            lp2: 0.0,
            hp_alpha: 1.0 - libm::expf(-2.0 * PI * NOISE_CUTOFF_HZ * dt),
            envelope: 1.0,
            // Fifteen milliseconds: long enough to average the hiss, short
            // enough that the gate reacts within a syllable.
            smoothing: 1.0 - libm::expf(-dt / 0.015),
            reference: INITIAL_REFERENCE,
            reference_track: 1.0 - libm::expf(-dt / 3.0),
            threshold: 0,
            open: true,
            hang_samples: (sample_rate * 0.25) as u32,
            hang: 0,
        }
    }

    /// Rebuilds for a new sample rate, keeping the threshold and what it has
    /// learned about the receiver.
    ///
    /// The reference survives deliberately. It describes the front end, not
    /// the mode or the rate, and this is called on every retune -- so
    /// discarding it meant the squelch spent its life re-learning and never
    /// arriving, which is most of why it did not work on a FUNcube.
    pub fn reconfigure(&mut self, sample_rate: f32) {
        let threshold = self.threshold;
        let reference = self.reference;
        *self = Self::new(sample_rate);
        self.threshold = threshold;
        self.reference = reference;
    }

    /// 0 leaves the gate open always; 100 demands an almost noiseless signal.
    pub fn set_threshold(&mut self, threshold: u8) {
        self.threshold = threshold.min(100);
    }

    pub fn threshold(&self) -> u8 {
        self.threshold
    }

    /// Measured noise, 0 (silent) to 100 (as loud as this receiver's hiss).
    pub fn level(&self) -> u8 {
        let scaled = self.envelope / self.reference.max(MIN_REFERENCE) * 100.0;
        scaled.clamp(0.0, 100.0) as u8
    }

    /// What an open squelch currently measures, for diagnostics.
    pub fn reference(&self) -> f32 {
        self.reference
    }

    pub fn is_open(&self) -> bool {
        self.open
    }

    /// Feeds one discriminator sample and returns whether audio should pass.
    #[inline]
    pub fn update(&mut self, discriminated: f32) -> bool {
        // Two one-pole low-passes, subtracted from the input to give the
        // high-pass. Cheaper than a biquad and needs no history of the input.
        self.lp1 += self.hp_alpha * (discriminated - self.lp1);
        let once = discriminated - self.lp1;
        self.lp2 += self.hp_alpha * (once - self.lp2);
        let noise = libm::fabsf(once - self.lp2);

        self.envelope += self.smoothing * (noise - self.envelope);

        // A threshold of zero is off rather than "open at any noise level",
        // so that the control has a definite disabled position. The reference
        // is still learned, so that turning the squelch on works immediately
        // instead of needing a quiet channel first.
        if self.threshold == 0 {
            self.open = true;
            self.learn();
            return true;
        }

        let level = self.level() as i16;
        let close_above = 100 - self.threshold as i16;
        if self.open {
            // Hysteresis of four counts, then the hang timer.
            if level > close_above + 4 {
                if self.hang >= self.hang_samples {
                    self.open = false;
                    self.hang = 0;
                } else {
                    self.hang += 1;
                }
            } else {
                self.hang = 0;
            }
        } else if level <= close_above {
            self.open = true;
            self.hang = 0;
        }

        // Only while shut: see the note on `reference`.
        if !self.open {
            self.learn();
        }
        self.open
    }

    /// Moves the reference towards what is currently being measured.
    #[inline]
    fn learn(&mut self) {
        self.reference += self.reference_track * (self.envelope - self.reference);
    }
}

/// Recovers the 38 kHz subcarrier of an FM stereo multiplex.
///
/// # What is in the signal
///
/// After the discriminator a broadcast station carries the mono sum below
/// 15 kHz, a 19 kHz pilot tone, and the left-minus-right difference as a
/// suppressed-carrier double sideband around 38 kHz. Recovering the difference
/// needs a 38 kHz carrier of the *right phase*, and the only reference is the
/// pilot at exactly half that frequency.
///
/// # Why a loop rather than a filter
///
/// Bandpassing the pilot and doubling it is simpler and worse: any phase error
/// in the regenerated carrier leaks one channel into the other, and a fixed
/// filter's phase shifts with the smallest frequency error. A phase-locked
/// loop tracks the pilot instead, so the carrier stays in phase with it.
/// A two-pole resonator, used to isolate the pilot before the loop sees it.
///
/// Without it the phase detector is driven by the programme audio, which is
/// ten times the pilot's amplitude and swamps it: the loop is dragged around
/// by the music and a mono station reads almost the same as a stereo one.
struct Bandpass {
    b0: f32,
    b2: f32,
    a1: f32,
    a2: f32,
    x1: f32,
    x2: f32,
    y1: f32,
    y2: f32,
}

impl Bandpass {
    fn new(centre: f32, q: f32, sample_rate: f32) -> Self {
        let w0 = 2.0 * core::f32::consts::PI * centre / sample_rate;
        let (sin_w0, cos_w0) = (libm::sinf(w0), libm::cosf(w0));
        let alpha = sin_w0 / (2.0 * q);
        let a0 = 1.0 + alpha;
        Self {
            b0: alpha / a0,
            b2: -alpha / a0,
            a1: -2.0 * cos_w0 / a0,
            a2: (1.0 - alpha) / a0,
            x1: 0.0,
            x2: 0.0,
            y1: 0.0,
            y2: 0.0,
        }
    }

    #[inline(always)]
    fn process(&mut self, x: f32) -> f32 {
        let y = self.b0 * x + self.b2 * self.x2 - self.a1 * self.y1 - self.a2 * self.y2;
        self.x2 = self.x1;
        self.x1 = x;
        self.y2 = self.y1;
        self.y1 = y;
        y
    }
}

pub struct StereoPilot {
    /// Isolates the pilot from the programme audio and the difference channel.
    filter: Bandpass,
    /// Table-driven oscillator. Calling `sinf` and `cosf` per sample instead
    /// costs about nine hundred cycles each once argument reduction is
    /// included, and at a 256 kHz intermediate rate that is more processor
    /// than the whole board has: it measured 141% of a core and left the
    /// executor twelve seconds behind.
    nco: Nco,
    frequency: f32,
    nominal: f32,
    sample_rate: f32,
    /// Smoothed in-phase correlation with the pilot, which is the lock signal.
    lock: f32,
}

impl StereoPilot {
    pub fn new(sample_rate: f32) -> Self {
        let mut nco = Nco::new();
        nco.set_frequency(19_000.0, sample_rate);
        Self {
            // Q of 20 is about 950 Hz wide at 19 kHz: narrow enough to reject
            // the audio below 15 kHz and the difference channel above 23, wide
            // enough that a transmitter slightly off frequency still passes.
            filter: Bandpass::new(19_000.0, 20.0, sample_rate),
            nco,
            frequency: 19_000.0,
            nominal: 19_000.0,
            sample_rate,
            lock: 0.0,
        }
    }

    /// Advances the loop by one sample of the composite signal, returning the
    /// regenerated 38 kHz carrier.
    #[inline]
    pub fn advance(&mut self, composite: f32) -> f32 {
        let pilot = self.filter.process(composite);
        let osc = self.nco.next();

        // Which of these is the error and which the lock signal is not
        // arbitrary. Against a pilot sin(theta) with local phase phi, the
        // product with cos(phi) has a mean of sin(theta - phi) -- zero at lock
        // and signed by which way to move. The product with sin(phi) has a
        // mean of cos(theta - phi), which is *maximum* at lock and so says
        // nothing about direction. Swapping them locks the loop in quadrature
        // and the doubled carrier comes out inverted: left and right change
        // places.
        let error = pilot * osc.re;
        let inphase = pilot * osc.im;

        // Proportional and integral terms for a loop bandwidth of roughly
        // 50 Hz. Their size follows from the detector's gain, which is half
        // the pilot amplitude -- about 0.05, since the pilot is a tenth of the
        // composite. Constants of order ten leave the loop far too slack: it
        // settles tens of degrees off, and at twice the frequency that is a
        // carrier well out of phase and channels that bleed into each other.
        const PROPORTIONAL: f32 = 2_000.0;
        const INTEGRAL: f32 = 300_000.0;

        self.frequency += INTEGRAL * error / self.sample_rate;
        // Held near the pilot: without a clamp, noise on a mono station walks
        // the oscillator away and it never reacquires when stereo returns.
        self.frequency = self
            .frequency
            .clamp(self.nominal - 100.0, self.nominal + 100.0);
        self.nco
            .set_frequency(self.frequency + PROPORTIONAL * error, self.sample_rate);

        // Averaged, not rectified. Rectifying measures how loud the signal is
        // rather than whether it contains a pilot: a strong mono station reads
        // exactly like a stereo one. Averaging the signed product cancels
        // everything that is not at the oscillator's frequency.
        self.lock += 0.0005 * (inphase - self.lock);

        // sin(2phi) by the double-angle identity, which costs two multiplies
        // rather than another table lookup or -- far worse -- another call to
        // the library.
        //
        // Sine, not cosine. The loop above locks so that `osc.im` is in phase
        // with the pilot; the difference channel rides on the pilot's second
        // harmonic in that same phase, so the carrier to multiply by is
        // sin(2phi) = 2 sin(phi) cos(phi). Regenerating cos(2phi) instead is
        // 90 degrees out: the product with the difference channel averages to
        // nothing, and all that survives into the audio is the noise around
        // 38 kHz. It sounds like stereo costs noise and delivers no width,
        // which is precisely how this was found -- by listening, after a test
        // that generated its own multiplex with the same mistake had passed.
        2.0 * osc.im * osc.re
    }

    /// Whether a pilot is present, and so whether the station is in stereo.
    ///
    /// Compared against the composite's own level by the caller: an absolute
    /// threshold would call a strong mono station stereo and a weak stereo one
    /// mono.
    pub fn lock_level(&self) -> f32 {
        libm::fabsf(self.lock)
    }

    pub fn reset(&mut self) {
        self.filter = Bandpass::new(19_000.0, 20.0, self.sample_rate);
        self.frequency = self.nominal;
        self.nco.set_frequency(self.nominal, self.sample_rate);
        self.lock = 0.0;
    }
}

/// Single-sideband detection, and with a pitch offset, CW.
///
/// # How one detector serves both sidebands
///
/// At complex baseband the upper sideband occupies positive frequencies and
/// the lower occupies negative ones. Conjugating a signal mirrors its
/// spectrum, so a lower-sideband signal becomes an upper-sideband one and the
/// same detector handles it. That is why there is no separate LSB path.
///
/// # Why the filter cannot simply be a low-pass
///
/// A real low-pass keeps both halves of a complex spectrum, so it would pass
/// both sidebands and they would fold on top of each other at the output. The
/// wanted sideband is therefore shifted to straddle zero *before* filtering,
/// where a symmetric low-pass of half the bandwidth keeps it and rejects the
/// other, and shifted back afterwards. That shift back is what this does.
///
/// The pre-filter shift belongs to whatever drives the decimation, since it
/// has to happen before the channel filter; [`Ssb::pre_shift_hz`] computes it.
pub struct Ssb {
    nco: Nco,
    bandwidth: f32,
}

impl Ssb {
    pub fn new(bandwidth_hz: f32, sample_rate: f32) -> Self {
        let mut nco = Nco::new();
        nco.set_frequency(bandwidth_hz / 2.0, sample_rate);
        Self {
            nco,
            bandwidth: bandwidth_hz,
        }
    }

    /// The shift to apply before the channel filter.
    ///
    /// `offset` is where the wanted signal sits relative to the tuned centre,
    /// and `pitch` is the audio frequency a carrier at that offset should
    /// produce -- zero for voice, a few hundred hertz for CW, where the point
    /// is to hear an audible tone rather than silence.
    ///
    /// For the lower sideband the input is conjugated first, which negates the
    /// offset, so the caller passes `lower` and this accounts for it.
    pub fn pre_shift_hz(bandwidth_hz: f32, offset_hz: f32, pitch_hz: f32, lower: bool) -> f32 {
        let effective = if lower { -offset_hz } else { offset_hz };
        pitch_hz - effective - bandwidth_hz / 2.0
    }

    /// Conjugates when the lower sideband is wanted, turning it into the upper.
    #[inline(always)]
    pub fn prepare(sample: C32, lower: bool) -> C32 {
        if lower {
            C32::new(sample.re, -sample.im)
        } else {
            sample
        }
    }

    pub fn bandwidth(&self) -> f32 {
        self.bandwidth
    }

    /// Shifts the filtered sideband back up and takes the real part, which is
    /// the audio.
    #[inline]
    pub fn demodulate(&mut self, sample: C32) -> f32 {
        sample.mul(self.nco.next()).re
    }
}

/// Audio sample rate the chain aims for. The achieved rate is the input rate
/// divided by the decimation, which rarely lands exactly here.
pub const TARGET_RATE: u32 = 48_000;

/// Beat note for CW, in hertz.
///
/// A carrier tuned exactly right produces no audio in SSB. CW offsets it to a
/// tone so the operator hears something; around 700 Hz sits where the ear
/// discriminates well and is comfortable over a long session.
pub const CW_PITCH_HZ: f32 = 700.0;

/// What the detector should do with the signal.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Mode {
    Nfm,
    Wfm,
    Am,
    Usb,
    Lsb,
    Cw,
    /// The sidebands as digital-mode programs want them: wide enough for the
    /// signals they place above what speech needs.
    Digu,
    Digl,
}

impl Mode {
    pub fn from_name(name: &str) -> Option<Self> {
        Some(match name {
            "nfm" => Mode::Nfm,
            "wfm" => Mode::Wfm,
            "am" => Mode::Am,
            "usb" => Mode::Usb,
            "lsb" => Mode::Lsb,
            "cw" => Mode::Cw,
            "digu" => Mode::Digu,
            "digl" => Mode::Digl,
            _ => return None,
        })
    }

    pub fn name(self) -> &'static str {
        match self {
            Mode::Nfm => "nfm",
            Mode::Wfm => "wfm",
            Mode::Am => "am",
            Mode::Usb => "usb",
            Mode::Lsb => "lsb",
            Mode::Cw => "cw",
            Mode::Digu => "digu",
            Mode::Digl => "digl",
        }
    }

    /// Stable code for carrying a mode through an atomic between tasks.
    ///
    /// Written out rather than using `as u32`, so adding a variant fails to
    /// compile here instead of defaulting silently. Extending the enum without
    /// extending the reverse mapping is exactly how USB, LSB and CW first
    /// reached the detector as narrow FM: the command arrived, the chain
    /// reconfigured, and the mode was wrong.
    pub fn code(self) -> u32 {
        match self {
            Mode::Nfm => 0,
            Mode::Wfm => 1,
            Mode::Am => 2,
            Mode::Usb => 3,
            Mode::Lsb => 4,
            Mode::Cw => 5,
            Mode::Digu => 6,
            Mode::Digl => 7,
        }
    }

    pub fn from_code(code: u32) -> Self {
        match code {
            1 => Mode::Wfm,
            2 => Mode::Am,
            3 => Mode::Usb,
            4 => Mode::Lsb,
            5 => Mode::Cw,
            6 => Mode::Digu,
            7 => Mode::Digl,
            _ => Mode::Nfm,
        }
    }

    /// Channel bandwidth.
    pub fn bandwidth_hz(self) -> f32 {
        match self {
            Mode::Nfm => 12_500.0,
            Mode::Wfm => 180_000.0,
            Mode::Am => 8_000.0,
            // Enough for speech; narrower sounds muffled, wider lets the
            // neighbouring signal in, which on a crowded band is worse.
            Mode::Usb | Mode::Lsb => 2_700.0,
            // Narrow enough to pull one signal out of a crowd, which is why
            // CW works at levels voice cannot.
            Mode::Cw => 800.0,
            Mode::Digu | Mode::Digl => 4_000.0,
        }
    }

    /// The rate the detector runs at.
    ///
    /// Wide FM must be demodulated above its deviation; at an audio rate the
    /// channel filter would clip the signal before the discriminator saw it,
    /// which distorts rather than band-limits.
    pub fn if_rate_hz(self) -> u32 {
        match self {
            Mode::Wfm => 240_000,
            _ => TARGET_RATE,
        }
    }

    pub fn deviation_hz(self) -> f32 {
        match self {
            Mode::Wfm => 75_000.0,
            _ => 5_000.0,
        }
    }

    pub fn is_ssb(self) -> bool {
        matches!(self, Mode::Usb | Mode::Lsb | Mode::Cw | Mode::Digu | Mode::Digl)
    }

    /// Whether the wanted sideband lies below the carrier.
    pub fn is_lower(self) -> bool {
        matches!(self, Mode::Lsb | Mode::Digl)
    }

    pub fn pitch_hz(self) -> f32 {
        match self {
            Mode::Cw => CW_PITCH_HZ,
            _ => 0.0,
        }
    }

    /// Output scaling.
    ///
    /// A discriminator can swing a full half-turn of phase on noise, well past
    /// what a real signal uses, so FM is scaled with headroom. Sideband output
    /// is the signal itself rather than a detector's full-scale swing and
    /// needs far more.
    pub fn gain(self) -> f32 {
        match self {
            Mode::Wfm => 5_000.0,
            Mode::Nfm => 8_000.0,
            Mode::Am => 16_000.0,
            Mode::Usb | Mode::Lsb | Mode::Cw | Mode::Digu | Mode::Digl => 20_000.0,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The filter against its definition, through every position of the ring.
    #[test]
    fn a_decimating_filter_is_the_sum_it_should_be() {
        const TAPS: usize = 23;
        let mut taps = [0.0f32; TAPS];
        lowpass(&mut taps, 0.2);
        let x: Vec<C32> =
            (0..300).map(|i| C32::new((i as f32 * 0.7).sin(), (i as f32 * 0.31).cos())).collect();
        let mut complex = FirDecimator::<TAPS>::new(3, 0.2);
        let mut real = RealFirDecimator::<TAPS>::new(3, 0.2);
        let mut outputs = 0;
        for n in 0..x.len() {
            let (c, r) = (complex.push(x[n]), real.push(x[n].re));
            assert_eq!(c.is_some(), (n + 1) % 3 == 0);
            let (Some(c), Some(r)) = (c, r) else { continue };
            let (mut re, mut im) = (0.0f32, 0.0f32);
            for (k, t) in taps.iter().enumerate() {
                if let Some(i) = (n + 1 + k).checked_sub(TAPS) {
                    re += x[i].re * t;
                    im += x[i].im * t;
                }
            }
            assert!((c.re - re).abs() < 1e-5 && (c.im - im).abs() < 1e-5, "at {n}");
            assert!((r - re).abs() < 1e-5, "at {n}");
            outputs += 1;
        }
        assert_eq!(outputs, 100);
    }

    #[test]
    fn signed_iq_maps_zero_to_zero_and_full_scale_to_about_one() {
        let zero = from_iq16(0, 0);
        assert_eq!(zero.re, 0.0);
        assert_eq!(zero.im, 0.0);
        // Signed samples have an exact zero, which offset binary does not --
        // so unlike `from_iq` there is no half-count centring to get wrong.
        let full = from_iq16(i16::MAX, i16::MIN);
        assert!((full.re - 1.0).abs() < 0.001);
        assert!((full.im + 1.0).abs() < 0.001);
    }
    extern crate std;
    use std::vec::Vec;

    const RATE: f32 = 48_000.0;

    fn tone(freq: f32, rate: f32, n: usize) -> Vec<C32> {
        (0..n)
            .map(|i| {
                let phase = 2.0 * PI * freq * i as f32 / rate;
                C32::new(libm::cosf(phase), libm::sinf(phase))
            })
            .collect()
    }

    #[test]
    fn the_oscillator_runs_at_the_requested_frequency() {
        let mut nco = Nco::new();
        nco.set_frequency(1000.0, RATE);
        // Over exactly one period the phase must come back around.
        let period = (RATE / 1000.0) as usize;
        let first = nco.next();
        for _ in 1..period {
            nco.next();
        }
        let after = nco.next();
        assert!((after.re - first.re).abs() < 0.02, "{} vs {}", after.re, first.re);
        assert!((after.im - first.im).abs() < 0.02);
    }

    #[test]
    fn mixing_moves_a_tone_to_zero() {
        // This is what lets a signal offset from centre be listened to without
        // retuning: shift it down by its offset and it sits at DC.
        let mut nco = Nco::new();
        nco.set_frequency(-5000.0, RATE);
        let input = tone(5000.0, RATE, 4096);

        let mut sum = C32::default();
        for s in &input {
            let mixed = s.mul(nco.next());
            sum.re += mixed.re;
            sum.im += mixed.im;
        }
        // A tone at DC has a large mean; anything else averages towards zero.
        let mean = (sum.re * sum.re + sum.im * sum.im).sqrt() / input.len() as f32;
        assert!(mean > 0.9, "mixed tone did not land at DC: mean {mean}");
    }

    #[test]
    fn the_filter_has_unity_gain_at_dc() {
        // Without normalisation, decimating would change the level and every
        // downstream gain would be wrong by the tap sum.
        let mut taps = [0.0f32; 63];
        lowpass(&mut taps, 0.1);
        let sum: f32 = taps.iter().sum();
        assert!((sum - 1.0).abs() < 1e-4, "DC gain {sum}");
    }

    #[test]
    fn the_decimator_emits_one_sample_per_factor() {
        let mut fir = FirDecimator::<32>::new(5, 0.1);
        let mut outputs = 0;
        for _ in 0..500 {
            if fir.push(C32::new(1.0, 0.0)).is_some() {
                outputs += 1;
            }
        }
        assert_eq!(outputs, 100, "500 inputs at factor 5 must give 100 outputs");
    }

    #[test]
    fn the_decimator_passes_dc_and_rejects_out_of_band() {
        // The point of the filter: a signal above the new Nyquist must not
        // fold back into the audio, where it would be an unremovable whistle.
        let mut fir = FirDecimator::<64>::new(10, 0.04);
        let mut passed = 0.0f32;
        for _ in 0..2000 {
            if let Some(out) = fir.push(C32::new(1.0, 0.0)) {
                passed = out.magnitude();
            }
        }
        assert!((passed - 1.0).abs() < 0.05, "DC came through at {passed}");

        // A tone well inside the stop band. The filter's computed response
        // there is about -90 dB, so anything much above the noise means the
        // decimator is not applying the filter it was given.
        //
        // The first outputs are skipped: until the history holds TAPS real
        // samples the filter is convolving partly with zeros, and that
        // transient is far larger than the steady-state stop-band level. An
        // earlier version of this test measured the transient and read it as
        // 25 dB of rejection where the filter actually gives 90.
        let mut fir = FirDecimator::<64>::new(10, 0.04);
        let mut worst = 0.0f32;
        let mut outputs = 0;
        for s in tone(0.25 * RATE, RATE, 4000) {
            if let Some(out) = fir.push(s) {
                outputs += 1;
                if outputs > 16 {
                    worst = worst.max(out.magnitude());
                }
            }
        }
        assert!(worst < 0.001, "stop-band tone survived at {worst}");
    }

    #[test]
    fn the_real_decimator_matches_the_complex_one_on_real_input() {
        // The audio stage must behave identically to the signal stage when fed
        // real samples, or wide FM audio would be filtered differently from
        // narrow.
        let mut real = RealFirDecimator::<32>::new(4, 0.1);
        let mut complex = FirDecimator::<32>::new(4, 0.1);
        for i in 0..400 {
            let v = libm::sinf(i as f32 * 0.05);
            match (real.push(v), complex.push(C32::new(v, 0.0))) {
                (Some(x), Some(y)) => assert!((x - y.re).abs() < 1e-4, "{x} vs {}", y.re),
                (None, None) => {}
                _ => panic!("stages disagreed on when to emit"),
            }
        }
    }

    #[test]
    fn fast_atan2_agrees_with_the_accurate_one() {
        let mut worst = 0.0f32;
        for i in 0..720 {
            let angle = (i as f32 - 360.0) * PI / 360.0;
            let (y, x) = (libm::sinf(angle), libm::cosf(angle));
            let mut error = (atan2_fast(y, x) - libm::atan2f(y, x)).abs();
            // Wrap, since +pi and -pi are the same direction.
            if error > PI {
                error = 2.0 * PI - error;
            }
            worst = worst.max(error);
        }
        assert!(worst < 0.01, "worst error {worst} rad");
    }

    #[test]
    fn fast_atan2_covers_all_four_quadrants() {
        // A sign slip in one quadrant inverts part of the FM audio, which
        // sounds like distortion rather than an obvious fault.
        for (y, x, expected) in [
            (1.0f32, 1.0f32, PI / 4.0),
            (1.0, -1.0, 3.0 * PI / 4.0),
            (-1.0, -1.0, -3.0 * PI / 4.0),
            (-1.0, 1.0, -PI / 4.0),
        ] {
            let got = atan2_fast(y, x);
            assert!((got - expected).abs() < 0.01, "atan2({y},{x}) = {got}, want {expected}");
        }
    }

    #[test]
    fn fm_reports_a_constant_offset_as_a_constant() {
        // A carrier offset by a fixed amount is a constant frequency, so the
        // demodulator must output a steady value -- half of full scale for
        // half the deviation.
        let deviation = 5000.0;
        let mut fm = Fm::new(deviation, RATE);
        let input = tone(deviation / 2.0, RATE, 600);

        let mut outputs = Vec::new();
        for s in input {
            outputs.push(fm.demodulate(s));
        }
        // Skip the first, which has no predecessor to compare against.
        let steady = &outputs[2..];
        let mean: f32 = steady.iter().sum::<f32>() / steady.len() as f32;
        assert!((mean - 0.5).abs() < 0.02, "mean {mean}, expected 0.5");

        let ripple = steady.iter().fold(0.0f32, |acc, v| acc.max((v - mean).abs()));
        assert!(ripple < 0.02, "output is not steady: ripple {ripple}");
    }

    #[test]
    fn fm_sign_follows_the_direction_of_the_offset() {
        let mut up = Fm::new(5000.0, RATE);
        let mut down = Fm::new(5000.0, RATE);
        let mut a = 0.0;
        let mut b = 0.0;
        for s in tone(2000.0, RATE, 200) {
            a = up.demodulate(s);
        }
        for s in tone(-2000.0, RATE, 200) {
            b = down.demodulate(s);
        }
        assert!(a > 0.0 && b < 0.0, "signs wrong: {a} and {b}");
    }

    /// Estimates the dominant frequency of a real signal by counting how often
    /// it crosses zero going upward.
    fn dominant_hz(samples: &[f32], rate: f32) -> f32 {
        let mut crossings = 0;
        for pair in samples.windows(2) {
            if pair[0] <= 0.0 && pair[1] > 0.0 {
                crossings += 1;
            }
        }
        crossings as f32 * rate / samples.len() as f32
    }

    /// Runs a tone at `signal_hz` through the SSB chain and returns the audio
    /// frequency it produces.
    fn ssb_audio_hz(signal_hz: f32, offset_hz: f32, pitch_hz: f32, lower: bool) -> f32 {
        const BW: f32 = 2_700.0;
        let mut pre = Nco::new();
        pre.set_frequency(Ssb::pre_shift_hz(BW, offset_hz, pitch_hz, lower), RATE);
        let mut filter = FirDecimator::<64>::new(1, BW / 2.0 / RATE);
        let mut ssb = Ssb::new(BW, RATE);

        let mut out = Vec::new();
        for s in tone(signal_hz, RATE, 8192) {
            let prepared = Ssb::prepare(s, lower);
            let shifted = prepared.mul(pre.next());
            if let Some(filtered) = filter.push(shifted) {
                out.push(ssb.demodulate(filtered));
            }
        }
        // Skip the filter transient.
        dominant_hz(&out[256..], RATE)
    }

    #[test]
    fn every_mode_survives_the_round_trip_through_an_integer() {
        // The mode travels between tasks as an integer. A variant missing from
        // the reverse mapping silently becomes narrow FM, which presents as a
        // demodulator that ignores the mode selector entirely.
        for mode in [
            Mode::Nfm,
            Mode::Wfm,
            Mode::Am,
            Mode::Usb,
            Mode::Lsb,
            Mode::Cw,
            Mode::Digu,
            Mode::Digl,
        ] {
            assert_eq!(Mode::from_code(mode.code()), mode, "{mode:?} did not round-trip");
            assert_eq!(Mode::from_name(mode.name()), Some(mode), "{mode:?} name");
        }
    }

    #[test]
    fn mode_codes_are_distinct() {
        let modes = [
            Mode::Nfm,
            Mode::Wfm,
            Mode::Am,
            Mode::Usb,
            Mode::Lsb,
            Mode::Cw,
            Mode::Digu,
            Mode::Digl,
        ];
        for (i, a) in modes.iter().enumerate() {
            for b in &modes[i + 1..] {
                assert_ne!(a.code(), b.code(), "{a:?} and {b:?} share a code");
            }
        }
    }

    #[test]
    fn sideband_modes_are_narrow_and_fm_is_not() {
        // A sideband filter wider than a few kilohertz admits the neighbouring
        // signal; a wide-FM filter narrower than the deviation clips it.
        assert!(Mode::Usb.bandwidth_hz() < 4_000.0);
        assert!(Mode::Cw.bandwidth_hz() < Mode::Usb.bandwidth_hz());
        assert!(Mode::Wfm.bandwidth_hz() > 2.0 * Mode::Wfm.deviation_hz());
        assert!(Mode::Wfm.if_rate_hz() as f32 > 2.0 * Mode::Wfm.deviation_hz());
    }

    #[test]
    fn only_cw_has_a_pitch_and_only_lsb_is_lower() {
        assert_eq!(Mode::Cw.pitch_hz(), CW_PITCH_HZ);
        assert_eq!(Mode::Usb.pitch_hz(), 0.0);
        assert!(Mode::Lsb.is_lower());
        assert!(!Mode::Usb.is_lower() && !Mode::Cw.is_lower());
        for m in [Mode::Usb, Mode::Lsb, Mode::Cw] {
            assert!(m.is_ssb(), "{m:?}");
        }
        for m in [Mode::Nfm, Mode::Wfm, Mode::Am] {
            assert!(!m.is_ssb(), "{m:?}");
        }
    }

    #[test]
    fn upper_sideband_maps_frequency_above_the_carrier_to_audio() {
        // A tone 1 kHz above where the receiver is set must come out at 1 kHz.
        let audio = ssb_audio_hz(1_000.0, 0.0, 0.0, false);
        assert!((audio - 1_000.0).abs() < 60.0, "got {audio} Hz");

        let audio = ssb_audio_hz(2_000.0, 0.0, 0.0, false);
        assert!((audio - 2_000.0).abs() < 80.0, "got {audio} Hz");
    }

    #[test]
    fn lower_sideband_maps_frequency_below_the_carrier_to_audio() {
        // The mirror image: a tone 1 kHz *below* gives 1 kHz of audio, and the
        // conjugation is what makes one detector serve both.
        let audio = ssb_audio_hz(-1_000.0, 0.0, 0.0, true);
        assert!((audio - 1_000.0).abs() < 60.0, "got {audio} Hz");
    }

    #[test]
    fn the_wrong_sideband_is_rejected() {
        // A tone on the unwanted side must not appear. Without the pre-shift
        // and half-bandwidth filter both sidebands fold together and every
        // signal is heard twice, mirrored.
        let wanted = ssb_audio_hz(1_000.0, 0.0, 0.0, false);
        assert!(wanted > 800.0, "wanted sideband missing: {wanted}");

        // Same tone, but asking for the lower sideband: it is on the wrong
        // side and should produce little.
        const BW: f32 = 2_700.0;
        let mut pre = Nco::new();
        pre.set_frequency(Ssb::pre_shift_hz(BW, 0.0, 0.0, true), RATE);
        let mut filter = FirDecimator::<64>::new(1, BW / 2.0 / RATE);
        let mut ssb = Ssb::new(BW, RATE);
        let mut worst: f32 = 0.0;
        let mut n = 0;
        for s in tone(1_000.0, RATE, 8192) {
            let prepared = Ssb::prepare(s, true);
            if let Some(f) = filter.push(prepared.mul(pre.next())) {
                n += 1;
                if n > 256 {
                    worst = worst.max(ssb.demodulate(f).abs());
                }
            }
        }
        assert!(worst < 0.1, "wrong sideband leaked at {worst}");
    }

    #[test]
    fn cw_puts_a_carrier_at_the_chosen_pitch() {
        // A carrier exactly on frequency is silent in SSB. CW offsets it to an
        // audible tone, which is the whole point -- without it, tuning a CW
        // signal correctly makes it disappear.
        let silent = ssb_audio_hz(0.0, 0.0, 0.0, false);
        assert!(silent < 60.0, "carrier should be near silent, got {silent} Hz");

        let audible = ssb_audio_hz(0.0, 0.0, 700.0, false);
        assert!((audible - 700.0).abs() < 60.0, "got {audible} Hz, wanted 700");
    }

    #[test]
    fn an_offset_signal_still_lands_at_the_right_pitch() {
        // Listening off-centre must not change the audio frequency: a signal
        // 5 kHz up, selected by offset, sounds the same as one on centre.
        let audio = ssb_audio_hz(5_000.0 + 800.0, 5_000.0, 0.0, false);
        assert!((audio - 800.0).abs() < 60.0, "got {audio} Hz");
    }

    #[test]
    fn deemphasis_attenuates_treble_and_passes_bass() {
        // The point of it: the transmitter boosted the treble, so a receiver
        // that does not cut it back sounds bright and hissy.
        const RATE_HZ: f32 = 48_000.0;
        let level = |freq: f32| {
            let mut d = Deemphasis::new(50e-6, RATE_HZ);
            let mut peak = 0.0f32;
            for i in 0..8000 {
                let x = libm::sinf(2.0 * PI * freq * i as f32 / RATE_HZ);
                let y = d.process(x);
                if i > 4000 {
                    peak = peak.max(libm::fabsf(y));
                }
            }
            peak
        };

        let bass = level(100.0);
        let treble = level(10_000.0);
        assert!(bass > 0.9, "bass attenuated to {bass}");
        // 50 us corners at about 3.2 kHz, so 10 kHz should be well down.
        assert!(treble < 0.4, "treble only reached {treble}");
        assert!(bass > treble * 2.0);
    }

    /// Builds an FM stereo multiplex carrying the given tones on left and
    /// right, exactly as a transmitter composes it.
    fn multiplex(left: f32, right: f32, rate: f32, n: usize) -> Vec<f32> {
        (0..n)
            .map(|i| {
                let t = i as f32 / rate;
                let l = libm::sinf(2.0 * PI * left * t);
                let r = libm::sinf(2.0 * PI * right * t);
                let sum = (l + r) * 0.5;
                let diff = (l - r) * 0.5;
                // Sum at baseband, pilot at 19 kHz, difference on a suppressed
                // carrier at 38 kHz.
                //
                // Both are sines, and that matters: the broadcast subcarrier
                // is the pilot's second harmonic *in phase*, so a receiver
                // that regenerates cos(2 theta) instead of sin(2 theta) is in
                // quadrature and recovers no difference signal at all -- only
                // the noise in that band. Generating this with a cosine hides
                // exactly that mistake, because the test then shares it.
                sum + 0.1 * libm::sinf(2.0 * PI * 19_000.0 * t)
                    + diff * libm::sinf(2.0 * PI * 38_000.0 * t)
            })
            .collect()
    }

    #[test]
    fn the_pilot_loop_locks_and_regenerates_the_subcarrier() {
        // Locked means the regenerated carrier stays in phase with the real
        // 38 kHz one. Correlating the two is the direct check.
        const RATE_HZ: f32 = 240_000.0;
        let mpx = multiplex(1_000.0, 3_000.0, RATE_HZ, 240_000);
        let mut pll = StereoPilot::new(RATE_HZ);

        let mut correlation = 0.0f32;
        let mut reference_power = 0.0f32;
        for (i, sample) in mpx.iter().enumerate() {
            let carrier = pll.advance(*sample);
            if i > 120_000 {
                // The true carrier the transmitter used -- the same sine the
                // multiplex above modulates the difference channel onto, not
                // merely something at 38 kHz. Correlating against a cosine
                // would accept a carrier in quadrature, which carries no
                // difference signal at all.
                let t = i as f32 / RATE_HZ;
                let truth = libm::sinf(2.0 * PI * 38_000.0 * t);
                correlation += carrier * truth;
                reference_power += truth * truth;
            }
        }
        let normalised = correlation / reference_power;
        assert!(
            normalised > 0.8,
            "regenerated carrier correlates only {normalised} with the real one"
        );
        assert!(pll.lock_level() > 0.01, "lock level {}", pll.lock_level());
    }

    #[test]
    fn stereo_separates_the_channels() {
        // The whole purpose: a tone on the left must not appear on the right.
        // Phase error in the regenerated carrier is what breaks this, which is
        // why the loop exists rather than a fixed filter.
        const RATE_HZ: f32 = 240_000.0;
        let mpx = multiplex(1_000.0, 5_000.0, RATE_HZ, 480_000);
        let mut pll = StereoPilot::new(RATE_HZ);

        let mut sum_filter = RealFirDecimator::<64>::new(1, 15_000.0 / RATE_HZ);
        let mut diff_filter = RealFirDecimator::<64>::new(1, 15_000.0 / RATE_HZ);

        let mut left = Vec::new();
        let mut right = Vec::new();
        for (i, sample) in mpx.iter().enumerate() {
            let carrier = pll.advance(*sample);
            let sum = sum_filter.push(*sample).unwrap();
            // Multiplying by the carrier brings the difference to baseband;
            // the factor of two restores what the modulation halved.
            let diff = diff_filter.push(*sample * carrier * 2.0).unwrap();
            if i > 300_000 {
                left.push(sum + diff);
                right.push(sum - diff);
            }
        }

        // Energy of each tone in each channel, by correlation.
        let energy = |data: &[f32], freq: f32, offset: usize| {
            let mut re = 0.0f32;
            let mut im = 0.0f32;
            for (n, v) in data.iter().enumerate() {
                let t = (n + offset) as f32 / RATE_HZ;
                re += v * libm::cosf(2.0 * PI * freq * t);
                im += v * libm::sinf(2.0 * PI * freq * t);
            }
            libm::sqrtf(re * re + im * im) / data.len() as f32
        };

        let l_wanted = energy(&left, 1_000.0, 300_001);
        let l_bleed = energy(&left, 5_000.0, 300_001);
        let r_wanted = energy(&right, 5_000.0, 300_001);
        let r_bleed = energy(&right, 1_000.0, 300_001);

        assert!(l_wanted > 0.1, "left tone missing: {l_wanted}");
        assert!(r_wanted > 0.1, "right tone missing: {r_wanted}");
        // Ten to one is about 20 dB, which is comfortably audible separation
        // and far more than a phase-slipped carrier would give.
        assert!(
            l_wanted > l_bleed * 10.0,
            "right leaked into left: wanted {l_wanted}, bleed {l_bleed}"
        );
        assert!(
            r_wanted > r_bleed * 10.0,
            "left leaked into right: wanted {r_wanted}, bleed {r_bleed}"
        );
    }

    #[test]
    fn a_mono_signal_produces_no_lock() {
        // Without a pilot there is no stereo, and claiming otherwise would
        // decode noise into the difference channel.
        const RATE_HZ: f32 = 240_000.0;
        let mut pll = StereoPilot::new(RATE_HZ);
        let mut stereo = StereoPilot::new(RATE_HZ);
        for i in 0..240_000 {
            let t = i as f32 / RATE_HZ;
            pll.advance(libm::sinf(2.0 * PI * 1_000.0 * t));
        }
        for s in multiplex(1_000.0, 1_000.0, RATE_HZ, 240_000) {
            stereo.advance(s);
        }
        assert!(
            stereo.lock_level() > pll.lock_level() * 3.0,
            "mono {} should be far below stereo {}",
            pll.lock_level(),
            stereo.lock_level()
        );
    }

    #[test]
    fn am_removes_the_carrier_but_keeps_the_modulation() {
        let mut am = Am::new();
        // Unmodulated carrier: after the average settles, the output is zero.
        for _ in 0..20000 {
            am.demodulate(C32::new(0.5, 0.0));
        }
        let quiet = am.demodulate(C32::new(0.5, 0.0));
        assert!(quiet.abs() < 0.01, "carrier leaked through at {quiet}");

        // A step in envelope must appear at the output.
        let loud = am.demodulate(C32::new(0.9, 0.0));
        assert!(loud > 0.3, "modulation did not come through: {loud}");
    }

    #[test]
    fn iq_conversion_centres_on_the_midpoint_between_codes() {
        // 127 and 128 straddle true zero; neither is zero on its own.
        let low = from_iq(127, 127);
        let high = from_iq(128, 128);
        assert!((low.re + high.re).abs() < 1e-6, "not symmetric about zero");
        assert!(from_iq(255, 255).re > 0.99);
        assert!(from_iq(0, 0).re < -0.99);
    }

    /// A crude deterministic noise source, so the test is repeatable.
    fn hiss(seed: &mut u32) -> f32 {
        *seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        (*seed >> 8) as f32 / 8_388_608.0 - 1.0
    }

    const SQ_RATE: f32 = 48_000.0;

    /// Amplitude of a real narrow-FM discriminator with no signal: a phase
    /// step uniform in (-pi, pi] scaled by `Fm`'s gain at this rate.
    const SQ_HISS: f32 = PI * (SQ_RATE / (2.0 * PI * 5_000.0));

    #[test]
    fn noise_reads_high_and_a_clean_tone_reads_low() {
        let mut squelch = NoiseSquelch::new(SQ_RATE);
        let mut seed = 1;
        for _ in 0..SQ_RATE as usize {
            squelch.update(hiss(&mut seed) * SQ_HISS);
        }
        let noisy = squelch.level();

        // A 1 kHz tone is below the 6 kHz measurement band, so it should read
        // as quiet however loud it is -- that is the whole point of measuring
        // noise rather than amplitude.
        //
        // Shown hiss first, because the reading is a proportion of what this
        // receiver's idle channel measures rather than an absolute scale. A
        // squelch that has never heard hiss has no reference to be quiet
        // against, and asking it is meaningless rather than merely untested.
        //
        // With a threshold set, too: the reference is learned only while the
        // gate is shut, so with the squelch switched off it would follow the
        // tone down and the reading would climb back towards full scale. That
        // is correct behaviour and makes the reading meaningless in the one
        // state where nothing reads it.
        let mut squelch = NoiseSquelch::new(SQ_RATE);
        squelch.set_threshold(60);
        let mut seed = 3;
        for _ in 0..SQ_RATE as usize {
            // At this receiver's hiss amplitude, not unity: the reading is a
            // proportion of it, so warming up on something quieter than the
            // real thing flatters the tone by the same factor.
            squelch.update(hiss(&mut seed) * SQ_HISS);
        }
        for n in 0..SQ_RATE as usize {
            let t = n as f32 / SQ_RATE;
            squelch.update(libm::sinf(2.0 * PI * 1_000.0 * t));
        }
        let clean = squelch.level();

        assert!(noisy > 50, "noise should read high, got {noisy}");
        assert!(clean < 10, "a 1 kHz tone should read quiet, got {clean}");
    }

    #[test]
    fn a_threshold_of_zero_never_closes() {
        let mut squelch = NoiseSquelch::new(SQ_RATE);
        squelch.set_threshold(0);
        let mut seed = 7;
        for _ in 0..SQ_RATE as usize {
            assert!(squelch.update(hiss(&mut seed) * SQ_HISS));
        }
    }

    #[test]
    fn it_closes_on_noise_and_reopens_on_signal() {
        let mut squelch = NoiseSquelch::new(SQ_RATE);
        squelch.set_threshold(60);
        let mut seed = 11;
        for _ in 0..SQ_RATE as usize {
            squelch.update(hiss(&mut seed) * SQ_HISS);
        }
        assert!(!squelch.is_open(), "noise should have closed it");

        for n in 0..SQ_RATE as usize {
            let t = n as f32 / SQ_RATE;
            squelch.update(libm::sinf(2.0 * PI * 1_000.0 * t));
        }
        assert!(squelch.is_open(), "a clean tone should have reopened it");
    }

    #[test]
    fn the_hang_timer_rides_through_a_brief_dropout() {
        let mut squelch = NoiseSquelch::new(SQ_RATE);
        squelch.set_threshold(60);
        // Idle first, so the reference is learned and the gate is shut, then a
        // signal to open it -- the order a receiver actually meets them in.
        let mut seed = 13;
        for _ in 0..SQ_RATE as usize {
            squelch.update(hiss(&mut seed) * SQ_HISS);
        }
        assert!(!squelch.is_open(), "hiss should have shut the gate");
        for n in 0..SQ_RATE as usize {
            let t = n as f32 / SQ_RATE;
            squelch.update(libm::sinf(2.0 * PI * 1_000.0 * t));
        }
        assert!(squelch.is_open(), "a signal should have opened it");

        // 50 ms of noise, well inside the 250 ms hang.
        for _ in 0..(SQ_RATE * 0.05) as usize {
            squelch.update(hiss(&mut seed) * SQ_HISS);
        }
        assert!(squelch.is_open(), "a 50 ms dropout should not close the gate");
    }

    #[test]
    fn the_reading_adapts_to_a_quieter_receiver() {
        // The same channel through two front ends an order of magnitude apart
        // in noise -- an RTL-SDR and something like a FUNcube. Both are idle,
        // so both must read as idle, and a signal must still read as a signal
        // on either. Against a fixed scale the quieter one read 2 to 88 where
        // the louder read 96 to 100, and its squelch never closed at all.
        for (name, amp) in [("loud front end", SQ_HISS), ("quiet front end", SQ_HISS / 10.0)] {
            let mut squelch = NoiseSquelch::new(SQ_RATE);
            let mut seed = 5;
            // Seconds, not minutes: the reference rises in half a second.
            for _ in 0..(SQ_RATE as usize * 3) {
                squelch.update(hiss(&mut seed) * amp);
            }
            let idle = squelch.level();

            for n in 0..SQ_RATE as usize {
                let t = n as f32 / SQ_RATE;
                squelch.update(libm::sinf(2.0 * PI * 1_000.0 * t) * amp);
            }
            let signal = squelch.level();

            assert!(idle > 90, "{name}: an idle channel read {idle}");
            assert!(signal < 15, "{name}: a signal read {signal}");
        }
    }

    /// Runs one second of `signal` through the blocker the way the audio
    /// chain does -- sum a block, track, subtract -- and returns the output.
    fn dc_block_blocks(rate: f32, block_len: usize, signal: impl Fn(usize) -> C32) -> Vec<C32> {
        let mut dc = DcBlock::new(rate);
        let mut out = Vec::new();
        let total = rate as usize;
        let mut start = 0;
        while start < total {
            let end = (start + block_len).min(total);
            let mut sum = C32::default();
            for n in start..end {
                let s = signal(n);
                sum.re += s.re;
                sum.im += s.im;
            }
            dc.track(sum, end - start);
            let offset = dc.offset();
            for n in start..end {
                let s = signal(n);
                out.push(C32::new(s.re - offset.re, s.im - offset.im));
            }
            start = end;
        }
        out
    }

    #[test]
    fn the_dc_blocker_removes_a_constant_and_keeps_a_tone() {
        let offset = C32::new(0.30, -0.20);
        // A FUNcube's 1 ms blocks and an RTL-SDR's, which are what the chain
        // is fed: the corner must not depend on either.
        for (rate, block_len) in [(192_000.0f32, 192usize), (2_048_000.0, 2048)] {
            let out = dc_block_blocks(rate, block_len, |_| offset);
            let last = out[out.len() - 1];
            assert!(
                last.re.abs() < 0.001 && last.im.abs() < 0.001,
                "{rate}: a constant should settle to nothing, got {} {}",
                last.re,
                last.im
            );

            // A tone well above the corner passes at full amplitude, offset or
            // not.
            let out = dc_block_blocks(rate, block_len, |n| {
                let phase = 2.0 * PI * 5_000.0 * n as f32 / rate;
                C32::new(libm::cosf(phase) + offset.re, libm::sinf(phase) + offset.im)
            });
            // Skip the settling of the mean estimate.
            let peak = out[out.len() / 2..]
                .iter()
                .map(|s| libm::sqrtf(s.re * s.re + s.im * s.im))
                .fold(0.0f32, f32::max);
            assert!(
                (peak - 1.0).abs() < 0.05,
                "{rate}: a 5 kHz tone should survive, peak was {peak}"
            );
        }
    }

    #[test]
    fn the_dc_blocker_corner_is_the_same_per_block_as_per_sample() {
        // After 1/(2*pi*50) s, about 3.2 ms, a step should be 63% tracked,
        // whether that time is covered in one block or many.
        let rate = 2_048_000.0f32;
        let tau = (rate / (2.0 * PI * DC_CORNER_HZ)) as usize;
        for block_len in [tau, tau / 4] {
            let mut dc = DcBlock::new(rate);
            let mut done = 0;
            while done < tau {
                let n = block_len.min(tau - done);
                dc.track(C32::new(n as f32, 0.0), n);
                done += n;
            }
            let tracked = dc.offset().re;
            assert!(
                (tracked - 0.632).abs() < 0.01,
                "block {block_len}: tracked {tracked} of a unit step"
            );
        }
    }

    #[test]
    fn the_compile_time_sine_table_matches_libm() {
        for (i, &v) in SINE.iter().enumerate() {
            let want = libm::sinf(2.0 * PI * i as f32 / SINE_LEN as f32);
            assert!(
                (v - want).abs() < 1e-6,
                "entry {i}: table {v}, libm {want}"
            );
        }
        // The four quarter points exactly, which the series must not smear.
        assert_eq!(SINE[0], 0.0);
        assert_eq!(SINE[SINE_LEN / 4], 1.0);
        assert!(SINE[SINE_LEN / 2].abs() < 1e-7);
        assert_eq!(SINE[3 * SINE_LEN / 4], -1.0);
    }

}
