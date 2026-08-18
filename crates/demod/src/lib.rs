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

// ── Oscillator ──────────────────────────────────────────────────────────────

/// Quarter-wave sine table. A full table would be four times the size for no
/// extra information, and the symmetry costs one comparison per lookup.
const SINE_BITS: usize = 10;
const SINE_LEN: usize = 1 << SINE_BITS;

/// Complex oscillator for shifting a signal in frequency.
///
/// Phase is a 32-bit accumulator, so frequency resolution is the sample rate
/// divided by 2^32 -- fractions of a millihertz at any rate used here, and
/// with no drift, since phase never leaves the integer domain.
pub struct Nco {
    phase: u32,
    step: u32,
    table: [f32; SINE_LEN],
}

impl Nco {
    pub fn new() -> Self {
        let mut table = [0.0f32; SINE_LEN];
        for (i, v) in table.iter_mut().enumerate() {
            *v = libm::sinf(2.0 * PI * i as f32 / SINE_LEN as f32);
        }
        Self {
            phase: 0,
            step: 0,
            table,
        }
    }

    /// Sets the shift in hertz. Negative moves a signal above the centre down
    /// towards it, which is the usual direction.
    pub fn set_frequency(&mut self, hz: f32, sample_rate: f32) {
        let normalised = hz / sample_rate;
        self.step = (normalised * 4_294_967_296.0) as i64 as u32;
    }

    #[inline(always)]
    fn sine(&self, phase: u32) -> f32 {
        self.table[(phase >> (32 - SINE_BITS)) as usize]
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
        self.position = (self.position + 1) % TAPS;

        self.countdown -= 1;
        if self.countdown != 0 {
            return None;
        }
        self.countdown = self.factor;

        let mut acc = C32::default();
        let mut index = self.position;
        for tap in self.taps.iter() {
            let s = self.history[index];
            acc.re += s.re * tap;
            acc.im += s.im * tap;
            index = (index + 1) % TAPS;
        }
        Some(acc)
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
        self.position = (self.position + 1) % TAPS;

        self.countdown -= 1;
        if self.countdown != 0 {
            return None;
        }
        self.countdown = self.factor;

        let mut acc = 0.0;
        let mut index = self.position;
        for tap in self.taps.iter() {
            acc += self.history[index] * tap;
            index = (index + 1) % TAPS;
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

#[cfg(test)]
mod tests {
    use super::*;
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
}
