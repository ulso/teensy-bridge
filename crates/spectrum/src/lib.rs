//! Turns raw I/Q samples into a spectrum frame small enough to send to a
//! browser.
//!
//! # Why this runs on the board
//!
//! The sibling pico-io-bridge sends raw PCM to the browser and lets JavaScript
//! do the transform: at 48 kHz mono that is 96 kB/s and entirely reasonable.
//! An RTL-SDR at 2.4 Msps produces 4.8 MB/s, which no browser is going to
//! receive over this link, so the transform happens here and only the result
//! is sent -- about 1 kB per frame instead of 192 kB.
//!
//! # Frame contents
//!
//! One byte per bin, holding magnitude in dB mapped onto a fixed display
//! range. A byte is enough: the display is a waterfall a few hundred pixels
//! tall, and sending f32 would quadruple the traffic to convey precision
//! nobody can see.

#![no_std]

use core::f32::consts::PI;

use microfft::Complex32;

/// Bins per frame. 1024 at 2.4 Msps gives about 2.3 kHz per bin, which
/// resolves an FM station's structure without making frames large.
pub const FFT_LEN: usize = 1024;

/// Bytes of raw I/Q consumed per frame: interleaved 8-bit I and Q.
pub const IQ_BYTES: usize = FFT_LEN * 2;

/// Bottom of the displayed range, in dB relative to full scale.
pub const DB_FLOOR: f32 = -100.0;
/// Top of the displayed range.
pub const DB_CEIL: f32 = 0.0;

/// Precomputed Hann window.
///
/// Without a window, a tone that does not land exactly on a bin smears across
/// the whole span -- spectral leakage -- and a strong carrier drowns the noise
/// floor everywhere. Hann trades a little resolution for around 30 dB better
/// sidelobe suppression, which is what makes a waterfall readable.
pub struct Window {
    coefficients: [f32; FFT_LEN],
}

impl Default for Window {
    fn default() -> Self {
        Self::new()
    }
}

impl Window {
    pub fn new() -> Self {
        let mut coefficients = [0.0f32; FFT_LEN];
        let n = FFT_LEN as f32;
        for (i, c) in coefficients.iter_mut().enumerate() {
            *c = 0.5 * (1.0 - libm::cosf(2.0 * PI * i as f32 / (n - 1.0)));
        }
        Self { coefficients }
    }

    pub fn coefficient(&self, index: usize) -> f32 {
        self.coefficients[index]
    }
}

/// Converts one interleaved 8-bit I/Q block into windowed complex samples.
///
/// The dongle emits offset binary with 128 as zero, so each byte is centred
/// before use. Skipping that leaves a large DC component that shows up as a
/// permanent spike in the middle of the display and is often mistaken for a
/// real carrier.
pub fn to_complex(iq: &[u8], window: &Window, out: &mut [Complex32; FFT_LEN]) {
    debug_assert!(iq.len() >= IQ_BYTES);
    for i in 0..FFT_LEN {
        let w = window.coefficient(i);
        let re = (iq[2 * i] as f32 - 127.5) / 127.5;
        let im = (iq[2 * i + 1] as f32 - 127.5) / 127.5;
        out[i] = Complex32::new(re * w, im * w);
    }
}

/// Bytes of 16-bit I/Q needed for one transform: four per sample.
pub const IQ16_BYTES: usize = FFT_LEN * 4;

/// Windows 16-bit signed I/Q, as a FUNcube Dongle Pro+ sends it.
///
/// Signed two's complement rather than offset binary, so unlike the eight-bit
/// form there is an exact zero and no half-count centring to remove. Getting
/// that wrong leaves a DC term, which on a spectrum display is a permanent
/// spike in the middle of the screen that looks like a strong carrier.
pub fn to_complex_iq16(iq: &[u8], window: &Window, out: &mut [Complex32; FFT_LEN]) {
    debug_assert!(iq.len() >= IQ16_BYTES);
    const SCALE: f32 = 1.0 / 32768.0;

    // Two passes: find this block's mean, then subtract it.
    //
    // A zero-IF receiver puts its local oscillator at the tuned frequency, so
    // the oscillator leaks into its own mixer and self-mixes to zero hertz.
    // That, plus whatever offset the amplifiers and converter contribute,
    // lands as a fixed spike in the middle bin -- always present, unrelated to
    // any signal, and easily the strongest thing on the display. It is not a
    // fault to be fixed in the radio; it is a property of the architecture,
    // removed here.
    //
    // Subtracted before windowing, not after: the window tapers the ends of
    // the block towards zero, so a constant offset becomes the window's own
    // shape rather than a constant, and subtracting a mean afterwards would
    // leave that shape behind as spectral leakage.
    //
    // The mean of one block rather than a filter carried across blocks. Each
    // block is independent here, the offset drifts far more slowly than
    // 40 ms, and a per-block mean cannot go unstable or need a time constant
    // choosing.
    let mut sum_re = 0.0f32;
    let mut sum_im = 0.0f32;
    for i in 0..FFT_LEN {
        let at = 4 * i;
        sum_re += i16::from_le_bytes([iq[at], iq[at + 1]]) as f32;
        sum_im += i16::from_le_bytes([iq[at + 2], iq[at + 3]]) as f32;
    }
    let mean_re = sum_re / FFT_LEN as f32;
    let mean_im = sum_im / FFT_LEN as f32;

    for i in 0..FFT_LEN {
        let w = window.coefficient(i);
        let at = 4 * i;
        let re = (i16::from_le_bytes([iq[at], iq[at + 1]]) as f32 - mean_re) * SCALE;
        let im = (i16::from_le_bytes([iq[at + 2], iq[at + 3]]) as f32 - mean_im) * SCALE;
        out[i] = Complex32::new(re * w, im * w);
    }
}

/// Runs the transform in place and writes one byte per bin.
///
/// Output is in display order: negative frequencies first, DC in the middle,
/// positive frequencies last. The transform produces DC at index 0 with
/// negative frequencies in the upper half, so the halves are swapped -- a
/// spectrum drawn without that swap appears split down the middle with the
/// centre frequency at both edges.
pub fn frame(samples: &mut [Complex32; FFT_LEN], out: &mut [u8; FFT_LEN]) {
    let spectrum = microfft::complex::cfft_1024(samples);

    let half = FFT_LEN / 2;
    for (i, bin) in spectrum.iter().enumerate() {
        // Power rather than amplitude, so the dB conversion is 10*log10.
        let power = bin.re * bin.re + bin.im * bin.im;
        let db = if power > 0.0 {
            10.0 * libm::log10f(power / (FFT_LEN * FFT_LEN) as f32)
        } else {
            DB_FLOOR
        };
        let shifted = if i < half { i + half } else { i - half };
        out[shifted] = quantise(db);
    }
}

/// Maps a dB value onto a byte, clamping to the display range.
///
/// Clamped rather than wrapped: a signal above the ceiling should peg the
/// display, not reappear at the bottom looking like noise.
pub fn quantise(db: f32) -> u8 {
    let clamped = if db < DB_FLOOR {
        DB_FLOOR
    } else if db > DB_CEIL {
        DB_CEIL
    } else {
        db
    };
    let scaled = (clamped - DB_FLOOR) / (DB_CEIL - DB_FLOOR) * 255.0;
    scaled as u8
}

/// Recovers the dB value a byte represents. The inverse of [`quantise`],
/// within one step.
pub fn dequantise(byte: u8) -> f32 {
    DB_FLOOR + (byte as f32 / 255.0) * (DB_CEIL - DB_FLOOR)
}

/// The frequency a bin represents, relative to the tuned centre.
///
/// Signed: bins below the centre are negative. Callers add the tuned frequency
/// to label an axis.
pub fn bin_offset_hz(bin: usize, sample_rate_hz: u32) -> f32 {
    let half = FFT_LEN as f32 / 2.0;
    (bin as f32 - half) * sample_rate_hz as f32 / FFT_LEN as f32
}

#[cfg(test)]
mod tests {
    use super::*;

    extern crate std;
    use std::vec::Vec;

    /// Builds an interleaved I/Q buffer holding a complex tone at `bin_offset`
    /// bins from centre, in the dongle's offset-binary format.
    fn tone(bin_offset: f32, amplitude: f32) -> Vec<u8> {
        let mut out = Vec::with_capacity(IQ_BYTES);
        for i in 0..FFT_LEN {
            let phase = 2.0 * PI * bin_offset * i as f32 / FFT_LEN as f32;
            let re = amplitude * libm::cosf(phase);
            let im = amplitude * libm::sinf(phase);
            out.push((re * 127.0 + 127.5) as u8);
            out.push((im * 127.0 + 127.5) as u8);
        }
        out
    }

    fn spectrum_of(iq: &[u8]) -> [u8; FFT_LEN] {
        let window = Window::new();
        let mut samples = [Complex32::new(0.0, 0.0); FFT_LEN];
        to_complex(iq, &window, &mut samples);
        let mut out = [0u8; FFT_LEN];
        frame(&mut samples, &mut out);
        out
    }

    fn peak_bin(frame: &[u8; FFT_LEN]) -> usize {
        let mut best = 0;
        for (i, v) in frame.iter().enumerate() {
            if v > &frame[best] {
                best = i;
            }
        }
        best
    }

    #[test]
    fn a_tone_at_dc_lands_in_the_middle() {
        // The centre of the display is the tuned frequency. If the halves were
        // not swapped this would appear at bin 0, i.e. at the left edge.
        let frame = spectrum_of(&tone(0.0, 0.9));
        let peak = peak_bin(&frame);
        assert!(
            (peak as i32 - (FFT_LEN / 2) as i32).abs() <= 1,
            "peak at {peak}, expected centre {}",
            FFT_LEN / 2
        );
    }

    #[test]
    fn a_positive_offset_lands_above_centre_and_negative_below() {
        // Sign errors here mirror the spectrum, which looks entirely plausible
        // until you tune to a station you know and it sits on the wrong side.
        let up = peak_bin(&spectrum_of(&tone(100.0, 0.9)));
        let down = peak_bin(&spectrum_of(&tone(-100.0, 0.9)));
        assert!(up > FFT_LEN / 2, "positive offset landed at {up}");
        assert!(down < FFT_LEN / 2, "negative offset landed at {down}");
        // Symmetric about the centre.
        let centre = FFT_LEN / 2;
        assert!(
            ((up - centre) as i32 - (centre - down) as i32).abs() <= 2,
            "asymmetric: {up} and {down}"
        );
    }

    #[test]
    fn bin_position_tracks_the_requested_offset() {
        for offset in [-300.0f32, -64.0, 32.0, 200.0] {
            let peak = peak_bin(&spectrum_of(&tone(offset, 0.9))) as f32;
            let expected = FFT_LEN as f32 / 2.0 + offset;
            assert!(
                (peak - expected).abs() <= 2.0,
                "offset {offset}: peak {peak}, expected {expected}"
            );
        }
    }

    #[test]
    fn a_stronger_tone_reads_higher() {
        let loud = spectrum_of(&tone(100.0, 0.9));
        let quiet = spectrum_of(&tone(100.0, 0.09));
        let loud_peak = loud[peak_bin(&loud)];
        let quiet_peak = quiet[peak_bin(&quiet)];
        assert!(
            loud_peak > quiet_peak,
            "louder tone read {loud_peak}, quieter {quiet_peak}"
        );
        // Ten times the amplitude is 20 dB, which over a 100 dB range is
        // about 51 counts.
        let delta = loud_peak as i32 - quiet_peak as i32;
        assert!((30..=75).contains(&delta), "delta {delta} counts");
    }

    #[test]
    fn the_window_suppresses_leakage_from_an_off_bin_tone() {
        // A tone exactly between two bins is the worst case. Without a window
        // its energy spreads across the whole span and buries everything else.
        let frame = spectrum_of(&tone(100.5, 0.9));
        let peak = peak_bin(&frame);
        // Well away from the tone the level must be far below the peak.
        let far = frame[(peak + 300) % FFT_LEN];
        assert!(
            (frame[peak] as i32 - far as i32) > 40,
            "leakage: peak {} vs far {}",
            frame[peak],
            far
        );
    }

    #[test]
    fn a_constant_input_is_flat_except_for_the_dc_bin() {
        // Offset binary has no exact zero -- true zero is 127.5, between two
        // codes -- so a constant input always carries half an LSB of DC. That
        // is the centre spike every SDR display shows, and it is correct
        // behaviour rather than a defect.
        //
        // What matters is that it stays *at* DC: energy anywhere else would
        // mean the transform is smearing a constant across the span.
        let frame = spectrum_of(&[128u8; IQ_BYTES]);
        let centre = FFT_LEN / 2;

        assert!(frame[centre] > 80, "the DC offset should be visible at centre");

        for (i, &v) in frame.iter().enumerate() {
            if i.abs_diff(centre) > 4 {
                assert!(v < 40, "bin {i} away from DC reads {v}");
            }
        }
    }

    #[test]
    fn a_zero_mean_input_has_no_dc_spike() {
        // Alternating either side of 127.5 averages to true zero, so even the
        // centre bin should be quiet. This is the check that the centring
        // constant is right: using 128.0 instead of 127.5 would leave a
        // permanent spike no input could cancel.
        let mut iq = [0u8; IQ_BYTES];
        for (i, b) in iq.iter_mut().enumerate() {
            *b = if i % 4 < 2 { 127 } else { 128 };
        }
        let frame = spectrum_of(&iq);
        assert!(
            frame[FFT_LEN / 2] < 40,
            "zero-mean input still shows {} at DC",
            frame[FFT_LEN / 2]
        );
    }

    #[test]
    fn quantisation_clamps_at_both_ends() {
        assert_eq!(quantise(DB_CEIL + 50.0), 255, "above ceiling must peg");
        assert_eq!(quantise(DB_FLOOR - 50.0), 0, "below floor must not wrap");
        assert_eq!(quantise(DB_FLOOR), 0);
        assert_eq!(quantise(DB_CEIL), 255);
    }

    #[test]
    fn quantisation_round_trips_within_one_step() {
        let step = (DB_CEIL - DB_FLOOR) / 255.0;
        for db in [-100.0f32, -75.0, -50.0, -20.0, -1.0] {
            let back = dequantise(quantise(db));
            assert!((back - db).abs() <= step, "{db} came back as {back}");
        }
    }

    #[test]
    fn bin_offsets_span_the_sample_rate_and_centre_on_zero() {
        let rate = 2_400_000;
        assert_eq!(bin_offset_hz(FFT_LEN / 2, rate), 0.0, "centre is DC");
        let lowest = bin_offset_hz(0, rate);
        let highest = bin_offset_hz(FFT_LEN - 1, rate);
        assert!((lowest + rate as f32 / 2.0).abs() < 1.0);
        assert!(highest > 0.0 && highest < rate as f32 / 2.0);
        // The span covers the sample rate, which is what the display labels.
        assert!((highest - lowest - rate as f32 * (FFT_LEN - 1) as f32 / FFT_LEN as f32).abs() < 1.0);
    }
}
