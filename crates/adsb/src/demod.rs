//! Recovering Mode S frames from raw I/Q.
//!
//! # The signal
//!
//! Pulse position modulation at a megabit per second. Each bit occupies one
//! microsecond split into two half-chips: a pulse in the first half is a one,
//! a pulse in the second half is a zero. A frame is preceded by a preamble of
//! four pulses at 0, 1.0, 3.5 and 4.5 microseconds.
//!
//! There is no carrier to track and no channel to filter, so the whole
//! demodulator is the magnitude of each sample followed by comparisons. That
//! is why this costs a fraction of what audio does despite running at the full
//! sample rate.
//!
//! # Sample rate
//!
//! Anything from 2 Msps upwards works; the windows are computed from the rate
//! rather than hard-coded to sample indices, so 2.4 Msps -- which this board
//! already runs -- needs no special case.

use crate::message::LONG_BYTES;
use libm::ceilf;

/// Bits in a long frame.
pub const LONG_BITS: usize = 112;

/// Microseconds occupied by the preamble.
pub const PREAMBLE_US: f32 = 8.0;

/// Samples a long frame needs, preamble included, at a given rate.
pub fn frame_samples(samples_per_us: f32) -> usize {
    ceilf((PREAMBLE_US + LONG_BITS as f32) * samples_per_us) as usize + 2
}

/// Squared magnitude of one I/Q pair.
///
/// Squared rather than the magnitude itself: the comparisons that follow are
/// all relative, so the square root would cost time and change nothing.
#[inline(always)]
pub fn power(i: u8, q: u8) -> u32 {
    let di = i as i32 - 127;
    let dq = q as i32 - 127;
    (di * di + dq * dq) as u32
}

/// Converts a buffer of interleaved 8-bit I/Q into sample powers.
pub fn power_buffer(iq: &[u8], out: &mut [u32]) -> usize {
    let n = (iq.len() / 2).min(out.len());
    for k in 0..n {
        out[k] = power(iq[2 * k], iq[2 * k + 1]);
    }
    n
}

/// Finds frames in a buffer of sample powers.
pub struct Demodulator {
    samples_per_us: f32,
}

impl Demodulator {
    pub fn new(sample_rate_hz: u32) -> Self {
        Self {
            samples_per_us: sample_rate_hz as f32 / 1_000_000.0,
        }
    }

    #[inline(always)]
    fn at(&self, start: usize, micros: f32) -> usize {
        start + (micros * self.samples_per_us) as usize
    }

    /// Whether a preamble begins at `start`.
    ///
    /// Requires the four pulse positions to stand above the quiet positions
    /// between them. Checking the quiet slots matters as much as the pulses:
    /// a steady strong carrier passes a pulses-only test everywhere, and the
    /// band has plenty of those.
    pub fn preamble_at(&self, power: &[u32], start: usize) -> bool {
        if start + self.at(0, PREAMBLE_US) >= power.len() {
            return false;
        }

        let pulse = |us: f32| power[self.at(start, us)];

        // Cheap rejection first. This runs at every sample position -- two
        // million times a second -- so the common case of "no preamble here"
        // must cost as little as possible. A real preamble always has its
        // first pulse well above the gap that follows.
        let first = pulse(0.0);
        if first == 0 || pulse(0.5) * 2 >= first {
            return false;
        }

        let high = [first, pulse(1.0), pulse(3.5), pulse(4.5)];
        let low = [
            pulse(1.5),
            pulse(2.0),
            pulse(2.5),
            pulse(3.0),
            pulse(4.0),
            pulse(5.0),
            pulse(5.5),
        ];

        let weakest = high.iter().copied().min().unwrap_or(0);
        if weakest == 0 {
            return false;
        }
        // Every quiet slot must sit clearly below the weakest pulse. Half is
        // the threshold dump1090 uses and it works because the modulation is
        // on-off, not a shallow amplitude change.
        low.iter().all(|&v| v * 2 < weakest)
    }

    /// Slices the bits following a preamble at `start`.
    ///
    /// Returns false when the message would run past the end of the buffer,
    /// which is how a frame straddling two buffers is handled: the caller
    /// keeps the tail and retries with the next one.
    pub fn bits_at(&self, power: &[u32], start: usize, out: &mut [u8; LONG_BYTES]) -> bool {
        let first = self.at(start, PREAMBLE_US);
        let last = self.at(start, PREAMBLE_US + LONG_BITS as f32);
        if last >= power.len() {
            return false;
        }

        out.fill(0);
        for bit in 0..LONG_BITS {
            let us = PREAMBLE_US + bit as f32;
            let early = power[self.at(start, us)];
            let late = power[self.at(start, us + 0.5)];
            if early > late {
                out[bit / 8] |= 1 << (7 - bit % 8);
            }
        }
        let _ = first;
        true
    }

    /// Scans a buffer, calling `found` for each frame that passes parity.
    ///
    /// Returns the number of samples at the end that could hold the start of a
    /// frame running past the buffer, so the caller can carry them over.
    pub fn scan(&self, power: &[u32], mut found: impl FnMut(&[u8; LONG_BYTES])) -> usize {
        let span = frame_samples(self.samples_per_us);
        if power.len() <= span {
            return power.len();
        }

        let mut frame = [0u8; LONG_BYTES];
        let mut i = 0;
        while i + span < power.len() {
            if self.preamble_at(power, i) && self.bits_at(power, i, &mut frame) {
                if crate::message::syndrome(&frame) == 0 {
                    found(&frame);
                    // Skip the whole frame: the tail of a valid message cannot
                    // also be the start of another, and rescanning it produces
                    // spurious partial matches.
                    i += span;
                    continue;
                }
            }
            i += 1;
        }
        power.len() - i
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::message::{decode, Payload};
    extern crate std;
    use std::vec;
    use std::vec::Vec;

    const RATE: u32 = 2_400_000;

    const fn hex(text: &[u8; 28]) -> [u8; 14] {
        const fn nibble(c: u8) -> u8 {
            match c {
                b'0'..=b'9' => c - b'0',
                b'A'..=b'F' => c - b'A' + 10,
                _ => 0,
            }
        }
        let mut out = [0u8; 14];
        let mut i = 0;
        while i < 14 {
            out[i] = (nibble(text[i * 2]) << 4) | nibble(text[i * 2 + 1]);
            i += 1;
        }
        out
    }

    const IDENT: [u8; 14] = hex(b"8D4840D6202CC371C32CE0576098");

    /// Builds the power waveform a transmitter would produce for a frame,
    /// which is what lets the demodulator be tested without an aeroplane.
    fn transmit(message: &[u8; 14], rate: u32, lead: usize, amplitude: u32) -> Vec<u32> {
        let per_us = rate as f32 / 1_000_000.0;
        let total = lead + frame_samples(per_us) + 64;
        let mut out = vec![0u32; total];

        let mut pulse = |us: f32| {
            let from = lead + (us * per_us) as usize;
            let to = lead + ((us + 0.5) * per_us) as usize;
            for s in out.iter_mut().take(to.max(from + 1)).skip(from) {
                *s = amplitude;
            }
        };

        for us in [0.0, 1.0, 3.5, 4.5] {
            pulse(us);
        }
        for bit in 0..LONG_BITS {
            let one = message[bit / 8] & (1 << (7 - bit % 8)) != 0;
            pulse(PREAMBLE_US + bit as f32 + if one { 0.0 } else { 0.5 });
        }
        out
    }

    #[test]
    fn a_transmitted_frame_comes_back_intact() {
        // Encode, demodulate, decode: if any of the timing is wrong this
        // fails, and it needs no aircraft to run.
        let wave = transmit(&IDENT, RATE, 100, 10_000);
        let demod = Demodulator::new(RATE);

        let mut seen = Vec::new();
        demod.scan(&wave, |frame| seen.push(*frame));

        assert_eq!(seen.len(), 1, "expected exactly one frame, got {}", seen.len());
        assert_eq!(&seen[0], &IDENT);

        let message = decode(&seen[0]).expect("decodes");
        assert_eq!(message.icao, 0x4840D6);
        match message.payload {
            Payload::Identification { callsign } => assert_eq!(&callsign, b"KLM1023 "),
            other => panic!("wrong payload: {other:?}"),
        }
    }

    #[test]
    fn it_works_at_two_megasamples_as_well() {
        // The windows are computed from the rate rather than hard-coded, so
        // the standard 2 Msps must work without a special case.
        let wave = transmit(&IDENT, 2_000_000, 50, 8_000);
        let demod = Demodulator::new(2_000_000);
        let mut seen = Vec::new();
        demod.scan(&wave, |f| seen.push(*f));
        assert_eq!(seen.len(), 1);
        assert_eq!(&seen[0], &IDENT);
    }

    #[test]
    fn noise_alone_produces_no_frames() {
        // The band is full of things that briefly resemble a preamble. Any of
        // them getting through would invent an aircraft.
        let mut state = 12345u32;
        let noise: Vec<u32> = (0..20_000)
            .map(|_| {
                state = state.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                (state >> 20) & 0x3ff
            })
            .collect();

        let demod = Demodulator::new(RATE);
        let mut count = 0;
        demod.scan(&noise, |_| count += 1);
        assert_eq!(count, 0, "noise produced {count} frames");
    }

    #[test]
    fn a_steady_carrier_is_not_mistaken_for_a_preamble() {
        // Checking only the pulse positions would match everywhere on a
        // constant signal, which is why the quiet slots are checked too.
        let carrier = vec![5_000u32; 20_000];
        let demod = Demodulator::new(RATE);
        let mut count = 0;
        demod.scan(&carrier, |_| count += 1);
        assert_eq!(count, 0);
    }

    #[test]
    fn a_corrupted_frame_is_rejected_rather_than_reported() {
        let mut wave = transmit(&IDENT, RATE, 100, 10_000);
        // Blank a stretch in the middle of the data, which inverts some bits.
        let per_us = RATE as f32 / 1_000_000.0;
        let from = 100 + ((PREAMBLE_US + 40.0) * per_us) as usize;
        for s in wave.iter_mut().skip(from).take(20) {
            *s = 0;
        }

        let demod = Demodulator::new(RATE);
        let mut count = 0;
        demod.scan(&wave, |_| count += 1);
        assert_eq!(count, 0, "damaged frame was reported as good");
    }

    #[test]
    fn two_frames_in_one_buffer_are_both_found() {
        let per_us = RATE as f32 / 1_000_000.0;
        let mut wave = transmit(&IDENT, RATE, 100, 10_000);
        let second = transmit(&IDENT, RATE, 40, 9_000);
        wave.extend_from_slice(&second);
        let _ = per_us;

        let demod = Demodulator::new(RATE);
        let mut count = 0;
        demod.scan(&wave, |f| {
            assert_eq!(f, &IDENT);
            count += 1;
        });
        assert_eq!(count, 2, "found {count} frames");
    }

    #[test]
    fn the_tail_is_reported_so_a_split_frame_can_be_carried_over() {
        // A frame is 120 microseconds and a buffer is under a millisecond, so
        // messages straddle buffers routinely. The scan reports how much of
        // the end could still be the start of one.
        let wave = vec![0u32; 5_000];
        let demod = Demodulator::new(RATE);
        let tail = demod.scan(&wave, |_| panic!("no frames expected"));
        assert!(tail >= frame_samples(RATE as f32 / 1_000_000.0));
        assert!(tail < wave.len());
    }
}
