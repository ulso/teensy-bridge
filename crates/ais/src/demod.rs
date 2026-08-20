//! Recovering bits and frames from a demodulated AIS channel.
//!
//! Takes the output of an FM discriminator -- AIS is GMSK, so a frequency
//! discriminator recovers the symbol directly -- and produces validated
//! frames. The mixing, decimation and discrimination happen upstream, where
//! the firmware already has those pieces for the audio modes.

use crate::frame::{destuff, fcs, pack, MAX_PAYLOAD_BYTES};

/// Bits per second on both AIS channels.
pub const BAUD: u32 = 9600;

/// Frames shorter than this cannot hold a message and an FCS.
const MIN_FRAME_BITS: usize = 40;

/// Recovers a bit clock from a discriminator signal.
///
/// The signal crosses zero at symbol boundaries, and an AIS burst opens with
/// a 24-bit alternating training sequence precisely so that a receiver has
/// crossings to lock to. The loop nudges its phase towards each crossing
/// rather than jumping to it, so that noise moves the clock a little and a
/// real timing offset moves it all the way.
pub struct BitSync {
    /// Samples per symbol.
    period: f32,
    /// Position within the current symbol, in samples.
    phase: f32,
    previous: f32,
    /// Slow mean, removed to cancel the receiver's frequency offset. Without
    /// it a tuning error biases every symbol the same way and the slicer
    /// reads a constant.
    dc: f32,
    dc_rate: f32,
}

impl BitSync {
    pub fn new(sample_rate_hz: u32) -> Self {
        let period = sample_rate_hz as f32 / BAUD as f32;
        Self {
            period,
            phase: 0.0,
            previous: 0.0,
            dc: 0.0,
            // About a symbol's worth of averaging per hundred symbols: slow
            // enough not to track the data, fast enough to follow drift.
            dc_rate: 1.0 / (period * 100.0),
        }
    }

    /// Feeds one sample. Returns a symbol level when one is due.
    pub fn push(&mut self, sample: f32) -> Option<bool> {
        self.dc += self.dc_rate * (sample - self.dc);
        let value = sample - self.dc;

        // A zero crossing marks a symbol boundary. Pull the phase towards it
        // by a fraction, which is a first-order loop: enough to acquire
        // during the training sequence and not so much that one noisy sample
        // throws the clock.
        if (value >= 0.0) != (self.previous >= 0.0) {
            let error = if self.phase > self.period / 2.0 {
                self.period - self.phase
            } else {
                -self.phase
            };
            self.phase += 0.15 * error;
        }
        self.previous = value;

        self.phase += 1.0;
        if self.phase >= self.period {
            self.phase -= self.period;
            // Sampled at the boundary rather than the centre would land on
            // the transitions; the half-period offset is what makes this the
            // middle of the symbol.
            return Some(value >= 0.0);
        }
        None
    }
}

/// State of the frame assembler.
#[derive(Clone, Copy, PartialEq)]
enum State {
    /// Watching for the opening flag.
    Hunting,
    /// Inside a frame, collecting until the closing flag.
    Collecting,
}

/// What the framer has seen, for telling a quiet band from a broken decoder.
///
/// Zero frames can mean no ships, a mistuned receiver, or a demodulator that
/// is wrong somewhere. These separate those: flags mean the bit clock is
/// recovering real structure, candidates mean whole frames are being
/// delimited, and the gap between candidates and frames is the check sequence
/// failing.
#[derive(Default, Clone, Copy)]
pub struct FramerStats {
    /// HDLC flags recognised in the bit stream.
    pub flags: u32,
    /// Flag-delimited runs of a plausible length.
    pub candidates: u32,
    /// Candidates whose frame check sequence passed.
    pub frames: u32,
}

/// Assembles NRZI levels into checked frames.
pub struct Framer {
    pub stats: FramerStats,
    state: State,
    /// The last eight decoded bits, for spotting a flag.
    history: u8,
    previous_level: bool,
    have_previous: bool,
    bits: [bool; crate::frame::MAX_PAYLOAD_BITS],
    len: usize,
}

impl Default for Framer {
    fn default() -> Self {
        Self::new()
    }
}

impl Framer {
    pub const fn new() -> Self {
        Self {
            stats: FramerStats { flags: 0, candidates: 0, frames: 0 },
            state: State::Hunting,
            history: 0,
            previous_level: false,
            have_previous: false,
            bits: [false; crate::frame::MAX_PAYLOAD_BITS],
            len: 0,
        }
    }

    /// Feeds one raw symbol level. Returns a frame body when one passes its
    /// check sequence.
    ///
    /// `out` receives the message without flags or FCS; the return is its
    /// length in bytes.
    pub fn push(&mut self, level: bool, out: &mut [u8; MAX_PAYLOAD_BYTES]) -> Option<usize> {
        // NRZI: a transition is a zero, no transition is a one.
        let bit = if self.have_previous {
            level == self.previous_level
        } else {
            self.have_previous = true;
            self.previous_level = level;
            return None;
        };
        self.previous_level = level;
        self.history = (self.history << 1) | bit as u8;

        if self.history == crate::frame::FLAG {
            self.stats.flags = self.stats.flags.wrapping_add(1);
            let done = if self.state == State::Collecting && self.len >= MIN_FRAME_BITS {
                self.stats.candidates = self.stats.candidates.wrapping_add(1);
                // The flag is not part of the body, and neither are the seven
                // bits of it already appended.
                self.finish(out)
            } else {
                None
            };
            self.state = State::Collecting;
            self.len = 0;
            return done;
        }

        if self.state == State::Collecting {
            if self.len == self.bits.len() {
                // Longer than any real message: this is not a frame.
                self.state = State::Hunting;
                self.len = 0;
            } else {
                self.bits[self.len] = bit;
                self.len += 1;
            }
        }
        None
    }

    fn finish(&mut self, out: &mut [u8; MAX_PAYLOAD_BYTES]) -> Option<usize> {
        // Drop the seven flag bits that were appended before the flag was
        // recognised; the eighth is the one that completed it.
        let end = self.len.checked_sub(7)?;
        let mut unstuffed = [false; crate::frame::MAX_PAYLOAD_BITS];
        let n = destuff(&self.bits[..end], &mut unstuffed)?;
        if n < MIN_FRAME_BITS || n % 8 != 0 {
            return None;
        }
        let mut bytes = [0u8; MAX_PAYLOAD_BYTES];
        let count = pack(&unstuffed[..n], &mut bytes);
        if count < 3 {
            return None;
        }
        // The FCS covers everything before it and is sent least significant
        // byte first.
        let body = count - 2;
        let expected = u16::from_le_bytes([bytes[body], bytes[body + 1]]);
        if fcs(&bytes[..body]) != expected {
            return None;
        }
        out[..body].copy_from_slice(&bytes[..body]);
        self.stats.frames = self.stats.frames.wrapping_add(1);
        Some(body)
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use crate::message::{decode, Message};
    use std::vec::Vec;

    /// Builds an AIS burst from a payload, per ITU-R M.1371.
    ///
    /// Written from the specification rather than from the demodulator: FCS,
    /// then bit stuffing, then NRZI, then flags and a training sequence. If
    /// this shared the receiver's constants it could only prove that the code
    /// agrees with itself.
    fn transmit(payload: &[u8]) -> Vec<bool> {
        let mut body: Vec<bool> = Vec::new();
        let crc = fcs(payload).to_le_bytes();
        for byte in payload.iter().chain(crc.iter()) {
            for i in (0..8).rev() {
                body.push((byte >> i) & 1 == 1);
            }
        }

        // Stuff a zero after any five consecutive ones.
        let mut stuffed: Vec<bool> = Vec::new();
        let mut ones = 0;
        for b in body {
            stuffed.push(b);
            ones = if b { ones + 1 } else { 0 };
            if ones == 5 {
                stuffed.push(false);
                ones = 0;
            }
        }

        let flag = [false, true, true, true, true, true, true, false];
        let mut bits: Vec<bool> = Vec::new();
        // Training: alternating levels, so the receiver has crossings to lock
        // to before the flag arrives.
        for i in 0..24 {
            bits.push(i % 2 == 0);
        }
        bits.extend_from_slice(&flag);
        bits.extend_from_slice(&stuffed);
        bits.extend_from_slice(&flag);

        // NRZI encode: a zero flips the level, a one holds it.
        let mut level = false;
        let mut levels = Vec::new();
        levels.push(level);
        for b in bits {
            if !b {
                level = !level;
            }
            levels.push(level);
        }
        levels
    }

    fn shape(levels: &[bool], samples_per_symbol: usize) -> Vec<f32> {
        let mut out = Vec::new();
        for &l in levels {
            for _ in 0..samples_per_symbol {
                out.push(if l { 1.0 } else { -1.0 });
            }
        }
        out
    }

    fn payload_for_test() -> [u8; 21] {
        let mut p = [0u8; 21];
        // Type 1, MMSI 265547250, at 60 N 5 E.
        let fields: &[(usize, usize, u32)] = &[
            (0, 6, 1),
            (8, 30, 265_547_250),
            (50, 10, 100),
            (61, 28, (5 * 600_000) as u32),
            (89, 27, (60 * 600_000) as u32),
            (116, 12, 900),
        ];
        for &(offset, len, value) in fields {
            for i in 0..len {
                if (value >> (len - 1 - i)) & 1 == 1 {
                    p[(offset + i) / 8] |= 1 << (7 - (offset + i) % 8);
                }
            }
        }
        p
    }

    #[test]
    fn a_synthesised_burst_decodes_end_to_end() {
        let payload = payload_for_test();
        let levels = transmit(&payload);
        let mut framer = Framer::new();
        let mut out = [0u8; MAX_PAYLOAD_BYTES];
        let mut got = None;
        for &l in &levels {
            if let Some(n) = framer.push(l, &mut out) {
                got = Some(n);
            }
        }
        let n = got.expect("no frame recovered");
        assert_eq!(n, payload.len(), "frame length");
        assert_eq!(&out[..n], &payload[..]);

        let Some(Message::PositionReport { mmsi, position, .. }) = decode(&out[..n]) else {
            panic!("frame did not decode as a position report");
        };
        assert_eq!(mmsi, 265_547_250);
        let p = position.expect("position");
        assert!((p.latitude - 60.0).abs() < 1e-3);
        assert!((p.longitude - 5.0).abs() < 1e-3);
    }

    #[test]
    fn a_corrupted_frame_is_rejected() {
        // One flipped bit must fail the check sequence. A receiver that
        // accepts it puts a ghost ship on the chart.
        let payload = payload_for_test();
        let mut levels = transmit(&payload);
        let middle = levels.len() / 2;
        levels[middle] = !levels[middle];
        let mut framer = Framer::new();
        let mut out = [0u8; MAX_PAYLOAD_BYTES];
        let mut accepted = 0;
        for &l in &levels {
            if framer.push(l, &mut out).is_some() {
                accepted += 1;
            }
        }
        assert_eq!(accepted, 0, "a corrupted frame was accepted");
    }

    #[test]
    fn the_bit_clock_recovers_from_a_sampled_waveform() {
        // Ten samples per symbol, as the firmware will run it: 2.4 Msps
        // decimated by 25 gives 96 kHz against 9600 baud.
        let payload = payload_for_test();
        let levels = transmit(&payload);
        let wave = shape(&levels, 10);

        let mut sync = BitSync::new(96_000);
        let mut framer = Framer::new();
        let mut out = [0u8; MAX_PAYLOAD_BYTES];
        let mut got = None;
        for s in wave {
            if let Some(level) = sync.push(s) {
                if let Some(n) = framer.push(level, &mut out) {
                    got = Some(n);
                }
            }
        }
        let n = got.expect("no frame recovered through the bit clock");
        assert_eq!(&out[..n], &payload[..]);
    }

    #[test]
    fn a_frequency_offset_does_not_stop_it() {
        // A tuning error shows up as a constant added to the discriminator
        // output. Without DC removal the slicer would read one level for the
        // whole burst.
        let payload = payload_for_test();
        let levels = transmit(&payload);
        let wave: Vec<f32> = shape(&levels, 10).into_iter().map(|s| s + 0.6).collect();

        let mut sync = BitSync::new(96_000);
        let mut framer = Framer::new();
        let mut out = [0u8; MAX_PAYLOAD_BYTES];
        let mut got = None;
        for s in wave {
            if let Some(level) = sync.push(s) {
                if let Some(n) = framer.push(level, &mut out) {
                    got = Some(n);
                }
            }
        }
        assert!(got.is_some(), "a 0.6 offset defeated the demodulator");
    }
}
