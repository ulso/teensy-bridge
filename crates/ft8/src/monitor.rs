//! The waterfall: a slot's worth of spectra, kept as bytes.

use core::mem::MaybeUninit;

use crate::decode::{self, Decoded};
use crate::message::CallsignTable;

/// Samples per symbol at 12.8 kHz.
pub const BLOCK_SAMPLES: usize = 2048;

/// Spectra per symbol. Two, so a signal that starts mid-symbol still has a
/// transform that lines up with it to within a quarter symbol.
pub(crate) const TIME_OSR: usize = 2;

/// Bins per tone spacing, for the same reason in frequency.
pub(crate) const FREQ_OSR: usize = 2;

const SUBBLOCK: usize = BLOCK_SAMPLES / TIME_OSR;
const NFFT: usize = BLOCK_SAMPLES * FREQ_OSR;

/// Lowest and highest audio frequency searched, in tone spacings: 200 Hz and
/// 3000 Hz, the passband of an SSB receiver.
pub(crate) const MIN_BIN: usize = 32;
const MAX_BIN: usize = 481;
pub(crate) const NUM_BINS: usize = MAX_BIN - MIN_BIN;

/// Symbols in a 15-second slot, rounded down.
pub const MAX_BLOCKS: usize = 93;

/// Bytes per symbol in the waterfall.
pub(crate) const BLOCK_STRIDE: usize = TIME_OSR * FREQ_OSR * NUM_BINS;

const WATERFALL_BYTES: usize = MAX_BLOCKS * BLOCK_STRIDE;

/// Collects one slot of audio as a waterfall, and decodes it.
///
/// Feed it 12.8 kHz audio from the start of a slot with [`push`], call
/// [`decode`] once the slot is over (or nearly: a message is 12.64 s long and
/// may start up to 2.5 s late), then [`reset`] for the next one.
///
/// [`push`]: Monitor::push
/// [`decode`]: Monitor::decode
/// [`reset`]: Monitor::reset
pub struct Monitor {
    /// Magnitudes in 0.5 dB steps from -120 dB, indexed
    /// `[block][time_sub][freq_sub][bin]`.
    pub(crate) mag: [u8; WATERFALL_BYTES],
    /// Complete symbols stored in `mag`.
    pub(crate) num_blocks: usize,
    /// Hann window with the FFT's normalisation folded in.
    window: [f32; NFFT],
    /// The last `NFFT` samples, as a ring.
    ring: [f32; NFFT],
    /// Samples written since the slot began.
    written: usize,
    /// Transform input and output.
    scratch: [f32; NFFT],
}

impl Monitor {
    /// Initialises a monitor where it lies, without building one on the
    /// stack: it is about 215 KB.
    pub fn init(slot: &mut MaybeUninit<Self>) -> &mut Self {
        // SAFETY: every field is an integer, a float or an array of them, for
        // which all-zero bytes are a valid value.
        let me = unsafe {
            core::ptr::write_bytes(slot.as_mut_ptr(), 0, 1);
            slot.assume_init_mut()
        };
        for (i, w) in me.window.iter_mut().enumerate() {
            let s = libm::sinf(core::f32::consts::PI * i as f32 / NFFT as f32);
            *w = (2.0 / NFFT as f32) * s * s;
        }
        me
    }

    /// Starts a new slot.
    pub fn reset(&mut self) {
        self.num_blocks = 0;
        self.written = 0;
        self.ring.fill(0.0);
    }

    /// Samples taken since the slot began. Audio pushed once the waterfall is
    /// full is not counted.
    pub fn samples(&self) -> usize {
        self.written
    }

    /// The waterfall collected so far, one byte per bin in 0.5 dB steps from
    /// -120 dB: `2 * dB + 240`, clamped to a byte.
    pub fn waterfall(&self) -> &[u8] {
        &self.mag[..self.num_blocks * BLOCK_STRIDE]
    }

    /// Complete symbols collected so far.
    pub fn blocks(&self) -> usize {
        self.num_blocks
    }

    /// True once the slot's waterfall is full; further audio is ignored.
    pub fn is_full(&self) -> bool {
        self.num_blocks >= MAX_BLOCKS
    }

    /// Adds audio, at 12.8 kHz, in any amount.
    pub fn push(&mut self, samples: &[f32]) {
        for &s in samples {
            if self.is_full() {
                return;
            }
            self.ring[self.written % NFFT] = s;
            self.written += 1;
            if self.written.is_multiple_of(SUBBLOCK) {
                self.transform(self.written / SUBBLOCK - 1);
            }
        }
    }

    /// Transforms the `NFFT` samples ending at the current position, which
    /// completes sub-block `index` of the slot.
    fn transform(&mut self, index: usize) {
        let block = index / TIME_OSR;
        let time_sub = index % TIME_OSR;

        let oldest = self.written % NFFT;
        for k in 0..NFFT {
            self.scratch[k] = self.window[k] * self.ring[(oldest + k) % NFFT];
        }
        let spectrum = microfft::real::rfft_4096(&mut self.scratch);

        let mut offset = block * BLOCK_STRIDE + time_sub * FREQ_OSR * NUM_BINS;
        for freq_sub in 0..FREQ_OSR {
            for bin in MIN_BIN..MAX_BIN {
                let c = spectrum[bin * FREQ_OSR + freq_sub];
                let power = c.re * c.re + c.im * c.im;
                let db = 10.0 * libm::log10f(1e-12 + power);
                self.mag[offset] = (2.0 * db + 240.0).clamp(0.0, 255.0) as u8;
                offset += 1;
            }
        }
        if time_sub == TIME_OSR - 1 {
            self.num_blocks = block + 1;
        }
    }

    /// Decodes what has been collected, calling `found` once per distinct
    /// message, strongest sync first. Returns how many were found.
    ///
    /// `calls` resolves hashed callsigns and learns the ones it sees, so it
    /// should outlive a single slot.
    pub fn decode(&self, calls: &mut CallsignTable, found: impl FnMut(&Decoded)) -> usize {
        decode::decode(self, calls, found)
    }
}
