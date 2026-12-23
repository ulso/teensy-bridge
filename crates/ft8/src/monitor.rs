//! The waterfall: a slot's worth of spectra, kept as bytes.

use core::marker::PhantomData;
use core::mem::MaybeUninit;

use crate::decode::{self, Decoded};
use crate::message::CallsignTable;
use crate::protocol::{Ft8, Protocol};
use crate::{FREQ_OSR, TIME_OSR};

/// Bins searched, per sub-bin step.
pub(crate) const fn num_bins<P: Protocol>() -> usize {
    P::MAX_BIN - P::MIN_BIN
}

/// Bytes per symbol in the waterfall.
pub(crate) const fn block_stride<P: Protocol>() -> usize {
    TIME_OSR * FREQ_OSR * num_bins::<P>()
}

/// Collects one slot of audio as a waterfall, and decodes it.
///
/// Feed it audio at the protocol's rate from the start of a slot with
/// [`push`], call [`decode`] once the waterfall is full (or the slot is
/// over), then [`reset`] for the next one.
///
/// [`push`]: Monitor::push
/// [`decode`]: Monitor::decode
/// [`reset`]: Monitor::reset
pub struct Monitor<P: Protocol = Ft8> {
    /// Magnitudes in 0.5 dB steps from -120 dB, indexed
    /// `[block][time_sub][freq_sub][bin]`.
    pub(crate) mag: P::Waterfall,
    /// Complete symbols stored in `mag`.
    pub(crate) num_blocks: usize,
    /// Hann window with the FFT's normalisation folded in.
    window: P::Frame,
    /// The last frame's worth of samples, as a ring.
    ring: P::Frame,
    /// Samples written since the slot began.
    written: usize,
    /// Transform input and output.
    scratch: P::Frame,
    _protocol: PhantomData<P>,
}

impl<P: Protocol> Monitor<P> {
    const NFFT: usize = P::BLOCK_SAMPLES * FREQ_OSR;
    const SUBBLOCK: usize = P::BLOCK_SAMPLES / TIME_OSR;

    /// Initialises a monitor where it lies, without building one on the
    /// stack: an FT8 one is about 215 KB.
    #[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
    pub fn init(slot: &mut MaybeUninit<Self>) -> &mut Self {
        // SAFETY: every field is an integer, a float, an array of them or a
        // marker, for all of which all-zero bytes are a valid value.
        let me = unsafe {
            core::ptr::write_bytes(slot.as_mut_ptr(), 0, 1);
            slot.assume_init_mut()
        };
        assert_eq!(me.window.as_ref().len(), Self::NFFT);
        assert_eq!(me.mag.as_ref().len(), P::MAX_BLOCKS * block_stride::<P>());
        let n = Self::NFFT as f32;
        for (i, w) in me.window.as_mut().iter_mut().enumerate() {
            let s = libm::sinf(core::f32::consts::PI * i as f32 / n);
            *w = (2.0 / n) * s * s;
        }
        me
    }

    /// Starts a new slot.
    #[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
    pub fn reset(&mut self) {
        self.num_blocks = 0;
        self.written = 0;
        self.ring.as_mut().fill(0.0);
    }

    /// Samples taken since the slot began. Audio pushed once the waterfall is
    /// full is not counted.
    #[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
    pub fn samples(&self) -> usize {
        self.written
    }

    /// The waterfall collected so far, one byte per bin in 0.5 dB steps from
    /// -120 dB: `2 * dB + 240`, clamped to a byte.
    #[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
    pub fn waterfall(&self) -> &[u8] {
        &self.mag.as_ref()[..self.num_blocks * block_stride::<P>()]
    }

    /// Complete symbols collected so far.
    #[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
    pub fn blocks(&self) -> usize {
        self.num_blocks
    }

    /// True once the slot's waterfall is full; further audio is ignored.
    #[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
    pub fn is_full(&self) -> bool {
        self.num_blocks >= P::MAX_BLOCKS
    }

    /// Adds audio, at the protocol's rate, in any amount.
    #[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
    pub fn push(&mut self, samples: &[f32]) {
        for &s in samples {
            if self.is_full() {
                return;
            }
            self.ring.as_mut()[self.written % Self::NFFT] = s;
            self.written += 1;
            if self.written.is_multiple_of(Self::SUBBLOCK) {
                self.transform(self.written / Self::SUBBLOCK - 1);
            }
        }
    }

    /// Samples until the next transform. Pushing no more than this at a time
    /// does at most one of them, which is most of what a push costs.
    #[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
    pub fn until_transform(&self) -> usize {
        Self::SUBBLOCK - self.written % Self::SUBBLOCK
    }

    /// Adds silence until there are `samples` samples in all.
    ///
    /// At the start of a slot, where a late start puts most of it, this costs
    /// next to nothing: silence after nothing but silence has a spectrum that
    /// is known.
    #[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
    pub fn pad_to(&mut self, samples: usize) {
        if self.written == 0 {
            let whole = (samples / Self::SUBBLOCK).min(P::MAX_BLOCKS * TIME_OSR);
            // The bottom of the scale. The ring is all zeros already.
            self.mag.as_mut()[..whole * FREQ_OSR * num_bins::<P>()].fill(0);
            self.num_blocks = whole / TIME_OSR;
            self.written = whole * Self::SUBBLOCK;
        }
        while self.written < samples && !self.is_full() {
            const ZEROS: [f32; 256] = [0.0; 256];
            let n = (samples - self.written).min(ZEROS.len());
            self.push(&ZEROS[..n]);
        }
    }

    /// Transforms the `NFFT` samples ending at the current position, which
    /// completes sub-block `index` of the slot.
    #[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
    fn transform(&mut self, index: usize) {
        let block = index / TIME_OSR;
        let time_sub = index % TIME_OSR;

        let nfft = Self::NFFT;
        let oldest = self.written % nfft;
        {
            let (scratch, window, ring) = (self.scratch.as_mut(), self.window.as_ref(), self.ring.as_ref());
            for k in 0..nfft {
                scratch[k] = window[k] * ring[(oldest + k) % nfft];
            }
        }
        let spectrum = P::rfft(&mut self.scratch);
        let mag = self.mag.as_mut();

        let mut offset = block * block_stride::<P>() + time_sub * FREQ_OSR * num_bins::<P>();
        for freq_sub in 0..FREQ_OSR {
            for bin in P::MIN_BIN..P::MAX_BIN {
                let c = spectrum[bin * FREQ_OSR + freq_sub];
                let power = c.re * c.re + c.im * c.im;
                let db = 10.0 * libm::log10f(1e-12 + power);
                mag[offset] = (2.0 * db + 240.0).clamp(0.0, 255.0) as u8;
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
    #[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
    pub fn decode(&self, calls: &mut CallsignTable, found: impl FnMut(&Decoded)) -> usize {
        decode::decode(self, calls, found)
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use std::boxed::Box;

    use super::*;
    use crate::protocol::Ft4;

    /// Silence put in directly against silence transformed, with something
    /// after it that reaches back into it.
    fn padding_is_silence<P: Protocol>() {
        let tone: std::vec::Vec<f32> = (0..3 * P::BLOCK_SAMPLES).map(|i| libm::sinf(i as f32 * 0.4)).collect();
        for samples in [0, 1, 700, P::BLOCK_SAMPLES / 2, 5 * P::BLOCK_SAMPLES + 77] {
            let (mut a, mut b) = (Box::new_uninit(), Box::new_uninit());
            let (a, b) = (Monitor::<P>::init(&mut a), Monitor::<P>::init(&mut b));
            // Something to be cleared away first.
            a.push(&tone);
            a.reset();
            a.pad_to(samples);
            b.push(&std::vec![0.0; samples]);
            assert_eq!(a.samples(), samples);
            a.push(&tone);
            b.push(&tone);
            assert_eq!((a.samples(), a.blocks()), (b.samples(), b.blocks()));
            assert!(a.waterfall() == b.waterfall(), "{samples}");
        }
    }

    #[test]
    fn padding_is_the_same_as_pushing_silence() {
        padding_is_silence::<Ft8>();
        padding_is_silence::<Ft4>();
    }

    #[test]
    fn padding_past_the_end_fills_the_slot() {
        let mut m = Box::new_uninit();
        let m = Monitor::<Ft4>::init(&mut m);
        m.pad_to(usize::MAX);
        assert!(m.is_full());
    }

    #[test]
    fn a_push_of_until_transform_does_exactly_one() {
        let mut m = Box::new_uninit();
        let m = Monitor::<Ft8>::init(&mut m);
        m.push(&[0.5; 100]);
        let n = m.until_transform();
        m.push(&std::vec![0.5; n - 1]);
        assert_eq!(m.until_transform(), 1);
        m.push(&[0.5]);
        assert_eq!(m.until_transform(), n + 100);
    }
}
