//! What differs between FT8 and FT4.
//!
//! The two share everything after the soft bits: the same 77-bit messages,
//! the same 14-bit CRC, the same LDPC(174,91) code. They differ in how the
//! codeword is sent. FT8 uses 8 tones 6.25 Hz apart, 160 ms symbols and
//! 15-second slots. FT4 uses 4 tones 20.833 Hz apart, 48 ms symbols and
//! 7.5-second slots, and scrambles the message first so that a CQ is not a
//! long run of zeros.
//!
//! [`Monitor`](crate::Monitor) and [`Decoder`](crate::Decoder) are generic
//! over a [`Protocol`], and the arrays each needs are its associated types,
//! so every size is fixed at compile time and nothing is allocated.

use microfft::Complex32;

use crate::{FREQ_OSR, TIME_OSR};

/// The constants of one protocol.
pub trait Protocol: Sized + 'static {
    /// Audio rate the decoder expects, in hertz: `RATE_NUM / RATE_DEN`.
    ///
    /// Chosen so that a symbol is a power of two of samples, which every
    /// transform then is too.
    const RATE_NUM: u32;
    const RATE_DEN: u32;

    /// Slot length.
    const SLOT_MS: u32;

    /// Symbol duration in seconds; its inverse is the tone spacing.
    const SYMBOL_PERIOD: f32;

    /// Samples per symbol.
    const BLOCK_SAMPLES: usize;

    /// Audio searched, in tone spacings from zero: 200 to 3000 Hz.
    const MIN_BIN: usize;
    const MAX_BIN: usize;

    /// Symbols of audio kept per slot. Enough for the latest start the sync
    /// search tries, and no more.
    const MAX_BLOCKS: usize;

    /// Symbols in a transmission, ramps included.
    const SYMBOLS: usize;

    /// Tones, and bits per data symbol.
    const TONES: usize;
    const BITS_PER_SYMBOL: usize;

    /// Data symbols: 174 bits at `BITS_PER_SYMBOL` each.
    const DATA_SYMBOLS: usize;

    /// Gray code: bits to tone.
    const GRAY: &'static [u8];

    /// Where each sync group begins, in symbols, and its length.
    const SYNC_AT: &'static [usize];
    const SYNC_LEN: usize;

    /// XORed into the 77 message bits before the CRC and the code; zero for
    /// FT8.
    const SCRAMBLE: [u8; 10];

    /// One slot's waterfall: `MAX_BLOCKS * TIME_OSR * FREQ_OSR * (MAX_BIN -
    /// MIN_BIN)` bytes.
    type Waterfall: AsRef<[u8]> + AsMut<[u8]>;

    /// One transform's worth of samples: `BLOCK_SAMPLES * FREQ_OSR`.
    type Frame: AsRef<[f32]> + AsMut<[f32]>;

    /// Tone `k` of sync group `group`.
    fn sync_tone(group: usize, k: usize) -> u8;

    /// The symbol that data symbol `k` is sent as.
    fn data_symbol(k: usize) -> usize;

    /// Real FFT of one frame, in place.
    fn rfft(frame: &mut Self::Frame) -> &mut [Complex32];

    /// The audio rate as a float.
    fn sample_rate() -> f32 {
        Self::RATE_NUM as f32 / Self::RATE_DEN as f32
    }
}

const fn waterfall_bytes(max_blocks: usize, min_bin: usize, max_bin: usize) -> usize {
    max_blocks * TIME_OSR * FREQ_OSR * (max_bin - min_bin)
}

/// FT8: 79 symbols of 8-FSK, three 7-symbol Costas arrays at 0, 36 and 72.
///
/// 12.8 kHz makes a symbol 2048 samples. It also divides the sample rates of
/// the radios this is fed from: 256 kHz by 20, 192 kHz by 15.
pub struct Ft8;

/// The 7x7 Costas array, sent at symbols 0, 36 and 72.
pub(crate) const FT8_COSTAS: [u8; 7] = [3, 1, 4, 0, 6, 5, 2];

const FT8_WATERFALL: usize = waterfall_bytes(93, 32, 481);

impl Protocol for Ft8 {
    const RATE_NUM: u32 = 12_800;
    const RATE_DEN: u32 = 1;
    const SLOT_MS: u32 = 15_000;
    const SYMBOL_PERIOD: f32 = 0.160;
    const BLOCK_SAMPLES: usize = 2048;
    const MIN_BIN: usize = 32;
    const MAX_BIN: usize = 481;
    // 14.88 s: the whole slot, rounded down to a symbol.
    const MAX_BLOCKS: usize = 93;
    const SYMBOLS: usize = 79;
    const TONES: usize = 8;
    const BITS_PER_SYMBOL: usize = 3;
    const DATA_SYMBOLS: usize = 58;
    const GRAY: &'static [u8] = &[0, 1, 3, 2, 5, 6, 4, 7];
    const SYNC_AT: &'static [usize] = &[0, 36, 72];
    const SYNC_LEN: usize = 7;
    const SCRAMBLE: [u8; 10] = [0; 10];

    type Waterfall = [u8; FT8_WATERFALL];
    type Frame = [f32; 4096];

    fn sync_tone(_group: usize, k: usize) -> u8 {
        FT8_COSTAS[k]
    }

    fn data_symbol(k: usize) -> usize {
        // Skip the first Costas array, and the second after 29 symbols.
        k + if k < 29 { 7 } else { 14 }
    }

    fn rfft(frame: &mut Self::Frame) -> &mut [Complex32] {
        microfft::real::rfft_4096(frame)
    }
}

/// FT4: 105 symbols of 4-FSK -- a ramp, then four 4-symbol sync groups at
/// 1, 34, 67 and 100 with 29 data symbols between each pair, then a ramp.
///
/// 10 666.7 Hz (32 kHz / 3) makes a symbol 512 samples. It divides 256 kHz by
/// 24 and 192 kHz by 18.
pub struct Ft4;

pub(crate) const FT4_COSTAS: [[u8; 4]; 4] = [[0, 1, 3, 2], [1, 0, 2, 3], [2, 3, 1, 0], [3, 2, 0, 1]];

const FT4_WATERFALL: usize = waterfall_bytes(128, 10, 144);

impl Protocol for Ft4 {
    const RATE_NUM: u32 = 32_000;
    const RATE_DEN: u32 = 3;
    const SLOT_MS: u32 = 7_500;
    const SYMBOL_PERIOD: f32 = 0.048;
    const BLOCK_SAMPLES: usize = 512;
    // 208 to 3000 Hz.
    const MIN_BIN: usize = 10;
    const MAX_BIN: usize = 144;
    // 6.14 s of the 7.5. A message starts half a second in and lasts 5.04 s;
    // the sync search reaches 20 symbols past the start of the audio, so its
    // last sync symbol lands in block 123. The rest of the slot is time to
    // decode in.
    const MAX_BLOCKS: usize = 128;
    const SYMBOLS: usize = 105;
    const TONES: usize = 4;
    const BITS_PER_SYMBOL: usize = 2;
    const DATA_SYMBOLS: usize = 87;
    const GRAY: &'static [u8] = &[0, 1, 3, 2];
    const SYNC_AT: &'static [usize] = &[1, 34, 67, 100];
    const SYNC_LEN: usize = 4;
    const SCRAMBLE: [u8; 10] = [0x4A, 0x5E, 0x89, 0xB4, 0xB0, 0x8A, 0x79, 0x55, 0xBE, 0x28];

    type Waterfall = [u8; FT4_WATERFALL];
    type Frame = [f32; 1024];

    fn sync_tone(group: usize, k: usize) -> u8 {
        FT4_COSTAS[group][k]
    }

    fn data_symbol(k: usize) -> usize {
        // Skip the ramp and the first sync group, then each further group
        // after every 29 symbols.
        k + if k < 29 {
            5
        } else if k < 58 {
            9
        } else {
            13
        }
    }

    fn rfft(frame: &mut Self::Frame) -> &mut [Complex32] {
        microfft::real::rfft_1024(frame)
    }
}
