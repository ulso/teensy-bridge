//! FT8 reception: from audio to decoded messages.
//!
//! FT8 sends 77-bit messages in 15-second slots that start on the UTC
//! quarter minute. Each message is 79 symbols of 8-FSK, 160 ms each, with
//! 6.25 Hz between tones: 58 data symbols carrying 174 bits of LDPC(174,91)
//! codeword, and three 7-symbol Costas arrays (at symbols 0, 36 and 72) that
//! let a receiver find the signal in time and frequency.
//!
//! The decoder works on a whole slot at once:
//!
//! 1. [`Monitor`] turns the audio into a waterfall: one FFT every half
//!    symbol, each tone spacing split into two bins, magnitudes kept as
//!    0.5 dB steps in a byte.
//! 2. [`Monitor::decode`] (or a [`Decoder`], a step at a time) scores every time and frequency offset against the
//!    Costas pattern, keeps the best candidates, extracts soft bits for each
//!    and runs belief propagation over the LDPC code. A codeword that passes
//!    both the parity checks and the 14-bit CRC is a message.
//! 3. [`message`] unpacks the 77 bits into text.
//!
//! This is a port of ft8_lib by Kārlis Goba (MIT), whose structure it keeps,
//! written for a fixed configuration: 12.8 kHz audio, 200 to 3000 Hz. That
//! rate makes one symbol exactly 2048 samples, so every transform is a power
//! of two.
//!
//! No allocation. The monitor is about 215 KB and is meant to live in a
//! static, initialised in place with [`Monitor::init`].

#![no_std]

mod crc;
mod decode;
mod ldpc;
pub mod message;
mod monitor;
mod tables;

pub use decode::{Decoded, Decoder, Step, MAX_CANDIDATES};
pub use message::{CallsignTable, Text};
pub use monitor::{Monitor, BLOCK_SAMPLES, MAX_BLOCKS};

/// Audio rate the decoder expects.
///
/// Chosen so that a symbol is exactly 2048 samples. It also divides the
/// sample rates of the radios this is fed from: 256 kHz by 20, 192 kHz by 15.
pub const SAMPLE_RATE: u32 = 12_800;

/// Length of one FT8 slot in seconds.
pub const SLOT_SECONDS: u32 = 15;

/// Symbol duration in seconds; its inverse is the tone spacing.
pub const SYMBOL_PERIOD: f32 = 0.160;

/// The 7x7 Costas array, sent at symbols 0, 36 and 72.
pub(crate) const COSTAS: [u8; 7] = [3, 1, 4, 0, 6, 5, 2];

/// Gray code: three data bits to tone index.
pub(crate) const GRAY: [u8; 8] = [0, 1, 3, 2, 5, 6, 4, 7];

/// Codeword length in bits.
pub(crate) const LDPC_N: usize = 174;

/// Payload plus CRC bits.
pub(crate) const LDPC_K: usize = 91;

/// Parity checks.
pub(crate) const LDPC_M: usize = 83;

/// Payload bytes: 77 bits.
pub const PAYLOAD_BYTES: usize = 10;
