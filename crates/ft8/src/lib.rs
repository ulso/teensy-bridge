//! FT8 and FT4 reception: from audio to decoded messages.
//!
//! FT8 sends 77-bit messages in 15-second slots that start on the UTC
//! quarter minute. Each message is 79 symbols of 8-FSK, 160 ms each, with
//! 6.25 Hz between tones: 58 data symbols carrying 174 bits of LDPC(174,91)
//! codeword, and three 7-symbol Costas arrays (at symbols 0, 36 and 72) that
//! let a receiver find the signal in time and frequency. FT4 sends the same
//! messages with the same code four times faster, in 7.5-second slots; see
//! [`Protocol`] for how they differ.
//!
//! The decoder works on a whole slot at once:
//!
//! 1. [`Monitor`] turns the audio into a waterfall: two FFTs per symbol,
//!    each tone spacing split into two bins, magnitudes kept as 0.5 dB steps
//!    in a byte.
//! 2. [`Monitor::decode`] (or a [`Decoder`], a step at a time) scores every
//!    time and frequency offset against the sync pattern, keeps the best
//!    candidates, extracts soft bits for each and runs belief propagation
//!    over the LDPC code. A codeword that passes both the parity checks and
//!    the 14-bit CRC is a message.
//! 3. [`message`] unpacks the 77 bits into text.
//!
//! This is a port of ft8_lib by Kārlis Goba (MIT), whose structure it keeps,
//! written for fixed configurations: 200 to 3000 Hz of audio at a rate that
//! makes one symbol a power of two of samples -- 12.8 kHz for FT8, 32/3 kHz
//! for FT4 -- so every transform is a power of two.
//!
//! No allocation. An FT8 monitor is about 215 KB and an FT4 monitor about
//! 81 KB; both are meant to live in a static, initialised in place with
//! [`Monitor::init`].

#![no_std]

mod backlog;
mod crc;
mod decode;
mod ldpc;
pub mod message;
mod monitor;
mod protocol;
mod tables;

pub use backlog::Backlog;
pub use decode::{Decoded, Decoder, Step, MAX_CANDIDATES};
pub use message::{CallsignTable, Text};
pub use monitor::Monitor;
pub use protocol::{Ft4, Ft8, Protocol};

/// Spectra per symbol. Two, so a signal that starts mid-symbol still has a
/// transform that lines up with it to within a quarter symbol.
pub(crate) const TIME_OSR: usize = 2;

/// Bins per tone spacing, for the same reason in frequency.
pub(crate) const FREQ_OSR: usize = 2;

/// FT8 samples per symbol at 12.8 kHz.
pub const BLOCK_SAMPLES: usize = <Ft8 as Protocol>::BLOCK_SAMPLES;

/// FT8 symbols kept per slot.
pub const MAX_BLOCKS: usize = <Ft8 as Protocol>::MAX_BLOCKS;

/// Audio rate the FT8 decoder expects.
///
/// Chosen so that a symbol is exactly 2048 samples. It also divides the
/// sample rates of the radios this is fed from: 256 kHz by 20, 192 kHz by 15.
pub const SAMPLE_RATE: u32 = 12_800;

/// Length of one FT8 slot in seconds.
pub const SLOT_SECONDS: u32 = 15;

/// Codeword length in bits.
pub(crate) const LDPC_N: usize = 174;

/// Payload plus CRC bits.
pub(crate) const LDPC_K: usize = 91;

/// Parity checks.
pub(crate) const LDPC_M: usize = 83;

/// Payload bytes: 77 bits.
pub const PAYLOAD_BYTES: usize = 10;
