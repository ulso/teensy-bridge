//! ADS-B reception: 1090 MHz Mode S extended squitter.
//!
//! Cheap compared with anything carrying audio. The signal is pulse-position
//! modulated at a megabit per second, so there is no decimation, no channel
//! filter and no oscillator -- just the magnitude of each sample, a search for
//! the preamble, and a comparison of two half-bit windows.

#![no_std]

pub mod demod;
pub mod message;
pub mod track;

pub use demod::{power_buffer, Demodulator};
pub use message::{decode, position, Message, Payload};
pub use track::{Aircraft, Tracker};
