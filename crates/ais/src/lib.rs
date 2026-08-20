//! AIS reception: framing and message decoding for ITU-R M.1371.
//!
//! Ships transmit on two 25 kHz channels in the marine VHF band, 161.975 MHz
//! and 162.025 MHz, using GMSK at 9600 bits per second. The link layer is
//! HDLC and the payload is a packed bit field.

#![no_std]

pub mod demod;
pub mod frame;
pub mod message;
pub mod track;

pub use frame::{destuff, fcs, nrzi_decode, pack, FLAG, MAX_PAYLOAD_BITS, MAX_PAYLOAD_BYTES, SLOT_BITS};
pub use demod::{BitSync, Framer, FramerStats, BAUD};
pub use message::{decode, Message, Position};
pub use track::{Ship, Tracker};
