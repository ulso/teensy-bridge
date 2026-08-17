//! Pure logic for teensy-bridge.
//!
//! Everything here is free of hardware and of embassy, so it builds and runs
//! on the host. The firmware binary cannot be unit tested — it only links for
//! `thumbv7em-none-eabihf` — so anything worth testing lives here instead.
//! That will matter most for the `rtl_tcp` command codec and the RTL2832
//! register arithmetic.

#![no_std]

pub mod net;
pub mod rng;

pub use net::prefix_to_mask;
pub use rng::SeedRng;
