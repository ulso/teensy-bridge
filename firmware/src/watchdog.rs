//! The hardware watchdog, as a way of surviving a starved executor.
//!
//! # Why this exists
//!
//! Embassy runs every task on one thread, and awaiting a future that is always
//! ready does not yield. So a sample loop that cannot keep up with its input
//! never gives the network or the serial console a turn, and the board stops
//! answering entirely: no fault, no panic, no log, no reset. It is
//! indistinguishable from dead hardware, and the only way out is the button.
//!
//! That is not a theoretical failure. Enabling ADS-B at 2.4 Msps does it every
//! time, and every occurrence cost a physical button press to recover from,
//! which makes the bug almost impossible to iterate on.
//!
//! With this running, a stall reboots the board after four seconds and `SRSR`
//! reports `WATCHDOG1` on the way back up -- so the failure identifies itself,
//! and the board comes back on its own.
//!
//! # Why the registers are written directly
//!
//! `imxrt-ral` ships no `wdog` module for the 1060 family, so there is nothing
//! to call. The block is four 16-bit registers and the sequence is fixed.

/// WDOG1 on the i.MX RT1060.
const WDOG1: usize = 0x400B_8000;
const WCR: usize = WDOG1; // control
const WSR: usize = WDOG1 + 0x02; // service
const WMCR: usize = WDOG1 + 0x08; // miscellaneous

/// Watchdog enable. Once set it cannot be cleared by software, which is the
/// point of it.
const WCR_WDE: u16 = 1 << 2;

/// Timeout, in half-second steps, minus one. Four seconds.
///
/// Long enough that no ordinary stall trips it -- enumeration and the DSP's
/// worst buffer are far below it -- and short enough to be useful.
const TIMEOUT: u16 = 7;

/// Starts the watchdog. Cannot be undone.
///
/// # Safety
///
/// Call once, before the executor starts, and only where [`feed`] will then be
/// called often enough.
pub unsafe fn start() {
    unsafe {
        // The power-down counter is a separate timer that resets the chip
        // sixteen seconds after boot unless it is switched off. It is not the
        // watchdog and is not wanted.
        core::ptr::write_volatile(WMCR as *mut u16, 0);

        // Read-modify-write rather than a fresh value: `WCR` also holds the
        // bits that decide whether the reset lines are asserted, and they are
        // active low. Writing a clean word with only the timeout and enable
        // set would assert them and reset the board immediately.
        let current = core::ptr::read_volatile(WCR as *const u16);
        let next = (current & 0x00FF) | (TIMEOUT << 8) | WCR_WDE;
        core::ptr::write_volatile(WCR as *mut u16, next);
    }
}

/// Restarts the timer. Must be called more often than [`TIMEOUT`].
pub fn feed() {
    // The two-word sequence is what the hardware requires; a single write, or
    // the words in the other order, does nothing at all.
    unsafe {
        core::ptr::write_volatile(WSR as *mut u16, 0x5555);
        core::ptr::write_volatile(WSR as *mut u16, 0xAAAA);
    }
}
