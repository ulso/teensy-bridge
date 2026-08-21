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
const BASE: usize = 0x400B_8000;
const WCR: usize = BASE; // control
const WSR: usize = BASE + 0x02; // service
const WICR: usize = BASE + 0x06; // interrupt control
const WMCR: usize = BASE + 0x08; // miscellaneous

/// Watchdog enable. Once set it cannot be cleared by software, which is the
/// point of it.
const WCR_WDE: u16 = 1 << 2;

/// Timeout, in half-second steps, minus one. Four seconds.
///
/// Long enough that no ordinary stall trips it -- enumeration and the DSP's
/// worst buffer are far below it -- and short enough to be useful.
const TIMEOUT: u16 = 7;

/// `WICR.WIE`, with an interrupt one half-second before the reset.
///
/// The interrupt is the useful half of this. A watchdog that only resets says
/// that the board stopped; one that interrupts first says *where* it stopped,
/// because the handler can read the program counter the exception pushed --
/// which is the loop that was refusing to yield.
///
/// Nothing is logged from that handler. The UART it would log through is the
/// one `defmt` owns, and an interrupt handler writing to it is the re-entrancy
/// hazard `serial_cmd` documents avoiding. The record goes to `.uninit`
/// instead, with no lock and no peripheral, and the next boot prints it.
const WICR_ENABLE: u16 = (1 << 15) | 1;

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

        // Before `WCR`, because these fields are write-once after reset.
        core::ptr::write_volatile(WICR as *mut u16, WICR_ENABLE);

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

/// Captures the interrupted program counter when the watchdog is about to fire.
///
/// Naked, and a trampoline, because the value wanted is the stack pointer *as
/// the exception left it*. Any ordinary function prologue moves it first, so
/// there would be no way to find the frame from inside Rust. `EXC_RETURN` bit
/// 2 says which stack the frame is on.
#[unsafe(naked)]
#[unsafe(no_mangle)]
unsafe extern "C" fn WDOG1() {
    core::arch::naked_asm!(
        "tst lr, #4",
        "ite eq",
        "mrseq r0, msp",
        "mrsne r0, psp",
        "b {stalled}",
        stalled = sym stalled,
    )
}

/// Records the stall. Returns normally, so the watchdog still does the reset
/// and `SRSR` still reports `WATCHDOG1` on the way back up.
unsafe extern "C" fn stalled(frame: *const u32) {
    // The exception frame is r0, r1, r2, r3, r12, lr, pc, xpsr.
    let (lr, pc) = unsafe { (frame.add(5).read_volatile(), frame.add(6).read_volatile()) };
    crate::faultlog::record(crate::faultlog::STALL, pc, lr);

    // Clear the interrupt, or it re-enters continuously for the half second
    // before the reset and the board spends it servicing this instead.
    unsafe {
        let current = core::ptr::read_volatile(WICR as *const u16);
        core::ptr::write_volatile(WICR as *mut u16, current | (1 << 14));
    }
}
