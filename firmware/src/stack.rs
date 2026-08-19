//! Stack depth measurement.
//!
//! A stack overflow on this chip is silent. The stack grows down from the top
//! of DTCM towards address zero, so overflowing it walks into whatever sits
//! below -- and once the fault handler's own working space is gone, the
//! HardFault handler cannot run either. The board resets with no panic, no
//! fault message and `SRSR` reporting only "software or lockup", which is
//! indistinguishable by eye from a hang.
//!
//! Painting the unused stack at boot and scanning for the deepest disturbed
//! word turns that into a number that can be watched climbing.

unsafe extern "C" {
    /// Lowest address the stack may occupy -- the limit, despite the name.
    static __estack: u32;
    /// Initial stack pointer, at the top of the region.
    static __sstack: u32;
}

/// Unlikely to occur as real data, and obvious in a memory dump.
const PAINT: u32 = 0xC0FF_EE00;

/// Words left unpainted below the caller's own frame, so painting cannot
/// scribble over the frame doing the painting.
const HEADROOM: usize = 128;

fn bounds() -> (usize, usize) {
    (
        core::ptr::addr_of!(__estack) as usize,
        core::ptr::addr_of!(__sstack) as usize,
    )
}

/// Fills the unused stack with [`PAINT`].
///
/// Call once, as early in `main` as possible: anything already on the stack
/// above the current frame is never painted and so reads as "used" forever.
pub fn paint() {
    let (bottom, _) = bounds();
    let sp = cortex_m::register::msp::read() as usize;
    let limit = sp.saturating_sub(HEADROOM * 4);

    let mut addr = bottom;
    while addr < limit {
        // SAFETY: within the linker-defined stack region and below the current
        // frame, so no live data is touched.
        unsafe { core::ptr::write_volatile(addr as *mut u32, PAINT) };
        addr += 4;
    }
}

/// Returns (bytes used at the deepest point, bytes the stack can hold).
///
/// Finds the lowest address still holding the pattern. Anything below that was
/// never reached; everything above it was, at some point, part of a frame.
pub fn high_water() -> (usize, usize) {
    let (bottom, top) = bounds();
    let mut addr = bottom;
    while addr < top {
        // SAFETY: reading within the stack region.
        if unsafe { core::ptr::read_volatile(addr as *const u32) } != PAINT {
            break;
        }
        addr += 4;
    }
    (top - addr, top - bottom)
}
