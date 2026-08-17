//! D-cache maintenance for DMA-visible memory.
//!
//! Duplicated from `embassy-usb-imxrt` rather than shared: the two drivers are
//! independent crates and this is thirty lines of cache maintenance that must
//! not acquire a dependency edge between them.
//!
//! The Cortex-M7 in the i.MX RT1062 has a write-back data cache, and the USB
//! controller is a bus master that does not participate in cache coherency.
//! Every queue head, transfer descriptor, and data buffer therefore needs
//! explicit maintenance around each transfer.
//!
//! These operations are no-ops for addresses that are not cacheable (DTCM, for
//! example), so they are safe to apply unconditionally.
//!
//! # Line granularity
//!
//! Maintenance works on whole 32-byte cache lines. `invalidate` on a region
//! that shares a line with unrelated data would discard that neighbour's
//! pending writes, so every buffer this crate invalidates is allocated
//! 32-byte aligned and 32-byte padded — see [`crate::EndpointMemory`].

use cortex_m::asm::{dsb, isb};
use cortex_m::peripheral::CBP;

/// Cortex-M7 cache line size, in bytes.
pub const LINE_SIZE: usize = 32;

/// Rounds `size` up to a whole number of cache lines.
///
/// Unused here: this crate's buffers are fixed-size and aligned by type. Kept
/// so the module stays identical to its twin in `embassy-usb-imxrt`.
#[allow(dead_code)]
pub const fn round_up_to_line(size: usize) -> usize {
    size.div_ceil(LINE_SIZE) * LINE_SIZE
}

/// Runs a cache maintenance operation over every line covering
/// `addr..addr + size`.
///
/// `op` is one of the `CBP` register fields, each of which takes a virtual
/// address and acts on the line containing it.
#[inline]
fn by_address(addr: usize, size: usize, op: impl Fn(&cortex_m::peripheral::cbp::RegisterBlock, u32)) {
    if size == 0 {
        return;
    }

    // SAFETY: CBP::PTR points at the static Cache and Branch Predictor
    // maintenance block. Every register we touch is write-only, so there is no
    // read-modify-write to race with anyone else.
    let cbp = unsafe { &*CBP::PTR };

    dsb();

    let lines = (size - 1) / LINE_SIZE + 1;
    let mut addr = addr & !(LINE_SIZE - 1);
    for _ in 0..lines {
        op(cbp, addr as u32);
        addr += LINE_SIZE;
    }

    dsb();
    isb();
}

/// Writes dirty lines back to memory, so the USB controller sees what the CPU
/// wrote. Use before handing a buffer to the hardware for an IN transfer.
pub fn clean(addr: usize, size: usize) {
    // SAFETY: write to a write-only maintenance register.
    by_address(addr, size, |cbp, addr| unsafe { cbp.dccmvac.write(addr) });
}

/// Drops cached lines, so the CPU re-reads what the USB controller wrote. Use
/// after an OUT transfer completes, before reading the buffer.
///
/// # Safety of neighbouring data
///
/// Any dirty line in the range is discarded rather than written back. Only
/// call this on regions that own their cache lines outright.
pub fn invalidate(addr: usize, size: usize) {
    // SAFETY: write to a write-only maintenance register.
    by_address(addr, size, |cbp, addr| unsafe { cbp.dcimvac.write(addr) });
}

/// Writes dirty lines back and then drops them. Use on descriptors, which the
/// CPU and the controller both write.
pub fn clean_invalidate(addr: usize, size: usize) {
    // SAFETY: write to a write-only maintenance register.
    by_address(addr, size, |cbp, addr| unsafe { cbp.dccimvac.write(addr) });
}

/// Cleans and invalidates the lines backing `value`.
#[allow(dead_code)]
pub fn clean_invalidate_obj<T>(value: &T) {
    clean_invalidate(value as *const T as usize, core::mem::size_of::<T>());
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rounds_up_to_whole_lines() {
        assert_eq!(round_up_to_line(0), 0);
        assert_eq!(round_up_to_line(1), 32);
        assert_eq!(round_up_to_line(32), 32);
        assert_eq!(round_up_to_line(33), 64);
        assert_eq!(round_up_to_line(512), 512);
        assert_eq!(round_up_to_line(513), 544);
    }
}
