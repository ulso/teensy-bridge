//! Endpoint queue heads (dQH) and transfer descriptors (dTD).
//!
//! Layouts are fixed by the ChipIdea device controller — see the i.MX RT1060
//! reference manual, "Device Data Structures". The controller reads and writes
//! these in memory, so every field is accessed volatile and every struct is
//! aligned as the hardware requires.

use core::cell::UnsafeCell;

use crate::dcache;

/// A volatile cell. Like `VolatileCell`, but local so this crate stays
/// dependency-light.
#[repr(transparent)]
pub struct VCell<T: Copy>(UnsafeCell<T>);

impl<T: Copy> VCell<T> {
    pub const fn new(value: T) -> Self {
        Self(UnsafeCell::new(value))
    }

    #[inline(always)]
    pub fn read(&self) -> T {
        // SAFETY: the pointer comes from a live UnsafeCell of the right type.
        unsafe { self.0.get().read_volatile() }
    }

    #[inline(always)]
    pub fn write(&self, value: T) {
        // SAFETY: as above.
        unsafe { self.0.get().write_volatile(value) }
    }
}

// --- dTD -------------------------------------------------------------------

/// Transfer descriptor status bits, in the token's low byte.
pub mod status {
    pub const ACTIVE: u32 = 1 << 7;
    pub const HALTED: u32 = 1 << 6;
    pub const DATA_BUFFER_ERROR: u32 = 1 << 5;
    pub const TRANSACTION_ERROR: u32 = 1 << 3;
    pub const ANY_ERROR: u32 = HALTED | DATA_BUFFER_ERROR | TRANSACTION_ERROR;
}

const TOKEN_IOC: u32 = 1 << 15;
const TOKEN_TOTAL_BYTES_SHIFT: u32 = 16;
const TOKEN_TOTAL_BYTES_MASK: u32 = 0x7fff << TOKEN_TOTAL_BYTES_SHIFT;

/// A device transfer descriptor.
///
/// The hardware defines 32 bytes: a next pointer, a token, five buffer page
/// pointers, and one reserved word. The reserved word is where
/// `last_transfer_size` lives, which is how [`Td::bytes_transferred`] can
/// recover the transferred count from the token's remaining-bytes field.
///
/// Deliberately *not* over-aligned: a `Td` also appears as the overlay inside
/// a [`Qh`] at byte offset 8, which forcing 32-byte alignment would break.
/// Standalone descriptors get their alignment from the array that holds them.
#[repr(C)]
pub struct Td {
    next: VCell<u32>,
    token: VCell<u32>,
    buffer_pointers: [VCell<u32>; 5],
    /// Software-only, occupying the descriptor's reserved word.
    last_transfer_size: VCell<u32>,
}

const _: () = assert!(core::mem::size_of::<Td>() == 32);

impl Td {
    pub const fn new() -> Self {
        Td {
            next: VCell::new(0),
            token: VCell::new(0),
            buffer_pointers: [
                VCell::new(0),
                VCell::new(0),
                VCell::new(0),
                VCell::new(0),
                VCell::new(0),
            ],
            last_transfer_size: VCell::new(0),
        }
    }

    /// Points this descriptor at `ptr`, for a transfer of `size` bytes.
    ///
    /// The controller walks up to five 4 KiB pages. The first pointer carries
    /// the byte offset within its page; the rest must be page-aligned
    /// successors, which is what the loop below builds.
    pub fn set_buffer(&mut self, ptr: *mut u8, size: usize) {
        let token = (self.token.read() & !TOKEN_TOTAL_BYTES_MASK)
            | ((size as u32) << TOKEN_TOTAL_BYTES_SHIFT);
        self.token.write(token);
        self.last_transfer_size.write(size as u32);

        if size == 0 {
            for p in &self.buffer_pointers {
                p.write(0);
            }
            return;
        }

        const PAGE: u32 = 4096;
        self.buffer_pointers[0].write(ptr as u32);
        for idx in 1..self.buffer_pointers.len() {
            let prev = self.buffer_pointers[idx - 1].read();
            self.buffer_pointers[idx].write((prev & !(PAGE - 1)) + PAGE);
        }
    }

    /// Bytes actually moved by the last transfer.
    ///
    /// The controller decrements the token's byte count as it goes, so what
    /// remains is what it did not transfer.
    pub fn bytes_transferred(&self) -> usize {
        let remaining = (self.token.read() & TOKEN_TOTAL_BYTES_MASK) >> TOKEN_TOTAL_BYTES_SHIFT;
        (self.last_transfer_size.read().saturating_sub(remaining)) as usize
    }

    pub fn status(&self) -> u32 {
        self.token.read() & 0xff
    }

    pub fn clear_status(&mut self) {
        self.token.write(self.token.read() & !0xff);
    }

    /// Marks this descriptor as the end of the chain.
    pub fn set_terminate(&mut self) {
        self.next.write(1);
    }

    pub fn set_next(&mut self, next: *const Td) {
        self.next.write(next as u32);
    }

    pub fn set_active(&mut self) {
        self.token.write((self.token.read() & !0xff) | status::ACTIVE);
    }

    pub fn set_interrupt_on_complete(&mut self, ioc: bool) {
        let token = self.token.read();
        self.token
            .write(if ioc { token | TOKEN_IOC } else { token & !TOKEN_IOC });
    }

    pub fn clean_invalidate(&self) {
        dcache::clean_invalidate_obj(self);
    }

    /// Drops this descriptor from the cache so a read sees what the controller
    /// wrote. Safe because a `Td` is exactly one 32-byte cache line and owns
    /// it outright.
    pub fn invalidate(&self) {
        dcache::invalidate(self as *const Td as usize, core::mem::size_of::<Td>());
    }
}

// --- dQH -------------------------------------------------------------------

const CAP_IOS: u32 = 1 << 15;
const CAP_ZLT: u32 = 1 << 29;
const CAP_MAX_PACKET_SHIFT: u32 = 16;
const CAP_MAX_PACKET_MASK: u32 = 0x7ff << CAP_MAX_PACKET_SHIFT;

/// An endpoint queue head.
///
/// 64-byte aligned, and the array of them must start on a 2 KiB boundary —
/// see [`crate::State`].
#[repr(C, align(64))]
pub struct Qh {
    capabilities: VCell<u32>,
    _current_td: VCell<u32>,
    overlay: Td,
    /// The 8-byte SETUP packet the controller latches for control endpoints.
    setup: VCell<u64>,
}

const _: () = assert!(core::mem::size_of::<Qh>() == 64);

impl Qh {
    pub const fn new() -> Self {
        Qh {
            capabilities: VCell::new(0),
            _current_td: VCell::new(0),
            overlay: Td::new(),
            setup: VCell::new(0),
        }
    }

    /// Reads the latched SETUP packet.
    ///
    /// The caller is responsible for the setup tripwire protocol — see
    /// `ControlPipe::setup`.
    pub fn setup(&self) -> u64 {
        self.setup.read()
    }

    pub fn overlay_mut(&mut self) -> &mut Td {
        &mut self.overlay
    }

    pub fn set_max_packet_len(&mut self, len: usize) {
        let len = (len.min(1024) as u32) << CAP_MAX_PACKET_SHIFT;
        self.capabilities
            .write((self.capabilities.read() & !CAP_MAX_PACKET_MASK) | len);
    }

    #[cfg_attr(not(test), allow(dead_code))]
    pub fn max_packet_len(&self) -> usize {
        ((self.capabilities.read() & CAP_MAX_PACKET_MASK) >> CAP_MAX_PACKET_SHIFT) as usize
    }

    /// Enables hardware zero-length termination.
    ///
    /// The ZLT bit is inverted in hardware: 0 means "send the terminating
    /// zero-length packet for me".
    pub fn set_zero_length_termination(&mut self, zlt: bool) {
        let caps = self.capabilities.read();
        self.capabilities
            .write(if zlt { caps & !CAP_ZLT } else { caps | CAP_ZLT });
    }

    pub fn set_interrupt_on_setup(&mut self, ios: bool) {
        let caps = self.capabilities.read();
        self.capabilities
            .write(if ios { caps | CAP_IOS } else { caps & !CAP_IOS });
    }

    pub fn clean_invalidate(&self) {
        dcache::clean_invalidate_obj(self);
    }

    /// Drops this queue head from the cache. Needed before reading the SETUP
    /// buffer, which the controller writes behind our back. A `Qh` is 64-byte
    /// aligned and 64 bytes long, so it owns its cache lines.
    pub fn invalidate(&self) {
        dcache::invalidate(self as *const Qh as usize, core::mem::size_of::<Qh>());
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn td_token_fields_are_independent() {
        let mut td = Td::new();
        let mut buf = [0u8; 64];

        td.set_buffer(buf.as_mut_ptr(), 64);
        assert_eq!(td.bytes_transferred(), 0, "nothing transferred yet");

        td.set_interrupt_on_complete(true);
        td.set_active();
        assert_eq!(td.status(), status::ACTIVE);
        // Setting status must not clobber the byte count.
        assert_eq!(td.bytes_transferred(), 0);

        td.clear_status();
        assert_eq!(td.status(), 0);
    }

    #[test]
    fn td_reports_short_transfers() {
        let mut td = Td::new();
        let mut buf = [0u8; 512];
        td.set_buffer(buf.as_mut_ptr(), 512);

        // Hardware leaves 100 bytes unconsumed: a 412-byte short packet.
        let token = td.token.read();
        td.token
            .write((token & !TOKEN_TOTAL_BYTES_MASK) | (100 << TOKEN_TOTAL_BYTES_SHIFT));
        assert_eq!(td.bytes_transferred(), 412);
    }

    #[test]
    fn td_buffer_pointers_walk_pages() {
        let mut td = Td::new();
        let mut buf = [0u8; 64];
        td.set_buffer(buf.as_mut_ptr(), 64);

        let first = td.buffer_pointers[0].read();
        assert_eq!(first, buf.as_mut_ptr() as u32);
        for idx in 1..5 {
            let expected = (td.buffer_pointers[idx - 1].read() & !4095) + 4096;
            assert_eq!(td.buffer_pointers[idx].read(), expected);
        }
    }

    #[test]
    fn td_zero_length_clears_pointers() {
        let mut td = Td::new();
        let mut buf = [0u8; 64];
        td.set_buffer(buf.as_mut_ptr(), 64);
        td.set_buffer(core::ptr::null_mut(), 0);
        for p in &td.buffer_pointers {
            assert_eq!(p.read(), 0);
        }
    }

    #[test]
    fn qh_capability_bits() {
        let mut qh = Qh::new();

        qh.set_max_packet_len(512);
        assert_eq!(qh.max_packet_len(), 512);

        // Clamped to the hardware maximum.
        qh.set_max_packet_len(0xffff);
        assert_eq!(qh.max_packet_len(), 1024);

        // ZLT is stored inverted, and must not disturb the packet length.
        qh.set_zero_length_termination(true);
        assert_eq!(qh.capabilities.read() & CAP_ZLT, 0);
        qh.set_zero_length_termination(false);
        assert_eq!(qh.capabilities.read() & CAP_ZLT, CAP_ZLT);
        assert_eq!(qh.max_packet_len(), 1024);

        qh.set_interrupt_on_setup(true);
        assert_eq!(qh.capabilities.read() & CAP_IOS, CAP_IOS);
        assert_eq!(qh.max_packet_len(), 1024);
    }
}
