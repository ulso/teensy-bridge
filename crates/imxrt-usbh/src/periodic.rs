//! The EHCI periodic schedule.
//!
//! The asynchronous schedule is a ring the controller walks whenever it has
//! spare bus time; the periodic schedule is a 1024-entry table indexed by the
//! frame counter, walked once per frame. Endpoints that need a guaranteed
//! slice of every frame -- interrupt and isochronous -- live here, and cannot
//! be served from the async ring at all.
//!
//! # Why this exists
//!
//! A FUNcube Dongle Pro+ cannot be driven without it. Both of its useful
//! endpoints are periodic: HID tuning on interrupt IN/OUT, and I/Q on an
//! isochronous IN. The HID specification does allow reports through endpoint
//! zero, and this driver relied on that -- but the dongle answers only on its
//! interrupt endpoints, and every control-pipe HID request times out. That is
//! recorded in the firmware's `funcube` module, and confirmed again on this
//! board: `GET_REPORT`, `SET_REPORT`, at 64 bytes and at 8, all timeouts,
//! against a device that enumerates perfectly.
//!
//! # Interrupt first
//!
//! Interrupt transfers reuse the queue heads and qTDs the async schedule
//! already builds; only the linkage and one mask differ. Isochronous needs a
//! different descriptor form entirely (iTD, or siTD behind a hub), so it is a
//! separate step. Interrupt alone makes the tuner work, which is the half that
//! turns an unusable device into a usable one.

use core::cell::UnsafeCell;

use crate::descriptor::{LINK_TYPE_QH, Qh, TERMINATE};

/// Entries in the frame list. Fixed by the specification; `FRINDEX` wraps
/// here, and the register that selects a shorter list is optional and not
/// implemented on this part.
pub const FRAME_LIST_LEN: usize = 1024;

/// The frame list itself.
///
/// The controller reads this by DMA, so it must be uncached, 4 KiB aligned,
/// and `static`. Alignment is not a suggestion: `PERIODICLISTBASE` ignores the
/// low twelve bits, so a misaligned list is silently read from the wrong
/// address.
#[repr(C, align(4096))]
pub struct FrameList(UnsafeCell<[u32; FRAME_LIST_LEN]>);

// SAFETY: a `PeriodicSchedule` owns its `FrameList` exclusively; the cell
// exists because the controller reads it behind our back.
unsafe impl Sync for FrameList {}

impl Default for FrameList {
    fn default() -> Self {
        Self::new()
    }
}

impl FrameList {
    pub const fn new() -> Self {
        // Every entry invalid until something is linked in. A zeroed list
        // would be read as a pointer to address zero rather than as an empty
        // slot, and the controller would fetch descriptors out of the vector
        // table.
        FrameList(UnsafeCell::new([TERMINATE; FRAME_LIST_LEN]))
    }

    fn as_ptr(&self) -> *const u32 {
        self.0.get() as *const u32
    }

    /// Points every `interval`th entry at `qh`.
    ///
    /// `interval` is in frames and is rounded down to a power of two, because
    /// the frame list is walked by index: a period that does not divide 1024
    /// would visit the endpoint at an uneven rate, which for an interrupt
    /// endpoint means jitter and for isochronous means dropped frames.
    ///
    /// Called before the schedule is enabled, so no descriptor is being walked
    /// while the table changes.
    pub fn link(&self, qh: *const Qh, interval: usize) {
        let period = interval.max(1).next_power_of_two().min(FRAME_LIST_LEN);
        let period = if period > interval.max(1) { period / 2 } else { period };
        let period = period.max(1);
        let entry = (qh as u32) | LINK_TYPE_QH;

        // SAFETY: exclusive access; the caller guarantees the schedule is not
        // running yet.
        let list = unsafe { &mut *self.0.get() };
        let mut index = 0;
        while index < FRAME_LIST_LEN {
            list[index] = entry;
            index += period;
        }
        crate::dcache::clean(self.as_ptr() as usize, core::mem::size_of::<Self>());
    }
}

/// Interrupt schedule mask: which microframes of a frame the transaction may
/// start in.
///
/// Microframe zero only. A high-speed endpoint can be spread across several,
/// but a full-speed device attached directly to the root port has no
/// microframes to spread across -- the port runs at 12 Mbit/s and a frame is
/// a frame. Zero here would be the mistake that matters: a queue head in the
/// periodic list with an empty S-mask is walked and never executed, which
/// looks exactly like a device that does not answer.
pub const S_MASK_FRAME_START: u32 = 0x01;

/// Adds the interrupt schedule mask to a queue head already configured for its
/// endpoint.
///
/// Separate from `Qh::configure` because that is shared with the asynchronous
/// schedule, where these bits must stay clear.
pub fn set_interrupt_schedule(qh: &mut Qh, s_mask: u32) {
    qh.set_capabilities_mask(s_mask);
}

/// Builds the periodic schedule and points the controller at it.
///
/// Returns the address to write to `PERIODICLISTBASE`.
pub fn install(list: &'static FrameList, heads: &[(*const Qh, usize)]) -> u32 {
    for &(qh, interval) in heads {
        list.link(qh, interval);
    }
    list.as_ptr() as u32
}
