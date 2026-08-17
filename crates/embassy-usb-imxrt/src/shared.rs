//! State shared between the interrupt handler and the async tasks.
//!
//! The controller reports everything through one interrupt vector per core, so
//! the handler's job is to translate hardware events into wakeups and latched
//! flags. Tasks then consume those flags. Nothing here allocates or blocks.

use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

use embassy_sync::waitqueue::AtomicWaker;

/// Endpoints per direction supported by the hardware.
pub const MAX_ENDPOINTS: usize = 8;
/// One slot per endpoint per direction.
pub const EP_SLOTS: usize = MAX_ENDPOINTS * 2;

/// Slot index for an endpoint. Matches the queue head list ordering the
/// hardware expects: OUT then IN, for each endpoint number.
pub const fn slot(index: usize, is_in: bool) -> usize {
    index * 2 + is_in as usize
}

/// Bus event flags, latched by the interrupt handler.
pub mod event {
    pub const RESET: u32 = 1 << 0;
    pub const SUSPEND: u32 = 1 << 1;
    pub const PORT_CHANGE: u32 = 1 << 2;
}

pub struct Shared {
    /// One waker per endpoint slot, used for both transfer completion and for
    /// `wait_enabled`. An endpoint is owned by exactly one task, so the two
    /// uses never overlap.
    pub ep_waker: [AtomicWaker; EP_SLOTS],
    pub bus_waker: AtomicWaker,
    /// Completed transfers, in `ENDPTCOMPLETE` bit layout (OUT in 0..8, IN in
    /// 16..24). Latched here because the handler clears the hardware register.
    pub ep_complete: AtomicU32,
    /// Currently enabled endpoints, same bit layout.
    pub ep_enabled: AtomicU32,
    /// A SETUP packet is waiting in the endpoint 0 queue head.
    pub setup_pending: AtomicBool,
    /// Latched [`event`] flags.
    pub bus_events: AtomicU32,

    // --- Bring-up counters, read via `crate::diagnostics` ---
    /// Times `Bus::enable` has run.
    pub enables: AtomicU32,
    /// Bus resets seen from the host.
    pub resets: AtomicU32,
    /// SETUP packets latched.
    pub setups: AtomicU32,
}

impl Shared {
    pub const fn new() -> Self {
        Self {
            ep_waker: [const { AtomicWaker::new() }; EP_SLOTS],
            bus_waker: AtomicWaker::new(),
            ep_complete: AtomicU32::new(0),
            ep_enabled: AtomicU32::new(0),
            setup_pending: AtomicBool::new(false),
            bus_events: AtomicU32::new(0),
            enables: AtomicU32::new(0),
            resets: AtomicU32::new(0),
            setups: AtomicU32::new(0),
        }
    }

    /// Clears every latched event. Used on bus reset, so stale completions
    /// from before the reset cannot leak into the new session.
    pub fn reset(&self) {
        self.ep_complete.store(0, Ordering::Release);
        self.ep_enabled.store(0, Ordering::Release);
        self.setup_pending.store(false, Ordering::Release);
    }

    /// Consumes the completion flag for one endpoint, returning whether it was
    /// set.
    pub fn take_complete(&self, bit: u32) -> bool {
        self.ep_complete.fetch_and(!bit, Ordering::AcqRel) & bit != 0
    }

    pub fn is_enabled(&self, bit: u32) -> bool {
        self.ep_enabled.load(Ordering::Acquire) & bit != 0
    }

    pub fn set_enabled(&self, bit: u32, enabled: bool) {
        if enabled {
            self.ep_enabled.fetch_or(bit, Ordering::AcqRel);
        } else {
            self.ep_enabled.fetch_and(!bit, Ordering::AcqRel);
        }
    }
}

/// Per-core shared state. Index with `core_index()`.
pub static SHARED: [Shared; 2] = [Shared::new(), Shared::new()];

/// Index into [`SHARED`] for USB core `N` (1 or 2).
pub const fn core_index(n: u8) -> usize {
    (n - 1) as usize
}

/// Wakes the tasks waiting on every endpoint whose bit is set in `mask`, which
/// is in `ENDPTCOMPLETE` layout.
pub fn wake_endpoints(shared: &Shared, mask: u32) {
    for index in 0..MAX_ENDPOINTS {
        if mask & (1 << index) != 0 {
            shared.ep_waker[slot(index, false)].wake();
        }
        if mask & (1 << (index + 16)) != 0 {
            shared.ep_waker[slot(index, true)].wake();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn slots_are_unique_and_ordered() {
        // The queue head list is indexed 2*ep + direction, so OUT must come
        // first for each endpoint number.
        assert_eq!(slot(0, false), 0);
        assert_eq!(slot(0, true), 1);
        assert_eq!(slot(1, false), 2);
        assert_eq!(slot(7, true), 15);
        assert!(slot(7, true) < EP_SLOTS);
    }

    #[test]
    fn take_complete_consumes_once() {
        let shared = Shared::new();
        let bit = 1 << 3;
        shared.ep_complete.store(bit, Ordering::Release);

        assert!(shared.take_complete(bit));
        assert!(!shared.take_complete(bit), "flag must not fire twice");
    }

    #[test]
    fn take_complete_leaves_other_endpoints_alone() {
        let shared = Shared::new();
        shared.ep_complete.store((1 << 3) | (1 << 19), Ordering::Release);

        assert!(shared.take_complete(1 << 3));
        assert!(shared.take_complete(1 << 19), "IN endpoint flag was clobbered");
    }

    #[test]
    fn reset_clears_latched_state() {
        let shared = Shared::new();
        shared.ep_complete.store(0xffff_ffff, Ordering::Release);
        shared.ep_enabled.store(0xffff_ffff, Ordering::Release);
        shared.setup_pending.store(true, Ordering::Release);

        shared.reset();

        assert_eq!(shared.ep_complete.load(Ordering::Acquire), 0);
        assert_eq!(shared.ep_enabled.load(Ordering::Acquire), 0);
        assert!(!shared.setup_pending.load(Ordering::Acquire));
    }
}
