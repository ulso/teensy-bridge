//! Bookkeeping for a streaming transfer ring.
//!
//! Sustained bulk IN needs the controller to always have an active descriptor
//! ahead of it. A single buffer cannot do that: between one transfer finishing
//! and the next being queued, the device is NAKed and a device that streams
//! continuously -- like an RTL-SDR -- overruns its FIFO and drops samples.
//!
//! The arrangement is a circular chain of descriptors, all armed up front. The
//! controller walks them in order; software consumes finished ones from behind
//! and re-arms them. As long as software keeps ahead, the controller never
//! runs out.
//!
//! # The stall
//!
//! If software falls behind, the controller reaches a descriptor software has
//! not re-armed, finds it inactive, and stops working that queue head. It does
//! not resume on its own: the queue head has to be pointed at an active
//! descriptor again. Detecting that and restarting is the difference between
//! "drops a buffer under load" and "stops forever", so it is tracked
//! explicitly here rather than left to hardware behaviour.
//!
//! This module is pure index arithmetic and is covered by host tests. The
//! hardware half lives in `stream.rs`.

/// Tracks ownership of the descriptors in a ring.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RingState<const N: usize> {
    /// Next descriptor software will inspect. The controller is at or ahead
    /// of this one.
    head: usize,
    /// How many descriptors are currently armed for the controller.
    armed: usize,
    /// Buffers dropped because software did not re-arm in time.
    overruns: u32,
}

impl<const N: usize> Default for RingState<N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const N: usize> RingState<N> {
    pub const fn new() -> Self {
        assert!(N >= 2, "a ring needs at least two descriptors to overlap");
        Self {
            head: 0,
            armed: 0,
            overruns: 0,
        }
    }

    /// Marks every descriptor as armed, as after `start`.
    pub fn arm_all(&mut self) {
        self.head = 0;
        self.armed = N;
    }

    pub fn head(&self) -> usize {
        self.head
    }

    pub fn armed(&self) -> usize {
        self.armed
    }

    pub fn overruns(&self) -> u32 {
        self.overruns
    }

    /// Whether the controller has run out of armed descriptors.
    ///
    /// It stops at the first inactive one and will not restart by itself.
    pub fn is_stalled(&self) -> bool {
        self.armed == 0
    }

    /// Accounts for one descriptor completing, returning its index.
    ///
    /// Returns `None` if nothing is outstanding, which means the caller
    /// checked a descriptor the controller does not own.
    pub fn consume(&mut self) -> Option<usize> {
        if self.armed == 0 {
            return None;
        }
        let index = self.head;
        self.head = (self.head + 1) % N;
        self.armed -= 1;
        Some(index)
    }

    /// Accounts for re-arming the descriptor at `index`.
    ///
    /// Re-arming is only sound behind the controller, which is why this takes
    /// the index the caller just consumed rather than choosing one itself.
    pub fn rearm(&mut self) {
        debug_assert!(self.armed < N, "re-armed more descriptors than exist");
        if self.armed < N {
            self.armed += 1;
        }
    }

    /// Records that a buffer was lost because the ring ran dry.
    pub fn note_overrun(&mut self) {
        self.overruns = self.overruns.saturating_add(1);
    }

    /// How far the ring is from running dry, as a fraction in tenths.
    ///
    /// Useful as a health signal while streaming: a margin that trends towards
    /// zero means software is not keeping up and an overrun is coming.
    pub fn margin_tenths(&self) -> u32 {
        (self.armed as u32 * 10) / N as u32
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_fresh_ring_owns_nothing() {
        let r = RingState::<4>::new();
        assert_eq!(r.armed(), 0);
        assert!(r.is_stalled(), "nothing armed means the controller has no work");
        assert_eq!(r.head(), 0);
    }

    #[test]
    fn arming_hands_every_descriptor_to_the_controller() {
        let mut r = RingState::<4>::new();
        r.arm_all();
        assert_eq!(r.armed(), 4);
        assert!(!r.is_stalled());
    }

    #[test]
    fn consuming_walks_the_ring_in_order_and_wraps() {
        let mut r = RingState::<4>::new();
        r.arm_all();
        assert_eq!(r.consume(), Some(0));
        assert_eq!(r.consume(), Some(1));
        assert_eq!(r.consume(), Some(2));
        assert_eq!(r.consume(), Some(3));
        // Wraps rather than running off the end.
        r.rearm();
        assert_eq!(r.consume(), Some(0));
    }

    #[test]
    fn consuming_more_than_is_armed_reports_nothing() {
        // Guards against treating a descriptor the controller does not own as
        // a completion, which would hand out a buffer being written into.
        let mut r = RingState::<4>::new();
        r.arm_all();
        for _ in 0..4 {
            assert!(r.consume().is_some());
        }
        assert_eq!(r.consume(), None);
        assert!(r.is_stalled());
    }

    #[test]
    fn steady_state_keeps_the_ring_full() {
        // Consume-then-rearm is the streaming loop; the controller must never
        // see fewer descriptors than it started with.
        let mut r = RingState::<8>::new();
        r.arm_all();
        for _ in 0..100 {
            let i = r.consume().expect("something outstanding");
            assert!(i < 8);
            r.rearm();
            assert_eq!(r.armed(), 8);
        }
        assert!(!r.is_stalled());
        assert_eq!(r.overruns(), 0);
    }

    #[test]
    fn falling_behind_drains_the_ring_and_stalls() {
        // Consuming without re-arming is what a slow consumer looks like.
        let mut r = RingState::<4>::new();
        r.arm_all();
        r.consume();
        assert_eq!(r.margin_tenths(), 7);
        r.consume();
        assert_eq!(r.margin_tenths(), 5);
        r.consume();
        r.consume();
        assert!(r.is_stalled(), "the controller has nothing left to work on");
        assert_eq!(r.margin_tenths(), 0);
    }

    #[test]
    fn recovering_from_a_stall_restores_a_full_ring() {
        let mut r = RingState::<4>::new();
        r.arm_all();
        while r.consume().is_some() {}
        assert!(r.is_stalled());

        r.note_overrun();
        r.arm_all();

        assert!(!r.is_stalled());
        assert_eq!(r.armed(), 4);
        assert_eq!(r.head(), 0, "a restart begins at the first descriptor");
        assert_eq!(r.overruns(), 1, "the lost buffers are still counted");
    }

    #[test]
    fn margin_reports_headroom_not_occupancy() {
        let mut r = RingState::<10>::new();
        r.arm_all();
        assert_eq!(r.margin_tenths(), 10);
        for _ in 0..5 {
            r.consume();
        }
        assert_eq!(r.margin_tenths(), 5);
    }

    #[test]
    fn overrun_count_saturates_rather_than_wrapping() {
        // A wrapped counter would read as healthy after a long bad run.
        let mut r = RingState::<2>::new();
        for _ in 0..3 {
            r.note_overrun();
        }
        assert_eq!(r.overruns(), 3);

        let mut r2 = RingState::<2>::new();
        r2.overruns = u32::MAX;
        r2.note_overrun();
        assert_eq!(r2.overruns(), u32::MAX);
    }
}
