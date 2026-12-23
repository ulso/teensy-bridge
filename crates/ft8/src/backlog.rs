//! Audio that has to wait while the slot before it is decoded.

/// The latest audio, oldest first, in storage that belongs to someone else.
///
/// When it is full the oldest goes. What is left is then in one piece up to
/// the present, and what is missing is the beginning of a slot, where no
/// message has begun yet, rather than a hole in the middle of them all.
#[derive(Clone, Copy, Debug, Default)]
pub struct Backlog {
    first: usize,
    len: usize,
}

impl Backlog {
    pub const fn new() -> Self {
        Self { first: 0, len: 0 }
    }

    pub fn clear(&mut self) {
        *self = Self::new();
    }

    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// Adds audio, and returns how many of the oldest samples made way.
    #[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
    pub fn push(&mut self, store: &mut [f32], audio: &[f32]) -> usize {
        let capacity = store.len();
        if capacity == 0 {
            return audio.len();
        }
        let mut dropped = 0;
        for &sample in audio {
            store[(self.first + self.len) % capacity] = sample;
            if self.len < capacity {
                self.len += 1;
            } else {
                self.first = (self.first + 1) % capacity;
                dropped += 1;
            }
        }
        dropped
    }

    /// At most `most` of the oldest samples, as far as they lie in one piece.
    #[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
    pub fn front<'a>(&self, store: &'a [f32], most: usize) -> &'a [f32] {
        let n = self.len.min(store.len() - self.first).min(most);
        &store[self.first..self.first + n]
    }

    /// Lets go of the `n` oldest samples.
    #[cfg_attr(feature = "xip", unsafe(link_section = ".xip.ft8"))]
    pub fn pop(&mut self, store: &[f32], n: usize) {
        let n = n.min(self.len);
        self.len -= n;
        self.first = if self.len == 0 { 0 } else { (self.first + n) % store.len() };
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use std::vec::Vec;

    use super::*;

    fn drain(b: &mut Backlog, store: &[f32], most: usize) -> Vec<f32> {
        let mut out = Vec::new();
        while !b.is_empty() {
            let n = {
                let part = b.front(store, most);
                assert!(!part.is_empty() && part.len() <= most);
                out.extend_from_slice(part);
                part.len()
            };
            b.pop(store, n);
        }
        out
    }

    #[test]
    fn what_goes_in_comes_out_in_order() {
        let mut store = [0.0; 10];
        let mut b = Backlog::new();
        assert_eq!(b.push(&mut store, &[1.0, 2.0, 3.0]), 0);
        assert_eq!(b.push(&mut store, &[4.0]), 0);
        assert_eq!(drain(&mut b, &store, 3), [1.0, 2.0, 3.0, 4.0]);
    }

    #[test]
    fn the_oldest_makes_way_and_is_counted() {
        let mut store = [0.0; 5];
        let mut b = Backlog::new();
        assert_eq!(b.push(&mut store, &[1.0, 2.0, 3.0, 4.0]), 0);
        assert_eq!(b.push(&mut store, &[5.0, 6.0, 7.0]), 2);
        assert_eq!(drain(&mut b, &store, 100), [3.0, 4.0, 5.0, 6.0, 7.0]);
    }

    #[test]
    fn it_can_be_filled_while_it_is_emptied() {
        let mut store = [0.0; 7];
        let mut b = Backlog::new();
        let (mut next, mut out) = (0, Vec::new());
        for _ in 0..50 {
            let new: Vec<f32> = (next..next + 3).map(|v| v as f32).collect();
            next += 3;
            assert_eq!(b.push(&mut store, &new), 0);
            let n = b.front(&store, 4).len();
            out.extend_from_slice(b.front(&store, 4));
            b.pop(&store, n);
            // A second go where the first stopped at the end of the storage.
            let n = b.front(&store, 4 - n.min(4)).len();
            out.extend_from_slice(b.front(&store, n));
            b.pop(&store, n);
        }
        out.extend(drain(&mut b, &store, 7));
        assert_eq!(out, (0..next).map(|v| v as f32).collect::<Vec<_>>());
    }

    #[test]
    fn with_no_storage_everything_is_dropped() {
        let mut b = Backlog::new();
        assert_eq!(b.push(&mut [], &[1.0, 2.0]), 2);
        assert!(b.is_empty());
    }
}
